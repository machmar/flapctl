"""Talk to the running flapctl firmware through the Atmel-ICE (UPDI debug RAM access, CPU keeps running)."""
import os, struct, subprocess
from pyedbglib.hidtransport.hidtransportfactory import hid_transport
from pymcuprog.avrdebugger import AvrDebugger

HERE = os.path.dirname(os.path.abspath(__file__))
NM = r"C:\Program Files (x86)\Atmel\Studio\7.0\toolchain\avr8\avr8-gnu-toolchain\bin\avr-nm.exe"
FMT = "<BBHhHhHHHHHHHHHBBHBH"   # must match regs_t in flapctl.c
FIELDS = ("status cmd target position current duty raw raw_open raw_closed "
          "kp ki kd ilim cur_raw target_req rstfr boots ticks adcn dmax").split()
OFS = {"kp": 0x10, "ki": 0x12, "kd": 0x14, "ilim": 0x16, "dmax": 0x21}


class Flap:
    def __init__(self, reset=True):
        out = subprocess.check_output([NM, os.path.join(HERE, "..", "firmware", "flapctl.elf")], text=True)
        self.addr = next(int(l.split()[0], 16) & 0xFFFF for l in out.splitlines() if l.endswith(" R"))
        self.t = hid_transport()
        if not self.t.connect(product="atmel-ice"):
            raise RuntimeError("Atmel-ICE not found")
        self.d = AvrDebugger(self.t)
        self.d.setup_session("attiny814")
        if reset:
            self.d.start_debugging()  # resets the chip -> it recalibrates (~1 s)
            self.d.run()
        else:                         # attach to the running firmware, RAM untouched
            self.d.device.avr.activate_physical()
            self.d.attach(False)

    def read(self):
        b = bytes(self.d.sram_read(self.addr, struct.calcsize(FMT)))
        return dict(zip(FIELDS, struct.unpack(FMT, b)))

    def _w16(self, ofs, v):
        self.d.sram_write(self.addr + ofs, list(struct.pack("<H", int(v))))

    def set_open_percent(self, pct):
        """0 % = fully closed, 100 % = fully open."""
        self._w16(0x1A, round((100 - max(0.0, min(100.0, pct))) * 10))   # firmware works in permille closed
        self.d.sram_write(self.addr + 1, [2])                             # cmd 2: apply atomically

    def set(self, name, v):
        self._w16(OFS[name], v)

    def close(self):
        # detach without halting: a halted core would freeze the PWM output wherever it was
        try:
            self.d.device.avr.protocol.detach()
            self.d.device.avr.deactivate_physical()
        finally:
            self.t.disconnect()


def open_percent(r):
    return 100 - r["position"] / 10
