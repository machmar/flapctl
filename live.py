"""Live stream of flapctl's register file over the Atmel-ICE (UPDI debug). Ctrl+C to stop."""
import subprocess, sys, time
from pyedbglib.hidtransport.hidtransportfactory import hid_transport
from pymcuprog.avrdebugger import AvrDebugger

NM = r"C:\Program Files (x86)\Atmel\Studio\7.0\toolchain\avr8\avr8-gnu-toolchain\bin\avr-nm.exe"
ELF = __file__.replace("live.py", "flapctl.elf")
R = next(int(l.split()[0], 16) & 0xFFFF for l in subprocess.check_output([NM, ELF], text=True).splitlines()
         if l.endswith(" R"))  # address follows the build, never hard-coded

t = hid_transport()
if not t.connect(product="atmel-ice"):
    sys.exit("Atmel-ICE not found")
d = AvrDebugger(t)
d.setup_session("attiny814")
d.start_debugging()
d.run()
try:
    while True:
        b = bytes(d.sram_read(R, 0x18))
        u = lambda o: b[o] | b[o + 1] << 8
        raw = u(0x0A)
        print(f"raw {raw:4d}  {raw * 5 / 1023:5.3f} V   current {u(0x06):4d} mA   status 0x{b[0]:02x}", flush=True)
        time.sleep(0.05)
except KeyboardInterrupt:
    pass
finally:
    d.stop_debugging()
    t.disconnect()
