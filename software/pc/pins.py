"""Set the LMD18200 pins on the pintest firmware, then stream position/current. Ctrl+C stops.

  py pins.py                     just stream
  py pins.py brake=0 pwm=30 dir=1  drive one way at 30 % duty (pwm is 0..100 %)
  py pins.py dir=0                 flip direction
  py pins.py brake=1 pwm=0         bridge off
"""
import os, subprocess, sys, time
from pyedbglib.hidtransport.hidtransportfactory import hid_transport
from pyedbglib.protocols.avr8protocol import Avr8Protocol as P
from pymcuprog.avrdebugger import AvrDebugger

PORTB_OUT = 0x0424
TCA0_CMP1 = 0x0A2A                                # PWM compare, 0..1000 = 0..100 %
BIT = {"dir": 2, "brake": 3}
HERE = os.path.dirname(os.path.abspath(__file__))
NM = r"C:\Program Files (x86)\Atmel\Studio\7.0\toolchain\avr8\avr8-gnu-toolchain\bin\avr-nm.exe"
sym = {l.split()[2]: int(l.split()[0], 16) & 0xFFFF
       for l in subprocess.check_output([NM, os.path.join(HERE, "..", "firmware", "pintest.elf")], text=True).splitlines()
       if len(l.split()) == 3}

t = hid_transport()
if not t.connect(product="atmel-ice"):
    sys.exit("Atmel-ICE not found")
d = AvrDebugger(t)
d.setup_session("attiny814")
d.device.avr.activate_physical()
d.attach(False)                                   # no reset: pins keep their state
p = d.device.avr.protocol
rd = lambda a, n: bytes(p.memory_read(P.AVR8_MEMTYPE_SRAM, a, n))

out = rd(PORTB_OUT, 1)[0]
for arg in sys.argv[1:]:
    name, val = arg.lower().split("=")
    if name == "pwm":
        duty = max(0, min(100, float(val)))
        p.memory_write(P.AVR8_MEMTYPE_SRAM, TCA0_CMP1, round(duty * 10).to_bytes(2, "little"))
    else:
        out = out | (1 << BIT[name]) if int(val) else out & ~(1 << BIT[name])
p.memory_write(P.AVR8_MEMTYPE_SRAM, PORTB_OUT, bytes([out]))

try:
    while True:
        o = rd(PORTB_OUT, 1)[0]
        duty = int.from_bytes(rd(TCA0_CMP1, 2), "little") / 10
        pos = int.from_bytes(rd(sym["pos"], 2), "little")
        cur = int.from_bytes(rd(sym["cur"], 2), "little")
        pins = " ".join(f"{n}={o >> b & 1}" for n, b in BIT.items())
        print(f"pwm={duty:5.1f}% {pins}   pos {pos:4d}   cur {cur:4d} counts {cur * 4.802:5.0f} mA", flush=True)
        time.sleep(0.1)
except KeyboardInterrupt:
    pass
finally:
    p.detach()
    d.device.avr.deactivate_physical()
    t.disconnect()
