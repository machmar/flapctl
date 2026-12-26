"""Flap position app for the flapctl firmware. Streams position and current, takes targets.

  py -3 flap.py [max_pwm_percent]     default: MAX_PWM in flapctl.c

While it runs, type and press Enter:
  0..100   target, % open (0 = closed, 100 = open)
  m 40     max PWM duty 40 %
  c        recalibrate (runs into both end stops)
  q        quit (flap keeps its last target)
"""
import sys, threading, time
from flaplink import Flap, open_percent

f = Flap(reset=False)                      # attach to the running firmware, no recalibration
if len(sys.argv) > 1:
    f.set("dmax", max(0, min(100, float(sys.argv[1]))) * 10)   # else keep the firmware's MAX_PWM
lock, quit = threading.Lock(), threading.Event()


def keys():
    for line in sys.stdin:
        w = line.split()
        try:
            with lock:
                if not w: continue
                if w[0] == "q": break
                if w[0] == "c": f.d.sram_write(f.addr + 1, [1])
                elif w[0] == "m": f.set("dmax", max(0, min(100, float(w[1]))) * 10)
                else: f.set_open_percent(float(w[0]))
        except (ValueError, IndexError):
            print("?  0..100 | m <max %> | c | q")
    quit.set()


threading.Thread(target=keys, daemon=True).start()
try:
    while not quit.is_set():
        with lock:
            r = f.read()
        print(f"target {100 - r['target'] / 10:5.1f}%   pos {r['raw']:4d} {open_percent(r):5.1f}%   "
              f"cur {r['cur_raw']:4d} {r['current']:5d} mA   pwm {r['duty'] / 10:+6.1f}% (max {r['dmax'] / 10:.0f}%)   "
              f"{'CAL ' if r['status'] & 32 else ''}{'FAIL ' if r['status'] & 2 else ''}"
              f"{'ok' if r['status'] & 4 else ''}  boots {r['boots']}", flush=True)
        time.sleep(0.1)
except KeyboardInterrupt:
    pass
finally:
    f.close()
