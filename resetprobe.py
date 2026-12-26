"""Flash as soon as UPDI answers, then keep reading the reset log whenever it answers again."""
import subprocess, time, os, flaplink
HERE = os.path.dirname(os.path.abspath(__file__))
FLAGS = {1: "power-on", 2: "BROWN-OUT", 4: "ext", 8: "WATCHDOG", 16: "sw", 32: "updi"}

t0 = time.time()
import sys
if "--flash" in sys.argv:
    while subprocess.run(["sh", "build.sh", "flash"], cwd=HERE, capture_output=True).returncode:
        print(f"{time.time()-t0:5.1f}s waiting for UPDI (flap still plugged in?)", flush=True)
        time.sleep(1)
    print(f"{time.time()-t0:5.1f}s FLASHED", flush=True)
last = None
while time.time() - t0 < 240:
    try:
        f = flaplink.Flap(reset=False)
        r = f.read(); f.close()
        cause = ",".join(n for b, n in FLAGS.items() if r["rstfr"] & b)
        line = f"boots={r['boots']} last reset={cause} status=0x{r['status']:02x} raw={r['raw']}"
        if line != last:
            print(f"{time.time()-t0:5.1f}s {line}", flush=True); last = line
    except Exception as e:
        print(f"{time.time()-t0:5.1f}s no UPDI ({str(e)[:40]})", flush=True)
    time.sleep(1)
