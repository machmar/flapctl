"""Stream tick rate, mode, duty, current, position; reconnects after power cycles."""
import time, flaplink
f, t0, pt, pk = None, time.time(), 0, None
while time.time() - t0 < 120:
    try:
        if f is None:
            f = flaplink.Flap(reset=False); pk = None
        r = f.read(); now = time.time()
        rate = (r["ticks"] - pk) % 65536 / (now - pt) if pk is not None else 0
        pt, pk = now, r["ticks"]
        print(f"{now-t0:5.1f}s ticks/s={rate:6.0f} status=0x{r['status']:02x} boots={r['boots']} adcn={r['adcn']:2d} duty={r['duty']:5d} "
              f"cur={r['current']:5d}mA raw={r['raw']:4d}", flush=True)
    except Exception as e:
        print(f"{time.time()-t0:5.1f}s ERR {str(e)[:50]}", flush=True)
        try: f.t.disconnect()
        except Exception: pass
        f = None; time.sleep(0.5)
    time.sleep(0.2)
