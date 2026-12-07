import socket
import sys
import time

host = sys.argv[1]
port = int(sys.argv[2])
n = int(sys.argv[3]) if len(sys.argv) > 3 else 12
ts = []
for _ in range(n):
    s = socket.socket()
    s.settimeout(3)
    t = time.perf_counter()
    try:
        s.connect((host, port))
        ts.append((time.perf_counter() - t) * 1000)
    except Exception as e:
        print("err", e)
        break
    finally:
        s.close()
    time.sleep(0.1)
if ts:
    ts.sort()
    print(f"{host}:{port} n={len(ts)} min={ts[0]:.1f} "
          f"median={ts[len(ts)//2]:.1f} max={ts[-1]:.1f} ms")
