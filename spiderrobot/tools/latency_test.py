"""Measure HTTP response time of the robot (run on a laptop connected to the SpiderRobot Wi-Fi,
robot on a stand: /cmd?dir=stop removes PWM)."""
import time, statistics, urllib.request
BASE = "http://192.168.4.1"

def measure(path, n=60):
    t = []
    for _ in range(n):
        s = time.perf_counter()
        urllib.request.urlopen(BASE + path, timeout=3).read()
        t.append((time.perf_counter() - s) * 1000)
        time.sleep(0.2)
    t.sort()
    return statistics.median(t), t[int(0.95 * (len(t) - 1))], t[-1]

if __name__ == "__main__":
    for p in ["/status", "/camera", "/cmd?dir=stop"]:
        p50, p95, mx = measure(p)
        print(p, "p50=%.0f ms p95=%.0f ms max=%.0f ms" % (p50, p95, mx))
