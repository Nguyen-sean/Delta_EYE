"""Cho mắt 1 quay vòng tròn liên tục để test. Ctrl+C để dừng.
Chạy:  ~/.mpremote-venv/bin/python -B test/chay_lien_tuc.py [số giây=600] [độ nghiêng=5] [giây mỗi vòng=8]
Chưa calib: lấy NEUTRAL độ cho cả 3 motor làm vị trí giữa."""
import os
import signal
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                'ros2_ws/src/delta_eye_v3'))
from delta_eye_v3 import rig as R   # noqa: E402

NEUTRAL = 12.8
total, tilt, period = [float(a) for a in (sys.argv[1:] + ['600', '5', '8'][len(sys.argv) - 1:])]
tilt = min(tilt, 8.0)
r = R.Rig(eyes=(1,), neutral_file='/nonexistent', log=lambda s: print(s, flush=True))
r.neutral = {1: [NEUTRAL] * 3}
quit_now = []
for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
    signal.signal(s, lambda *a: quit_now.append(1))


def run(sec, until=lambda: False):
    end = time.monotonic() + sec
    while time.monotonic() < end and not quit_now and not r.fault and not until():
        r.service()
        time.sleep(0.002)


def check(why):
    if why:
        raise SystemExit('Dừng: ' + why)


try:
    run(3)
    check(r.why_not_ready(False))
    if not all(n.homed for n in r.nodes.values()):
        print('Chưa home -> home', flush=True)
        check(r.home())
        run(45, lambda: all(n.homed and n.state == R.ST_IDLE for n in r.nodes.values()))
    check(r.why_not_ready())
    check(r.look(0, 0, 0, 3000))
    run(3.5)
    check(r.look(0, tilt, 0, 1500))
    run(2)
    print('Bắt đầu quay: nghiêng {:g} độ, {:g} s/vòng, tối đa {:g} s'.format(tilt, period, total), flush=True)
    t0 = report = time.monotonic()
    while not quit_now and not r.fault and time.monotonic() - t0 < total:
        t = time.monotonic() - t0
        check(r.look(360 * t / period % 360, tilt, 0, 100))
        run(0.05)
        if time.monotonic() - report >= 10:
            report = time.monotonic()
            print('{:4.0f} s  '.format(t) + '  '.join(
                'n{} {:5.2f}'.format(i, n.pos / 1000) for i, n in r.nodes.items()), flush=True)
    if not quit_now and not r.fault:
        check(r.look(0, 0, 0, 2000))
        run(2.5)
finally:
    r.stop()
    print('Đã dừng. fault:', r.fault, flush=True)
