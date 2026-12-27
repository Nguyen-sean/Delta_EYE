"""Tăng tốc từng nấc đến khi mất bước nhiều. 3 motor cùng quay tới lui LOW..HIGH độ.
Chạy:  ~/.mpremote-venv/bin/python -B test/tang_toc.py     (Ctrl+C để dừng)
Cuối bài luôn trả maxhz/accel về giá trị ban đầu (node lưu vào config)."""
import os
import signal
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                'ros2_ws/src/delta_eye_v3'))
from delta_eye_v3 import rig as R   # noqa: E402

LOW, HIGH, TRIPS = 6.0, 22.0, 6
LEVELS = ((2000, 6000), (2500, 10000), (3000, 15000), (3500, 20000), (4000, 28000),
          (4500, 36000), (5000, 45000), (6000, 60000), (7000, 80000), (8000, 100000))
TOO_MANY = 6            # số lần node phải sửa mất bước trong 1 nấc
SPD = 14 * 1600 / 360   # vi bước / độ
R.QUERY_S = 0.05

logs, fixes, quit_now = [], [], []


def log(s):
    logs.append(s)
    if 'Encoder:' in s:
        fixes.append(s)
    if 'Đã nghe' not in s:
        print('   ', s, flush=True)


r = R.Rig(eyes=(1,), neutral_file='/nonexistent', log=log)
for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
    signal.signal(s, lambda *a: quit_now.append(1))


def run(sec, until=lambda: False, force=False):
    end = time.monotonic() + sec
    while time.monotonic() < end and (force or not (quit_now or r.fault)) and not until():
        r.service()
        time.sleep(0.001)


def there(deg):
    return all(n.state == R.ST_IDLE and abs(n.pos / 1000 - deg) < 0.4 for n in r.nodes.values())


def go(deg):
    why = r.move({i: deg for i in r.ids}, 0)
    if why:
        raise SystemExit('Dừng: ' + why)
    t = time.monotonic()
    run(0.15)
    run(6, lambda: there(deg))
    if not (there(deg) or r.fault or quit_now):
        raise SystemExit('Dừng: không tới đích %.1f độ sau 6 s' % deg)
    return time.monotonic() - t


def set_speed(maxhz, accel, force=False):
    r.set_speed(maxhz, accel)
    run(3, lambda: all(n.cfg and n.cfg['maxhz'] == maxhz and n.cfg['accel'] == accel
                       for n in r.nodes.values()), force)
    return all(n.cfg and n.cfg['maxhz'] == maxhz and n.cfg['accel'] == accel for n in r.nodes.values())


original = None
try:
    run(3)
    why = r.why_not_ready()
    if why:
        raise SystemExit('Dừng: ' + why)
    original = (int(r.nodes[1].cfg['maxhz']), int(r.nodes[1].cfg['accel']))
    go(LOW)
    print('maxhz  accel   độ/s  s/lượt  s lý thuyết  sửa bước', flush=True)
    for maxhz, accel in LEVELS:
        if quit_now or r.fault:
            break
        if not set_speed(maxhz, accel):
            raise SystemExit('Dừng: node không nhận tốc độ mới')
        before, times = len(fixes), []
        for _ in range(TRIPS):
            for goal in (HIGH, LOW):
                times.append(go(goal))
                if r.fault or quit_now or len(fixes) - before >= TOO_MANY:
                    break
            else:
                continue
            break
        run(0.5)
        d = (HIGH - LOW) * SPD
        ideal = d / maxhz + maxhz / accel
        n = len(fixes) - before
        print('%5d %6d %6.0f %7.2f %12.2f %9d' % (maxhz, accel, maxhz / SPD,
              sum(times) / len(times), ideal, n), flush=True)
        if n >= TOO_MANY or r.fault:
            print('=> Mất bước nhiều ở nấc này', flush=True)
            break
finally:
    fault = r.fault
    r.stop()
    run(1, force=True)
    print('fault:', fault, flush=True)
    if fault:
        r.clear()
        run(1.5, force=True)
        r.fault = None
    if original:
        print('Trả tốc độ về', original, '->', 'OK' if set_speed(*original, force=True) else 'CHƯA ĐƯỢC', flush=True)
    for i, n in r.nodes.items():
        print('n%d state=%s homed=%s pos=%.2f err=%d' % (
            i, None if n.state is None else R.STATE_NAMES[n.state], n.homed, n.pos / 1000, n.err))
