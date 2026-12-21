#!/usr/bin/env python3
"""Checks a capture from capture_imu.py against the raw ESP32 lines. Needs no ROS.

1. Every /imu message has the same values as the raw ESP32 line with the same ESP32 time.
2. The first settle + calibration samples give no odometry; every later sample gives one.
3. Every /odom message equals an independent recalculation from the raw lines.

Writes odom_check.csv (recalculated and published values side by side) in the capture folder.
Usage: python3 validate_odometry.py <capture folder> [--settle 20] [--calibration 10]
"""
import argparse
import csv
import math
import os

TOLERANCE = 1e-6  # m, rad, m/s


def read(path):
    with open(path) as f:
        return [[float(v) for v in row] for row in list(csv.reader(f))[1:] if row]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('folder')
    parser.add_argument('--settle', type=int, default=20)
    parser.add_argument('--calibration', type=int, default=10)
    args = parser.parse_args()
    raw = read(os.path.join(args.folder, 'raw.csv'))
    imu = read(os.path.join(args.folder, 'imu.csv'))
    odom = read(os.path.join(args.folder, 'odom.csv'))
    by_time = {int(r[1]): r[2:8] for r in raw}

    # 1. Match each /imu message to a raw line. The stamp moves exactly with the ESP32 time.
    first = [int(r[1]) for r in raw if r[2:8] == imu[0][1:7]]
    if not first:
        print('FAIL 1: the first /imu message matches no raw line')
        return
    t0 = first[0]
    samples, mismatches = [], 0
    for m in imu:
        t = t0 + round((m[0] - imu[0][0]) * 1000.0)
        values = by_time.get(t)
        if values != m[1:7]:
            mismatches += 1
        samples.append((t, m))
    published = {t for t, _ in samples}
    missed = [t for t in by_time if t0 <= t <= samples[-1][0] and t not in published]
    print(f'1. raw lines: {len(raw)}, /imu messages: {len(imu)}, different from raw: {mismatches},'
          f' raw lines in that period not published: {len(missed)}')

    # 2. and 3. Recalculate the odometry from the raw lines.
    skip = args.settle + args.calibration
    calibration = [by_time[t] for t, _ in samples[args.settle:skip]]
    bias_ax = sum(v[0] for v in calibration) / len(calibration)
    bias_ay = sum(v[1] for v in calibration) / len(calibration)
    bias_gz = sum(v[5] for v in calibration) / len(calibration)
    x = y = yaw = vx = vy = 0.0
    expected = []
    for (t_prev, _), (t, m) in zip(samples[skip - 1:], samples[skip:]):
        dt = (t - t_prev) / 1000.0
        ax, ay, gz = by_time[t][0] - bias_ax, by_time[t][1] - bias_ay, by_time[t][5] - bias_gz
        vx += (math.cos(yaw) * ax - math.sin(yaw) * ay) * dt
        vy += (math.sin(yaw) * ax + math.cos(yaw) * ay) * dt
        x += vx * dt
        y += vy * dt
        yaw += gz * dt
        expected.append((t, m[0], x, y, yaw, vx, vy))
    print(f'2. samples: {len(samples)}, without odometry: {skip},'
          f' /odom expected: {len(expected)}, received: {len(odom)}')

    worst = 0.0
    with open(os.path.join(args.folder, 'odom_check.csv'), 'w') as f:
        f.write('t_ms,stamp_s,x_calc,x_pub,y_calc,y_pub,yaw_calc,yaw_pub,vx_calc,vx_pub,'
                'vy_calc,vy_pub,max_diff\n')
        for e, o in zip(expected, odom):
            pub = (o[1], o[2], o[3], o[4], o[5])
            diffs = [abs(a - b) for a, b in zip(e[2:], pub)]
            # /odom gives yaw as a quaternion, so it wraps around after a full turn.
            diffs[2] = abs(math.atan2(math.sin(e[4] - o[3]), math.cos(e[4] - o[3])))
            diff = max(diffs)
            diff = max(diff, abs(e[1] - o[0]))  # same stamp as the /imu message
            worst = max(worst, diff)
            pairs = ','.join(f'{a},{b}' for a, b in zip(e[2:], pub))
            f.write(f'{e[0]},{e[1]:.6f},{pairs},{diff}\n')
    print(f'3. largest difference recalculated vs /odom: {worst:.2e}')
    print(f'   bias ax={bias_ax:.4f} ay={bias_ay:.4f} gz={bias_gz:.5f}')
    if expected:
        e = expected[-1]
        print(f'   after {(e[0] - samples[skip - 1][0]) / 1000:.1f} s: x={e[2]:.3f} m,'
              f' y={e[3]:.3f} m, yaw={math.degrees(e[4]):.1f} deg')

    ok = (mismatches == 0 and len(odom) == len(expected) and worst < TOLERANCE)
    print('PASS' if ok else 'FAIL')


if __name__ == '__main__':
    main()
