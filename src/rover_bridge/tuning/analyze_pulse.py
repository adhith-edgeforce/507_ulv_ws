#!/usr/bin/env python3
"""
analyze_pulse.py  --  read a drive_logger.py CSV, split it into pulses, and
suggest bridge parameters for each. Stdlib only (csv, math) -- runs on the NX
or the laptop.

It reproduces the measurement formulas from CLOSED_LOOP_TUNING_NOTES.txt so the
numbers are consistent with the guide:

    speed_ff = (output - deadband) / ((1 - deadband) * v)        [straight]
    yaw_ff   = |(right-left)/2| / ((1 - deadband) * w)           [arc]

and for spins it reports learned breakaway, the ramp time, rate tracking, and
the in-place DRIFT (how far the vehicle translated while it should have spun on
the spot) -- the two things you care about for loaded rotations.

Usage:
    python3 analyze_pulse.py <file.csv> [--deadband 0.07] [--settle 1.5]

  --deadband  the deadband currently in bridge_507.yaml (default 0.07).
  --settle    seconds to skip at the start of each pulse before averaging,
              so the ramp / breakaway transient is excluded (default 1.5).
"""

import argparse
import csv
import math


def load(path):
    rows = []
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            try:
                rows.append({
                    't': float(r['t_rel']),
                    'cmd_v': float(r['cmd_v']), 'cmd_w': float(r['cmd_w']),
                    'v_ref': float(r['v_ref']), 'v_meas': float(r['v_meas']),
                    'w_ref': float(r['w_ref']), 'w_meas': float(r['w_meas']),
                    'left': float(r['left']), 'right': float(r['right']),
                    'throttle': float(r['throttle']), 'yaw': float(r['yaw']),
                    'ox': float(r['odom_x']), 'oy': float(r['odom_y']),
                    'oyaw': float(r['odom_yaw']),
                    'mode': r.get('ctrl_mode', ''),
                    'brk': float(r['breakaway']) if r['breakaway'] not in
                           ('', 'nan') else float('nan'),
                })
            except (ValueError, KeyError):
                continue
    return rows


def segment(rows, cmd_eps=0.02, gap_s=0.5):
    """Group contiguous rows where a command is active into pulses."""
    pulses, cur = [], []
    last_t = None
    for r in rows:
        active = abs(r['cmd_v']) > cmd_eps or abs(r['cmd_w']) > cmd_eps
        if active:
            if cur and last_t is not None and (r['t'] - last_t) > gap_s:
                pulses.append(cur)
                cur = []
            cur.append(r)
            last_t = r['t']
        else:
            if cur:
                pulses.append(cur)
                cur = []
                last_t = None
    if cur:
        pulses.append(cur)
    return [p for p in pulses if len(p) >= 3]


def classify(p, v_eps=0.03, w_eps=0.03):
    cv = sum(r['cmd_v'] for r in p) / len(p)
    cw = sum(r['cmd_w'] for r in p) / len(p)
    if abs(cv) > v_eps and abs(cw) <= w_eps:
        return 'STRAIGHT', cv, cw
    if abs(cv) > v_eps and abs(cw) > w_eps:
        return ('ARC_LEFT' if cw > 0 else 'ARC_RIGHT'), cv, cw
    if abs(cv) <= v_eps and abs(cw) > w_eps:
        return ('SPIN_LEFT' if cw > 0 else 'SPIN_RIGHT'), cv, cw
    return 'MIXED', cv, cw


def steady(p, settle):
    t_start = p[0]['t']
    s = [r for r in p if (r['t'] - t_start) >= settle]
    return s if s else p[-max(1, len(p) // 3):]


def avg(rows, key):
    return sum(r[key] for r in rows) / len(rows)


def _delta(measured, current):
    """'0.812  vs current 0.700  (Δ +0.112, +16%)'"""
    if current is None or current == 0:
        return '%.3f' % measured
    d = measured - current
    pct = 100.0 * d / abs(current)
    return '%.3f  vs current %.3f  (Δ %+.3f, %+.0f%%)' % (measured, current, d, pct)


def report(p, kind, cv, cw, deadband, settle, base):
    t0 = p[0]['t']
    dur = p[-1]['t'] - t0
    s = steady(p, settle)
    db = deadband
    print('-' * 62)
    print('PULSE  %-9s  cmd v=%+.2f w=%+.2f   %.1fs, %d rows'
          % (kind, cv, cw, dur, len(p)))

    # time until motion actually started (breakaway / start delay)
    thr = 0.05
    moving = [r for r in p if abs(r['v_meas']) > thr or abs(r['w_meas']) > 0.08]
    start_delay = (moving[0]['t'] - t0) if moving else float('nan')
    print('  start delay to motion : %.2f s' % start_delay)

    if kind == 'STRAIGHT':
        v = avg(s, 'v_meas')
        left, right = avg(s, 'left'), avg(s, 'right')
        out = 0.5 * (left + right)
        print('  v_meas (steady)       : %.3f m/s   (ref %.3f)'
              % (v, avg(s, 'v_ref')))
        print('  effort  left/right    : %.3f / %.3f   (avg %.3f)'
              % (left, right, out))
        if right > 1e-3:
            ratio = left / right
            stronger = 'RIGHT' if left > right else 'LEFT'
            print('  L/R effort ratio      : %.3f  -> %s side stronger; '
                  'arc_left_scale ~ %s'
                  % (ratio, stronger, _delta(ratio, base.get('arc_left_scale'))))
        if v > 0.05 and (1 - db) * v > 1e-6:
            ff = (out - db) / ((1 - db) * v)
            print('  => speed_ff           : %s' % _delta(ff, base.get('speed_ff')))

    elif kind.startswith('ARC'):
        w = avg(s, 'w_meas')
        left, right = avg(s, 'left'), avg(s, 'right')
        diff = 0.5 * (right - left)
        print('  w_meas (steady)       : %+.3f rad/s  (ref %+.3f, cmd %+.3f)'
              % (w, avg(s, 'w_ref'), cw))
        if abs(cw) > 1e-3:
            print('  turn tracking         : %.0f%% of commanded rate'
                  % (100.0 * w / cw))
        print('  effort  left/right    : %.3f / %.3f   (diff/2 %+.3f)'
              % (left, right, diff))
        if abs(w) > 0.05 and (1 - db) * abs(w) > 1e-6:
            ff = abs(diff) / ((1 - db) * abs(w))
            print('  => yaw_ff (%s): %s' % (kind, _delta(ff, base.get('yaw_ff'))))
        if max(left, right) > 0.68:
            print('  !! outer side near max_effort_arc (0.7) -- out of turn '
                  'headroom; this is the "weak arc" cause. Raise max_effort_arc '
                  'or loosen the turn cap (design change).')

    elif kind.startswith('SPIN'):
        w = avg(s, 'w_meas')
        peak = max((abs(r['w_meas']) for r in p), default=0.0)
        brk = next((r['brk'] for r in reversed(p)
                    if not math.isnan(r['brk'])), float('nan'))
        # ramp time: command start -> gyro confirms rotation (0.08 rad/s)
        conf = next((r for r in p if abs(r['w_meas']) > 0.08), None)
        ramp = (conf['t'] - t0) if conf else float('nan')
        # drift: net translation over the pulse (should be ~0 for in-place)
        dx = p[-1]['ox'] - p[0]['ox']
        dy = p[-1]['oy'] - p[0]['oy']
        drift = math.hypot(dx, dy)
        rotated = abs(p[-1]['oyaw'] - p[0]['oyaw'])
        print('  w_meas (steady)       : %+.3f rad/s  (cmd %+.3f)  peak %.3f'
              % (w, cw, peak))
        if abs(cw) > 1e-3:
            print('  rate tracking         : %.0f%% of commanded'
                  % (100.0 * w / cw))
        print('  learned breakaway     : %s   (set spin_breakaway_init ~ this)'
              % _delta(brk, base.get('spin_breakaway_init'))
              if not math.isnan(brk) else
              '  learned breakaway     : n/a (no /drive/status breakaway logged)')
        print('  ramp time to breakaway: %.2f s   (slow start if large; '
              'raise spin_ramp_rate / spin_breakaway_init)' % ramp)
        print('  overshoot             : peak/steady = %.2f   (>1.4 = jumps '
              'wildly at start; lower spin_run_ratio / spin_ramp_rate)'
              % (peak / w if abs(w) > 1e-3 else float('nan')))
        print('  IN-PLACE DRIFT        : %.3f m over %.2f rad  (%.3f m/rad) '
              '-- should be ~0; nonzero = left/right spin imbalance'
              % (drift, rotated, drift / rotated if rotated > 0.1 else float('nan')))


def main():
    ap = argparse.ArgumentParser(description='Analyze a bridge-tuning CSV.')
    ap.add_argument('csv', help='CSV from drive_logger.py')
    ap.add_argument('--deadband', type=float, default=0.07)
    ap.add_argument('--settle', type=float, default=1.5)
    # Current bridge_507.yaml baseline (your earlier measurement). Analyzer
    # prints measured-vs-current deltas so this is a verify-and-refine pass,
    # not a from-scratch re-derivation. Override if the config changes.
    ap.add_argument('--speed-ff', type=float, default=0.28)
    ap.add_argument('--yaw-ff', type=float, default=0.70)
    ap.add_argument('--arc-left-scale', type=float, default=1.16)
    ap.add_argument('--spin-breakaway', type=float, default=0.40)
    args = ap.parse_args()

    base = {
        'speed_ff': args.speed_ff,
        'yaw_ff': args.yaw_ff,
        'arc_left_scale': args.arc_left_scale,
        'spin_breakaway_init': args.spin_breakaway,
    }

    rows = load(args.csv)
    if not rows:
        print('No usable rows in %s' % args.csv)
        return
    pulses = segment(rows)
    print('=' * 62)
    print('File: %s   rows=%d   pulses=%d   deadband=%.3f   settle=%.1fs'
          % (args.csv, len(rows), len(pulses), args.deadband, args.settle))
    print('Baseline (bridge_507.yaml): speed_ff=%.3f yaw_ff=%.3f '
          'arc_left_scale=%.3f spin_breakaway=%.3f'
          % (base['speed_ff'], base['yaw_ff'], base['arc_left_scale'],
             base['spin_breakaway_init']))
    print('=' * 62)
    for p in pulses:
        kind, cv, cw = classify(p)
        report(p, kind, cv, cw, args.deadband, args.settle, base)
    print('-' * 62)
    print('Reminder: measure on the real surface at the load you run. '
          'Feedforward on FIRM ground first; ki_* + max_effort_* absorb rough '
          'patches and heavy loaded rotations.')


if __name__ == '__main__':
    main()
