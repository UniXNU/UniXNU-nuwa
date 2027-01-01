#!/usr/bin/env python3
"""Measure a single stable preview pair from a stitcher telemetry CSV.

Required columns: frame (capture ID), pts (seconds), pair (0 Wide/Ultra,
1 Tele/Wide), ramp (frames), registered (last request ID), wideScale, fx, fy
(per-frame camera shift), and for each region P=L/R/C: Pvalid, Presult
(result's source capture ID), Ptx, Pty (residual target), Pox, Poy (output).
Use only fixed-zoom, unit-scale runs. Shifts are in coordinator units, not
screen pixels. Duplicate polls and collection gaps are normal. Request gaps
are observed ID differences, not evidence of missed registrations. Age and
T90 are counted from the source capture, not from device motion or display.
P95 uses the nearest rank. Reused IDs or same-frame results make timing
ambiguous; do not interpret them as immediate convergence.
"""
import argparse
import csv
from itertools import groupby, pairwise
import math
from pathlib import Path
from statistics import median


def load(path):
    # Keep the last poll of each capture, so a mid-frame async update is not
    # counted as another displayed frame. Never combine separate sessions.
    frames = {}
    with path.open(newline='') as src:
        reader = csv.DictReader(src)
        required = {'frame', 'pts', 'pair', 'ramp', 'registered', 'wideScale', 'fx', 'fy'}
        required.update(p + k for p in 'LRC' for k in ('valid', 'result', 'tx', 'ty', 'ox', 'oy'))
        missing = required.difference(reader.fieldnames or ())
        if missing:
            raise ValueError(f'{path}: missing columns: {sorted(missing)}')
        for row in reader:
            frame = int(row['frame'])
            if not math.isfinite(float(row['pts'])) or not 0 <= int(row['registered']) <= frame:
                raise ValueError(f'{path}: invalid timestamp or request at frame {frame}')
            if any(row[p + 'valid'] not in ('0', '1') for p in 'LRC'):
                raise ValueError(f'{path}: invalid registration status at frame {frame}')
            vector(row, 'f')
            for prefix in 'LRC':
                vector(row, prefix + 'o')
                if row[prefix + 'valid'] == '1':
                    vector(row, prefix + 't')
            if frames and frame < next(reversed(frames)):
                raise ValueError(f'{path}: capture ID went backwards')
            frames[frame] = row
    if len(frames) < 2:
        raise ValueError(f'{path}: need at least two distinct frames')
    rows = list(frames.values())
    if len({(r['pair'], r['ramp']) for r in rows}) != 1 or rows[0]['pair'] not in ('0', '1'):
        raise ValueError(f'{path}: expected one camera pair and ramp')
    if any(float(r['wideScale']) != 1 for r in rows):
        raise ValueError(f'{path}: changing scale is not supported')
    if any(float(a['pts']) >= float(b['pts']) for a, b in pairwise(rows)):
        raise ValueError(f'{path}: timestamps must increase')
    return rows


def stats(values):
    if not values:
        return 'n/a'
    return f'{median(values):.3g}/{sorted(values)[math.ceil(.95 * len(values)) - 1]:.3g}'


def vector(row, key):
    xy = float(row[key + 'x']), float(row[key + 'y'])
    if not all(map(math.isfinite, xy)):
        raise ValueError(f"frame {row['frame']}: invalid {key} shift")
    return xy


def residual(row, prefix):
    x, y = vector(row, prefix + 'o')
    fx, fy = vector(row, 'f')
    return x - fx, y - fy


def target_shift(row, prefix):
    return vector(row, prefix + 't') if row[prefix + 'valid'] == '1' else None


def region_stats(rows, prefix):
    ages, t90 = [], []
    accepted = total = changes = ambiguous = 0
    previous = None
    last_id = 0
    for result, group in groupby(rows, key=lambda r: int(r[prefix + 'result'])):
        samples = list(group)
        first = samples[0]
        if not last_id <= result <= int(first['frame']):
            raise ValueError(f'{prefix}: inconsistent result ID {result}')
        last_id = result
        if not result:
            continue
        total += 1
        # Under load the coordinator may stamp an older completion with
        # the next request ID. Do not score it as a zero-latency result.
        target = target_shift(first, prefix)
        if result == int(first['frame']) or any(target_shift(r, prefix) != target for r in samples[1:]):
            ambiguous += 1
            previous = None
            continue
        if target is None:
            previous = None
            continue
        accepted += 1
        ages.extend(int(r['frame']) - result for r in samples)
        if previous is not None and result != int(rows[-1][prefix + 'result']):
            # First observed frame within 10% of a new target. Exclude small
            # changes and boundary groups, report how many were observed.
            delta = math.dist(previous, target)
            if delta >= 0.05:
                changes += 1
                for r in samples:
                    if math.dist(residual(r, prefix), target) <= 0.1 * delta:
                        t90.append(int(r['frame']) - result)
                        break
        previous = target
    steps = [math.dist(residual(a, prefix), residual(b, prefix))
             for a, b in pairwise(rows) if int(b['frame']) == int(a['frame']) + 1]
    timing = f'age {stats(ages)}, t90 {stats(t90)} ({len(t90)}/{changes})'
    return (f'{prefix}: scored {accepted}/{total}, ambiguous {ambiguous}, '
            f'{timing}, residual step {stats(steps)}')


def report(path):
    rows = load(path)
    start, end = rows[0], rows[-1]
    frames = int(end['frame']) - int(start['frame'])
    seconds = float(end['pts']) - float(start['pts'])
    requests = [int(k) for k, _ in groupby(rows, key=lambda r: r['registered']) if int(k) > 0]
    if len(requests) < 2:
        raise ValueError(f'{path}: need at least two registration requests')
    gaps = [b - a for a, b in pairwise(requests)]
    if any(d <= 0 for d in gaps):
        raise ValueError(f'{path}: request ID went backwards')
    motion = [math.dist(vector(a, 'f'), vector(b, 'f'))
              for a, b in pairwise(rows) if int(b['frame']) == int(a['frame']) + 1]
    print(f"{path}: pair {start['pair']}, {len(rows)}/{frames + 1} frames, {frames / seconds:.3f} fps, "
          f"ramp {start['ramp']}, request gaps {stats(gaps)}, motion step {stats(motion)} (median/p95)")
    for prefix in 'LRC':
        print(' ', region_stats(rows, prefix))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', nargs='+', type=Path)
    for path in parser.parse_args().csv:
        report(path)
