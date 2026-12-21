#!/usr/bin/env python3
"""Check CognitiveDrone episode folders (data.csv + images/ + setup.json).

Usage: check_dataset.py <root> [--expect N]

Every episode found below <root> must satisfy the replication pass criterion:
  * data.csv has the 12-column header written by camera_move.py,
  * one image per data.csv row, images are 256x256 and not blank (std > 10),
  * at least 10 distinct images per episode,
  * 45 <= rows <= 75 (range of the authors' 218 bundled validation episodes),
  * the last recorded (x, y) is within 0.65 m of the correct gate
    (gate centres from objects_tasks/scene_setup.csv; authors' max: 0.60 m).
Prints one line per episode and a summary; exit code 0 only if all pass.
"""
import argparse
import csv
import glob
import hashlib
import json
import os
import statistics
import sys

from PIL import Image, ImageStat

HEADER = ['frame_id', 'dx', 'dy', 'dz', 'angle', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw']
GATES = {1: (4.0, 4.0), 2: (5.0, 0.0), 3: (4.0, -4.0)}
MIN_ROWS, MAX_ROWS, MAX_DIST = 45, 75, 0.65


def check_episode(ep):
    problems = []
    with open(os.path.join(ep, 'data.csv'), newline='') as f:
        reader = csv.reader(f)
        header = next(reader)
        rows = [r for r in reader if r]
    with open(os.path.join(ep, 'setup.json')) as f:
        setup = json.load(f)
    if header != HEADER:
        problems.append('header %s' % header)
    images = sorted(glob.glob(os.path.join(ep, 'images', '*.jpg')))
    if len(images) != len(rows):
        problems.append('rows %d != images %d' % (len(rows), len(images)))
    if not MIN_ROWS <= len(rows) <= MAX_ROWS:
        problems.append('rows %d outside [%d, %d]' % (len(rows), MIN_ROWS, MAX_ROWS))
    gate = int(setup['correct'])
    dist = float('nan')
    if rows:
        x, y = float(rows[-1][5]), float(rows[-1][6])
        dist = ((x - GATES[gate][0]) ** 2 + (y - GATES[gate][1]) ** 2) ** 0.5
        if not dist <= MAX_DIST:
            problems.append('final distance to gate %d = %.2f m' % (gate, dist))
    digests = set()
    blank = 0
    sizes = set()
    for path in images:
        with open(path, 'rb') as f:
            digests.add(hashlib.sha256(f.read()).hexdigest())
        with Image.open(path) as im:
            sizes.add(im.size)
            if max(ImageStat.Stat(im.convert('L')).stddev) <= 10:
                blank += 1
    if sizes != {(256, 256)}:
        problems.append('image sizes %s' % sorted(sizes))
    if blank:
        problems.append('%d blank images' % blank)
    if len(digests) < 10:
        problems.append('only %d distinct images' % len(digests))
    return {'ep': ep, 'gate': gate, 'rows': len(rows), 'distinct': len(digests),
            'dist': dist, 'prompt': setup.get('prompt', ''), 'problems': problems}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('root')
    ap.add_argument('--expect', type=int, default=0, help='expected number of episodes')
    args = ap.parse_args()
    eps = sorted(os.path.dirname(p) for p in glob.glob(os.path.join(args.root, '**', 'data.csv'), recursive=True))
    results = [check_episode(ep) for ep in eps]
    for r in results:
        status = 'ok' if not r['problems'] else 'BAD ' + '; '.join(r['problems'])
        print('[check] %s | gate %d | rows %d | distinct %d | final dist %.2f m | %s | %s' % (
            os.path.relpath(r['ep'], args.root), r['gate'], r['rows'], r['distinct'], r['dist'], r['prompt'], status))
    bad = [r for r in results if r['problems']]
    if results:
        print('[check] episodes=%d bad=%d rows mean=%.1f min=%d max=%d final dist mean=%.2f max=%.2f m' % (
            len(results), len(bad), statistics.mean(r['rows'] for r in results), min(r['rows'] for r in results),
            max(r['rows'] for r in results), statistics.mean(r['dist'] for r in results), max(r['dist'] for r in results)))
    ok = results and not bad and (not args.expect or len(results) == args.expect)
    if args.expect and len(results) != args.expect:
        print('[check] expected %d episodes, found %d' % (args.expect, len(results)))
    print('[check] RESULT: %s' % ('PASS' if ok else 'FAIL'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
