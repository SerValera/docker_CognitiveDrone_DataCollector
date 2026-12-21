#!/usr/bin/env python3
"""Audit the bundled task JSONs and label meshes (diagnostic only, always exits 0).

Usage: audit_assets.py <model_for_data_collection dir>
Reports, per <Category>/<Type>: task options whose .dae file is missing, meshes whose
texture file is missing (rendered as a blank white label), and how many tasks are affected.
"""
import glob
import json
import os
import re
import sys

TEXTURE = re.compile(r'<init_from>([^<]+\.(?:png|jpe?g|webp|JPG|PNG))</init_from>')


def main():
    root = sys.argv[1]
    for js in sorted(glob.glob(os.path.join(root, '*', '*.json'))):
        cat = os.path.basename(os.path.dirname(js))
        typ = os.path.splitext(os.path.basename(js))[0]
        folder = os.path.join(os.path.dirname(js), typ)
        with open(js, encoding='utf-8') as f:
            tasks = json.load(f)
        missing_dae, blank = set(), set()
        for task in tasks:
            for opt in task['options']:
                path = os.path.join(folder, opt)
                if not os.path.exists(path):
                    missing_dae.add(opt)
                    continue
                with open(path, errors='ignore') as f:
                    for tex in TEXTURE.findall(f.read()):
                        if not os.path.exists(os.path.join(os.path.dirname(path), tex)):
                            blank.add(opt)
        bad = missing_dae | blank
        any_bad = sum(1 for t in tasks if bad & set(t['options']))
        correct_bad = sum(1 for t in tasks if t['options'][int(t['correct']) - 1] in bad)
        print('[audit] %s/%s: %d tasks; missing .dae %s; missing texture %s; tasks with a bad option %d; '
              'with a bad correct option %d' % (cat, typ, len(tasks), sorted(missing_dae) or '-',
                                                sorted(blank) or '-', any_bad, correct_bad))
    return 0


if __name__ == '__main__':
    sys.exit(main())
