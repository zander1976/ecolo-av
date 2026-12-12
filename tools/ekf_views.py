#!/usr/bin/env python3
"""
The two EKF views of proposal 9.4 from a recording: the checks, and the data for Rerun.

T6.1's saved viewer layout for both filters (tools/ekf_views.yaml). Read-only: it opens a
bag folder and writes next to --out.

    pixi run tools/ros.sh python3 tools/ekf_views.py bags/<drive> --out /tmp/views/<drive>
    pixi run tools/ros.sh python3 tools/ekf_views.py bags/<drive> --out ... --label "car, 4 Dec"
    pixi run -e rerun python tools/ekf_views_rerun.py /tmp/views/<drive>.npz   (the Rerun view)

For each view (local, global) it:
  1. reads every series the layout names, on one time axis (header stamps);
  2. runs the view's checks: PASS, FAIL, N/A (a topic absent: never skipped silently) or INFO;
  3. writes <out>-checks.txt, and <out>.npz (every series and the layout) for
     tools/ekf_views_rerun.py, which draws the saved Rerun views.
Exit 1 if a check FAILs. Reading needs ROS (rosbag2_py, through tools/ros.sh); the maths is
tools/ekf_views_core.py (no ROS, tested).
"""

import argparse
import json
from pathlib import Path
import sys

import ekf_views_core as core
import numpy as np
import yaml

LAYOUT = Path(__file__).resolve().parent / 'ekf_views.yaml'


def read_bag(path, want):
    """Return a finished core.Series from a bag folder (needs ROS: rosbag2_py)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    present = {t: k for t, k in types.items() if t in want}
    rec = core.Series(want)
    if not present:
        return rec.finish()
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(present)))
    classes = {t: get_message(k) for t, k in present.items()}
    while reader.has_next():
        topic, data, log_ns = reader.read_next()
        rec.add(topic, deserialize_message(data, classes[topic]), log_ns)
    return rec.finish()


def arrays(views, rec):
    """Return the npz contents: every series by 'view|panel|label|t,y' and the layout."""
    out = {}
    for vname, view in views.items():
        for panel in view['panels']:
            for s in panel['series']:
                got = rec.series(s['topic'], s['field'])
                if got is not None:
                    key = f'{vname}|{panel["name"]}|{s["label"]}'
                    out[key + '|t'], out[key + '|y'] = got
        for s in view['map']['series']:
            if rec.has(s['topic']):
                d = rec.data[s['topic']]
                key = f'{vname}|MAP|{s["label"]}'
                out[key + '|t'] = d['t'] - rec.t0
                out[key + '|x'], out[key + '|y'] = d[s['x']], d[s['y']]
    out['__views__'] = np.array(json.dumps(views))
    return out


def report(views, rec, results, bag, label):
    """Return the printout: what's present, and each check."""
    lines = [f'recording: {bag}', f'  {label}'] if label else [f'recording: {bag}']
    for t, n in sorted(rec.zero.items()):
        lines.append(f'  note: {n} message(s) on {t} had a zero stamp and were left out')
    for vname, view in views.items():
        lines.append(f'\n== view "{vname}": {view["title"]}')
        for panel in view['panels']:
            for s in panel['series']:
                got = rec.series(s['topic'], s['field'])
                if got is None:
                    lines.append(f'  absent   {s["label"]:34s} {s["topic"]}')
                    continue
                tt, yy = got
                hz = (len(tt) - 1) / (tt[-1] - tt[0]) if len(tt) > 1 and tt[-1] > tt[0] else 0
                lines.append(f'  present  {s["label"]:34s} {s["topic"]:28s} n {len(tt):6d}  '
                             f'{hz:6.1f} Hz  finite {np.isfinite(yy).mean() * 100:5.1f} %')
        for name, verdict, text in results[vname]:
            lines.append(f'  check {name:10s} {verdict:4s}  {text}')
    return '\n'.join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0].strip())
    ap.add_argument('bag', help='a bag folder (MCAP), e.g. bags/<drive>')
    ap.add_argument('--out', required=True, help='output prefix: <out>-checks.txt, <out>.npz')
    ap.add_argument('--layout', default=str(LAYOUT))
    ap.add_argument('--label', default='', help="a line under the report's title")
    a = ap.parse_args(argv)
    views = yaml.safe_load(Path(a.layout).read_text())['views']
    rec = read_bag(a.bag, core.wanted(views))
    results = core.run_checks(views, rec)
    text = report(views, rec, results, a.bag, a.label)
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(f'{a.out}-checks.txt').write_text(text + '\n')
    print(text)
    np.savez(f'{a.out}.npz', **arrays(views, rec))
    print(f'\nwrote {a.out}-checks.txt and {a.out}.npz')
    fails = sum(v == 'FAIL' for rows in results.values() for _, v, _ in rows)
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
