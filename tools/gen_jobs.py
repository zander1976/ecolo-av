#!/usr/bin/env python3
"""
Write docs/bench-to-road.md's job tables from docs/jobs.yaml. No ROS needed.

usage: tools/gen_jobs.py            (writes the tables between the `<!-- jobs: ... -->` marks)
       tools/gen_jobs.py --check    (exit 1 if the document is out of date)

The web page's Tests, Jobs list reads the same file (aav_web's jobs.rs), so the page and
the document can't disagree (docs/designs/2026-12-28_the-garage.md, 7).
"""

from pathlib import Path
import re
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
JOBS = ROOT / 'docs' / 'jobs.yaml'
PAGE = ROOT / 'docs' / 'bench-to-road.md'
STAGES = ('laptop', 'bench', 'hall', 'lot', 'roads')
COLUMNS = {'job': 'Job', 'how': 'How', 'pass': 'Pass'}
BLOCK = re.compile(r'(<!-- jobs: (\S+) [^\n]*-->\n\n).*?(\n<!-- /jobs -->)', re.S)


def problems(spec):
    """Return what is wrong with the file, in words."""
    found = []
    parts = {p['id']: p for p in spec['parts']}
    for p in spec['parts']:
        if p['stage'] not in STAGES:
            found.append(f"part {p['id']}: stage {p['stage']} is not one of {STAGES}")
        found += [f"part {p['id']}: no folder {c}" for c in p['code']
                  if not (ROOT / c).exists()]
    seen = set()
    for j in spec['jobs']:
        if j['id'] in seen:
            found.append(f"{j['id']} is there twice")
        seen.add(j['id'])
        if j['part'] not in parts:
            found.append(f"{j['id']}: no part {j['part']}")
        found += [f"{j['id']}: no {k}" for k in COLUMNS if not str(j.get(k, '')).strip()]
        if extra := set(j) - {'id', 'part', 'left', 'who', 'done', 'try', *COLUMNS}:
            found.append(f"{j['id']}: {', '.join(sorted(extra))} means nothing here")
    return found


def table(spec, part_id):
    """Return one part's table."""
    part = next(p for p in spec['parts'] if p['id'] == part_id)
    columns = part.get('columns', COLUMNS)
    out = [f"| # | {' | '.join(columns.values())} | Name |", '|---' * (len(columns) + 2) + '|']
    for j in spec['jobs']:
        if j['part'] == part_id:
            who = j.get('who') or '____'
            if j.get('done'):
                who = f"✅ {who}, {j['done']}"
            out.append(f"| {j['id']} | {' | '.join(str(j[c]) for c in columns)} | {who} |")
    return '\n'.join(out) + '\n'


def render(spec, page):
    """Return the document with every table written again."""
    marked = [m[2] for m in BLOCK.finditer(page)]
    if marked != [p['id'] for p in spec['parts']]:
        raise ValueError(f"{PAGE.name}'s marks are {marked}: one a part, in jobs.yaml's order")
    return BLOCK.sub(lambda m: m[1] + table(spec, m[2]) + m[3], page)


def main():
    """Write the tables, or check them."""
    spec = yaml.safe_load(JOBS.read_text(encoding='utf-8'))
    if wrong := problems(spec):
        sys.exit('docs/jobs.yaml: ' + '; '.join(wrong))
    page = PAGE.read_text(encoding='utf-8')
    new = render(spec, page)
    if '--check' in sys.argv[1:]:
        if new != page:
            sys.exit('docs/bench-to-road.md is out of date: python3 tools/gen_jobs.py')
    elif new != page:
        PAGE.write_text(new, encoding='utf-8')


if __name__ == '__main__':
    main()
