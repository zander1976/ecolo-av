#!/usr/bin/env python3
"""
Write the job documents from docs/jobs.yaml. No ROS needed.

usage: tools/gen_jobs.py            (writes them)
       tools/gen_jobs.py --check    (exit 1 if one is out of date)

| Document | Gets |
|---|---|
| docs/steps-<n>-<stage>.md | all of it: a card for each job, its steps and its picture |
| docs/bench-to-road.md | the short tables, between the `<!-- jobs: ... -->` marks |
| docs/every-step.md | who leads what, between the `<!-- leads -->` marks |

The web page's Tests, Jobs list reads the same file (aav_web's jobs.rs), so the page and
the documents can't disagree (docs/designs/2026-12-28_the-garage.md, 7).
"""

from pathlib import Path
import re
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / 'docs'
JOBS = DOCS / 'jobs.yaml'
PAGE = DOCS / 'bench-to-road.md'
HEAD = DOCS / 'every-step.md'
# Each stage, in order: its page's title, and what it is for.
STAGES = {
    'laptop': ('Your laptop', 'Learn what a healthy car looks like, break it, and swap its '
               'parts. No car, no risk. **Start here today.**'),
    'setup': ('Set up the car', 'Every computer on the newest software, every sensor fitted '
              'and talking, the car measured. **Nothing moves.**'),
    'bench': ('The bench', 'The car on stands. Is each sensor right? Does every stop work? '
              '**Nobody leaves the bench until all of it passes.**'),
    'hall': ('The hall', 'How does this car move, and does it know where it is with no GPS? '
             '**Nobody stands in front of a moving car: we use a dummy.**'),
    'lot': ('The parking lot', 'Every way of knowing where we are, every driver, and every kind '
            'of thing in the way: pretend first, then a dummy. **Never a person.**'),
    'roads': ('The roads', 'Watch real traffic, then ride along with it, then join it. '
              '**Only with permission, and a safety driver.**'),
}
COLUMNS = {'job': 'Job', 'how': 'How', 'pass': 'Pass'}
WORDS = ('ask', 'time', 'shows', 'not')
OPTIONAL = {'fools', 'picture', 'words', 'photo', 'left', 'who', 'done', 'try'}
BLOCK = re.compile(r'(<!-- jobs: (\S+) [^\n]*-->\n\n).*?(\n<!-- /jobs -->)', re.S)
LEADS = re.compile(r'(<!-- leads [^\n]*-->\n\n).*?(\n<!-- /leads -->)', re.S)


def steps_page(stage):
    """Return the name of a stage's page."""
    return f'steps-{list(STAGES).index(stage)}-{stage}.md'


def problems(spec):
    """Return what is wrong with the file, in words."""
    found = []
    parts = {p['id']: p for p in spec['parts']}
    for p in spec['parts']:
        if p['stage'] not in STAGES:
            found.append(f"part {p['id']}: stage {p['stage']} is not one of {tuple(STAGES)}")
        found += [f"part {p['id']}: no folder {c}" for c in p['code']
                  if not (ROOT / c).exists()]
    seen = set()
    for j in spec['jobs']:
        if j['id'] in seen:
            found.append(f"{j['id']} is there twice")
        seen.add(j['id'])
        if j['part'] not in parts:
            found.append(f"{j['id']}: no part {j['part']}")
        found += [f"{j['id']}: no {k}" for k in (*COLUMNS, *WORDS)
                  if not str(j.get(k, '')).strip()]
        if not j.get('steps'):
            found.append(f"{j['id']}: no steps")
        if not (j.get('picture') or j.get('photo')):
            found.append(f"{j['id']}: no picture, and no photo asked for")
        if j.get('picture') and not (DOCS / j['picture']).exists():
            found.append(f"{j['id']}: no picture docs/{j['picture']}")
        if j.get('picture') and not j.get('words'):
            found.append(f"{j['id']}: no words under its picture")
        known = {'id', 'part', 'steps', *COLUMNS, *WORDS, *OPTIONAL}
        if extra := set(j) - known:
            found.append(f"{j['id']}: {', '.join(sorted(extra))} means nothing here")
    return found


def name(job, blank='____'):
    """Return who has a job, and its proof once it is done."""
    who = job.get('who') or blank
    return f"✅ {who}, {job['done']}" if job.get('done') else who


def table(spec, part_id):
    """Return one part's short table."""
    part = next(p for p in spec['parts'] if p['id'] == part_id)
    columns = part.get('columns', COLUMNS)
    page = steps_page(part['stage'])
    out = [f"| # | {' | '.join(columns.values())} | Name |", '|---' * (len(columns) + 2) + '|']
    for j in spec['jobs']:
        if j['part'] == part_id:
            out.append(f"| [{j['id']}]({page}#{j['id'].lower()}) | "
                       f"{' | '.join(str(j[c]) for c in columns)} | {name(j)} |")
    return '\n'.join(out) + '\n'


def leads(spec):
    """Return the table of who leads each part."""
    out = ['| Part | Jobs | It takes | Leads it |', '|---|---|---|---|']
    for p in spec['parts']:
        ids = [j['id'] for j in spec['jobs'] if j['part'] == p['id']]
        done = sum(bool(j.get('done')) for j in spec['jobs'] if j['part'] == p['id'])
        out.append(f"| [{p['title']}]({steps_page(p['stage'])}#part-{p['id'].lower()}) | "
                   f"{done} of {len(ids)} done | {p['needs']} | {p.get('lead') or '____'} |")
    return '\n'.join(out) + '\n'


def capital(text):
    """Return the text with its first letter large, past any **."""
    return re.sub(r'[a-z]', lambda m: m[0].upper(), text, count=1) if re.match(
        r'\**[a-z]', text) else text


def card(job):
    """Return a job's card: the question, the steps, what it proves and what it does not."""
    out = [f"### {job['id']} · {capital(job['job'])} {{#{job['id'].lower()}}}", '',
           f"> **We want to know:** {job['ask']}", '']
    if job.get('picture'):
        out += [f"![{job['words']}]({job['picture']})", '', f"*Picture: {job['words']}*", '']
    out += [f"**Time, people, things:** {job['time']}", '']
    out += [f'{n}. {step}' for n, step in enumerate(job['steps'], 1)]
    out += ['', '| | |', '|---|---|', f"| **It counts when** | {job['pass']} |",
            f"| **It proves** | {job['shows']} |",
            f"| **It does not prove** | {job['not']} |"]
    if job.get('fools'):
        out.append(f"| **What can fool us** | {job['fools']} |")
    if job.get('left'):
        out.append(f"| **Nobody has yet** | {job['left']} |")
    if job.get('photo'):
        out.append(f"| **📷 Take this photo** | {job['photo']} |")
    # A how that is a row of the checklist ("4") says so.
    how = str(job['how'])
    if how == 'all' or re.fullmatch(r'[\d.]+( to [\d.]+)?', how):
        how = f'[First-drive checklist](first-drive-checklist.md), {how}'
    out += [f'| **More** | {how} |', f"| **Name** | {name(job, '________')} |", '']
    return out


def stage_page(spec, stage):
    """Return one stage's page, all its cards."""
    title, words = STAGES[stage]
    number = list(STAGES).index(stage)
    parts = [p for p in spec['parts'] if p['stage'] == stage]
    every = list(STAGES)
    out = [f'# Step by step {number}: {title}', '',
           '<!-- Made from docs/jobs.yaml by tools/gen_jobs.py: edit that, never this. -->', '',
           words, '', 'What the boxes mean, the addresses and the rules: '
           '[Every step](every-step.md).', '', '| Part | Jobs | It takes |', '|---|---|---|']
    for p in parts:
        ids = ' '.join(f"[{j['id']}](#{j['id'].lower()})" for j in spec['jobs']
                       if j['part'] == p['id'])
        out.append(f"| [{p['title']}](#part-{p['id'].lower()}) | {ids} | {p['needs']} |")
    out.append('')
    for p in parts:
        out += ['---', '', f"## {p['title']} {{#part-{p['id'].lower()}}}", '',
                f"**It takes:** {p['needs']}. **Leads it:** {p.get('lead') or '________'}", '']
        for j in spec['jobs']:
            if j['part'] == p['id']:
                out += card(j)
    if number + 1 < len(every):
        after = every[number + 1]
        out += ['---', '', f'All of it passed? Next: [{STAGES[after][0]}]({steps_page(after)}).']
    return '\n'.join(out).rstrip() + '\n'


def render(spec, page):
    """Return bench-to-road.md with every table written again."""
    marked = [m[2] for m in BLOCK.finditer(page)]
    if marked != [p['id'] for p in spec['parts']]:
        raise ValueError(f"{PAGE.name}'s marks are {marked}: one a part, in jobs.yaml's order")
    return BLOCK.sub(lambda m: m[1] + table(spec, m[2]) + m[3], page)


def documents(spec):
    """Return every document as it should be, by its path."""
    head = HEAD.read_text(encoding='utf-8')
    if not LEADS.search(head):
        raise ValueError(f'{HEAD.name} has no <!-- leads --> marks')
    return {PAGE: render(spec, PAGE.read_text(encoding='utf-8')),
            HEAD: LEADS.sub(lambda m: m[1] + leads(spec) + m[2], head),
            **{DOCS / steps_page(stage): stage_page(spec, stage) for stage in STAGES}}


def main():
    """Write the documents, or check them."""
    spec = yaml.safe_load(JOBS.read_text(encoding='utf-8'))
    if wrong := problems(spec):
        sys.exit('docs/jobs.yaml: ' + '; '.join(wrong))
    old = [path.name for path, text in documents(spec).items()
           if not path.exists() or path.read_text(encoding='utf-8') != text]
    if '--check' in sys.argv[1:]:
        if old:
            sys.exit(f"docs/{', '.join(old)} out of date: python3 tools/gen_jobs.py")
        return
    for path, text in documents(spec).items():
        if path.name in old:
            path.write_text(text, encoding='utf-8')


if __name__ == '__main__':
    main()
