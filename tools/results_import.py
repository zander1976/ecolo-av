#!/usr/bin/env python3
"""
Every test tool's own files into the one store's records (`tools/results.py`).

    pixi run results-import                 # backfill: every old run under ~/aav-tests,
                                            # and criterion's last run (target/bench)
    pixi run results-import --dry-run       # print what it would add
    python3 tools/results_import.py criterion DIR --package ndt-core --since EPOCH
                                            # benchmark.sh, after one package's benchmarks

Each tool writes its own record at its end through the same functions (`*_record`), so a
live run and a backfilled one look the same. A backfill skips any run already there (by its
id); a run whose commit is unknown says `unknown`.

| Tool | Read from | Numbers |
|---|---|---|
| benchmark | criterion's `new/estimates.json` | `<package>/<bench file>/<id>` (ns, mean) |
| flame | samply's profile and its symbols | `hot/<package>/<module>/<function>` (its own share) |
| profile | `samples.csv`, `profile.md` | `cpu/<program>` (% mean), `mem/<program>` (MB peak) |
| nightly | `scores.csv`, a row a run | `time_s`, `closest_m`, `box_m`, `cpu_pct`, `mem_mb` |
| perception | `perception.md`'s first table | `<kind>/found`, `kept`, `first_at_m`, `off_m`... |
| hard-stop | `summary.json` | every number in it, by its keys |
| latency | `latency.md`'s tables | `<stage>_s` (the median over the runs) |
| run-all | `hidden-vs-found.txt` | `<what>/hidden`, `<what>/found` |
| ladder | `ladder.yaml` | none: the rung passed or not |

No ROS (`tools/tests/test_results_import.py`).
"""

import argparse
import csv
import datetime
import gzip
import json
from pathlib import Path
import re
import statistics
import sys

import results

TESTS = Path.home() / 'aav-tests'
CRITERION = results.ROOT / 'target' / 'bench' / 'criterion'
FOLDER_TIME = re.compile(r'(\d{4}-\d{2}-\d{2})[-_](\d{6})')
UNKNOWN = ('unknown', False)


def at_commit(text):
    """Return (commit, dirty) from text like `commit 117eb7255+`; unknown if none."""
    found = re.search(r'commit ([0-9a-f]{6,40})(\+?)', text or '')
    return (found.group(1), bool(found.group(2))) if found else UNKNOWN


def plain_commit(text):
    """Return (commit, dirty) from a bare `117eb7255+` (the nightly's and ladder's)."""
    text = (text or '').strip()
    return (text.rstrip('+'), text.endswith('+')) if text else UNKNOWN


def folder_time(path, fallback=None):
    """Return the local time a run's folder is named for (`2026-12-21-171811`), else mtime."""
    found = FOLDER_TIME.search(str(path))
    if found:
        when = datetime.datetime.strptime(''.join(found.groups()), '%Y-%m-%d%H%M%S')
        return when.astimezone()
    if fallback is None:
        try:
            fallback = Path(path).stat().st_mtime
        except OSError:
            return results.now()
    return datetime.datetime.fromtimestamp(fallback).astimezone().replace(microsecond=0)


def number(text):
    """Return a float from a table's cell, or None (`never`, `-`, empty)."""
    try:
        return float(str(text).strip().rstrip('%').replace(',', ''))
    except ValueError:
        return None


def md_tables(text):
    """Return each Markdown table in text as a list of {header: cell} rows."""
    tables, rows, head = [], None, None
    for line in text.splitlines() + ['']:
        if line.startswith('|'):
            cells = [c.strip().strip('*') for c in line.strip().strip('|').split('|')]
            if head is None:
                head = cells
            elif set(''.join(cells)) <= set('-: '):
                rows = []
            elif rows is not None:
                rows.append(dict(zip(head, cells)))
        elif head is not None:
            if rows is not None:
                tables.append(rows)
            rows, head = None, None
    return tables


def slug(text):
    """Return a name's part: lower case, spaces as `_`, no `/`."""
    return re.sub(r'[\s/]+', '_', str(text).strip()).lower()


# ---- benchmark (criterion) ----

def bench_file(package):
    """Return the stem of a package's one benchmark file (`align`), else `benches`."""
    found = sorted(results.ROOT.glob(f'ros/**/crates/{package}/benches/*.rs'))
    return found[0].stem if len(found) == 1 else 'benches'


def criterion_numbers(folder, package, since=None):
    """
    Return ([Number], newest mtime) for criterion's benchmarks under `folder`.

    `since` (seconds since the epoch): only the ones run since then, one package's run.
    """
    out, newest, file = [], None, bench_file(package)
    for estimates in sorted(Path(folder).glob('**/new/estimates.json')):
        mtime = estimates.stat().st_mtime
        if since is not None and mtime < since:
            continue
        try:
            mean = json.loads(estimates.read_text())['mean']['point_estimate']
            about = json.loads((estimates.parent / 'benchmark.json').read_text())
        except (OSError, ValueError, KeyError):
            continue
        name = about.get('full_id') or about.get('title') or estimates.parent.parent.name
        out.append(results.Number(f'{package}/{file}/{name.replace("/", " · ")}', mean, 'ns',
                                  'lower'))
        newest = max(newest or mtime, mtime)
    return out, newest


HOT_LEAST = 0.01        # a function under this share of the samples isn't worth a graph


def plain_symbol(symbol):
    """
    Return (module, function) of a Rust symbol, its generics dropped.

    `<mpc_core::qp::Solver>::solve::<8>` is ('qp', 'Solver::solve'); a C name or one of no
    crate's is ('other', the name).
    """
    # Drop every <...>, but keep what a leading one is about (`<Type as Trait>::f`).
    text = symbol
    if text.startswith('<'):
        depth = 0
        for i, c in enumerate(text):
            depth += (c == '<') - (c == '>' and text[i - 1] != '-')
            if depth == 0:
                text = text[1:i].split(' as ')[0].lstrip('&') + text[i + 1:]
                break
    out, depth = '', 0
    for i, c in enumerate(text):
        if c == '<':
            depth += 1
        elif c == '>' and text[i - 1] != '-':
            depth -= 1
        elif depth == 0:
            out += c
    parts = [p for p in out.split('::') if p and not p.startswith('{')]
    if len(parts) < 2:
        return 'other', (parts or [symbol])[0].strip()
    # The function, with its type if it has one (a type starts with a capital).
    keep = 2 if len(parts) > 2 and parts[-2][:1].isupper() else 1
    return '::'.join(parts[1:-keep]) or 'lib', '::'.join(parts[-keep:]).strip()


def flame_numbers(profile, symbols, package):
    """
    Return [Number] `hot/<package>/<module>/<function>`: each one's own share of the samples.

    profile: samply's saved profile; symbols: its .syms.json sidecar
    (--unstable-presymbolicate). Own time, not what it calls: the shares add up to at most 1.
    """
    names = symbols['string_table']
    at = {d['debug_name']: {a: d['symbol_table'][i]['symbol'] for a, i in d['known_addresses']}
          for d in symbols['data']}
    libs = [lib['debugName'] for lib in profile['libs']]
    own, every = {}, 0
    for t in profile['threads']:
        frames, funcs, stacks = t['frameTable'], t['funcTable'], t['stackTable']
        samples = t['samples']
        for stack, weight in zip(samples['stack'],
                                 samples.get('weight') or [1] * len(samples['stack'])):
            if stack is None:
                continue
            every += weight
            frame = stacks['frame'][stack]
            resource = funcs['resource'][frames['func'][frame]]
            if resource is None or resource < 0:
                continue
            lib = libs[t['resourceTable']['lib'][resource]]
            symbol = at.get(lib, {}).get(frames['address'][frame])
            if symbol is not None:
                key = plain_symbol(names[symbol])
                own[key] = own.get(key, 0) + weight
    return [results.Number(f'hot/{package}/{module}/{function.replace("/", " ")}',
                           round(n / every, 4), 'share', 'none')
            for (module, function), n in sorted(own.items(), key=lambda kv: -kv[1])
            if n >= HOT_LEAST * every]


def flame_record(path, package, at=None):
    """Return one Record of the hot functions in a samply profile, or None without symbols."""
    path = Path(path)
    sidecar = path.with_name(path.name.removesuffix('.gz') + '.syms.json')
    try:
        with gzip.open(path, 'rt') as f:
            profile = json.load(f)
        symbols = json.loads(sidecar.read_text())
    except (OSError, ValueError):
        return None
    numbers = flame_numbers(profile, symbols, package)
    if not numbers:
        return None
    return results.record('flame', package, numbers, at=at,
                          when=folder_time('', path.stat().st_mtime), files=[str(path)])


def criterion_record(folder, package, since=None, at=None):
    """Return one Record for a package's benchmarks under `folder`, or None if none ran."""
    numbers, newest = criterion_numbers(folder, package, since)
    if not numbers:
        return None
    return results.record('benchmark', package, numbers, at=at, when=folder_time('', newest),
                          files=[str(folder)])


# ---- profile ----

def profile_numbers(programs):
    """Return [Number] from {program: (mean CPU %, peak MB)}."""
    out = []
    for name, (cpu, mb) in sorted(programs.items()):
        out += [results.Number(f'cpu/{slug(name)}', cpu, '%', 'lower'),
                results.Number(f'mem/{slug(name)}', mb, 'MB', 'lower')]
    return out


def profile_folder(folder, busy=None, wall_s=None):
    """Return the Record of a `pixi run profile` folder (samples.csv), or None."""
    folder = Path(folder)
    try:
        with open(folder / 'samples.csv', newline='') as f:
            rows = list(csv.DictReader(f))
    except OSError:
        return None
    cpu, mb = {}, {}
    for row in rows:
        name = row['program']
        cpu.setdefault(name, []).append(number(row['cpu_pct']) or 0.0)
        mb[name] = max(mb.get(name, 0.0), number(row['mb']) or 0.0)
    if not cpu:
        return None
    report = folder / 'profile.md'
    text = report.read_text() if report.exists() else ''
    passed = True if 'the course: PASS' in text else False if 'the course: FAIL' in text \
        else None
    course = folder.name.split('-', 4)[-1] if FOLDER_TIME.search(folder.name) else folder.name
    return results.record(
        'profile', course, profile_numbers({n: (statistics.fmean(c), mb[n])
                                            for n, c in cpu.items()}),
        passed=passed, at=at_commit(text), when=folder_time(folder), busy=busy,
        wall_s=wall_s, files=[str(report)])


# ---- nightly ----

def nightly_record(row, folder=None):
    """Return the Record of one `scores.csv` row (a dict of its columns)."""
    numbers = []
    for name, unit, better in (('time_s', 's', 'lower'), ('closest_m', 'm', 'higher'),
                               ('box_m', 'm', 'none'), ('cpu_pct', '%', 'lower'),
                               ('mem_mb', 'MB', 'lower')):
        value = number(row.get(name, ''))
        if value is not None:
            numbers.append(results.Number(name, value, unit, better))
    gates = re.match(r'(\d+)/(\d+)', row.get('gates', ''))
    if gates:
        numbers.append(results.Number('gates', int(gates.group(1)), 'gates', 'higher'))
    passed = {'1': True, '0': False}.get(str(row.get('passed', '')).strip())
    when = datetime.datetime.strptime(row['date'][:16], '%Y-%m-%d %H:%M').astimezone() \
        if re.match(r'\d{4}-\d{2}-\d{2} \d{2}:\d{2}', row.get('date', '')) \
        else results.now()
    r = results.record('nightly', row.get('test', ''), numbers, passed=passed,
                       at=plain_commit(row.get('commit')), when=when,
                       busy=number(row.get('load', '')), wall_s=number(row.get('wall_s', '')),
                       note=row.get('note', ''), files=[str(folder)] if folder else [])
    r.run_id += f'-{row.get("run", 1)}'
    return r


def nightly_file(path):
    """Return the Records of every row of a nightly `scores.csv`."""
    try:
        with open(path, newline='') as f:
            return [nightly_record(row, Path(path).parent) for row in csv.DictReader(f)
                    if row.get('date')]
    except OSError:
        return []


# ---- perception ----

PERCEPTION = (('Found', 'found', 'things', 'higher'), ('Kept %', 'kept', '%', 'higher'),
              ('First at (m)', 'first_at_m', 'm', 'higher'), ('Off (m)', 'off_m', 'm', 'lower'),
              ('Named %', 'named', '%', 'higher'))


def perception_numbers(text):
    """Return [Number] from a `perception.md`: its first table (a row a kind), made up."""
    tables = [t for t in md_tables(text) if t and 'Kind' in t[0]]
    out = []
    for row in tables[0] if tables else []:
        for column, name, unit, better in PERCEPTION:
            value = number(row.get(column, ''))
            if value is not None:
                out.append(results.Number(f'{slug(row["Kind"])}/{name}', value, unit, better))
    made_up = re.search(r'Made up: (\d+) thing', text)
    if made_up:
        out.append(results.Number('made_up', int(made_up.group(1)), 'things', 'lower'))
    return out


def perception_record(report, passed=None, at=None):
    """Return the Record of one run's `perception.md`, or None if it has no table."""
    report = Path(report)
    numbers = perception_numbers(report.read_text())
    if not numbers:
        return None
    run = report.parent.parent if report.parent.name.startswith('run-') else report.parent
    return results.record('perception', 'perception', numbers, passed=passed, at=at,
                          when=folder_time(run), files=[str(report)])


# ---- hard stop and any JSON score ----

def json_numbers(data, prefix=''):
    """Return [Number] for every number in a JSON value, named by its keys' path."""
    out = []
    if isinstance(data, dict):
        for key, value in data.items():
            out += json_numbers(value, f'{prefix}{slug(key)}/')
    elif isinstance(data, list):
        if data and all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in data):
            out.append(results.Number(f'{prefix}mean'.strip('/'), statistics.fmean(data)))
    elif isinstance(data, (int, float)) and not isinstance(data, bool):
        name = prefix.strip('/')
        better = 'lower' if name.endswith(('_pct', 'error', '_m')) else 'none'
        out.append(results.Number(name, data, '%' if name.endswith('_pct') else '', better))
    return out


def hard_stop_record(summary, folder, at=None, when=None):
    """Return the Record of a hard stop's `summary.json` (a dict)."""
    numbers = json_numbers({k: v for k, v in summary.items() if k not in ('seeds', 'verdict')})
    return results.record('hard-stop', 'hard-stop', numbers,
                          passed=summary.get('verdict') == 'good', at=at,
                          when=when or folder_time(folder),
                          note='' if summary.get('verdict') == 'good'
                          else str(summary.get('verdict', '')),
                          files=[str(Path(folder) / 'summary.json')])


# ---- latency ----

def latency_numbers(text):
    """Return [Number]: each stage's seconds after t0, the median over the runs' tables."""
    seen = {}
    for table in md_tables(text):
        for row in table:
            value = number(row.get('s after t0', ''))
            if 'Stage' in row and value is not None:
                seen.setdefault(slug(row['Stage']), []).append(value)
    return [results.Number(f'{stage}_s', statistics.median(v), 's', 'lower')
            for stage, v in seen.items()]


def latency_record(report):
    """Return the Record of a `latency.md`, or None if no run reached a stage."""
    report = Path(report)
    text = report.read_text()
    numbers = latency_numbers(text)
    if not numbers:
        return None
    return results.record('latency', 'latency', numbers, at=at_commit(text),
                          when=folder_time(report.parent), files=[str(report)])


# ---- RUN ALL ----

def run_all_numbers(text):
    """Return [Number] from `hidden-vs-found.txt`'s `key: hidden X, found Y` lines."""
    out = []
    for key, hidden, found in re.findall(
            r'^(\w+): hidden (-?[\d.]+), found (-?[\d.]+)', text, re.M):
        out += [results.Number(f'{key}/hidden', float(hidden)),
                results.Number(f'{key}/found', float(found))]
    return out


def run_all_record(folder, passed=None, at=None):
    """Return the Record of a RUN ALL folder, or None without its hidden-vs-found."""
    report = Path(folder) / 'hidden-vs-found.txt'
    if not report.exists():
        return None
    return results.record('run-all', 'run-all', run_all_numbers(report.read_text()),
                          passed=passed, at=at, when=folder_time(folder),
                          files=[str(report)])


# ---- sim-check ----

def sim_check_record(checks, test='sim-check', wall_s=None, files=()):
    """
    Return the Record of a sim-check: [(name, ok, detail)], `ok` True, False or None (a note).

    Each check a number, 1 passed or 0 not (the Safety tab's history of each), and the counts.
    """
    numbers, seen = [], set()
    for name, ok, _ in checks:
        key = slug(name)
        if ok is None or key in seen:
            continue
        seen.add(key)
        numbers.append(results.Number(f'check/{key}', 1 if ok else 0, '', 'higher'))
    failed = sum(ok is False for _, ok, _ in checks)
    numbers += [results.Number('checks/passed', sum(ok is True for _, ok, _ in checks), '',
                               'higher'),
                results.Number('checks/failed', failed, '', 'lower')]
    note = '; '.join(f'{n}: {d}' for n, ok, d in checks if ok is False)[:500]
    return results.record('sim-check', test, numbers, passed=failed == 0, wall_s=wall_s,
                          note=note, files=files)


# ---- the ladder ----

def ladder_record(entry):
    """Return the Record of one `ladder.yaml` result."""
    when = datetime.datetime.strptime(str(entry['when'])[:16], '%Y-%m-%d %H:%M').astimezone()
    return results.record('ladder', f'{entry["rung"]}-{entry.get("place", "sim")}',
                          passed=entry.get('result') == 'pass',
                          at=plain_commit(entry.get('commit')), when=when, busy=None,
                          note=entry.get('note', ''),
                          files=[entry['report_file']] if entry.get('report_file') else [])


# ---- the backfill ----

def backfill(tests=TESTS, criterion=CRITERION, bags=None):
    """Return every Record the old files under `tests` (and criterion's, and `bags`') hold."""
    tests, found = Path(tests), []
    found += nightly_file(tests / 'nightly' / 'scores.csv')
    found += [profile_folder(f) for f in sorted((tests / 'profile').glob('*'))]
    found += [latency_record(f) for f in sorted((tests / 'latency').glob('*/latency.md'))]
    reports = sorted((tests / 'perception').glob('*/run-*/perception.md'))
    found += [perception_record(f, at=UNKNOWN) for f in reports]
    for summary in sorted((tests / 'hard-stop').glob('*/summary.json')):
        try:
            data = json.loads(summary.read_text())
            found.append(hard_stop_record(data, summary.parent, at=UNKNOWN))
        except ValueError:
            pass
    found += [run_all_record(f, at=UNKNOWN)
              for f in sorted(Path(bags or results.ROOT / 'bags').glob('*_run-all'))]
    ladder = tests / 'ladder.yaml'
    if ladder.exists():
        import yaml
        for entry in (yaml.safe_load(ladder.read_text()) or {}).get('results', []):
            try:
                found.append(ladder_record(entry))
            except (KeyError, ValueError):
                pass
    if Path(criterion).is_dir():
        found += benchmarks_by_package(criterion)
    return [r for r in found if r is not None]


def benchmarks_by_package(criterion):
    """
    Return a Record a package for criterion's last run, matching names to the bench files.

    criterion's folders hold no package's name; each bench file's `bench_function("<id>"`
    and `benchmark_group("<group>"` say which package a benchmark is.
    """
    owners = {}
    for bench in results.ROOT.glob('ros/**/crates/*/benches/*.rs'):
        package = bench.parent.parent.name
        for name in re.findall(r'(?:bench_function|benchmark_group)\(\s*"([^"]+)"',
                               bench.read_text()):
            owners[name] = package
    by_package = {}
    for estimates in Path(criterion).glob('**/new/estimates.json'):
        try:
            about = json.loads((estimates.parent / 'benchmark.json').read_text())
        except (OSError, ValueError):
            continue
        package = owners.get(about.get('group_id')) or owners.get(about.get('full_id'))
        if package:
            by_package.setdefault(package, set()).add(estimates.stat().st_mtime)
    out = []
    for package, times in sorted(by_package.items()):
        numbers, newest = criterion_numbers(criterion, package, since=None)
        mine = [n for n in numbers if owners.get(n.name.split('/', 2)[2].split(' · ')[0])
                == package]
        if mine:
            out.append(results.record('benchmark', package, mine, at=UNKNOWN,
                                      when=folder_time('', max(times)), busy=None,
                                      files=[str(criterion)]))
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n\n')[0])
    parser.add_argument('what', nargs='?', default='backfill',
                        choices=('backfill', 'criterion', 'flame'))
    parser.add_argument('folder', nargs='?', type=Path,
                        help="criterion: its folder; flame: samply's profile")
    parser.add_argument('--package', help='criterion, flame: the package just run')
    parser.add_argument('--since', type=float, help='criterion: the run began (epoch s)')
    parser.add_argument('--tests', type=Path, default=TESTS, help=f'backfill: ({TESTS})')
    parser.add_argument('--bags', type=Path,
                        help="backfill: RUN ALL's bag folders (this checkout's bags/)")
    parser.add_argument('--criterion', type=Path, default=CRITERION,
                        help=f"backfill: criterion's benchmarks ({CRITERION})")
    parser.add_argument('--dry-run', action='store_true', help='print, add nothing')
    args = parser.parse_args(argv)
    if args.what == 'criterion':
        if not (args.folder and args.package):
            parser.error('criterion: needs its folder and --package')
        found = [criterion_record(args.folder, args.package, args.since)]
    elif args.what == 'flame':
        if not (args.folder and args.package):
            parser.error('flame: needs the profile and --package')
        found = [flame_record(args.folder, args.package)]
    else:
        found = backfill(args.tests, criterion=args.criterion, bags=args.bags)
    found = [r for r in found if r is not None]
    if args.dry_run:
        for r in found:
            print(f'{r.run_id}: {len(r.numbers)} numbers, passed {r.passed}')
        return 0
    added = results.write(found)
    print(f'results: {added} added, {len(found) - added} already there ({results.path()})')
    return 0


if __name__ == '__main__':
    sys.exit(main())
