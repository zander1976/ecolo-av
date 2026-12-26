"""Each test tool's own files into the store's records (tools/results_import.py)."""

import gzip
import json
import os

import pytest
import results
import results_import as imp


@pytest.fixture(autouse=True)
def store(tmp_path, monkeypatch):
    monkeypatch.setenv('AAV_RESULTS_DIR', str(tmp_path / 'results'))
    monkeypatch.setenv('AAV_MACHINE', 'test-mac')


def names(record):
    return {n.name: n.value for n in record.numbers}


def bench(folder, group, function, mean, when):
    """Write one criterion benchmark's files as criterion does."""
    leaf = folder / group / (function or '') / 'new'
    leaf.mkdir(parents=True)
    full = f'{group}/{function}' if function else group
    (leaf / 'estimates.json').write_text(json.dumps({'mean': {'point_estimate': mean}}))
    (leaf / 'benchmark.json').write_text(json.dumps(
        {'group_id': group, 'function_id': function, 'full_id': full}))
    for f in leaf.iterdir():
        os.utime(f, (when, when))


def test_criterion_one_package_since_its_run(tmp_path):
    crit = tmp_path / 'criterion'
    bench(crit, 'ndt match, yard, 0.5 m and 4 degrees off', None, 2.5e6, 2000)
    bench(crit, 'global, 6400 x 6400', 'steady, nothing changed', 9e3, 1000)
    r = imp.criterion_record(crit, 'ndt-core', since=1500, at=('abc', False))
    assert names(r) == {'ndt-core/align/ndt match, yard, 0.5 m and 4 degrees off': 2.5e6}
    assert r.numbers[0].unit == 'ns' and r.numbers[0].better == 'lower'
    assert imp.criterion_record(crit, 'ndt-core', since=3000) is None


def test_criterion_backfill_finds_each_benchmarks_package(tmp_path):
    crit = tmp_path / 'criterion'
    bench(crit, 'ndt match, yard, 0.5 m and 4 degrees off', None, 2.5e6, 2000)
    bench(crit, 'global, 6400 x 6400', 'steady, nothing changed', 9e3, 1000)
    got = {r.test: names(r) for r in imp.benchmarks_by_package(crit)}
    assert got == {
        'costmap': {'costmap/update/global, 6400 x 6400 · steady, nothing changed': 9e3},
        'ndt-core': {'ndt-core/align/ndt match, yard, 0.5 m and 4 degrees off': 2.5e6}}


def test_a_symbol_is_its_module_and_its_function():
    assert imp.plain_symbol('<mpc_core::qp::Solver>::solve::<8>') == ('qp', 'Solver::solve')
    assert imp.plain_symbol('mpc_core::line::nearest') == ('line', 'nearest')
    assert imp.plain_symbol('<tick::Drive>::tick') == ('lib', 'Drive::tick')
    assert imp.plain_symbol('<a::B as core::ops::Fn<(), Output = ()>>::call') == ('lib', 'B::call')
    assert imp.plain_symbol('_platform_memmove') == ('other', '_platform_memmove')


def test_the_hot_functions_own_shares_from_a_flame_graph(tmp_path):
    thread = {
        'samples': {'stack': [1, 1, 1, 0, None], 'weight': None},
        'stackTable': {'frame': [0, 1]}, 'frameTable': {'address': [10, 20], 'func': [0, 1]},
        'funcTable': {'resource': [0, 0]}, 'resourceTable': {'lib': [0]}}
    path = tmp_path / 'mpc-20261226-120000.json.gz'
    with gzip.open(path, 'wt') as f:
        json.dump({'libs': [{'debugName': 'tick'}], 'threads': [thread]}, f)
    assert imp.flame_record(path, 'mpc-core') is None       # no symbols beside it
    (tmp_path / 'mpc-20261226-120000.json.syms.json').write_text(json.dumps({
        'string_table': ['mpc_core::tick', '<mpc_core::qp::Solver>::solve'],
        'data': [{'debug_name': 'tick', 'symbol_table': [{'symbol': 0}, {'symbol': 1}],
                  'known_addresses': [[10, 0], [20, 1]]}]}))
    record = imp.flame_record(path, 'mpc-core')
    assert (record.tool, record.test) == ('flame', 'mpc-core')
    assert [(n.name, n.value) for n in record.numbers] == [
        ('hot/mpc-core/qp/Solver::solve', 0.75), ('hot/mpc-core/lib/tick', 0.25)]


def test_profile_folder_mean_cpu_peak_memory_and_its_commit(tmp_path):
    folder = tmp_path / '2026-12-17-101500-s-course'
    folder.mkdir()
    (folder / 'samples.csv').write_text(
        's,program,cpu_pct,mb\n1.0,ndt_node,10.0,100\n2.0,ndt_node,20.0,120\n'
        '2.0,ego_node,4.0,30\n')
    (folder / 'profile.md').write_text(
        '# Profile: s-course\n\n2026-12-17 10:15, commit 117eb7255+, 300 s, 300 samples, '
        'the course: PASS\n')
    r = imp.profile_folder(folder)
    assert names(r) == {'cpu/ndt_node': 15.0, 'mem/ndt_node': 120.0, 'cpu/ego_node': 4.0,
                        'mem/ego_node': 30.0}
    assert (r.test, r.commit, r.dirty, r.passed) == ('s-course', '117eb7255', True, True)
    assert r.time.startswith('2026-12-17T10:15:00')


def test_nightly_rows_each_a_record(tmp_path):
    (tmp_path / 'scores.csv').write_text(
        'date,commit,test,run,passed,gates,time_s,closest_m,box_m,cpu_pct,mem_mb,load,'
        'wall_s,note\n'
        '2026-12-19 02:00,b3f27d1,s-course,1,1,5/5,110.9,3.17,,250,2100,1.2,300,\n'
        '2026-12-19 02:10,b3f27d1,s-course,2,,,,,,,,1.0,10,no campus\n')
    first, second = imp.nightly_file(tmp_path / 'scores.csv')
    assert names(first) == {'time_s': 110.9, 'closest_m': 3.17, 'cpu_pct': 250.0,
                            'mem_mb': 2100.0, 'gates': 5.0}
    assert (first.passed, first.load, first.commit) == (True, 1.2, 'b3f27d1')
    assert first.run_id != second.run_id and second.passed is None and second.note == 'no campus'


PERCEPTION = """# Perception: perception

488 things messages.

| Kind | Placed | Found | Kept % | First at (m) | Off (m) | Named % |
|---|---:|---:|---:|---:|---:|---:|
| car | 2 | 2 | 100 | 20.4 | 0.25 | 98 |
| person | 2 | 2 | 100 | 23.0 | 0.09 | 86 |

Made up: 0 things inside the area.

| Thing | At (x, y) | Kept % | Off (m) | Named % | Turned |
|---|---|---:|---:|---:|---:|
| 1 car | 209.2, 136.1 | 100 | 0.19 | 96 | 0 (0) |
"""


def test_perception_each_kinds_columns(tmp_path):
    report = tmp_path / '2026-12-21-171811' / 'run-1' / 'perception.md'
    report.parent.mkdir(parents=True)
    report.write_text(PERCEPTION)
    r = imp.perception_record(report)
    got = names(r)
    assert got['person/named'] == 86 and got['car/off_m'] == 0.25 and got['made_up'] == 0
    assert 'car/placed' not in got
    assert r.time.startswith('2026-12-21T17:18:11')


def test_hard_stop_summary_numbers_and_verdict(tmp_path):
    summary = {'runs': 2, 'seeds': [1, 2], 'live_pct': {'mean': 12.0, 'max': 15.0},
               'fresh_noise_pct': {'mean': 6.5}, 'verdict': 'good'}
    r = imp.hard_stop_record(summary, tmp_path / '2026-12-20-090000')
    assert names(r) == {'runs': 2, 'live_pct/mean': 12.0, 'live_pct/max': 15.0,
                        'fresh_noise_pct/mean': 6.5}
    assert r.passed is True
    bad = imp.hard_stop_record(dict(summary, verdict='peak 30 %'), tmp_path / 'x')
    assert bad.passed is False and bad.note == 'peak 30 %'


def test_latency_medians_over_the_runs_and_never_left_out(tmp_path):
    folder = tmp_path / '2026-12-17-120000'
    folder.mkdir()
    table = ('| Stage | When it shows the post | s after t0 | s after the one before |\n'
             '|---|---|---:|---:|\n| lidar | a cloud | {a} | |\n| plan | a plan | never | |\n')
    (folder / 'latency.md').write_text(
        '# Latency chain, 2026-12-17 12:00, commit 0123abcd\n\n## Run 1\n\n' +
        table.format(a='0.10') + '\n## Run 2\n\n' + table.format(a='0.30') + '\n'
        '## Run 3\n\n' + table.format(a='0.20') + '\n')
    r = imp.latency_record(folder / 'latency.md')
    assert names(r) == {'lidar_s': 0.2}
    assert r.commit == '0123abcd'


def test_run_all_hidden_and_found(tmp_path):
    folder = tmp_path / '2026-12-19_101010_run-all'
    folder.mkdir()
    (folder / 'hidden-vs-found.txt').write_text(
        'plan: steer at (3, 4)\nsteer_lag: hidden 0.300, found 0.304 (+0.004, +1 %)\n'
        'pitch_hz: hidden 1.400, not taken\n')
    r = imp.run_all_record(folder)
    assert names(r) == {'steer_lag/hidden': 0.3, 'steer_lag/found': 0.304}
    assert r.time.startswith('2026-12-19T10:10:10')


def test_ladder_entry():
    r = imp.ladder_record({'rung': 'stands', 'place': 'sim', 'result': 'pass',
                           'when': '2026-12-01 10:00', 'commit': 'abc1234+'})
    assert (r.test, r.passed, r.commit, r.dirty) == ('stands-sim', True, 'abc1234', True)


def test_backfill_adds_once(tmp_path):
    tests = tmp_path / 'aav-tests'
    (tests / 'nightly').mkdir(parents=True)
    (tests / 'nightly' / 'scores.csv').write_text(
        'date,commit,test,run,passed\n2026-12-19 02:00,b3f27d1,s-course,1,1\n')
    # Only this test's folders: the checkout's own bags/ and target/bench/criterion may
    # hold real runs (23 Dec: tonight's benchmarks made it 4).
    only = ['--tests', str(tests), '--bags', str(tmp_path / 'bags'),
            '--criterion', str(tmp_path / 'criterion')]
    assert imp.main(only) == 0
    assert imp.main(only) == 0
    assert len(results.read()) == 1


def test_markdown_tables_are_read_apart():
    tables = imp.md_tables('| a | b |\n|---|---|\n| 1 | 2 |\n\ntext\n| c |\n|---|\n| 3 |\n')
    assert tables == [[{'a': '1', 'b': '2'}], [{'c': '3'}]]


def test_sim_check_each_check_and_the_counts():
    checks = [('start-up', True, 'up'), ('drive', False, 'stuck at 3 m'),
              ('a note', None, 'the camera off'), ('drive', True, 'again')]
    r = imp.sim_check_record(checks, 'sim-check --obstacle', wall_s=120)
    assert names(r) == {'check/start-up': 1, 'check/drive': 0, 'checks/passed': 2,
                        'checks/failed': 1}
    assert (r.passed, r.test, r.note) == (False, 'sim-check --obstacle', 'drive: stuck at 3 m')


def test_a_test_session_never_writes_the_real_store():
    assert 'aav-tests' not in str(results.folder())
