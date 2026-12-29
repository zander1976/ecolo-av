"""docs/jobs.yaml: the one list of jobs, and the document made from it."""

import copy
from pathlib import Path
import subprocess
import sys

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))

import gen_jobs  # noqa: E402, I100

SPEC = yaml.safe_load(gen_jobs.JOBS.read_text(encoding='utf-8'))


def test_the_document_is_in_step():
    done = subprocess.run([sys.executable, str(ROOT / 'tools' / 'gen_jobs.py'), '--check'],
                          capture_output=True, text=True, check=False)
    assert done.returncode == 0, done.stderr


def test_a_name_and_a_proof_reach_the_table():
    spec = copy.deepcopy(SPEC)
    job = spec['jobs'][0]
    assert f"| {job['id']} | " in gen_jobs.table(spec, job['part'])
    job.update(who='Sam', done='2027-01-10, [issue 9](x)')
    row = gen_jobs.table(spec, job['part']).splitlines()[2]
    assert row.endswith('| ✅ Sam, 2027-01-10, [issue 9](x) |')


def test_mistakes_are_named():
    spec = copy.deepcopy(SPEC)
    spec['jobs'][1]['id'] = spec['jobs'][0]['id']
    spec['jobs'][2]['pass'] = ' '
    spec['jobs'][3]['whoo'] = 'Sam'
    said = ' '.join(gen_jobs.problems(spec))
    for words in ('twice', 'no pass', 'whoo'):
        assert words in said
