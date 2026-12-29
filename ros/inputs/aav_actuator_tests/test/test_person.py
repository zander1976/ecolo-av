"""The person at the keyboard or on the web page: the same questions, and gone means stop."""

import json
import os
import pathlib
import re
import subprocess
import sys
import threading
import time

from aav_actuator_tests import person, safety

import pytest

PACKAGE = pathlib.Path(__file__).resolve().parent.parent

# A test as the real ones are: asks before it moves, then drives until Ctrl-C.
DRIVES = """
import sys, time
from aav_actuator_tests import person, safety
person.watch({quiet})
if person.nobody():
    sys.exit('REFUSED')
try:
    if not safety.confirmed(person.confirm('Type "hallway": ', 'hallway'), 'hallway'):
        print('Cancelled'); sys.exit(1)
    print('MOVING', flush=True)
    time.sleep(20)
except KeyboardInterrupt:
    print('STOPPED', flush=True)
    sys.exit(3)
"""


class Page:
    """The web page's side: the beat file, the questions, the answers."""

    def __init__(self, tmp_path, script, quiet=0.6):
        self.beat = tmp_path / 'beat'
        self.beat.touch()
        self.beating = True
        env = dict(os.environ, PYTHONPATH=str(PACKAGE), PYTHONUNBUFFERED='1',
                   AAV_PAGE_BEAT=str(self.beat))
        self.run = subprocess.Popen([sys.executable, '-c', script.format(quiet=quiet)],
                                    env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, text=True)
        threading.Thread(target=self.touch, daemon=True).start()

    def touch(self):
        while self.run.poll() is None:
            if self.beating:
                os.utime(self.beat)
            time.sleep(0.05)

    def until(self, words):
        for line in self.run.stdout:
            if words in line:
                return line
        raise AssertionError(f'never said {words}')

    def question(self):
        return json.loads(self.until(person.MARK)[len(person.MARK):])

    def say(self, name, answer):
        self.run.stdin.write(f'{name} {answer}\n')
        self.run.stdin.flush()


@pytest.fixture
def page(tmp_path):
    pages = []

    def start(script=DRIVES, **kw):
        pages.append(Page(tmp_path, script, **kw))
        return pages[-1]
    yield start
    for p in pages:
        p.run.kill()
        p.run.wait()


def test_it_moves_only_on_the_answer_to_this_question(page):
    p = page()
    q = p.question()
    assert q['confirm'] == 'hallway'
    assert [b['say'] for b in q['buttons']] == ['hallway', 'cancel']
    p.say('1-1', 'hallway')    # an older question's answer
    time.sleep(0.3)
    assert p.run.poll() is None
    p.say(q['id'], 'cancel')
    assert 'MOVING' not in p.run.stdout.read()
    assert p.run.wait(5) == 1


def test_a_page_that_goes_quiet_stops_the_car(page):
    p = page()
    q = p.question()
    p.say(q['id'], 'hallway')
    p.until('MOVING')
    p.beating = False
    began = time.monotonic()
    p.until('STOPPED')
    assert time.monotonic() - began < 2.0
    assert p.run.wait(5) == 3


def test_a_page_gone_while_it_asks_never_moves_it(page):
    p = page()
    p.question()
    p.run.stdin.close()
    said = p.run.stdout.read()
    assert 'STOPPED' in said and 'MOVING' not in said


def test_two_programs_share_one_stdin_a_line_each(page):
    # car_test asks, then runs actuator_test with the same stdin, which asks too.
    p = page("""
import subprocess, sys
from aav_actuator_tests import person
print('one', person.ready('first'), flush=True)
subprocess.run([sys.executable, '-c', 'from aav_actuator_tests import person; '
                'print("two", person.number("second", 0, 9), flush=True)'])
""")
    a = p.question()
    p.say(a['id'], '')
    b = p.question()
    assert b['number'] == [0, 9] and b['id'] != a['id']
    p.say(b['id'], '7')
    p.until('two 7')


def test_with_neither_a_terminal_nor_a_page_there_is_nobody(monkeypatch):
    monkeypatch.delenv(person.BEAT, raising=False)
    monkeypatch.setattr(sys, 'stdin', open(os.devnull))
    assert person.nobody()
    assert not safety.confirmed(person.confirm('? ', 'brake'), 'brake')
    monkeypatch.setenv(person.BEAT, '/tmp/x')
    assert not person.nobody()


def test_every_question_goes_through_person():
    # A bare input() can't be answered on the page; isatty() would refuse it there.
    for path in (PACKAGE / 'aav_actuator_tests').glob('*.py'):
        if path.name != 'person.py':
            text = path.read_text()
            assert not re.search(r'(?<![\w.])input\(', text), path.name
            assert 'isatty' not in text, path.name
