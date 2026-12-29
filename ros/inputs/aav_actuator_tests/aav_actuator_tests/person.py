"""
The person who answers a test's questions: at the keyboard, or on the car's web page.

No ROS here. The questions are the same, and so is what each answer means; only the way
they are asked differs. A test may move the real car only after a person answers, so
nobody() is True where neither is there (a pipe, a script), and the tests refuse.

| | At the keyboard | On the page (aav_web's cartest.rs; AAV_PAGE_BEAT is set) |
|---|---|---|
| A question | input() | one line, `@ask {json}`: its id, its words, its buttons or number |
| The answer | what is typed | one line on stdin, `<id> <answer>`; another id is ignored |
| Stop | Ctrl-C | the page's STOP: Ctrl-C (SIGINT) to the whole process group |
| The person has gone | the terminal's hang-up | the beat file isn't touched for QUIET: Ctrl-C |

The page touches the beat file only while the browser that started the test keeps saying it
is there. Both programs of a session (car_test and the actuator_test it runs) watch it
themselves, so the car stops even when the web page's own program has died.
"""

import itertools
import json
import os
import signal
import sys
import threading
import time

BEAT = 'AAV_PAGE_BEAT'   # the environment: the beat file; set, the person is on the page
MARK = '@ask '
QUIET = 2.0              # s without a beat: the person's page has gone
LOOK = 0.1               # s between looks at it

_count = itertools.count(1)
_interrupt = threading.Event()


def on_page():
    """Return True when the person answers on the web page."""
    return bool(os.environ.get(BEAT))


def nobody():
    """Return True when no person can answer: the real car must not move."""
    return not (on_page() or sys.stdin.isatty())


def confirm(prompt, word):
    """Ask before the car moves; return what was said, for safety.confirmed."""
    return _ask(prompt, {'confirm': word, 'buttons': [
        {'say': word, 'words': f'YES, START {word}', 'does': 'go'},
        {'say': 'cancel', 'words': 'NO, cancel', 'does': 'stop'}]})


def ready(prompt, words='DONE', others=()):
    """
    Ask the person to say when; return '' or one of `others`' words, None: nobody there.

    others: (what is said, the button's words) beside the usual one.
    """
    buttons = [{'say': '', 'words': words, 'does': 'go'}]
    buttons += [{'say': say, 'words': shown, 'does': 'other'} for say, shown in others]
    return _ask(prompt, {'buttons': buttons})


def number(prompt, least, most, may_skip=False):
    """Ask for a number; return what was said, as text (the caller judges it)."""
    question = {'number': [least, most]}
    if may_skip:
        question['buttons'] = [{'say': '', 'words': 'SKIP', 'does': 'other'}]
    return _ask(prompt, question)


def _ask(prompt, question):
    if not on_page():
        try:
            return input(prompt)
        except EOFError:
            return None
    # Unique among this session's programs: an answer to an older question is never taken.
    name = f'{os.getpid()}-{next(_count)}'
    print('\n' + MARK + json.dumps({'id': name, 'ask': prompt.strip(), **question}),
          flush=True)
    while True:
        line = _line()
        if line is None:   # the page's program has gone
            _stop('the web page has gone')
            return None
        said, _, answer = line.partition(' ')
        if said == name:
            print(f'(answered: {answer or "done"})', flush=True)
            return answer


def _line():
    """Read one line of stdin, no further: the rest may be for the other program."""
    data = b''
    while True:
        try:
            byte = os.read(0, 1)
        except OSError:
            return None
        if not byte:
            return None
        if byte == b'\n':
            return data.decode(errors='replace').rstrip('\r')
        data += byte


def _stop(why):
    """Ctrl-C to this program, once: it stops the car and writes its report."""
    if not _interrupt.is_set():
        _interrupt.set()
        print(f'STOP: {why}', flush=True)
        os.kill(os.getpid(), signal.SIGINT)


def watch(quiet=QUIET):
    """
    On the page: stop this program when the page goes quiet. Call it once, at the start.

    Timed by when the file last changed as this program saw it, on the steady clock: a
    computer that sets its clock can't hide a page that has gone.
    """
    if not on_page():
        return None
    path = os.environ[BEAT]

    def seen():
        try:
            return os.stat(path).st_mtime_ns
        except OSError:
            return None

    def look():
        last, at = seen(), time.monotonic()
        while not _interrupt.is_set():
            time.sleep(LOOK)
            now = seen()
            if now is not None and now != last:
                last, at = now, time.monotonic()
            elif time.monotonic() - at > quiet:
                _stop(f'nothing from the page for {quiet:g} s')

    thread = threading.Thread(target=look, name='page-watch', daemon=True)
    thread.start()
    return thread
