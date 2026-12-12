"""
The docs name only commands and tools that exist (Ben, 12 Dec: "We have cleaned up a lot of
the command names (pixi) and even where the tools are found now").

Every `pixi run <word>` in our Markdown's code (inline spans and code blocks) is a pixi
task or a program the environment has, and every `tools/<file>` it names is in the
repository. History and plans are left alone: the history and design folders,
decisions.md, TODO.md (commands still to build), PROVENANCE.md files, and any line that
says the thing went (`HISTORY_WORDS`).
"""

from pathlib import Path
import re
import subprocess

from test_readme_commands import tasks

ROOT = Path(__file__).resolve().parents[2]

# Programs inside the pixi environments, run with `pixi run <program>`.
PROGRAMS = {
    'bash', 'cargo', 'colcon', 'env', 'fastdds', 'ffmpeg', 'playwright', 'pytest',
    'python', 'python3', 'rerun', 'ros2', 'sh', 'swift', 'tools',
}
# Records of how things were: their old names stay as they were written.
HISTORY_PATHS = ('archive/', 'docs/history/', 'docs/designs/', 'docs/decisions.md', 'TODO.md')
# A line that says a command went, or isn't built yet, may name it.
HISTORY_WORDS = ('went', 'removed', 'until', 'not built yet', 'was called', 'were called')

PIXI_RUN = re.compile(r'pixi run(?: -e \S+)?(?: --[\w-]+(?: \S+)?)* ([a-z][\w-]*)')
# `./tools/...` is a folder inside someone else's download (NVIDIA's L4T), not ours.
TOOL = re.compile(r'(?<![./\w])tools/[\w./-]+\.(?:py|sh|swift)\b')


def _pages():
    out = subprocess.run(['git', 'ls-files', '-z', '*.md'], cwd=ROOT, check=True,
                         capture_output=True, text=True).stdout
    for name in out.split('\0'):
        if not name or name.startswith(HISTORY_PATHS) or name.endswith('PROVENANCE.md'):
            continue
        path = ROOT / name
        if path.is_file():
            yield name, path.read_text(encoding='utf-8', errors='replace')


SPAN = re.compile(r'`([^`\n]+)`')


def _current_lines():
    """Each line's code, outside history: a code block's whole line, else its `spans`."""
    for name, text in _pages():
        in_block = False
        for number, line in enumerate(text.splitlines(), 1):
            if line.lstrip().startswith('```'):
                in_block = not in_block
                continue
            if any(word in line for word in HISTORY_WORDS):
                continue
            code = line if in_block else ' | '.join(SPAN.findall(line))
            if code:
                yield f'{name}:{number}', code


def test_every_pixi_run_names_a_task_or_a_program():
    known = tasks() | PROGRAMS
    wrong = [f'{where}: pixi run {match.group(1)}'
             for where, line in _current_lines()
             for match in PIXI_RUN.finditer(line)
             if match.group(1) not in known]
    assert not wrong, 'no such pixi task (see pixi.toml):\n' + '\n'.join(wrong)


def test_every_tool_named_is_there():
    wrong = [f'{where}: {match.group(0)}'
             for where, line in _current_lines()
             for match in TOOL.finditer(line)
             if not (ROOT / match.group(0)).exists()]
    assert not wrong, 'no such file:\n' + '\n'.join(wrong)
