"""
tools/car_install.sh on a made-up car computer: two versions, and a way back (no ROS).

The real script runs, with a pretend kit (a two-file repository, an environment of one file,
a pixi whose build passes or fails) and a pretend `uname`: the audit of 23 Dec, 5.1 and 5.2.
CI's ARM job installs the real kit.
"""

import hashlib
import os
from pathlib import Path
import subprocess
import tarfile

import pytest

ROOT = Path(__file__).resolve().parents[2]

PIXI = """#!/usr/bin/env bash
# run --as-is build ...: makes install/, or fails where the repository says so.
if [[ "$3" == build ]]; then
  if [[ -f BROKEN ]]; then echo "Failed   <<< aav_ego [1.0s]"; exit 1; fi
  mkdir -p install && cp version install/version && exit 0
fi
[[ "$3" == tools/ros.sh ]] && shift
shift 2
exec "$@"
"""
UNPACK = """#!/usr/bin/env bash
mkdir -p "$2/$4" && cp "$5" "$2/$4/packed"
"""


def script(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    path.chmod(0o755)


def git(folder, *args):
    subprocess.run(['git', '-C', str(folder), '-c', 'user.name=t', '-c', 'user.email=t@t',
                    *args], check=True, capture_output=True)


class Car:
    """A home folder, a pretend repository, and the kits made from it."""

    def __init__(self, tmp):
        self.tmp, self.home = tmp, tmp / 'home'
        self.home.mkdir()
        self.prefix, self.data = self.home / 'aav-jazzy', self.home / 'aav'
        script(tmp / 'path' / 'uname',
               '#!/bin/sh\n[ "$1" = -m ] && echo aarch64 || echo ${AAV_UNAME:-Linux}\n')
        # Linux is asked for its processors too (with /proc/meminfo there: never on a Mac).
        script(tmp / 'path' / 'getconf', '#!/bin/sh\n'
               '[ "$1" = _NPROCESSORS_ONLN ] && echo 4 || echo "glibc 2.39"\n')
        script(tmp / 'path' / 'df', '#!/bin/sh\necho x\necho "a 1 1 99999999 1% /"\n')
        # macOS's own mv has no -T: the script asks uname, which is made up here.
        script(tmp / 'path' / 'mv', '#!/bin/sh\nif [ "$1" = -fT ]; then shift\n'
               '  exec python3 -c "import os,sys; os.replace(sys.argv[1], sys.argv[2])" "$@"\n'
               'fi\nexec /bin/mv "$@"\n')
        self.repo = tmp / 'repo'
        self.repo.mkdir()
        git(self.repo, 'init', '-q', '-b', 'main')
        script(self.repo / 'tools' / 'ros.sh', '#!/bin/sh\nexec "$@"\n')
        (self.repo / 'pixi.toml').write_text('build = "x"\n')

    def commit(self, version, broken=False):
        (self.repo / 'version').write_text(version)
        (self.repo / 'BROKEN').unlink(missing_ok=True)
        if broken:
            (self.repo / 'BROKEN').write_text('')
        git(self.repo, 'add', '-A')
        git(self.repo, 'commit', '-qm', version)

    def kit(self, env='env 1'):
        kit = self.tmp / 'kit'
        subprocess.run(['rm', '-rf', str(kit)], check=True)
        script(kit / 'bin' / 'pixi', PIXI)
        script(kit / 'bin' / 'pixi-unpack', UNPACK)
        script(kit / 'car_install.sh', (ROOT / 'tools' / 'car_install.sh').read_text())
        (kit / 'aav-jazzy-linux-aarch64.tar').write_text(env)
        (kit / 'aav-src.tar.gz').write_text('')
        git(self.repo, 'bundle', 'create', str(kit / 'aav.bundle'), 'HEAD', 'main')
        crates = self.tmp / 'vendor'
        crates.mkdir(exist_ok=True)
        with tarfile.open(kit / 'rust-crates.tar.gz', 'w:gz') as tar:
            tar.add(crates, 'vendor')
        sums = [f'{hashlib.sha256(f.read_bytes()).hexdigest()}  {f.relative_to(kit)}\n'
                for f in sorted(kit.rglob('*')) if f.is_file()]
        (kit / 'SHA256SUMS').write_text(''.join(sums))
        return kit / 'car_install.sh'

    def run(self, what, *args):
        env = dict(os.environ, HOME=str(self.home),
                   PATH=f'{self.tmp / "path"}:{os.environ["PATH"]}')
        done = subprocess.run(['bash', str(what), *args], env=env, capture_output=True,
                              text=True, timeout=120)
        return done.returncode, done.stdout + done.stderr

    def runs(self):
        """Return the version the car runs, through the aav.sh the services call."""
        code, out = self.run(self.prefix / 'aav.sh', 'cat', 'install/version')
        assert code == 0, out
        return out.strip()


@pytest.fixture
def car(tmp_path):
    if os.geteuid() == 0:
        pytest.skip('car_install.sh refuses root')
    return Car(tmp_path)


def installed(car, version, **kit):
    car.commit(version)
    code, out = car.run(car.kit(**kit))
    assert code == 0, out
    return out


def test_a_new_version_takes_over_only_when_built_and_back_goes_back(car):
    installed(car, 'one')
    assert car.runs() == 'one'
    installed(car, 'two')
    assert car.runs() == 'two'
    # A build that fails: the car still runs two, and the script says it failed.
    car.commit('three', broken=True)
    code, out = car.run(car.kit())
    assert code == 1 and 'NOT changed over' in out and 'aav_ego' in out
    assert car.runs() == 'two'
    # Back, and forward again.
    back = car.repo.parent / 'kit' / 'car_install.sh'
    assert car.run(back, '--back')[0] == 0
    assert car.runs() == 'one'
    assert car.run(back, '--back')[0] == 0
    assert car.runs() == 'two'
    listed = car.run(back, '--list')[1]
    assert '<- current' in listed and '<- previous' in listed and 'never finished' in listed


def test_the_newest_two_stay_with_their_environments(car):
    installed(car, 'one', env='env 1')
    installed(car, 'two', env='env 2')
    installed(car, 'three', env='env 2')
    assert len(list((car.prefix / 'releases').iterdir())) == 2
    assert len(list((car.prefix / 'envs').iterdir())) == 1      # env 1 went with one
    assert car.runs() == 'three'
    assert car.run(car.prefix / 'aav.sh', 'test', '-f', '.pixi/envs/default/packed')[0] == 0


def test_the_recordings_outlive_every_version(car):
    installed(car, 'one')
    bag = car.prefix / 'aav' / 'bags' / 'drive1'
    bag.mkdir(parents=True)
    (bag / 'metadata.yaml').write_text('x')
    installed(car, 'two')
    installed(car, 'three')
    assert (car.prefix / 'aav' / 'bags' / 'drive1' / 'metadata.yaml').exists()
    subprocess.run(['rm', '-rf', str(car.prefix)], check=True)       # the documented undo
    assert (car.data / 'bags' / 'drive1' / 'metadata.yaml').exists()


def test_an_older_kit_says_so(car):
    installed(car, 'one')
    old = car.kit()
    kept = car.tmp / 'old-kit'
    old.parent.rename(kept)
    installed(car, 'two')
    code, out = car.run(kept / 'car_install.sh')
    assert code == 0 and 'OLDER' in out
    assert car.runs() == 'one'


def test_the_install_before_releases_is_kept_until_two_new_ones(car):
    old = car.prefix / 'aav'
    script(car.prefix / 'aav.sh', f'#!/bin/sh\ncd "{old}" && exec "$@"\n')
    (old / 'install').mkdir(parents=True)
    (old / 'install' / 'version').write_text('before')
    (old / 'bags' / 'old-drive').mkdir(parents=True)
    assert car.runs() == 'before'
    # A failed build leaves it running.
    car.commit('one', broken=True)
    assert car.run(car.kit())[0] == 1
    assert car.runs() == 'before'
    installed(car, 'two')
    assert car.runs() == 'two' and (car.data / 'bags' / 'old-drive').is_dir()
    back = car.tmp / 'kit' / 'car_install.sh'
    assert car.run(back, '--back')[0] == 0
    assert car.runs() == 'before'
    assert car.run(back)[0] == 0                     # the kit again: two
    installed(car, 'three')
    assert car.runs() == 'three' and not (car.prefix / 'aav-old').exists()
