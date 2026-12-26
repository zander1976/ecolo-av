#!/usr/bin/env bash
# Install our Jazzy stack on a car computer from the USB kit (tools/car_kit.sh), offline.
#
# usage: bash /media/<you>/<stick>/car-kit/car_install.sh [--dry-run] [--all] [--screens]
#                                                          [--no-verify] [--even-if-failed]
#        bash ~/aav-jazzy/aav/tools/car_install.sh --back     the version before this one
#        bash ~/aav-jazzy/aav/tools/car_install.sh --list     the versions here
#
#   --dry-run    only the checks: says what it would do, changes nothing
#   --all        also build the HUD (aav_hud, the in-car screen and the map)
#   --screens    --all, then the HUD and the map start at login, full screen, each on its
#                own monitor (tools/car_screens_install.sh: two systemd *user* units).
#                Only on the computer that drives the dash's screens. docs/car-screens.md
#   --no-verify  skip the checksums of the kit's files (they take a minute from a stick)
#   --even-if-failed  change over although a package didn't build (it says which)
#
# Each kit is its own folder, ~/aav-jazzy/releases/<commit>. The car keeps running the old
# one until the new one is built whole; only then does `current` change over (the audit of
# 23 Dec, 5.1). --back changes back. The newest two stay, older ones go.
# The recordings and the baked scenes are in ~/aav (bags/, maps/scenes/), outside it.
#
# Run it as your normal user, on the car computer itself (an Orin or a Pi, 64-bit).
# To undo it all, delete the folder ~/aav-jazzy (the recordings stay)
# (after --screens, first: bash ~/aav-jazzy/aav/tools/car_screens_install.sh uninstall)
#
# It never uses sudo, and never touches /opt/ros (the 2025-26 Humble), ~/.bashrc, ~/.cargo,
# or a system service. Run it again at any time: it skips what is already done, and a new
# kit unpacks the environment again only if that changed.
#
# Portable: bash 3.2, no GNU-only flags (it also runs its checks on a Mac, and refuses).
set -euo pipefail

KIT=$(cd "$(dirname "$0")" && pwd)
PREFIX="${HOME:?}/aav-jazzy"
DATA="$HOME/aav"    # the recordings and the maps made on the car: never in PREFIX
PACK=aav-jazzy-linux-aarch64.tar
NEED_GB=13          # the environment unpacked (9.1 GiB, measured) + the build + room
NEED_GB_AGAIN=4     # when the environment is already unpacked: the code and its build
# Built only with --all or --screens: the screens are DASH-UI's, not the Orin's or the Motor-Pi's.
# Only a package nothing else depends on can be skipped: colcon then fails its dependents.
SKIP_PACKAGES="aav_hud"

dry=0 all=0 screens=0 verify=1 anyway=0 back=0 list=0
for arg in "$@"; do
  case "$arg" in
    --dry-run) dry=1 ;;
    --all) all=1 ;;
    --screens) screens=1 all=1 ;;
    --no-verify) verify=0 ;;
    --even-if-failed) anyway=1 ;;
    --back) back=1 ;;
    --list) list=1 ;;
    -h|--help) sed -n '2,31p' "$0"; exit 0 ;;
    *) echo "unknown option: $arg (try --help)" >&2; exit 2 ;;
  esac
done

problems=0
ok()   { printf '  OK    %-14s %s\n' "$1" "$2"; }
bad()  { printf '  STOP  %-14s %s\n' "$1" "$2"; problems=$((problems + 1)); }
note() { printf '  NOTE  %-14s %s\n' "$1" "$2"; }
step() { printf '\n== %s\n' "$*"; }

sha256() {   # sha256 of a file, on Linux or a Mac
  if command -v sha256sum >/dev/null; then sha256sum "$1" | awk '{print $1}'
  else shasum -a 256 "$1" | awk '{print $1}'; fi
}

# The pack's checksum, as the kit recorded it: it tells a new environment from the old one.
pack_id() { awk -v f="$PACK" '$2 == f {print $1}' "$KIT/SHA256SUMS" 2>/dev/null; }

# A link's target, or nothing.
target() { if [[ -L "$PREFIX/$1" ]]; then readlink "$PREFIX/$1"; fi; }

# Point a link in PREFIX somewhere else, in one step: never a moment without it.
point() {   # name target
  ln -sfn "$2" "$PREFIX/.$1.new"
  if [[ "$(uname -s)" == Darwin ]]; then mv -fh "$PREFIX/.$1.new" "$PREFIX/$1"
  else mv -fT "$PREFIX/.$1.new" "$PREFIX/$1"; fi
}

# The links the docs, the services and the launch files use, whatever the version.
links() {
  point aav current/aav
  point onnxruntime current/onnxruntime
}

if [[ $list == 1 ]]; then
  for r in "$PREFIX"/releases/*; do
    [[ -d "$r" ]] || continue
    name=releases/$(basename "$r") mark=""
    if [[ "$name" == "$(target current)" ]]; then mark="  <- current"; fi
    if [[ "$name" == "$(target previous)" ]]; then mark="  <- previous (--back)"; fi
    if [[ ! -f "$r/BUILT" ]]; then mark="$mark  (never finished building)"; fi
    printf '%s  %s%s\n' "$name" "$(cat "$r/VERSION" 2>/dev/null)" "$mark"
  done
  if [[ -d "$PREFIX/aav-old" ]]; then echo "aav-old  the install before releases/ (--back)"; fi
  exit 0
fi

if [[ $back == 1 ]]; then
  if [[ -n "$(target previous)" && -d "$PREFIX/$(target previous)" ]]; then
    was=$(target current) now=$(target previous)
    point current "$now"
    point previous "$was"
    links
  elif [[ -d "$PREFIX/aav-old" && -f "$PREFIX/aav-old.sh" ]]; then
    # The install before releases/: its built files hold the path ~/aav-jazzy/aav.
    # Only the links go (unlink refuses a folder).
    for link in aav onnxruntime current; do
      if [[ -L "$PREFIX/$link" ]]; then unlink "$PREFIX/$link"; fi
    done
    mv "$PREFIX/aav-old" "$PREFIX/aav"
    if [[ -d "$PREFIX/onnxruntime-old" ]]; then mv "$PREFIX/onnxruntime-old" "$PREFIX/onnxruntime"; fi
    mv "$PREFIX/aav-old.sh" "$PREFIX/aav.sh"
    now="the install before releases/"
  else
    echo "no version to go back to in $PREFIX (--list)" >&2
    exit 1
  fi
  echo "now: $now"
  echo "what runs already keeps the old one: systemctl --user restart aav-car, or start it again"
  exit 0
fi

step "Checks (nothing changes yet)"

os=$(uname -s) arch=$(uname -m)
if [[ "$os" == Linux ]]; then ok "system" "Linux"; else bad "system" "$os: this is for the car's Linux computers"; fi
if [[ "$arch" == aarch64 ]]; then
  ok "processor" "aarch64"
else
  bad "processor" "$arch: the kit is for aarch64 (64-bit ARM). A Pi on a 32-bit OS says armv7l"
fi
if [[ "$(id -u)" == 0 ]]; then bad "user" "root: run it as your normal user, without sudo"; else ok "user" "$(id -un)"; fi

if [[ "$os" == Linux ]]; then
  glibc=$(getconf GNU_LIBC_VERSION 2>/dev/null | awk '{print $2}')
  major=${glibc%%.*} minor=${glibc#*.}; minor=${minor%%.*}
  if [[ -n "$glibc" ]] && (( major > 2 || (major == 2 && minor >= 28) )); then
    ok "glibc" "$glibc (needs 2.28 or newer)"
  else
    bad "glibc" "${glibc:-unknown}: needs 2.28 or newer (Ubuntu 20.04 and later have it)"
  fi
fi

missing=""
for f in "$PACK" aav.bundle aav-src.tar.gz rust-crates.tar.gz bin/pixi bin/pixi-unpack SHA256SUMS; do
  [[ -f "$KIT/$f" ]] || missing="$missing $f"
done
if [[ -z "$missing" ]]; then ok "kit" "$KIT"; else bad "kit" "missing from $KIT:$missing"; fi

if [[ $verify == 1 && -z "$missing" ]]; then
  bad_sums=""
  while read -r sum file; do
    [[ -f "$KIT/$file" ]] || continue
    [[ "$(sha256 "$KIT/$file")" == "$sum" ]] || bad_sums="$bad_sums $file"
  done < "$KIT/SHA256SUMS"
  if [[ -z "$bad_sums" ]]; then ok "checksums" "every file copied whole"; else bad "checksums" "damaged:$bad_sums (copy them again)"; fi
fi

# Already unpacked from this same kit? Then little disk is needed.
env_done=0
env_id=$(pack_id | cut -c1-12) || env_id=""   # no kit here: said above
ENV="$PREFIX/envs/$env_id/env"
for e in "$ENV" "$PREFIX/env"; do    # the second: where the installs before 26 Dec put it
  if [[ -f "$e/.aav-kit" && "$(cat "$e/.aav-kit")" == "$(pack_id)" ]]; then env_done=1; fi
done
need=$NEED_GB
if [[ $env_done == 1 ]]; then need=$NEED_GB_AGAIN; fi
where=$PREFIX
if [[ ! -d "$where" ]]; then where=$HOME; fi
free_kb=$(df -Pk "$where" | awk 'NR == 2 {print $4}')
free_gb=$((free_kb / 1024 / 1024))
if (( free_gb >= need )); then ok "disk" "$free_gb GB free in $where (needs $need)"; else bad "disk" "$free_gb GB free in $where, needs $need"; fi

if command -v git >/dev/null; then ok "git" "$(git --version)"; else note "git" "none: the code comes from aav-src.tar.gz instead"; fi

workers=4 mem_gb=0
if [[ -r /proc/meminfo ]]; then
  mem_gb=$(awk '/^MemTotal/ {print int($2 / 1024 / 1024 + 0.5)}' /proc/meminfo)
  cpus=$(getconf _NPROCESSORS_ONLN)
  workers=$cpus
  if (( mem_gb < 6 )); then workers=1; fi   # Rust's linker needs 1-2 GB each: a 4 GB Pi builds one at a time
  ok "memory" "$mem_gb GB, $cpus cores: builds $workers package(s) at a time"
fi

for d in /opt/ros/*; do
  if [[ -d "$d" ]]; then note "left alone" "$d"; fi
done

if (( problems > 0 )); then
  printf '\n%d check(s) failed: nothing was changed.\n' "$problems"
  exit 1
fi
if [[ $dry == 1 ]]; then
  printf '\nDry run: every check passed. Without --dry-run it would fill %s:\n' "$PREFIX"
  printf '  releases/<commit>/ (the code, built), envs/ (Jazzy, %s), crates/ (Rust), aav.sh\n' \
    "$( [[ $env_done == 1 ]] && echo "already there" || echo "unpacked")"
  printf 'The version there now (%s) runs on until the new one is built.\n' "$(target current)"
  if [[ $screens == 1 ]]; then
    printf 'Then, for --screens, tools/car_screens_install.sh: aav-hud and aav-map (systemd user\n'
    printf 'units) in ~/.config/systemd/user, an autostart entry, ~/.config/aav/screens.env\n'
  fi
  exit 0
fi

T0=$(date +%s)
mkdir -p "$PREFIX/tmp" "$PREFIX/releases"

step "1. ROS 2 Jazzy into $PREFIX/envs/$env_id"
if [[ $env_done == 1 && ! -e "$ENV/.aav-kit" ]]; then
  mkdir -p "$PREFIX/envs/$env_id"
  ln -sfn "$PREFIX/env" "$ENV"
  echo "the same as in $PREFIX/env: used from there"
elif [[ $env_done == 1 ]]; then
  echo "already unpacked from this kit"
else
  # Beside the one in use, never over it. The prefix is written into the files as they
  # unpack, so it unpacks in place. TMPDIR on the same disk: pixi-unpack extracts there
  # first, and can then hard-link, not copy.
  rm -rf "${PREFIX:?}/envs/${env_id:?}"
  mkdir -p "$PREFIX/envs/$env_id"
  t=$(date +%s)
  cp "$KIT/bin/pixi-unpack" "$PREFIX/tmp/pixi-unpack"
  chmod +x "$PREFIX/tmp/pixi-unpack"
  TMPDIR="$PREFIX/tmp" "$PREFIX/tmp/pixi-unpack" -o "$PREFIX/envs/$env_id" -e env "$KIT/$PACK"
  pack_id > "$ENV/.aav-kit"
  echo "took $(( $(date +%s) - t )) s; $(du -sh "$ENV" | awk '{print $1}') on disk"
fi
rm -rf "${PREFIX:?}/tmp"

step "2. The code into $PREFIX/releases"
rm -rf "${PREFIX:?}/releases/.new"
new="$PREFIX/releases/.new"
mkdir -p "$new"
if command -v git >/dev/null; then
  git clone -q "$KIT/aav.bundle" "$new/aav"
  # The stick won't be there later: point origin at GitHub, for when there is internet.
  git -C "$new/aav" remote set-url origin git@github.com:AAV-2025-2026/ecolo-av.git
  commit=$(git -C "$new/aav" rev-parse --short=12 HEAD)
  version=$(git -C "$new/aav" log -1 --format='%h %cs %s')
else
  mkdir -p "$new/aav"
  tar -xzf "$KIT/aav-src.tar.gz" -C "$new/aav"
  commit=src-$(awk '$2 == "aav-src.tar.gz" {print substr($1, 1, 12)}' "$KIT/SHA256SUMS")
  version="$commit (from aav-src.tar.gz, no git here)"
fi
REL="$PREFIX/releases/${commit:?}"
if [[ -d "$REL" ]]; then
  rm -rf "${PREFIX:?}/releases/.new"      # this version again: its build goes on
  echo "already there: $version"
else
  mv "$new" "$REL"
  echo "$version" > "$REL/VERSION"
  echo "$version"
fi
old=$(target current)
if [[ -n "$old" && "$old" != "releases/$commit" ]]; then
  echo "in use until this one is built: $(cat "$PREFIX/current/VERSION" 2>/dev/null)"
  if [[ -d "$PREFIX/current/aav/.git" ]] && command -v git >/dev/null; then
    if [[ -n "$(git -C "$PREFIX/current/aav" status --porcelain --untracked-files=no)" ]]; then
      echo "NOTE: that one has edits made on this computer: they stay in $PREFIX/$old/aav" >&2
    fi
    if git -C "$PREFIX/current/aav" merge-base --is-ancestor "$commit" HEAD 2>/dev/null; then
      echo "NOTE: this kit is OLDER than the version in use" >&2
    fi
  fi
fi
mkdir -p "$REL/bin"
cp "$KIT/bin/pixi" "$REL/bin/"
chmod +x "$REL/bin/pixi"

# The recordings and the scenes baked here live in ~/aav, so no version owns them and
# removing ~/aav-jazzy keeps them.
keep_data() {   # a repository's folder: its bags/ and maps/scenes/ become links to DATA
  local sub f
  for sub in bags maps/scenes; do
    mkdir -p "$DATA/$sub" "$(dirname "$1/$sub")"
    if [[ -d "$1/$sub" && ! -L "$1/$sub" ]]; then
      for f in "$1/$sub"/*; do
        [[ -e "$f" ]] || continue
        if [[ -e "$DATA/$sub/$(basename "$f")" ]]; then
          echo "STOP: $f and $DATA/$sub both have it: move one by hand" >&2
          exit 1
        fi
        mv "$f" "$DATA/$sub/"
        echo "moved $(basename "$f") to $DATA/$sub"
      done
      rmdir "$1/$sub"
    fi
    ln -sfn "$DATA/$sub" "$1/$sub"
  done
}
keep_data "$REL/aav"
if [[ -d "$PREFIX/aav" && ! -L "$PREFIX/aav" ]]; then keep_data "$PREFIX/aav"; fi

# Pixi uses the unpacked environment as this project's own: pixi run --as-is works offline.
mkdir -p "$REL/aav/.pixi/envs"
ln -sfn "$ENV" "$REL/aav/.pixi/envs/default"
if [[ -d "$KIT/models" ]]; then
  mkdir -p "$REL/aav/models"
  for m in "$KIT"/models/*; do
    if [[ -e "$m" && ! -e "$REL/aav/models/$(basename "$m")" ]]; then
      cp -R "$m" "$REL/aav/models/"
    fi
  done
fi
# What the HUD and the map window draw (maps/streets, places, campus, osm). A newer kit's
# file replaces the old one: nobody edits these on the car.
for m in "$KIT"/maps/*/*; do
  [[ -f "$m" ]] || continue
  rel=${m#"$KIT/"}
  if ! cmp -s "$m" "$REL/aav/$rel"; then
    mkdir -p "$(dirname "$REL/aav/$rel")"
    # Beside it first: a stick pulled out half way leaves the old file whole.
    cp "$m" "$REL/aav/$rel.new"
    mv "$REL/aav/$rel.new" "$REL/aav/$rel"
    echo "copied $rel"
  fi
done

# TensorRT's engine takes minutes to build: the version before has it, for the same model.
for m in "$PREFIX"/current/aav/models/*.cache; do
  [[ -d "$m" ]] || continue
  onnx=$(basename "$m" .cache).onnx
  if [[ ! -e "$REL/aav/models/$(basename "$m")" ]] \
     && cmp -s "$PREFIX/current/aav/models/$onnx" "$REL/aav/models/$onnx"; then
    cp -R "$m" "$REL/aav/models/"
    echo "kept $(basename "$m")"
  fi
done

# The detector's ONNX Runtime (the Jetson build: TensorRT, CUDA), if the kit has it: at
# $PREFIX/onnxruntime/lib, where detector.launch.py looks first (aav_description's
# vehicle.onnxruntime_places) and sets ORT_DYLIB_PATH.
ort=$(ls "$KIT"/onnxruntime/onnxruntime-*.tar.gz 2>/dev/null | tail -n 1 || true)
if [[ -n "$ort" ]]; then
  ort_id=$(awk -v f="onnxruntime/$(basename "$ort")" '$2 == f {print substr($1, 1, 12)}' "$KIT/SHA256SUMS")
  ORT="$PREFIX/onnxruntimes/${ort_id:?}"
  if [[ -f "$ORT/.aav-kit" ]]; then
    echo "ONNX Runtime: already there"
  else
    rm -rf "${PREFIX:?}/onnxruntimes/${ort_id:?}"
    mkdir -p "$ORT"
    tar -xzf "$ort" -C "$ORT"
    if [[ -f "$ORT/lib/libonnxruntime.so" ]]; then
      echo "$ort_id" > "$ORT/.aav-kit"
      echo "ONNX Runtime: $(basename "$ort") into $ORT/lib"
    else
      rm -rf "${PREFIX:?}/onnxruntimes/${ort_id:?}"
      echo "WARNING: $(basename "$ort") has no lib/libonnxruntime.so: the detector won't start" >&2
    fi
  fi
  if [[ -d "$ORT" ]]; then ln -sfn "$ORT" "$REL/onnxruntime"; fi
else
  echo "NOTE: no ONNX Runtime in this kit: the Orin's detector is skipped at launch (docs/onnx.md)"
fi

crates_id=$(awk '$2 == "rust-crates.tar.gz" {print substr($1, 1, 12)}' "$KIT/SHA256SUMS")
CARGO="$PREFIX/crates/${crates_id:?}"
step "3. Rust crates into $CARGO (so cargo needs no internet)"
if [[ -f "$CARGO/.aav-kit" ]]; then
  echo "already there"
else
  rm -rf "${PREFIX:?}/crates/${crates_id:?}"
  mkdir -p "$CARGO"
  tar -xzf "$KIT/rust-crates.tar.gz" -C "$CARGO"
  {
    echo "# Written by car_install.sh: crates come from the kit, never from crates.io"
    echo "# (nor from git: rclrs from Ben's fork, while it is patched; docs/languages.md)."
    if [[ -f "$CARGO/sources.toml" ]]; then
      # cargo vendor's own list of the sources it replaced; its folder is the car's.
      sed -n '/^\[source.vendored-sources\]/q;p' "$CARGO/sources.toml"
    else
      printf '[source.crates-io]\nreplace-with = "vendored-sources"\n\n'
    fi
    printf '[source.vendored-sources]\ndirectory = "%s"\n\n' "$CARGO/vendor"
    printf '[net]\noffline = true\n'
  } > "$CARGO/config.toml"
  echo "$crates_id" > "$CARGO/.aav-kit"
  echo "$(ls "$CARGO/vendor" | wc -l | tr -d ' ') crates"
fi

step "4. aav.sh: runs a command inside our Jazzy"
cat > "$REL/aav.sh" <<EOF
#!/usr/bin/env bash
# Written by car_install.sh. Runs a pixi task or a command inside our Jazzy, apart from the
# car's Humble:  $PREFIX/aav.sh car orin    or    $PREFIX/aav.sh ros2 topic list
# This file is one version's ($commit); $PREFIX/aav.sh runs the current one's.
P="$PREFIX"
R="$REL"
# A Humble terminal (its setup.bash, sourced in ~/.bashrc) would leak into ours: clear it.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH \\
  ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_PACKAGE_PATH ROS_ETC_DIR ROS_ROOT \\
  ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_SHLVL \\
  VIRTUAL_ENV PIXI_PROJECT_ROOT PIXI_ENVIRONMENT_NAME
# Our own ROS network: the 2025-26 software uses domain 0 or 10, so on 42 they never meet.
# A Mac that wants to see this computer sets the same: export ROS_DOMAIN_ID=42
export ROS_DOMAIN_ID=42
# Pixi and cargo keep their files in \$P, and never go online.
export PIXI_HOME="\$P/pixi-home" PIXI_CACHE_DIR="\$P/pixi-cache" PIXI_FROZEN=true
export CARGO_HOME="$CARGO" CARGO_NET_OFFLINE=true
export AAV_KIT_SHELL=1
cd "\$R/aav"
# A pixi task (car, build...) as it is; any other command with our built packages on top.
if awk -v t="\${1:-}" '\$1 == t && \$2 == "=" {f = 1} END {exit !f}' pixi.toml \\
   || [[ ! -f install/setup.bash ]]; then
  exec "\$R/bin/pixi" run --as-is "\$@"
fi
exec "\$R/bin/pixi" run --as-is tools/ros.sh "\$@"
EOF
chmod +x "$REL/aav.sh"
echo "done"

step "5. Build our packages (colcon, offline)"
skip=""
if [[ $all == 0 ]]; then skip="--packages-skip $SKIP_PACKAGES"; fi
t=$(date +%s)
build_ok=1
if [[ -f "$REL/BUILT" ]]; then unlink "$REL/BUILT"; fi
ln -sfn "$REL/build.log" "$PREFIX/build.log"
# The build task (colcon build --symlink-install), not colcon through ros.sh: with our own
# install/ sourced, the Rust packages link against it and fail (seen on a Mac, 15 Oct).
# shellcheck disable=SC2086  # $skip is a list of words on purpose
CARGO_BUILD_JOBS=$(( workers > 2 ? workers : 2 )) \
  "$REL/aav.sh" build --continue-on-error --parallel-workers "$workers" $skip \
  2>&1 | tee "$REL/build.log" || build_ok=0   # pipefail: colcon's status
echo "the build took $(( $(date +%s) - t )) s (log: $PREFIX/build.log)"
web_ok=1
if [[ $all == 0 ]]; then
  # The Orin's web page alone (aav_hud's aav_web, no raylib): car.launch.py's web part.
  echo "aav_hud: only the web page (AAV_WEB_ONLY)"
  # shellcheck disable=SC2086
  CARGO_BUILD_JOBS=$(( workers > 2 ? workers : 2 )) \
    "$REL/aav.sh" build --packages-select aav_hud --cmake-args -DAAV_WEB_ONLY=ON \
    2>&1 | tee -a "$REL/build.log" || web_ok=0
fi

if [[ $build_ok == 0 || $web_ok == 0 ]]; then
  printf '\nThese did not build (%s):\n' "$PREFIX/build.log"
  grep -E '^(Failed|Aborted) +<<<' "$REL/build.log" || true
  if [[ $anyway == 0 ]]; then
    echo "NOT changed over: this computer still runs $(cat "$PREFIX/current/VERSION" 2>/dev/null || echo "what it ran before")."
    echo "Fix it and run this again (what is built stays), or --even-if-failed to use it as it is."
    exit 1
  fi
  echo "WARNING: changing over all the same (--even-if-failed)"
fi
date > "$REL/BUILT"

step "6. Change over to this version"
if [[ -d "$PREFIX/aav" && ! -L "$PREFIX/aav" ]]; then
  # The install before releases/, kept for --back. Its built files hold its old path, so
  # --back moves it back.
  mv "$PREFIX/aav" "$PREFIX/aav-old"
  mv "$PREFIX/aav.sh" "$PREFIX/aav-old.sh"
  if [[ -d "$PREFIX/onnxruntime" && ! -L "$PREFIX/onnxruntime" ]]; then
    mv "$PREFIX/onnxruntime" "$PREFIX/onnxruntime-old"
  fi
fi
if [[ -n "$old" && "$old" != "releases/$commit" ]]; then point previous "$old"; fi
point current "releases/$commit"
links
cat > "$PREFIX/.aav.sh.new" <<EOF
#!/usr/bin/env bash
# Written by car_install.sh. Runs a command inside the current version's Jazzy:
#   $PREFIX/aav.sh car orin    or    $PREFIX/aav.sh ros2 topic list
# The version before: bash $PREFIX/aav/tools/car_install.sh --back
exec "\$(cd "$PREFIX/current" && pwd -P)/aav.sh" "\$@"
EOF
chmod +x "$PREFIX/.aav.sh.new"
mv -f "$PREFIX/.aav.sh.new" "$PREFIX/aav.sh"
echo "current: $version"
if [[ -n "$(target previous)" ]]; then echo "previous: $(cat "$PREFIX/previous/VERSION" 2>/dev/null) (--back)"; fi

# Keep these two; what only older versions used goes.
for r in "$PREFIX"/releases/*; do
  name=$(basename "$r")
  if [[ -d "$r" && "releases/$name" != "$(target current)" && "releases/$name" != "$(target previous)" ]]; then
    rm -rf "${PREFIX:?}/releases/${name:?}"
    echo "removed releases/$name"
  fi
done
if [[ -n "$(target previous)" ]]; then
  # Two versions of this kind now: the install before releases/ is no longer the way back.
  for name in aav-old aav-old.sh onnxruntime-old cargo bin; do
    if [[ -e "$PREFIX/$name" ]]; then
      rm -rf "${PREFIX:?}/${name:?}"
      echo "removed $name"
    fi
  done
  linked=$(for e in "$PREFIX"/envs/*/env; do readlink "$e" || true; done)
  if [[ -d "$PREFIX/env" ]] && ! grep -qxF "$PREFIX/env" <<<"$linked"; then
    rm -rf "${PREFIX:?}/env"
    echo "removed env"
  fi
fi
used=$(for r in "$PREFIX"/releases/*; do
  readlink "$r/aav/.pixi/envs/default" || true
  readlink "$r/onnxruntime" || true
  sed -n 's/^export CARGO_HOME="\([^"]*\)".*/\1/p' "$r/aav.sh" 2>/dev/null || true
done)
for kind in envs onnxruntimes crates; do
  for d in "$PREFIX/$kind"/*; do
    [[ -d "$d" ]] || continue
    name=$(basename "$d")
    if ! grep -qF "$d" <<<"$used"; then
      rm -rf "${PREFIX:?}/${kind:?}/${name:?}"
      echo "removed $kind/$name"
    fi
  done
done

screens_ok=1
if [[ $screens == 1 ]]; then
  step "7. The screens: the HUD and the map at login (docs/car-screens.md)"
  bash "$PREFIX/aav/tools/car_screens_install.sh" install || screens_ok=0
fi

step "Finished in $(( $(date +%s) - T0 )) s; $(du -sh "$PREFIX" | awk '{print $1}') in $PREFIX"
if [[ $screens_ok == 0 ]]; then
  echo "WARNING: the screens weren't set up: see step 7 above (docs/car-screens.md)."
fi
cat <<EOF

Next (docs/car-install.md):
  $PREFIX/aav.sh tools/car_listen.sh      read-only: the devices, and who can open them
  $PREFIX/aav.sh ros2 topic list          our domain (42): empty until we start something
  $PREFIX/aav.sh car motor_pi             our stack (or: car orin). Only once the
                                          2025-26 software is stopped, and the team agrees
The version before:  bash $PREFIX/aav/tools/car_install.sh --back
Undo everything:     delete the folder $PREFIX (the recordings stay, in $DATA)
EOF
if [[ $screens == 1 ]]; then
  echo "  (first the screens: bash $PREFIX/aav/tools/car_screens_install.sh uninstall)"
fi
