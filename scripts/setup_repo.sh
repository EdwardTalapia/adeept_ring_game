#!/usr/bin/env bash
# Turn this folder into the main ADEEPT game repo, with each sub-project tracked
# as a git submodule. Run from anywhere; nothing is committed or pushed unless
# you pass --commit / --push.
#
#   scripts/setup_repo.sh                 # git init + submodules + stage, then show status
#   scripts/setup_repo.sh --commit        # ...and make the single orchestration commit
#   scripts/setup_repo.sh --commit --push git@github.com:<you>/adeept_ring_game.git
#
# ros2/ and Adeept_Serial_Servo_Test/ have no remote yet. By default they are
# committed as normal folders of this repo. To make them submodules too, create
# an empty GitHub repo for each and pass its URL:
#   ROS2_URL=git@github.com:<you>/adeept_ros2.git \
#   SERVO_URL=git@github.com:<you>/Adeept_Serial_Servo_Test.git \
#   scripts/setup_repo.sh --commit
# (each folder gets its own initial commit and is pushed to that URL first).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

commit=0 push_url=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --commit) commit=1 ;;
    --push) push_url="$2"; shift ;;
    -h|--help) sed -n '2,18p' "$0"; exit 0 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
  shift
done
[[ -n "$push_url" && $commit -eq 0 ]] && { echo "--push needs --commit" >&2; exit 2; }

say() { printf '\033[1;34m[setup]\033[0m %s\n' "$*"; }

# ---- main repo ---------------------------------------------------------------
if [[ ! -d .git ]]; then
  say "git init (branch main)"
  git init -q -b main
fi

# ---- existing repos with remotes -> submodules (added in place, no re-clone) ----
add_existing() {  # dir
  local dir=$1 url
  if git config -f .gitmodules --get "submodule.$dir.url" >/dev/null 2>&1; then
    say "$dir already a submodule"; return
  fi
  url=$(git -C "$dir" remote get-url origin)
  if [[ -n "$(git -C "$dir" status --porcelain)" ]]; then
    say "WARNING: $dir has uncommitted changes; the submodule pins its last commit only"
  fi
  say "submodule $dir -> $url @ $(git -C "$dir" rev-parse --short HEAD)"
  git submodule add -q "$url" "$dir"
}
add_existing RVIZ
add_existing simple_arm_controller_interface

# ---- local-only folders: submodule if a URL was given, else plain files ----
add_local() {  # dir url
  local dir=$1 url=$2
  [[ -z "$url" ]] && { say "$dir: no URL given, tracked as normal files"; return; }
  if git config -f .gitmodules --get "submodule.$dir.url" >/dev/null 2>&1; then
    say "$dir already a submodule"; return
  fi
  if [[ ! -d "$dir/.git" ]]; then
    say "$dir: git init + initial commit"
    git -C "$dir" init -q -b main
    cp .gitignore "$dir/.gitignore"
    git -C "$dir" add -A
    git -C "$dir" commit -q -m "Initial import"
  fi
  git -C "$dir" remote get-url origin >/dev/null 2>&1 || git -C "$dir" remote add origin "$url"
  say "$dir: pushing to $url (the submodule commit must exist on the remote)"
  git -C "$dir" push -u origin main
  git submodule add -q "$url" "$dir"
}
add_local ros2 "${ROS2_URL:-}"
add_local Adeept_Serial_Servo_Test "${SERVO_URL:-}"

# ---- stage everything else ---------------------------------------------------
git add -A
say "staged:"
git status --short

if [[ $commit -eq 1 ]]; then
  git commit -q -F - <<'MSG'
Orchestrate servo bridge, Xbox teleop and RViz ring game

- adeept_game package: game_coordinator node (teleop -> preview/shot ->
  serial_bridge relay, ring respawn, HUD) and game.launch.py, the single
  entry point for the whole system
- RVIZ and simple_arm_controller_interface tracked as git submodules,
  plus adeept.repos / deps.repos manifests for vcstool
- start_ros2_docker.sh mounts the whole repo, passes the Xbox controller
  through and installs pygame
- README.md: how it works + architecture diagram
MSG
  say "committed: $(git log --oneline -1)"
fi

if [[ -n "$push_url" ]]; then
  git remote get-url origin >/dev/null 2>&1 || git remote add origin "$push_url"
  git push -u origin main
fi
