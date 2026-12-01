#!/usr/bin/env bash
# Start the ros2-dev container with display access and the microcontroller's
# USB serial port. Run on the HOST (not inside the container).
#
#   ./start_ros2_docker.sh              # auto-detect board, wait up to 30 s for it
#   ./start_ros2_docker.sh --mock       # no board needed (mock / RViz only)
#   ./start_ros2_docker.sh --port /dev/ttyUSB1
#   ./start_ros2_docker.sh --dry-run    # print the docker command, don't run it
#   ./start_ros2_docker.sh --no-joy     # don't pass the Xbox controller (/dev/input) through
#
# Running it again while the container is up opens another shell in it.
# If you unplug/replug the board, exit the container and run this again.
set -euo pipefail

IMAGE="ros2-dev:latest"
NAME="adeept_ros"
WORKSPACE="$HOME/ros2_ws"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"   # whole game repo (ros2/, RVIZ/, adeept_game/, ...)
WAIT_S=30

port="" mock=0 dry=0 joy=1
while [[ $# -gt 0 ]]; do
  case "$1" in
    --mock) mock=1 ;;
    --port) port="$2"; shift ;;
    --dry-run) dry=1 ;;
    --no-joy) joy=0 ;;
    -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
  shift
done

say()  { printf '\033[1;34m[adeept]\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[adeept] WARNING:\033[0m %s\n' "$*" >&2; }
die()  { printf '\033[1;31m[adeept] ERROR:\033[0m %s\n' "$*" >&2; exit 1; }

[[ -f /.dockerenv ]] && die "you are inside a container. Run this on the host (type 'exit' first)."
command -v docker >/dev/null || die "docker not found on the host."
docker image inspect "$IMAGE" >/dev/null 2>&1 || die "image $IMAGE not found."

# ---- already running? just open another shell -----------------------------
if docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
  say "container $NAME is already running; opening another shell in it."
  [[ $dry -eq 1 ]] && { echo "docker exec -it $NAME bash"; exit 0; }
  exec docker exec -it "$NAME" /entrypoint.sh bash
fi

# ---- find the serial port --------------------------------------------------
find_ports() { ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || true; }

if [[ $mock -eq 0 && -z "$port" ]]; then
  ports=$(find_ports)
  if [[ -z "$ports" ]]; then
    say "no /dev/ttyUSB* or /dev/ttyACM* yet; plug in the board (waiting ${WAIT_S}s, Ctrl+C to stop)..."
    for _ in $(seq "$WAIT_S"); do
      sleep 1; ports=$(find_ports); [[ -n "$ports" ]] && break
    done
  fi
  if [[ -z "$ports" ]]; then
    if lsusb 2>/dev/null | grep -q "1a86:7523"; then
      warn "a CH340 board is on USB but has no /dev/ttyUSB* node."
      if [[ -f /usr/lib/udev/rules.d/85-brltty.rules ]] && dpkg -l brltty 2>/dev/null | grep -q '^ii'; then
        warn "brltty (braille driver) is installed and often steals CH340 ports."
        warn "fix once with:  sudo apt remove brltty   then replug the board."
      fi
    fi
    die "no serial device found. Check the cable, or use --mock."
  fi
  if [[ $(wc -l <<<"$ports") -gt 1 ]]; then
    warn "several serial ports found:"; sed 's/^/    /' <<<"$ports" >&2
    warn "using the first; pass --port to choose another."
  fi
  port=$(head -1 <<<"$ports")
fi

device_args=()
if [[ $mock -eq 0 ]]; then
  [[ -e "$port" ]] || die "$port does not exist."
  grp=$(stat -c '%G' "$port"); gid=$(stat -c '%g' "$port")
  # Host-side permission check (the container gets the group via --group-add).
  if ! id -nG "$USER" | tr ' ' '\n' | grep -qx "$grp"; then
    warn "host user $USER is not in group '$grp' (owner group of $port)."
    warn "fix once with:  sudo usermod -aG $grp $USER   then log out and back in."
  fi
  if fuser "$port" >/dev/null 2>&1; then
    warn "$port is already open by another program (Arduino IDE Serial Monitor?). Close it."
  fi
  device_args=(--device "$port:$port" --group-add "$gid")
  say "board port: $port (group $grp, gid $gid)"
else
  say "mock mode: no serial device passed to the container."
fi

# ---- Xbox controller --------------------------------------------------------
joy_args=()
if [[ $joy -eq 1 && -d /dev/input ]]; then
  # pygame/SDL reads /dev/input/event* (read-only, shared with the host).
  joy_args=(--device /dev/input:/dev/input)
  in_gid=$(getent group input | cut -d: -f3 || true)
  [[ -n "$in_gid" ]] && joy_args+=(--group-add "$in_gid")
  ls /dev/input/js* >/dev/null 2>&1 && say "game controller found: $(ls /dev/input/js* | tr '\n' ' ')" \
    || warn "no /dev/input/js* yet; plug in the Xbox controller BEFORE starting the container."
fi

# ---- display ---------------------------------------------------------------
display_args=()
if [[ -n "${DISPLAY:-}" ]]; then
  if command -v xhost >/dev/null; then
    [[ $dry -eq 0 ]] && xhost +local:docker >/dev/null
    trap '[[ $dry -eq 0 ]] && xhost -local:docker >/dev/null 2>&1 || true' EXIT
  else
    warn "xhost not found; GUI windows may fail. Install: sudo apt install x11-xserver-utils"
  fi
  display_args=(-e DISPLAY="$DISPLAY" -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix:rw)
  [[ -e /dev/dri ]] && display_args+=(--device /dev/dri)
else
  warn "no DISPLAY set; RViz and the keyboard window won't open."
fi

# ---- run -------------------------------------------------------------------
[[ -d "$WORKSPACE" ]] || die "$WORKSPACE not found."
[[ -d "$REPO/ros2" ]] || die "$REPO/ros2 not found."

# Inside: install pyserial + pygame if missing (image lacks them), then interactive shell.
inner='python3 -c "import serial" 2>/dev/null || { echo "[adeept] installing pyserial..."; pip3 install --user -q pyserial; }
python3 -c "import pygame" 2>/dev/null || { echo "[adeept] installing pygame..."; pip3 install --user -q pygame; }
echo
echo "[adeept] serial port: ${ADEEPT_PORT:-none (mock)}"
echo "[adeept] build:  cd /workspace && colcon build --symlink-install --packages-up-to adeept_game adeept_teleop && source install/setup.bash"
echo "[adeept] game (mock): ros2 launch adeept_game game.launch.py"
[ -n "${ADEEPT_PORT:-}" ] && echo "[adeept] game (real): ros2 launch adeept_game game.launch.py mock:=false armed:=true port:=$ADEEPT_PORT"
echo "[adeept] jog only:    ros2 launch adeept_teleop keyboard_jog.launch.py"
echo
exec bash'

port_env=""
[[ $mock -eq 0 ]] && port_env="$port"

cmd=(docker run -it --rm --name "$NAME"
     "${display_args[@]}" "${device_args[@]}" "${joy_args[@]}"
     -e ADEEPT_PORT="$port_env"
     -v "$WORKSPACE:/workspace"
     -v "$REPO:/workspace/src/adeept_game_repo"
     "$IMAGE" bash -c "$inner")

if [[ $dry -eq 1 ]]; then
  printf '%q ' "${cmd[@]}"; echo
  exit 0
fi
say "starting $NAME ..."
"${cmd[@]}"
