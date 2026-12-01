# ADEEPT Ring Game
link to class presentation: https://docs.google.com/presentation/d/1E3e0xSnl3kh--t4xFtMB0hZk6GmKzcDq/edit?usp=sharing&ouid=100648169141920158491&rtpof=true&sd=true


Drive the physical ADEEPT arm with an Xbox controller to put its gripper through
rings in RViz. You aim a see-through **preview arm**, press **A** to "shoot", the
real arm moves there, and if its tip ends up inside the ring you score and the
ring jumps somewhere new.

This repo is the **orchestrator**. It owns no hardware, teleop or RViz code of its
own. It ties three existing projects together and starts them all from a single
launch file:

| Folder | What it is | Tracked as |
|---|---|---|
| `ros2/` | `adeept_hardware` (serial bridge to the servos, calibration) and `adeept_teleop` (keyboard jog) | in-tree (or submodule, see [Git layout](#git-layout)) |
| `simple_arm_controller_interface/` | Xbox controller → joint targets (`xbox_teleop.py`) | submodule |
| `RVIZ/` | Ring marker, score tracker, preview-arm RViz setup | submodule |
| `Adeept_Serial_Servo_Test/` | Arduino firmware `ServoSerial.ino` + bench scripts | in-tree (or submodule) |
| **`adeept_game/`** | **The orchestrator: `game_coordinator` node + `game.launch.py`** | this repo |

## Quick start

```bash
# host: plug in the board AND the Xbox controller first, then
./start_ros2_docker.sh                 # or --mock for no board

# inside the container
cd /workspace && colcon build --symlink-install --packages-up-to adeept_game adeept_teleop
source install/setup.bash

ros2 launch adeept_game game.launch.py                                         # mock arm
ros2 launch adeept_game game.launch.py mock:=false armed:=true port:=$ADEEPT_PORT  # real arm
```

| Control | Action |
|---|---|
| Left stick X | base (A0) |
| Left stick Y | shoulder (A1) |
| Right stick Y | elbow (A2) |
| RT / LT | gripper close / open (A5) |
| **A** | send: the real arm moves to the preview pose |
| **B** | cancel: the preview snaps back to the last sent pose |
| **Y** | put the ring at the arm tip's current position (handy for tuning) |

### Controller mapping (measured)

Measured with `simple_arm_controller_interface/scripts/test_controller.py` on the
lab controller (pygame reports it as `Generic X-Box pad`). This is the standard
SDL Xbox layout, which is what `xbox_teleop.py` and `game_coordinator` expect.

| Axis | Input | Values | Used for |
|---|---|---|---|
| 0 | Left stick L/R | left −1, right +1 | base (A0) |
| 1 | Left stick U/D | up −1, down +1 (teleop inverts: up = +) | shoulder (A1) |
| 2 | LT | released −1, pressed +1 | gripper open (A5) |
| 3 | Right stick L/R | left −1, right +1 | *unused* |
| 4 | Right stick U/D | up −1, down +1 (teleop inverts: up = +) | elbow (A2) |
| 5 | RT | released −1, pressed +1 | gripper close (A5) |

| Button | Input | Used for |
|---|---|---|
| 0 | A | send (`game_coordinator` `send_button`) |
| 1 | B | cancel (`cancel_button`) |
| 2 | X | *unused* |
| 3 | Y | ring to tip (`ring_here_button`) |
| 4 | LB | *unused* |
| 5 | RB | *unused* |
| 6 | View / Back (left middle) | *unused* |
| 7 | Menu / Start (right middle) | *unused* |
| 8 | Xbox | *unused* |
| 9 | L3 (left stick click) | *unused* |
| 10 | R3 (right stick click) | *unused* |

The D-pad is reported by pygame as a **hat** (`joystick.get_hat(0)`), not as
axes or buttons, so `test_controller.py` does not show it. It is currently unused.
The wrist (A3) has no controller input yet; the D-pad, LB/RB or right stick L/R
are free for it.

No controller? Use `input:=none` and topics, or the RViz repo's keyboard stand-in:

```bash
ros2 topic pub --once /game/send std_msgs/msg/Empty     # also /game/cancel, /game/ring_here
python3 RVIZ/temp/keyboard_teleop.py --ros-args \
  -r /preview/joint_states:=/teleop/preview -r /arm_command:=/teleop/arm_command
```

### Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `mock` | `true` | Bridge simulates the servos (no serial port) |
| `armed` | `false` | Must be `true` with `mock:=false` to open the port |
| `port` | `/dev/ttyUSB0` | Arduino serial port |
| `input` | `xbox` | `xbox` starts `xbox_teleop.py`; `none` = topics / keyboard only |
| `rviz` | `true` | Start RViz with `adeept_game/config/game.rviz` |
| `calibration_file` | `adeept_hardware/config/servo_calibration.yaml` | Shared by bridge and coordinator |
| `ring_file` | `adeept_game/config/game_ring.yaml` | Ring size/position and random-spawn limits for the real arm |
| `move_ring` | `every_shot` | When the ring jumps to a new random spot: `every_shot` (hit or miss), `hit`, or `never` |
| `tip_parent`, `tip_x/y/z` | `A3`, A4 finger origin | Where the scoring point (`end_effector_link`) sits |

## Architecture

```mermaid
flowchart LR
    subgraph HW["Physical hardware"]
        PAD["🎮 Xbox controller"]
        UNO["Arduino UNO<br/>ServoSerial.ino"]
        SERVOS["5 servos<br/>A0 A1 A2 A3 A5"]
    end

    subgraph TELEOP["simple_arm_controller_interface (submodule)"]
        XT["xbox_teleop.py<br/>+ motion_logic.py"]
    end

    subgraph GAME["adeept_game (orchestrator)"]
        GC["game_coordinator"]
        LAUNCH[["game.launch.py<br/>starts every node below"]]
    end

    subgraph RV["RVIZ (submodule)"]
        TM["target_marker.py"]
        ST["score_tracker.py"]
    end

    subgraph ROS2["ros2/adeept_hardware"]
        SB["serial_bridge"]
    end

    subgraph VIZ["Visualisation"]
        RSP["robot_state_publisher<br/>(solid arm)"]
        RSPP["robot_state_publisher<br/>ns=preview (ghost arm)"]
        TIP["static TF<br/>A3 → end_effector_link"]
        RVIZ2["RViz2<br/>game.rviz"]
    end

    PAD -- "sticks / triggers" --> XT
    PAD -- "A / B / Y buttons" --> GC
    XT -- "/arm_controller/joint_trajectory<br/>joint_1..4, absolute" --> GC

    GC -- "/preview/joint_states (20 Hz)" --> RSPP
    GC -- "/arm_command (on A)" --> ST
    GC -- "/arm/joint_command<br/>last shot, 20 Hz" --> SB
    GC -- "/move_ring_random (after each shot)<br/>/move_ring (Y)" --> TM
    GC -- "/game/hud" --> RVIZ2

    SB -- "S&lt;id&gt;,&lt;deg&gt; over USB" --> UNO --> SERVOS
    UNO -- "OK &lt;id&gt; &lt;deg&gt; ACK" --> SB
    SB -- "/joint_states<br/>(ACKed setpoints)" --> RSP
    SB -- "/joint_states" --> ST
    SB -- "/joint_states" --> GC

    TM -- "/target_marker" --> ST
    TM -- "/target_marker" --> RVIZ2
    ST -- "/score" --> GC
    RSP -- "/tf" --> ST
    TIP -- "/tf_static" --> ST
    RSP & RSPP & TIP -- "/tf" --> RVIZ2
```

### How a shot works

1. **Aim.** `xbox_teleop.py` (unchanged, from the teleop repo) publishes its
   absolute angles for `joint_1..4` at 20 Hz. `game_coordinator` takes the
   *change* since the last message, maps it onto the URDF joints
   (`joint_1→A0, joint_2→A1, joint_3→A2, joint_4→A5`), clamps it to the
   calibrated limits and publishes the result as `/preview/joint_states`. The
   ghost arm in RViz moves; the real arm does not.
2. **Shoot (A).** The coordinator freezes the preview as the *shot*,
   publishes it once on `/arm_command` (which arms `score_tracker`) and then
   republishes it at 20 Hz on `/arm/joint_command`.
3. **Move.** `serial_bridge` rate-limits each joint to `max_speed_deg_s`,
   converts radians to servo degrees through the calibration, sends `S<id>,<deg>`
   to the Arduino and publishes every ACKed setpoint on `/joint_states`. The
   solid arm in RViz follows.
4. **Score.** When `/joint_states` stays within 0.02 rad of the shot for 0.3 s,
   `score_tracker` looks up `base_link → end_effector_link` in TF and counts a
   hit if the tip is within the ring's radius. It publishes `/score`.
5. **Next ring.** Once the arm has sat at the shot for 1 s (by then
   `score_tracker` has judged it), the coordinator sends `/move_ring_random`
   and `target_marker` picks a new spot, hit or miss (`move_ring:=every_shot`,
   the default). Use `move_ring:=hit` to move only after hits, or `never`. The HUD shows
   the score and whether the last shot was a hit or a miss.

### Why the coordinator exists (the integration gaps it closes)

| Gap between the projects | How `game_coordinator` / `game.launch.py` handles it |
|---|---|
| Teleop and RViz use `joint_1..4`; the URDF, calibration and bridge use `A0..A5` | Name mapping via the `input_joint_names` / `target_joint_names` parameters |
| Teleop starts at 0 rad with ±1.57 limits; the real arm starts at its calibration pose (e.g. A1 = π) | Uses deltas, so the preview starts at the arm's real pose, clamped to calibration limits |
| Teleop streams `JointTrajectory` with no "send" step; the game wants preview + shot | Coordinator owns preview/shot and reads A/B/Y itself |
| Bridge HOLDs if `/arm/joint_command` is quiet for 0.5 s; a shot is a single message | Relays the last shot at 20 Hz. If the coordinator dies, the bridge's HOLD still protects the arm |
| `score_tracker` needs `end_effector_link`; the URDF has none | Static TF from `A3` (launch args) for both the real and preview arm, so the URDF repo stays untouched |
| `RVIZ/src/preview.launch.py` hard-codes the placeholder URDF and `fake_arm.py` | Not used. `game.launch.py` starts the same nodes with the real URDF and the real bridge |
| `ring.yaml` is sized for the placeholder arm | `adeept_game/config/game_ring.yaml` with real-arm estimates |
| Ring respawn is a hard-coded constant in `score_tracker.py`, and misses are only logged | Coordinator detects when a shot is finished, compares `/score`, and triggers `/move_ring_random` (`move_ring` arg) |
| RVIZ and teleop folders aren't ROS packages | Launch runs their scripts in place from the repo checkout (found from the launch file's real path, or `ADEEPT_GAME_ROOT`) |

No file inside a submodule is modified, so each team can keep working in its
own repo and the orchestrator just bumps the pinned commit.

### Safety (inherited from `serial_bridge`)

- `mock:=false` without `armed:=true`: the port is never opened.
- On startup every enabled servo goes to `start_deg`. **Put the arm in that pose first.**
- Targets outside `min_deg..max_deg` are rejected (the coordinator already clamps).
- Missing ACK or unplugged USB latches a FAULT and stops commands. Restart the launch.
- `/joint_states` holds **commanded setpoints the board ACKed**, not measured
  angles (the servos have no feedback). A hit means the commanded pose was in
  the ring.

## Git layout

```
adeept_ring_game/                 main repo (this one)
├── adeept_game/                  orchestrator ROS 2 package
│   ├── adeept_game/game_coordinator.py
│   ├── launch/game.launch.py     ← the one launch file
│   └── config/{game_ring.yaml, game.rviz}
├── RVIZ/                         submodule  SanjivA336/RVIZ
├── simple_arm_controller_interface/  submodule  tom-paliotta/simple_arm_controller_interface
├── ros2/                         adeept_hardware + adeept_teleop
├── Adeept_Serial_Servo_Test/     firmware + bench scripts
├── adeept.repos                  vcstool manifest of the submodules
├── deps.repos                    vcstool manifest of workspace deps (adeept_urdf)
├── scripts/setup_repo.sh         creates the repo/submodules (see below)
└── start_ros2_docker.sh          host → container launcher
```

- **Submodules** pin exact commits: `git clone --recurse-submodules …`, then
  `git submodule update --remote` to pull the latest from each team.
- **vcstool** works across all of them at once: `vcs status .`, `vcs pull .`,
  or import into a fresh checkout with `vcs import < adeept.repos`.
- `adeept_urdf` stays in `~/ros2_ws/src` (`deps.repos`), not in this repo, so
  colcon never builds two copies of it.

`scripts/setup_repo.sh` does the git setup and only commits or pushes when you
pass a flag:

```bash
scripts/setup_repo.sh                    # init + submodules + stage, review `git status`
scripts/setup_repo.sh --commit           # one commit with all the orchestration
scripts/setup_repo.sh --commit --push git@github.com:<you>/adeept_ring_game.git
# ros2/ and Adeept_Serial_Servo_Test/ as submodules too (create empty repos first):
ROS2_URL=git@github.com:<you>/adeept_ros2.git SERVO_URL=git@github.com:<you>/Adeept_Serial_Servo_Test.git \
  scripts/setup_repo.sh --commit
```

## Tuning on the real arm

1. **Calibrate** every joint first (`ros2/README.md`, `calibrate_servo`).
2. **Tip point:** measure the fingertip relative to the `A3` frame and pass
   `tip_x:= tip_y:= tip_z:=` (or change the defaults in `game.launch.py`).
3. **Rings:** drive the arm to a pose you like, press **Y** (ring moves to the
   tip), and copy the logged coordinates into `game_ring.yaml`. Set
   `shoulder_height`, `min_reach` and `max_reach` so random rings stay reachable.
4. **Stick directions:** if a stick moves a joint the wrong way, flip its sign
   in the coordinator's `input_scale` parameter.

## Known limitations

- The teleop clamps its internal angles at ±1.57 rad. After about 90° of travel
  in one direction its output stops changing, so the preview stops too.
  Restart the teleop to reset it (the coordinator ignores jumps larger than 0.5 rad).
- The wrist (A3) is not on the controller; it stays at its start pose.
- Only one controller is supported (the teleop always opens joystick 0).
