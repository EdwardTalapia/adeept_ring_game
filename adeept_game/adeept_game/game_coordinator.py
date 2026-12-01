"""game_coordinator: glue between the Xbox teleop, the RViz ring game and the servo bridge.

None of the three sub-repos are modified; this node translates between them.

  simple_arm_controller_interface/xbox_teleop.py
      /arm_controller/joint_trajectory  (joint_1..joint_4, absolute, 20 Hz)
                      |
                      v   (deltas, renamed to URDF joints, clamped to calibration)
  game_coordinator --> /preview/joint_states   ghost arm in RViz       (always)
                   --> /arm_command            "shot" for score_tracker (on SEND)
                   --> /arm/joint_command      held target for serial_bridge (relay_hz)
                   --> /move_ring_random       new ring after each shot (move_ring param)
                   --> /game/hud               score text in RViz
  serial_bridge    --> /joint_states           solid arm + score check

Why deltas: the teleop keeps its own absolute angles starting at 0 rad with
+/-1.57 limits, but the real arm starts at the calibration start pose (A1 = pi
rad). Integrating the teleop's per-tick changes onto the arm's actual pose makes
the preview start where the arm is and stay within the calibrated limits.

Why a relay: serial_bridge goes to HOLD (freezes) if /arm/joint_command is
silent for command_timeout_s (0.5 s). A shot is one message, so the last sent
target is republished at relay_hz while this node is alive. If this node dies,
the bridge's HOLD safety still applies.

Inputs for SEND / CANCEL / RING-HERE (any of these work):
  Xbox buttons (pygame, read-only, alongside the teleop): A=send, B=cancel, Y=ring here
  Topics: /game/send, /game/cancel, /game/ring_here  (std_msgs/Empty)
  Keyboard: RVIZ/temp/keyboard_teleop.py remapped onto /teleop/preview + /teleop/arm_command
"""
import math
import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Int32
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformException, TransformListener

RESET_JUMP_RAD = 0.5  # one input tick moving more than this = teleop restarted, ignore
ARRIVED_RAD = 0.02    # same "arrived" tolerance as RVIZ/src/score_tracker.py
SETTLE_S = 1.0        # arm still at the shot this long = score_tracker has judged it (it needs 0.3 s)
RING_MODES = ("every_shot", "hit", "never")


class GameCoordinator(Node):
    def __init__(self):
        super().__init__("game_coordinator")
        p = self.declare_parameter
        cal_file = p("calibration_file", "").value
        self.input_names = list(p("input_joint_names", ["joint_1", "joint_2", "joint_3", "joint_4"]).value)
        target_names = list(p("target_joint_names", ["A0", "A1", "A2", "A5"]).value)
        scales = [float(s) for s in p("input_scale", [1.0, 1.0, 1.0, 1.0]).value]
        relay_hz = p("relay_hz", 20.0).value
        # When the ring jumps to a new random spot: after every finished shot, only after hits, or never.
        self.move_ring = p("move_ring", "every_shot").value
        if self.move_ring not in RING_MODES:
            raise RuntimeError(f"move_ring must be one of {RING_MODES}")
        self.base_frame = p("base_frame", "base_link").value
        self.tip_frame = p("tip_frame", "end_effector_link").value
        use_joystick = p("use_joystick", True).value
        self.buttons = {
            "send": p("send_button", 0).value,       # Xbox A
            "cancel": p("cancel_button", 1).value,   # Xbox B
            "ring_here": p("ring_here_button", 3).value,  # Xbox Y
        }

        if not (len(self.input_names) == len(target_names) == len(scales)):
            raise RuntimeError("input_joint_names, target_joint_names and input_scale must be the same length")
        self.mapping = {i: (t, s) for i, t, s in zip(self.input_names, target_names, scales)}

        # Joint limits (rad) from the same calibration the bridge uses, so the
        # bridge never rejects a target we send.
        self.limits = {}
        if cal_file:
            from adeept_hardware.calibration import load_calibration
            self.limits = {j.joint_name: j.q_limits() for j in load_calibration(cal_file)}
        else:
            self.get_logger().warn("no calibration_file: preview is not clamped")

        self.order = None       # joint order, copied from the bridge's /joint_states
        self.state = {}         # arm position reported by the bridge (rad)
        self.preview = {}       # ghost arm target (rad)
        self.sent = None        # last shot sent to the arm (rad)
        self.last_input = None  # last absolute teleop angles, for deltas
        self.score = None
        self.shot_pending = False  # a shot was sent and has not been judged yet
        self.score_at_send = 0
        self.still_since = None
        self.last_result = ""

        self.preview_pub = self.create_publisher(JointState, "/preview/joint_states", 10)
        self.shot_pub = self.create_publisher(JointState, "/arm_command", 10)
        self.bridge_pub = self.create_publisher(JointState, "/arm/joint_command", 10)
        self.ring_random_pub = self.create_publisher(Empty, "/move_ring_random", 10)
        self.ring_move_pub = self.create_publisher(Point, "/move_ring", 10)
        self.hud_pub = self.create_publisher(Marker, "/game/hud", 10)

        self.create_subscription(JointState, "/joint_states", self.on_state, 10)
        self.create_subscription(JointTrajectory, "/arm_controller/joint_trajectory", self.on_trajectory, 10)
        self.create_subscription(JointState, "/teleop/preview", self.on_teleop_preview, 10)
        self.create_subscription(JointState, "/teleop/arm_command", lambda _m: self.send(), 10)
        self.create_subscription(Empty, "/game/send", lambda _m: self.send(), 10)
        self.create_subscription(Empty, "/game/cancel", lambda _m: self.cancel(), 10)
        self.create_subscription(Empty, "/game/ring_here", lambda _m: self.ring_here(), 10)
        self.create_subscription(Int32, "/score", self.on_score, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.joystick = None
        self.pygame = None
        self.prev_buttons = {}
        if use_joystick:
            self.init_pygame()
        self.create_timer(1.0 / relay_hz, self.tick)

        self.get_logger().info("waiting for /joint_states from serial_bridge ...")

    # ------------------------------------------------------------ arm state
    def on_state(self, msg):
        for n, q in zip(msg.name, msg.position):
            self.state[n] = q
        if self.order is None and msg.name:
            self.order = list(msg.name)
            self.preview = dict(self.state)
            self.get_logger().info(f"arm reported joints {self.order}; game ready (A=send, B=cancel)")

    # ---------------------------------------------------------------- input
    def on_trajectory(self, msg):
        if msg.points:
            self.apply_input(msg.joint_names, msg.points[-1].positions)

    def on_teleop_preview(self, msg):
        self.apply_input(msg.name, msg.position)

    def apply_input(self, names, positions):
        current = dict(zip(names, positions))
        last, self.last_input = self.last_input, current
        if last is None or self.order is None:
            return
        for name, q in current.items():
            if name not in self.mapping or name not in last:
                continue
            delta = q - last[name]
            if delta == 0.0 or abs(delta) > RESET_JUMP_RAD:
                continue
            target, scale = self.mapping[name]
            if target not in self.preview:
                continue
            new = self.preview[target] + scale * delta
            if target in self.limits:
                lo, hi = self.limits[target]
                new = min(max(new, lo), hi)
            self.preview[target] = new

    # -------------------------------------------------------------- actions
    def send(self):
        if self.order is None:
            self.get_logger().warn("send ignored: arm not reporting yet")
            return
        self.sent = dict(self.preview)
        self.shot_pub.publish(self.make_msg(self.sent))  # score_tracker starts watching
        self.shot_pending, self.still_since = True, None
        self.score_at_send = self.score or 0
        self.get_logger().info("sent: " + ", ".join(f"{n}={math.degrees(self.sent[n]):+.0f}" for n in self.order))

    def cancel(self):
        if self.order is None:
            return
        self.preview = dict(self.sent if self.sent is not None else self.state)

    def ring_here(self):
        """Move the ring to where the arm tip is now (for tuning ring positions)."""
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, self.tip_frame, Time())
        except TransformException as e:
            self.get_logger().warn(f"ring_here: no tip transform ({e})")
            return
        t = tf.transform.translation
        self.ring_move_pub.publish(Point(x=t.x, y=t.y, z=t.z))
        self.get_logger().info(f"ring moved to tip: x={t.x:.3f} y={t.y:.3f} z={t.z:.3f}")

    def on_score(self, msg):
        self.score = msg.data

    def check_shot_done(self):
        """Shot is finished once the arm has sat at the sent pose for SETTLE_S.
        score_tracker judges after 0.3 s still, so by then it has scored a hit
        (or logged a miss) and the ring can move without spoiling that check."""
        if not self.shot_pending:
            return
        arrived = all(abs(self.state.get(n, 1e9) - q) < ARRIVED_RAD for n, q in self.sent.items())
        now = self.get_clock().now().nanoseconds * 1e-9
        if not arrived:
            self.still_since = None
            return
        if self.still_since is None:
            self.still_since = now
            return
        if now - self.still_since < SETTLE_S:
            return
        self.shot_pending = False
        hit = (self.score or 0) > self.score_at_send
        self.last_result = "HIT!" if hit else "miss"
        if self.move_ring == "every_shot" or (self.move_ring == "hit" and hit):
            self.ring_random_pub.publish(Empty())
            self.get_logger().info(f"shot finished ({self.last_result}); new ring")

    # ----------------------------------------------------------------- loop
    def tick(self):
        self.poll_joystick()
        if self.order is None:
            return
        self.check_shot_done()
        self.preview_pub.publish(self.make_msg(self.preview))
        if self.sent is not None:
            self.bridge_pub.publish(self.make_msg(self.sent))
        self.publish_hud()

    def make_msg(self, angles):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.order)
        msg.position = [float(angles.get(n, self.state.get(n, 0.0))) for n in self.order]
        return msg

    def publish_hud(self):
        pending = self.sent is None or any(
            abs(self.preview[n] - self.sent.get(n, 0.0)) > 1e-3 for n in self.order)
        m = Marker()
        m.header.frame_id = self.base_frame
        m.ns, m.id = "game_hud", 0
        m.type, m.action = Marker.TEXT_VIEW_FACING, Marker.ADD
        m.pose.position.z = 0.28
        m.pose.orientation.w = 1.0
        m.scale.z = 0.025
        m.color.r = m.color.g = m.color.b = m.color.a = 1.0
        if self.shot_pending:
            status = "moving..."
        elif pending:
            status = "aiming (A = send, B = cancel)"
        else:
            status = "at target"
        last = f"   last shot: {self.last_result}" if self.last_result else ""
        m.text = f"Score: {self.score if self.score is not None else 0}{last}\n{status}"
        self.hud_pub.publish(m)

    # ------------------------------------------------------------- joystick
    def init_pygame(self):
        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
        os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
        os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
        try:
            import pygame
        except ImportError:
            self.get_logger().warn("pygame not installed: Xbox buttons disabled, use /game/send")
            return
        pygame.init()
        pygame.joystick.init()
        self.pygame = pygame
        self.joystick_retry = 0

    def poll_joystick(self):
        pg = self.pygame
        if pg is None:
            return
        if self.joystick is None:
            self.joystick_retry -= 1
            if self.joystick_retry > 0:
                return
            self.joystick_retry = 40  # rescan every ~2 s
            pg.joystick.quit()
            pg.joystick.init()
            if pg.joystick.get_count() == 0:
                return
            self.joystick = pg.joystick.Joystick(0)
            self.joystick.init()
            self.get_logger().info(f"buttons from {self.joystick.get_name()}: A=send B=cancel Y=ring here")
        try:
            pg.event.pump()
            for action, idx in self.buttons.items():
                down = idx < self.joystick.get_numbuttons() and bool(self.joystick.get_button(idx))
                if down and not self.prev_buttons.get(action):
                    {"send": self.send, "cancel": self.cancel, "ring_here": self.ring_here}[action]()
                self.prev_buttons[action] = down
        except pg.error as e:
            self.get_logger().warn(f"joystick lost ({e}); rescanning")
            self.joystick = None


def main(args=None):
    rclpy.init(args=args)
    node = GameCoordinator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
