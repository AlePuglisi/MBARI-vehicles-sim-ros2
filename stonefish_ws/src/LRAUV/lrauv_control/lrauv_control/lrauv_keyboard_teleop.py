#!/usr/bin/env python3
"""
Keyboard teleop for the LRAUV (1 aft thruster + 4 cruciform rudders).

Keyboards give presses, not releases, so commands are latched: each key press nudges
the value by `step`, holding a key ramps it (OS auto-repeat), and it stays until changed.
This fits an AUV well: set a cruise thrust, hold a rudder angle for a turn, re-center.

  w / s   : thrust  forward / reverse
  a / d   : yaw rudders  left / right
  r / f   : pitch rudders  nose up / nose down
  c       : center rudders (yaw = pitch = 0)
  SPACE   : stop everything (thrust 0, rudders centered)
  p       : save front camera image (needs a camera in the .scn)
  Ctrl-C  : quit

Same topics, rudder order [U, D, L, R] and sign parameters as lrauv_joystick_controller.py:
  ros2 run <pkg> lrauv_keyboard_controller.py --ros-args -p yaw_sign:=-1.0
Note: rudders only have authority while the vehicle is moving through the water.
"""

import os
import select
import sys
import termios
import tty

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray

HELP = """
LRAUV keyboard teleop  (values are latched, range -1..1)
--------------------------------------------------------
  w / s : thrust forward / reverse
  a / d : yaw rudders  left / right
  r / f : pitch rudders  nose up / down

  c      : center rudders
  SPACE  : stop (thrust 0 + rudders centered)
  p      : save camera image
  Ctrl-C : quit
"""


def mix_rudders(yaw, pitch, max_angle, yaw_sign=1.0, pitch_sign=1.0):
    """yaw>0 = bow right, pitch>0 = bow up -> [U, D, L, R] setpoints (rad).
    Opposite fins have opposite rotation axes, so each pair gets opposite setpoints.
    (See lrauv_joystick_controller.py for the derivation.)"""
    y = yaw_sign * float(np.clip(yaw, -1, 1)) * max_angle
    p = pitch_sign * float(np.clip(pitch, -1, 1)) * max_angle
    return [-y, +y, -p, +p]


class TerminalKeyboard:
    """Non-blocking single-key reader (cbreak mode, so Ctrl-C still works)."""

    def __init__(self):
        if not sys.stdin.isatty():
            raise RuntimeError('stdin is not a TTY: run this node directly in a terminal')
        self.fd = sys.stdin.fileno()
        self.old_settings = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)

    def read_keys(self):
        keys = []
        while select.select([self.fd], [], [], 0)[0]:
            data = os.read(self.fd, 1024)
            if not data:
                break
            keys.extend(data.decode(errors='ignore'))
        return keys

    def restore(self):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_settings)


class LrauvKeyboardController(Node):

    def __init__(self):
        super().__init__('lrauv_keyboard_controller')

        self.declare_parameter('step', 0.05)
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('max_thrust', 1.0)
        self.declare_parameter('max_rudder_angle', 0.6)
        self.declare_parameter('thrust_sign', 1.0)
        self.declare_parameter('yaw_sign', 1.0)
        self.declare_parameter('pitch_sign', 1.0)
        self.declare_parameter('image_dir',
            '/home/ale/projects/MBARI-vehicles-sim-ros2/stonefish_ws/src/lrauv/lrauv_sim/data/images')
        self.step = self.get_parameter('step').value
        self.max_thrust = self.get_parameter('max_thrust').value
        self.max_rudder = self.get_parameter('max_rudder_angle').value
        self.thrust_sign = self.get_parameter('thrust_sign').value
        self.yaw_sign = self.get_parameter('yaw_sign').value
        self.pitch_sign = self.get_parameter('pitch_sign').value
        self.img_dir = self.get_parameter('image_dir').value

        self.thruster_pub = self.create_publisher(
            Float64MultiArray, '/lrauv/controller/thruster_setpoints_sim', 10)
        self.rudder_pub = self.create_publisher(
            Float64MultiArray, '/lrauv/controller/rudder_setpoints_sim', 10)
        self.img_sub = self.create_subscription(
            Image, '/lrauv/front_camera/image_color', self.image_callback, 10)

        self.thrust = 0.0
        self.yaw = 0.0
        self.pitch = 0.0
        self.cv_bridge = CvBridge()
        self.cv_image = None
        self.img_count = 1

        print(HELP)
        self.kb = TerminalKeyboard()
        self.timer = self.create_timer(1.0 / self.get_parameter('rate').value, self.update)

    def image_callback(self, msg):
        try:
            self.cv_image = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Error converting image: {e}')

    def save_image(self):
        if self.cv_image is None:
            self.get_logger().warn('No camera image received yet')
            return
        os.makedirs(self.img_dir, exist_ok=True)
        cv2.imwrite(os.path.join(self.img_dir, f'camera_{self.img_count}.jpg'), self.cv_image)
        self.img_count += 1

    def handle_key(self, key):
        key = key.lower()
        s = self.step
        if key == 'w':
            self.thrust += s
        elif key == 's':
            self.thrust -= s
        elif key == 'd':
            self.yaw += s            # bow right
        elif key == 'a':
            self.yaw -= s            # bow left
        elif key == 'r':
            self.pitch += s          # nose up
        elif key == 'f':
            self.pitch -= s          # nose down
        elif key == 'c':
            self.yaw = self.pitch = 0.0
        elif key == ' ':
            self.thrust = self.yaw = self.pitch = 0.0
        elif key == 'p':
            self.save_image()
        self.thrust = float(np.clip(self.thrust, -1, 1))
        self.yaw = float(np.clip(self.yaw, -1, 1))
        self.pitch = float(np.clip(self.pitch, -1, 1))

    def publish(self):
        thr = Float64MultiArray()
        thr.data = [float(self.thrust_sign * self.thrust * self.max_thrust)]
        self.thruster_pub.publish(thr)
        rud = Float64MultiArray()
        rud.data = mix_rudders(self.yaw, self.pitch, self.max_rudder,
                               self.yaw_sign, self.pitch_sign)
        self.rudder_pub.publish(rud)

    def update(self):
        for key in self.kb.read_keys():
            self.handle_key(key)
        self.publish()
        sys.stdout.write(
            f'\rthrust {self.thrust:+.2f} | yaw rudder {self.yaw:+.2f} | '
            f'pitch rudder {self.pitch:+.2f}   ')
        sys.stdout.flush()

    def shutdown(self):
        self.kb.restore()
        try:
            self.thrust = self.yaw = self.pitch = 0.0
            self.publish()
        except Exception:
            pass
        print()


def main(args=None):
    rclpy.init(args=args)
    node = LrauvKeyboardController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()