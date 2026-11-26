#!/usr/bin/env python3
"""
Keyboard teleop for the 6-DOF MOLA AUV (Stonefish + ROS 2).

Same command space, thruster mixing matrix and light/servo/image features as the
joystick node, but driven from the terminal.

Terminals only report key *presses* (no releases), so each DOF is "latched":
every key press nudges that DOF by `step`, holding a key ramps it via the OS
auto-repeat, and the value stays until you change it. SPACE zeroes everything.

Run (the terminal running this node must have focus):
    ros2 run mola_auv_sim mola_auv_keyboard_controller.py
"""

import os
import select
import sys
import termios
import tty
from math import pi

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float64, Float64MultiArray
from std_srvs.srv import SetBool

HELP = """
MOLA AUV keyboard teleop  (values are latched, range -1..1)
---------------------------------------------------------
  w / s : surge  forward / back        q / e : yaw   left / right
  a / d : sway   left / right          i / k : pitch up / down key
  r / f : heave  up / down             j / l : roll  left / right key

  ]  / [ : tilt lights up / down       1 : toggle lights
  p      : save front camera image

  SPACE  : zero ALL commands           x : zero rotations only
  Ctrl-C : quit
"""

# key -> (index in [surge, sway, heave, roll, pitch, yaw], direction)
# Signs are identical to the joystick node (stick/arrow direction -> command sign).
KEY_MAP = {
    'w': (0, +1), 's': (0, -1),
    'd': (1, +1), 'a': (1, -1),
    'r': (2, +1), 'f': (2, -1),
    'j': (3, +1), 'l': (3, -1),
    'k': (4, +1), 'i': (4, -1),
    'e': (5, +1), 'q': (5, -1),
}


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


class MolaKeyboardController(Node):

    def __init__(self):
        super().__init__('mola_keyboard_controller')

        # ---- parameters ----
        self.declare_parameter('step', 0.05)           # command change per key event
        self.declare_parameter('servo_step', 0.1)      # rad per key press
        self.declare_parameter('rate', 20.0)           # publish rate [Hz]
        self.declare_parameter(
            'image_dir',
            '/home/ale/projects/MBARI-vehicles-sim-ros2/stonefish_ws/src/MOLA_AUV/mola_auv_sim/data/images')
        self.step = self.get_parameter('step').value
        self.servo_step = self.get_parameter('servo_step').value
        self.img_dir = self.get_parameter('image_dir').value

        # ---- ROS interfaces (same topics as the joystick node) ----
        self.thruster_pub = self.create_publisher(
            Float64MultiArray, '/mola_auv/controller/thruster_setpoints_sim', 10)
        self.lightL_servo_pub = self.create_publisher(Float64, '/mola_auv/servo/lightL', 10)
        self.lightR_servo_pub = self.create_publisher(Float64, '/mola_auv/servo/lightR', 10)
        self.lightL_cli = self.create_client(SetBool, '/mola_auv/lights/left')
        self.lightR_cli = self.create_client(SetBool, '/mola_auv/lights/right')
        self.img_sub = self.create_subscription(
            Image, '/mola_auv/front_camera/image_color', self.image_callback, 10)

        while not self.lightL_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for left light service...')
        while not self.lightR_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for right light service...')

        # ---- state ----
        self.cmd = np.zeros(6)          # [surge, sway, heave, roll, pitch, yaw]
        self.servo_state = 0.0
        self.lights_on = True
        self.cv_bridge = CvBridge()
        self.cv_image = None
        self.img_count = 1

        # Same mixing matrix as the joystick node: thrusters = M^T @ cmd
        self.M = 0.3 * np.array([
            [-1, -1, -1, -1, -1, -1, -1, -1],
            [-1, -1,  1,  1,  1,  1, -1, -1],
            [-1,  1, -1,  1,  1, -1,  1, -1],
            [ 1, -1, -1,  1, -1,  1,  1, -1],
            [ 1, -1,  1, -1,  1, -1,  1, -1],
            [-1, -1,  1,  1, -1, -1,  1,  1]])

        print(HELP)
        self.kb = TerminalKeyboard()
        self.timer = self.create_timer(1.0 / self.get_parameter('rate').value, self.update)

    # ------------------------------------------------------------------ keys
    def handle_key(self, key):
        key = key.lower()
        if key in KEY_MAP:
            idx, direction = KEY_MAP[key]
            self.cmd[idx] = np.clip(self.cmd[idx] + direction * self.step, -1.0, 1.0)
        elif key == ' ':
            self.cmd[:] = 0.0
        elif key == 'x':
            self.cmd[3:] = 0.0
        elif key == ']':
            self.move_servos(+self.servo_step)
        elif key == '[':
            self.move_servos(-self.servo_step)
        elif key == '1':
            self.toggle_lights()
        elif key == 'p':
            self.save_image()

    # --------------------------------------------------------------- actions
    def move_servos(self, delta):
        self.servo_state = float(np.clip(self.servo_state + delta, 0.0, pi / 2))
        left, right = Float64(), Float64()
        left.data = self.servo_state
        right.data = -self.servo_state
        self.lightL_servo_pub.publish(left)
        self.lightR_servo_pub.publish(right)

    def toggle_lights(self):
        self.lights_on = not self.lights_on
        req = SetBool.Request()
        req.data = self.lights_on
        self.lightL_cli.call_async(req).add_done_callback(
            lambda f: self.light_done(f, 'Left'))
        self.lightR_cli.call_async(req).add_done_callback(
            lambda f: self.light_done(f, 'Right'))

    def light_done(self, future, name):
        try:
            res = future.result()
            if not res.success:
                self.get_logger().warn(f'{name} light failed: {res.message}')
        except Exception as e:
            self.get_logger().error(f'{name} light service call failed: {e}')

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
        path = os.path.join(self.img_dir, f'camera_{self.img_count}.jpg')
        cv2.imwrite(path, self.cv_image)
        self.img_count += 1

    # ------------------------------------------------------------ main loop
    def publish_thrusters(self, zero=False):
        setpoints = np.zeros(8) if zero else self.M.T @ self.cmd
        max_thrust = np.max(np.abs(setpoints))
        if max_thrust > 0.4:                      # same limiter as the joystick node
            setpoints = setpoints / (max_thrust + 1.0)
        msg = Float64MultiArray()
        msg.data = setpoints.tolist()
        self.thruster_pub.publish(msg)

    def update(self):
        for key in self.kb.read_keys():
            self.handle_key(key)
        self.publish_thrusters()
        c = self.cmd
        sys.stdout.write(
            f'\rsurge {c[0]:+.2f} sway {c[1]:+.2f} heave {c[2]:+.2f} | '
            f'roll {c[3]:+.2f} pitch {c[4]:+.2f} yaw {c[5]:+.2f} | '
            f'lights {"ON " if self.lights_on else "OFF"} tilt {self.servo_state:.2f}   ')
        sys.stdout.flush()

    def shutdown(self):
        self.kb.restore()
        try:
            self.publish_thrusters(zero=True)
        except Exception:
            pass
        print()


def main(args=None):
    rclpy.init(args=args)
    node = MolaKeyboardController()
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