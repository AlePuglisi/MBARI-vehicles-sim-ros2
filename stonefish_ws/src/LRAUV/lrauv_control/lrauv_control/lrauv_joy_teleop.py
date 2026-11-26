#!/usr/bin/env python3
"""
Joystick teleop for the LRAUV (torpedo AUV: 1 aft thruster + 4 cruciform rudders).

  Left  stick  up/down    : thruster  (up = forward, down = reverse)
  Right stick left/right  : yaw   (rudders L/R of the vehicle -> turn left/right)
  Right stick up/down     : pitch (stick up = nose up)
  Triangle                : save front camera image (needs a camera in the .scn)

Publishes
  /lrauv/controller/thruster_setpoints_sim  Float64MultiArray [thruster]      (-1..1)
  /lrauv/controller/rudder_setpoints_sim    Float64MultiArray [U, D, L, R]    (rad)

Rudder order = order of definition in the .scn: RudderU, RudderD, RudderL, RudderR.
The rudder specs have max_angle = 1.0 rad, so "normalized" and "radians" are the same
number here; we scale by `max_rudder_angle` (default 0.6 rad, below the 0.9 rad stall).

If a direction comes out inverted in the sim, don't edit code, flip a sign parameter:
  ros2 run <pkg> lrauv_joystick_controller.py --ros-args -p yaw_sign:=-1.0
"""

import os

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image, Joy
from std_msgs.msg import Float64MultiArray


def mix_rudders(yaw, pitch, max_angle, yaw_sign=1.0, pitch_sign=1.0):
    """
    yaw   : -1..1, positive = bow to starboard (right)
    pitch : -1..1, positive = bow up
    returns [U, D, L, R] rudder setpoints in rad.

    All four fins are identical and rotated in 90 deg steps around the hull axis, with
    each fin's rotation axis pointing at the hull axis. Opposite fins therefore have
    opposite axes: to get a net side force the two fins of a pair get OPPOSITE
    setpoints (their roll moments cancel, their yaw/pitch moments add).
      U/D pair -> yaw,  L/R pair -> pitch.
    For a +setpoint about the inward axis, the trailing edge swings so that
      U: bow left, D: bow right, L: bow down, R: bow up   (vehicle moving forward)
    """
    y = yaw_sign * float(np.clip(yaw, -1, 1)) * max_angle
    p = pitch_sign * float(np.clip(pitch, -1, 1)) * max_angle
    return [-y, +y, -p, +p]


class LrauvJoystickController(Node):

    def __init__(self):
        super().__init__('lrauv_joystick_controller')

        # ---- parameters ----
        self.declare_parameter('max_thrust', 1.0)          # fraction of max rpm
        self.declare_parameter('max_rudder_angle', 0.6)    # rad
        self.declare_parameter('thrust_sign', 1.0)         # flip if +stick drives backwards
        self.declare_parameter('yaw_sign', 1.0)            # flip if stick right turns left
        self.declare_parameter('pitch_sign', 1.0)          # flip if stick up pitches down
        self.declare_parameter('deadzone', 0.05)
        self.declare_parameter('image_dir',
            '/home/ale/projects/MBARI-vehicles-sim-ros2/stonefish_ws/src/lrauv/lrauv_sim/data/images')
        self.max_thrust = self.get_parameter('max_thrust').value
        self.max_rudder = self.get_parameter('max_rudder_angle').value
        self.thrust_sign = self.get_parameter('thrust_sign').value
        self.yaw_sign = self.get_parameter('yaw_sign').value
        self.pitch_sign = self.get_parameter('pitch_sign').value
        self.deadzone = self.get_parameter('deadzone').value
        self.img_dir = self.get_parameter('image_dir').value

        # ---- ROS interfaces ----
        self.joy_sub = self.create_subscription(Joy, '/joy', self.joy_callback, 10)
        self.img_sub = self.create_subscription(
            Image, '/lrauv/front_camera/image_color', self.image_callback, 10)
        self.thruster_pub = self.create_publisher(
            Float64MultiArray, '/lrauv/controller/thruster_setpoints_sim', 10)
        self.rudder_pub = self.create_publisher(
            Float64MultiArray, '/lrauv/controller/rudder_setpoints_sim', 10)

        # ---- PS4 mapping (same axes as the ROV node) ----
        self.axis_thrust = 1     # left stick  up/down  (up = +1)
        self.axis_yaw = 3        # right stick left/right (left = +1)
        self.axis_pitch = 4      # right stick up/down  (up = +1)
        self.btn_triangle = 2

        self.cv_bridge = CvBridge()
        self.cv_image = None
        self.img_count = 1
        self.triangle_pressed = False

        self.get_logger().info('LRAUV joystick controller ready')

    def apply_deadzone(self, value):
        if abs(value) < self.deadzone:
            return 0.0
        return np.sign(value) * (abs(value) - self.deadzone) / (1.0 - self.deadzone)

    def image_callback(self, msg):
        try:
            self.cv_image = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Error converting image: {e}')

    def joy_callback(self, data: Joy):
        axes, buttons = data.axes, data.buttons

        thrust = self.apply_deadzone(axes[self.axis_thrust])     # up = forward
        yaw = -self.apply_deadzone(axes[self.axis_yaw])          # stick right = +yaw (right)
        pitch = self.apply_deadzone(axes[self.axis_pitch])       # stick up = nose up

        thr = Float64MultiArray()
        thr.data = [float(self.thrust_sign * thrust * self.max_thrust)]
        self.thruster_pub.publish(thr)

        rud = Float64MultiArray()
        rud.data = mix_rudders(yaw, pitch, self.max_rudder, self.yaw_sign, self.pitch_sign)
        self.rudder_pub.publish(rud)

        # Save one image per button press (rising edge)
        pressed = bool(buttons[self.btn_triangle]) if len(buttons) > self.btn_triangle else False
        if pressed and not self.triangle_pressed and self.cv_image is not None:
            os.makedirs(self.img_dir, exist_ok=True)
            cv2.imwrite(os.path.join(self.img_dir, f'camera_{self.img_count}.jpg'), self.cv_image)
            self.img_count += 1
        self.triangle_pressed = pressed

    def stop(self):
        try:
            self.thruster_pub.publish(Float64MultiArray(data=[0.0]))
            self.rudder_pub.publish(Float64MultiArray(data=[0.0] * 4))
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = LrauvJoystickController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()