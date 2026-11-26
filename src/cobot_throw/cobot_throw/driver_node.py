"""ROS 2 driver for the myCobot 280 over a serial port (USB or Bluetooth rfcomm).

Topics
  publishes   joint_states   sensor_msgs/JointState        (rad, 10 Hz default)
  subscribes  joint_cmd       sensor_msgs/JointState        (rad)  -> send_angles
              gripper_cmd     std_msgs/Float32              0 = open, 1 = close
              throw_macro     std_msgs/Float32MultiArray    [q1..q6 (deg), speed %, release_delay_s]

`dry_run:=true` runs without hardware (publishes the last commanded pose) so
you can test the whole ROS graph on a laptop.
"""
import math
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, Float32MultiArray


class CobotDriver(Node):
    def __init__(self):
        super().__init__("cobot_driver")
        self.declare_parameter("port", "/dev/rfcomm0")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("dry_run", False)
        self.declare_parameter("publish_hz", 10.0)
        self.declare_parameter("default_speed", 30)       # 1..100 (% of max)
        self.declare_parameter("max_speed", 60)           # safety clamp, raise slowly
        self.declare_parameter("gripper_speed", 70)
        self.declare_parameter("joint_names", [f"joint{i}" for i in range(1, 7)])

        self.dry = bool(self.get_parameter("dry_run").value)
        self.lock = threading.Lock()
        self.fake_q = [0.0] * 6
        self.arm = None
        if not self.dry:
            from pymycobot import MyCobot280  # imported late so dry_run works without it

            port = self.get_parameter("port").value
            baud = int(self.get_parameter("baud").value)
            self.get_logger().info(f"Opening {port} @ {baud}")
            self.arm = MyCobot280(port, baud)
            time.sleep(0.5)

        self.names = list(self.get_parameter("joint_names").value)
        self.pub = self.create_publisher(JointState, "joint_states", 10)
        self.create_subscription(JointState, "joint_cmd", self.on_joint_cmd, 10)
        self.create_subscription(Float32, "gripper_cmd", self.on_gripper, 10)
        self.create_subscription(Float32MultiArray, "throw_macro", self.on_throw, 10)
        self.create_timer(1.0 / float(self.get_parameter("publish_hz").value), self.tick)

    # -- helpers -----------------------------------------------------------
    def _speed(self, s):
        return int(max(1, min(int(self.get_parameter("max_speed").value), int(s))))

    def _send_angles(self, deg, speed):
        if self.dry:
            self.fake_q = [math.radians(x) for x in deg]
            return
        with self.lock:
            self.arm.send_angles(list(deg), self._speed(speed))

    def _gripper(self, flag):
        if self.dry:
            self.get_logger().info(f"[dry] gripper {'close' if flag else 'open'}")
            return
        with self.lock:
            self.arm.set_gripper_state(int(flag), int(self.get_parameter("gripper_speed").value))

    # -- callbacks ---------------------------------------------------------
    def tick(self):
        if self.dry:
            q = self.fake_q
        else:
            with self.lock:
                a = self.arm.get_angles()
            if not a or len(a) != 6:
                return  # controller did not answer this cycle
            q = [math.radians(x) for x in a]
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.names
        msg.position = q
        self.pub.publish(msg)

    def on_joint_cmd(self, msg: JointState):
        if len(msg.position) != 6:
            self.get_logger().warn("joint_cmd needs 6 positions")
            return
        self._send_angles([math.degrees(p) for p in msg.position], self.get_parameter("default_speed").value)

    def on_gripper(self, msg: Float32):
        self._gripper(1 if msg.data >= 0.5 else 0)

    def on_throw(self, msg: Float32MultiArray):
        d = list(msg.data)
        if len(d) != 8:
            self.get_logger().warn("throw_macro needs [q1..q6 deg, speed %, delay s]")
            return
        angles, speed, delay = d[:6], d[6], d[7]
        self.get_logger().info(f"THROW: speed {speed:.0f}% release after {delay:.3f}s -> {angles}")
        self._send_angles(angles, speed)
        threading.Timer(max(0.0, delay), self._gripper, args=(0,)).start()  # 0 = open


def main():
    rclpy.init()
    node = CobotDriver()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
