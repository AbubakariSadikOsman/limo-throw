"""Throw planner node: target (x, y) -> plan -> throw_macro for the driver.

subscribes  throw_target   std_msgs/Float32MultiArray   [x, y] box centre, base frame, metres
            joint_states   sensor_msgs/JointState
publishes   throw_macro    std_msgs/Float32MultiArray   [q1..q6 deg, speed %, release_delay_s]

The pymycobot controller executes its OWN speed profile when it receives
send_angles(angles, speed). The quintic trajectory computed here is therefore
a *model* used to choose the release pose, release speed and timing; the two
calibration parameters (deg_s_at_100pct, release_latency_s) tie the model to
the real servos. Measure them (docs/11_experiments_and_evaluation.md).
"""
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray

from . import throw_planner


class ThrowNode(Node):
    def __init__(self):
        super().__init__("throw_node")
        self.declare_parameter("release_xyz", [0.12, 0.0, 0.20])
        self.declare_parameter("box_top_z", 0.0)
        self.declare_parameter("qd_max_deg_s", 150.0)          # MEASURE on the real arm
        self.declare_parameter("deg_s_at_100pct", 150.0)       # MEASURE: peak deg/s at speed=100
        self.declare_parameter("release_latency_s", 0.0)       # CALIBRATE: command->gripper opens
        self.declare_parameter("payload_kg", 0.05)
        self.declare_parameter("fixed_theta_deg", -1.0)        # <0: choose min-speed angle
        self.q = np.zeros(6)
        self.create_subscription(JointState, "joint_states", self.on_state, 10)
        self.create_subscription(Float32MultiArray, "throw_target", self.on_target, 10)
        self.pub = self.create_publisher(Float32MultiArray, "throw_macro", 10)

    def on_state(self, msg):
        if len(msg.position) == 6:
            self.q = np.array(msg.position)

    def on_target(self, msg):
        p = self.get_parameter
        theta = float(p("fixed_theta_deg").value)
        plan = throw_planner.plan_throw(
            target_xy=list(msg.data[:2]),
            release_xyz=list(p("release_xyz").value),
            box_top_z=float(p("box_top_z").value),
            q_start=self.q,
            qd_max_rad_s=np.deg2rad(float(p("qd_max_deg_s").value)),
            payload=float(p("payload_kg").value),
            fixed_theta_deg=None if theta < 0 else theta,
        )
        if not plan.feasible:
            self.get_logger().error(f"Throw not feasible: {plan.reason}")
            return
        peak_deg_s = float(np.rad2deg(np.max(np.abs(plan.qd))))
        speed_pct = float(np.clip(100.0 * peak_deg_s / float(p("deg_s_at_100pct").value), 1, 100))
        delay = max(0.0, plan.duration - float(p("release_latency_s").value))
        out = Float32MultiArray()
        out.data = [float(x) for x in np.rad2deg(plan.q_release)] + [speed_pct, delay]
        self.get_logger().info(
            f"v={plan.speed:.2f} m/s theta={np.rad2deg(plan.theta):.0f} deg "
            f"flight={plan.flight_time * 1000:.0f} ms duration={plan.duration:.2f}s speed={speed_pct:.0f}%"
        )
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ThrowNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
