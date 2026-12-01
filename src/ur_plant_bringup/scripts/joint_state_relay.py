#!/usr/bin/env python3
# Joint-state relay for the open-loop observation mode (start_servo:=false):
# republishes /joint_states from the actuator plugin's bridged position and
# velocity topics so robot_state_publisher's TF animates in RViz. Pure
# passthrough — no control logic (the plant_servo owns /joint_states in
# normal mode).
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

JOINTS = [
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
]


class JointStateRelay(Node):
    def __init__(self):
        super().__init__("joint_state_relay")
        self.pos = {j: 0.0 for j in JOINTS}
        self.vel = {j: 0.0 for j in JOINTS}
        for j in JOINTS:
            self.create_subscription(
                Float64, f"/plant/actuator/{j}/joint_position",
                lambda msg, j=j: self.pos.__setitem__(j, msg.data), 10)
            self.create_subscription(
                Float64, f"/plant/actuator/{j}/joint_velocity",
                lambda msg, j=j: self.vel.__setitem__(j, msg.data), 10)
        self.pub = self.create_publisher(JointState, "/joint_states", 10)
        # 500 Hz, the real UR driver rate (sim-clock paced via use_sim_time).
        self.create_timer(0.002, self.publish)

    def publish(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINTS
        msg.position = [self.pos[j] for j in JOINTS]
        msg.velocity = [self.vel[j] for j in JOINTS]
        self.pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(JointStateRelay())
    rclpy.shutdown()


if __name__ == "__main__":
    main()
