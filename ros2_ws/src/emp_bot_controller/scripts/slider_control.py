#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


ARM_JOINTS = [
    "joint_1",
    "joint_2",
    "joint_3",
    "joint_4",
    "joint_5",
    "joint_6",
]
GRIPPER_JOINTS = ["joint_7", "joint_8"]


class SliderControl(Node):
    def __init__(self):
        super().__init__("slider_control")

        self.arm_publisher = self.create_publisher(
            Float64MultiArray,
            "/arm_controller/commands",
            10,
        )
        self.gripper_publisher = self.create_publisher(
            Float64MultiArray,
            "/gripper_controller/commands",
            10,
        )
        self.joint_commands_subscription = self.create_subscription(
            JointState,
            "/joint_commands",
            self.joint_commands_callback,
            10,
        )

        self.missing_joint_warning_sent = False

    def joint_commands_callback(self, message: JointState):
        positions = dict(zip(message.name, message.position))
        required_joints = ARM_JOINTS + GRIPPER_JOINTS
        missing_joints = [name for name in required_joints if name not in positions]

        if missing_joints:
            if not self.missing_joint_warning_sent:
                self.get_logger().warning(
                    "Waiting for slider joint positions for: "
                    + ", ".join(missing_joints)
                )
                self.missing_joint_warning_sent = True
            return

        self.missing_joint_warning_sent = False

        self.arm_publisher.publish(
            Float64MultiArray(data=[positions[name] for name in ARM_JOINTS])
        )
        self.gripper_publisher.publish(
            Float64MultiArray(data=[positions[name] for name in GRIPPER_JOINTS])
        )


def main(args=None):
    rclpy.init(args=args)
    node = SliderControl()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
