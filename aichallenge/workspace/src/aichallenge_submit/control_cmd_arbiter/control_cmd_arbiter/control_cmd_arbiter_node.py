#!/usr/bin/env python3

from typing import Optional

import rclpy
from rclpy.node import Node

from autoware_auto_control_msgs.msg import AckermannControlCommand
from std_msgs.msg import Bool


class ControlCmdArbiter(Node):
    def __init__(self):
        super().__init__("control_cmd_arbiter")

        self.declare_parameter("mpc_cmd_topic", "/mpc/control_cmd")
        self.declare_parameter("recovery_cmd_topic", "/recovery/control_cmd")
        self.declare_parameter("active_topic", "/stuck_recovery/active")
        self.declare_parameter("output_cmd_topic", "/control/command/control_cmd")

        mpc_cmd_topic = self.get_parameter("mpc_cmd_topic").value
        recovery_cmd_topic = self.get_parameter("recovery_cmd_topic").value
        active_topic = self.get_parameter("active_topic").value
        output_cmd_topic = self.get_parameter("output_cmd_topic").value

        self._mpc_cmd: Optional[AckermannControlCommand] = None
        self._recovery_cmd: Optional[AckermannControlCommand] = None
        self._recovery_active: bool = False

        self._cmd_pub = self.create_publisher(AckermannControlCommand, output_cmd_topic, 1)

        self._mpc_sub = self.create_subscription(
            AckermannControlCommand, mpc_cmd_topic, self._mpc_cmd_callback, 1)
        self._recovery_sub = self.create_subscription(
            AckermannControlCommand, recovery_cmd_topic, self._recovery_cmd_callback, 1)
        self._active_sub = self.create_subscription(
            Bool, active_topic, self._active_callback, 1)

        self._timer = self.create_timer(0.02, self._publish_cmd)  # 50 Hz

        self.get_logger().info(
            f"ControlCmdArbiter started: mpc={mpc_cmd_topic} "
            f"recovery={recovery_cmd_topic} active={active_topic} output={output_cmd_topic}"
        )

    def _mpc_cmd_callback(self, msg: AckermannControlCommand):
        self._mpc_cmd = msg

    def _recovery_cmd_callback(self, msg: AckermannControlCommand):
        self._recovery_cmd = msg

    def _active_callback(self, msg: Bool):
        self._recovery_active = msg.data

    def _publish_cmd(self):
        if self._recovery_active:
            if self._recovery_cmd is not None:
                self._cmd_pub.publish(self._recovery_cmd)
            else:
                self.get_logger().warn("Recovery active but no recovery command received yet")
        else:
            if self._mpc_cmd is not None:
                self._cmd_pub.publish(self._mpc_cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ControlCmdArbiter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
