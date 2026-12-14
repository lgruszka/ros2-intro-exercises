#!/usr/bin/env python3
"""walk_demo - W13, krok 2: stała prędkość przez `seconds` s, potem zero (Twist na /cmd_vel).

    ros2 run h2_basics walk_demo --ros-args -p vx:=0.2 -p wz:=0.0 -p seconds:=2.0

Węzeł publikuje 10 Hz. Strażnik przytnie prędkość do limitów i przepuści ją tylko przy trzymanym
czuwaku (R1 na pilocie; w makiecie: ros2 service call /h2/mock/deadman std_srvs/srv/SetBool "{data: true}").
"""
import time

from geometry_msgs.msg import Twist
from h2_basics.params import declare_float
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node


def main(args=None):
    # Ctrl+C bez zamykania kontekstu ROS: najpierw zatrzymanie / oddanie rąk, potem shutdown
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Node('walk_demo')
    vx, vy, wz = (declare_float(node, n, d) for n, d in (('vx', 0.2), ('vy', 0.0), ('wz', 0.0)))
    seconds = declare_float(node, 'seconds', 2.0)
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    cmd = Twist()
    cmd.linear.x, cmd.linear.y, cmd.angular.z = vx, vy, wz
    node.get_logger().info(f'/cmd_vel vx={vx} vy={vy} wz={wz} przez {seconds} s')
    end = time.monotonic() + seconds
    try:
        while time.monotonic() < end and rclpy.ok():
            pub.publish(cmd)
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    pub.publish(Twist())                 # zero na koniec (strażnik i tak zatrzyma po 0,5 s ciszy)
    node.get_logger().info('stop')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
