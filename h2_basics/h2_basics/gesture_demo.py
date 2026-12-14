#!/usr/bin/env python3
"""gesture_demo - W13, krok 1: gest H2 jednym wywołaniem usługi (klient std_srvs/Trigger).

    ros2 run h2_basics gesture_demo --ros-args -p gesture:=wave

To samo z terminala: ros2 service call /h2/gesture/wave std_srvs/srv/Trigger
Strażnik (h2_guard) odmówi, gdy robot idzie albo ręce trzyma arm_sdk; robot - gdy tryb nie obsługuje gestów (7404).
"""
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


def main(args=None):
    rclpy.init(args=args)
    node = Node('gesture_demo')
    name = node.declare_parameter('gesture', 'wave').value
    client = node.create_client(Trigger, f'/h2/gesture/{name}')
    code = 1
    if not client.wait_for_service(timeout_sec=5.0):
        node.get_logger().error(f'brak usługi /h2/gesture/{name} - czy działa h2_guard?')
    else:
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        res = future.result()
        if res is None:
            node.get_logger().error('brak odpowiedzi w 10 s')
        else:
            if res.success:
                node.get_logger().info(res.message)
            else:
                node.get_logger().warning(res.message)
            code = 0 if res.success else 1
    node.destroy_node()
    rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    raise SystemExit(main())
