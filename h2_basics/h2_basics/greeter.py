#!/usr/bin/env python3
"""greeter - W13, scenariusz powitania jako maszyna stanów: podejdź -> stań -> pomachaj -> wróć.

    ros2 run h2_basics greeter --ros-args -p goal_x:=1.0 -p goal_y:=0.0 -p gesture:=wave

Stany: IDZIE_DO_GOSCIA -> STOI -> GEST -> CZEKA_NA_KONIEC_GESTU -> WRACA -> KONIEC.
Każdy krok kończy się warunkiem z czujników (odometria, /h2/state), nie upływem czasu.
Ruch i gest i tak przechodzą przez strażnika: on nie pozwoli machać w marszu ani iść w trakcie gestu.
"""
import json
import math

from geometry_msgs.msg import Twist
from h2_basics.params import declare_float
from h2_basics.util import holonomic_p_control, quat_to_yaw
from nav_msgs.msg import Odometry
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


class Greeter(Node):
    def __init__(self):
        super().__init__('greeter')
        self.guest = (declare_float(self, 'goal_x', 1.0), declare_float(self, 'goal_y', 0.0))
        self.gesture = self.declare_parameter('gesture', 'wave').value
        self.tol = declare_float(self, 'tol', 0.15)
        self.max_v = declare_float(self, 'max_v', 0.25)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(String, '/h2/state', self.on_state, 10)
        self.client = self.create_client(Trigger, f'/h2/gesture/{self.gesture}')
        self.pose = None
        self.start = None
        self.h2 = {}
        self.state = 'IDZIE_DO_GOSCIA'
        self.t_state = self.now()
        self.future = None
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f'greeter: gość w {self.guest}, gest {self.gesture}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, quat_to_yaw(q.x, q.y, q.z, q.w))
        if self.start is None:
            self.start = self.pose[:2]

    def on_state(self, msg):
        self.h2 = json.loads(msg.data)

    def go(self, new):
        self.get_logger().info(f'{self.state} -> {new}')
        self.state, self.t_state = new, self.now()

    def drive_to(self, goal):
        """Jeden krok regulatora P; True = na miejscu (wysłane zero)."""
        x, y, yaw = self.pose
        dx, dy = goal[0] - x, goal[1] - y
        if math.hypot(dx, dy) < self.tol:
            self.cmd_pub.publish(Twist())
            return True
        vx, vy, wz = holonomic_p_control(dx, dy, yaw, 0.8, 1.5, self.max_v, 0.4)
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.angular.z = vx, vy, wz
        self.cmd_pub.publish(cmd)
        if self.h2.get('velocity_block'):
            self.get_logger().warning(f'strażnik: {self.h2["velocity_block"]}', throttle_duration_sec=2.0)
        return False

    def tick(self):
        if self.pose is None:
            return
        t = self.now() - self.t_state
        if self.state == 'IDZIE_DO_GOSCIA':
            if self.drive_to(self.guest):
                self.go('STOI')
        elif self.state == 'STOI':
            self.cmd_pub.publish(Twist())
            if t > 1.5 and not self.h2.get('walking', True):     # strażnik: robot przestał iść
                self.go('GEST')
        elif self.state == 'GEST':
            if self.future is None:
                if not self.client.service_is_ready():
                    self.get_logger().warning('czekam na usługę gestu (h2_guard)', throttle_duration_sec=2.0)
                    return
                self.future = self.client.call_async(Trigger.Request())
            elif self.future.done():
                res = self.future.result()
                self.future = None
                if res and res.success:
                    self.get_logger().info(res.message)
                    self.go('CZEKA_NA_KONIEC_GESTU')
                else:
                    self.get_logger().warning(f'gest odrzucony: {res.message if res else "brak odpowiedzi"}; '
                                              'wracam bez gestu')
                    self.go('WRACA')
        elif self.state == 'CZEKA_NA_KONIEC_GESTU':
            if t > 0.5 and not self.h2.get('gesture'):
                self.go('WRACA')
        elif self.state == 'WRACA':
            if self.drive_to(self.start):
                self.go('KONIEC')
                self.get_logger().info('powitanie zakończone')
                raise SystemExit(0)


def main(args=None):
    # Ctrl+C bez zamykania kontekstu ROS: najpierw zatrzymanie / oddanie rąk, potem shutdown
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Greeter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
