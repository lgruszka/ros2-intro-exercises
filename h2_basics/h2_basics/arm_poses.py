#!/usr/bin/env python3
"""arm_poses - W14: przejmij ręce, przejdź przez pozy z biblioteki, oddaj ręce.

    ros2 run h2_basics arm_poses                      # domyślnie tylko głowa
    ros2 run h2_basics arm_poses --ros-args -p poses:="['hands_front', 'right_hand_up', 'rest']" -p hold_s:=2.0

Domyślnie tylko głowa (nod, look_left, look_right, head_center) - lekkie przeguby, bezpieczny pierwszy kontakt
z arm_sdk. Pozy głowy nie ruszają rąk, pozy rąk nie ruszają głowy.
Węzeł NIE pisze do /arm_sdk: wysyła nazwę pozy na /h2/arm/pose, a ruch (limity zakresu i prędkości, CRC,
rampy wagi, przerwania) robi h2_guard. Koniec ruchu poznajemy po /joint_states (uchyb < 0,05 rad).
Ctrl+C w dowolnej chwili: węzeł prosi o oddanie rąk; gdy węzeł padnie, strażnik i tak trzyma bezpieczniki.
"""
import time

import json

from h2_basics import h2_spec as S
from h2_basics.params import declare_float
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool


class ArmPoses(Node):
    def __init__(self):
        super().__init__('arm_poses')
        self.poses = list(self.declare_parameter('poses', ['nod', 'head_center', 'look_left', 'look_right', 'head_center']).value)
        self.hold_s = declare_float(self, 'hold_s', 1.0)
        self.timeout_s = declare_float(self, 'timeout_s', 15.0)
        unknown = [p for p in self.poses if p not in S.POSES]
        if unknown:
            raise SystemExit(f'nieznane pozy {unknown}; znane: {", ".join(S.POSES)}')
        self.enable = self.create_client(SetBool, '/h2/arm/enable')
        self.pose_pub = self.create_publisher(String, '/h2/arm/pose', 10)
        self.q = {}
        self.guard = {}
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.create_subscription(String, '/h2/state', self.on_state, 10)

    def on_state(self, msg):
        self.guard = json.loads(msg.data)

    def on_js(self, msg):
        self.q = dict(zip(msg.name, msg.position))

    def call_enable(self, value):
        fut = self.enable.call_async(SetBool.Request(data=value))
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        res = fut.result()
        if res is None:
            raise RuntimeError('brak odpowiedzi /h2/arm/enable')
        self.get_logger().info(f'/h2/arm/enable {value}: {res.message}')
        return res.success

    def wait(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_released(self, timeout_s=15.0):
        """Czekaj, aż strażnik zgłosi ręce wolne (powrót, rampa wagi, ramki z wagą 0)."""
        end = time.monotonic() + timeout_s
        self.wait(0.5)
        while time.monotonic() < end and self.guard.get('arms') != 'wolne':
            self.wait(0.1)
        self.get_logger().info(f'ręce: {self.guard.get("arms")} (strażnik)')

    def reached(self, pose, tol=0.05):
        return self.q and all(abs(self.q.get(n, 1e9) - v) < tol for n, v in S.POSES[pose].items())

    def run(self):
        if not self.enable.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('brak usługi /h2/arm/enable - czy działa h2_guard?')
        if not self.call_enable(True):
            return 1
        self.wait(0.8)                                   # rampa wagi 0 -> 1 (0,5 s)
        for name in self.poses:
            self.pose_pub.publish(String(data=name))
            self.get_logger().info(f'poza {name}')
            t0 = time.monotonic()
            while not self.reached(name):
                self.wait(0.05)
                if self.aborted():
                    return 1
                if time.monotonic() - t0 > self.timeout_s:
                    self.get_logger().error(f'poza {name} nieosiągnięta w {self.timeout_s} s (zobacz /h2/state)')
                    return 1
            self.wait(self.hold_s)
            if self.aborted():
                return 1
        return 0

    def aborted(self):
        """Strażnik sam oddał ręce (przerwanie: uchyb, pochylenie, temperatura, błąd silnika)? Wtedy koniec sekwencji."""
        arms = self.guard.get('arms')
        if arms in (None, 'trzymane', 'przejmowanie'):
            return False
        self.get_logger().error(f'strażnik przerwał: {self.guard.get("arm_block") or arms} - kończę bez kolejnych póz')
        return True


def main(args=None):
    # Ctrl+C bez zamykania kontekstu ROS: najpierw zatrzymanie / oddanie rąk, potem shutdown
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ArmPoses()
    code = 1
    try:
        code = node.run()
    except KeyboardInterrupt:
        node.get_logger().warning('przerwane - oddaję ręce')
    except RuntimeError as exc:
        node.get_logger().error(str(exc))
    finally:
        try:
            if node.call_enable(False):                  # oddanie: powrót do pozy z przejęcia + rampa wagi
                node.wait_released()
        except Exception as exc:  # noqa: BLE001
            node.get_logger().error(f'oddanie rąk: {exc} - strażnik nadal pilnuje bezpieczników')
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    raise SystemExit(main())
