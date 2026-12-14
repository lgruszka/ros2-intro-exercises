#!/usr/bin/env python3
"""h2_sim - H2 w symulacji MuJoCo z naszą polityką chodu (W15). Tylko symulacja, nigdy na robocie.

Ta sama strona robota co makieta h2_mock (dziedziczy po niej obsługę API: usługa sport 7001/7007/7101/7105/7109,
usługa arm 7106/7107, arm_sdk z wagą w slocie 31 i CRC, pilot, /h2/mock/*), ale ruch liczy fizyka:
  - FSM 601/701/703: polityka chodu z komendą z SetVelocity (przez `duration` s), inaczej komenda zero (stoi);
  - FSM 4 (stanie zablokowane): przeguby trzymane w pozie domyślnej, bez polityki i bez równowagi - jak na robocie.
    Bez liny robot się przewraca (sim_check); ręce z arm_sdk ćwicz z liną: fsm:=4 gantry:=true;
  - ręce z arm_sdk w trybie chodu (701/703) przewracają NASZĄ politykę (nie była tego uczona) - w W15 nie rób tego;
  - FSM 1 / 0: tłumienie / zero momentu - robot upada (reset: /h2/mock/reset);
  - arm_sdk: cele rąk mieszane z celami polityki wagą;
  - gesty Unitree: w symulacji tylko POKAZOWE - widać je w /lowstate (ruch prawej ręki z makiety), ale nie zmieniają
    fizyki. Na robocie gest wykonuje sterownik Unitree, który sam pilnuje równowagi; nasza polityka tego nie umie
    (z gestem jako arm_sdk przewróciła się w scenariuszu S6, 14.12.2026);
  - głowa: w modelu z treningu (unitree_rl_mjlab, Unitree-H2-Flat) przeguby głowy są sztywne, więc h2_sim
    odtwarza głowę kinematycznie, jak makieta (cel z wagą, limit prędkości) - fizyka głowy nie jest symulowana.
/lowstate (31 przegubów, IMU z czujników modelu), /odommodestate (poza miednicy w świecie), /h2/mock/ground_truth.
Opcja gantry:=true: „suwnica” - tułów trzymany sprężyście w miejscu (stojak), do ćwiczeń W14 z rękami w FSM 4.

Uruchomienie: ros2 launch h2_basics sim.launch.py sim_dir:=<katalog z policy.onnx, sim_meta.json, scene/>
"""
import math
import os
import time

from h2_basics import h2_spec as S
from h2_basics.h2_mock import H2Mock
from h2_basics.params import declare_float
from h2_basics.policy_sim import H2PolicySim
from h2_basics.util import wrap_angle, yaw_to_quat
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from unitree_go.msg import SportModeState

MODES = {S.FSM_DAMP: 'damping', S.FSM_ZERO_TORQUE: 'zero_torque', S.FSM_LOCKED_STAND: 'locked'}


class H2Sim(H2Mock):
    def __init__(self):
        super().__init__(node_name='h2_sim')
        sim_dir = os.path.expanduser(str(self.declare_parameter('sim_dir', '').value))
        if not sim_dir or not os.path.isfile(os.path.join(sim_dir, 'policy.onnx')):
            raise SystemExit(f'h2_sim: podaj sim_dir z policy.onnx, sim_meta.json i scene/ (jest: {sim_dir!r})')
        self.sim = H2PolicySim(os.path.join(sim_dir, 'scene', 'scene.xml'), os.path.join(sim_dir, 'policy.onnx'),
                               os.path.join(sim_dir, 'sim_meta.json'))
        self.gantry = bool(self.declare_parameter('gantry', False).value)
        self.realtime = declare_float(self, 'realtime', 1.0)
        self.sim.set_mode(MODES.get(self.fsm, 'policy'))
        if self.gantry:
            self.settle_on_gantry()
        self.sim_time = 0.0
        self.warned_arms_walking = False
        self.wall0 = None
        self.was_fallen = False
        self.get_logger().info(
            f'h2_sim: {sim_dir}, polityka {len(self.sim.joint_names)} przegubów, krok {self.sim.step_dt * 1000:.0f} ms'
            + (', STOJAK (miednica trzymana w miejscu)' if self.gantry else '') + '. Tylko symulacja!')

    def settle_on_gantry(self, seconds=2.0):
        """Stojak trzyma tułów w pozie startowej; 2 s fizyki przed startem zegara, żeby ręce zwisły swobodnie.
        Jedna lina (jak w W12 R1) pozwalała tułowiowi przechylać się o ponad 5° nawet bez ruchu rąk, a strażnik
        słusznie przerywał - prawdziwa suwnica H2 trzyma robota za oba barki."""
        self.sim.set_fixture(True)
        for _ in range(int(seconds / self.sim.step_dt)):
            self.sim.step((0.0, 0.0, 0.0))

    # ---- tryby ------------------------------------------------------------------------------------
    def set_fsm_internal(self, fsm, why):
        super().set_fsm_internal(fsm, why)
        mode = MODES.get(self.fsm, 'policy')
        if hasattr(self, 'sim') and self.sim.mode != mode and not (mode == 'policy' and self.sim.fallen()):
            self.sim.set_mode(mode)

    def srv_reset(self, request, response):
        self.sim.reset()
        self.sim.set_mode(MODES.get(self.fsm0, 'policy'))
        if self.gantry:
            self.settle_on_gantry()
        self.was_fallen = False
        return super().srv_reset(request, response)

    # ---- fizyka (wołane z timera makiety, rate_hz) -------------------------------------------------
    def step(self):
        now = time.monotonic()
        if self.wall0 is None:
            self.wall0 = now
        target_time = (now - self.wall0) * self.realtime
        steps = 0
        while self.sim_time + self.sim.step_dt <= target_time and steps < 5:
            self.policy_step(time.monotonic())
            self.sim_time += self.sim.step_dt
            steps += 1
        if steps == 5:                                     # nie nadążamy - nie goń w nieskończoność
            self.sim_time = target_time
        dt = min(now - self.last, 0.1)
        self.last = now
        self.step_arms(now, dt)                            # kinematyka przegubów, których nie ma w modelu (głowa)
        self.tick += 1
        if not self.get_parameter('pause_lowstate').value:
            self.publish_lowstate(now)
        if self.tick % 10 == 0:
            self.publish_gt()

    def policy_step(self, now):
        walking = self.fsm in S.WALK_FSMS and now < self.v_until
        cmd = self.v_cmd if walking else (0.0, 0.0, 0.0)
        self.sim.arm_targets = {S.JOINT_BY_SLOT[s].name: self.q_cmd[s] for s in S.UPPER_SLOTS}
        self.sim.arm_weight = self.weight
        if self.weight > 0.0 and self.sim.mode == 'policy' and not self.warned_arms_walking:
            self.warned_arms_walking = True
            self.get_logger().warning(
                'arm_sdk w trybie chodu: NASZA polityka nie była uczona z rękami sterowanymi z zewnątrz i może upaść '
                '(sim_check: 2 z 4 póz). Ręce w W15 ćwicz w fsm:=4 gantry:=true. Na robocie decyduje sterownik Unitree.')
        if self.weight == 0.0:
            self.warned_arms_walking = False
        self.sim.step(cmd)
        if self.sim.fallen() and not self.was_fallen:
            self.was_fallen = True
            self.get_logger().error('H2 upadł w symulacji (/h2/mock/reset stawia go z powrotem)')

    # ---- wyjścia ----------------------------------------------------------------------------------
    def publish_lowstate(self, now):
        st = self.state
        quat, rpy, gyro, acc = self.sim.imu()
        st.mode_machine = 1
        st.tick = int(self.sim_time * 1000) & 0xFFFFFFFF
        st.imu_state.quaternion = list(quat)
        st.imu_state.rpy = [float(rpy[0]), float(rpy[1]), float(wrap_angle(rpy[2] + self.imu_yaw0))]
        st.imu_state.gyroscope = gyro
        st.imu_state.accelerometer = acc
        fault = self.inject_fault_s > 0 and self.arm_since is not None and now - self.arm_since > self.inject_fault_s
        for j in S.JOINTS:
            m = st.motor_state[j.slot]
            qd = self.sim.joint(j.name)
            if qd is None or (self.gesture and j.slot in S.ARM_SLOTS):
                # brak w modelu (głowa) albo gest pokazowy: stan kinematyczny jak w makiecie
                qd = (float(self.q[j.slot]), float(self.dq[j.slot]))
            m.q, m.dq = qd
            m.temperature = [40 + (int(self.inject_temp_c) if j.slot == 16 else 0)] * 2
            m.motorstate = 1 if (fault and j.slot == 25) else 0
        st.wireless_remote = S.remote_with_buttons(self.buttons)
        self.low_pub.publish(st)

    def publish_odom(self):
        if not self.get_parameter('odom_enabled').value or not hasattr(self, 'sim'):
            return
        x, y, z, quat = self.sim.base_pose()
        _, rpy, _, _ = self.sim.imu()
        vx, vy, wz = self.sim.world_velocity()
        o = SportModeState()
        o.position = [x, y, z]
        o.velocity = [vx, vy, 0.0]
        o.yaw_speed = wz
        o.imu_state.rpy = [float(v) for v in rpy]
        o.imu_state.quaternion = list(quat)
        self.odom_pub.publish(o)

    def publish_gt(self):
        x, y, z, (w, qx, qy, qz) = self.sim.base_pose()
        yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        od = Odometry()
        od.header.stamp = self.get_clock().now().to_msg()
        od.header.frame_id, od.child_frame_id = 'odom', 'pelvis'
        od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = x, y, z
        _, _, sz, cw = yaw_to_quat(yaw)
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = sz, cw
        self.gt_pub.publish(od)


def main(args=None):
    rclpy.init(args=args)
    node = H2Sim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
