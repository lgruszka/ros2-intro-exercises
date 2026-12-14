#!/usr/bin/env python3
"""h2_mock - makieta Unitree H2 EDU do ćwiczeń bez robota: odtwarza zachowanie API, nie fizykę.

Strona robota (te same tematy co prawdziwy H2 w ROS 2, więc h2_guard działa bez zmian):
  /api/sport/request -> /api/sport/response: 7001 GetFsmId, 7002 GetFsmMode, 7007/7109 zgoda arm_sdk,
    7008 lista FSM, 7101 SetFsmId, 7105 SetVelocity (tylko w 601/701/703, przez `duration` s, potem stop).
  /api/arm/request -> /api/arm/response: 7106 gest {"action_id": n} (kody 7400/7401/7402/7404 jak w SDK),
    7107 lista gestów; w trakcie gestu /arm/action/state (JSON id, name, holding) i ruch prawej ręki.
  /arm_sdk (unitree_hg/LowCmd): waga = motor_cmd[31].q; działa tylko w FSM 4/701/703 przy zgodzie arm_sdk;
    ramki z błędnym CRC odrzucone (jak robot: bez komunikatu); po ciszy waga ZOSTAJE (jak G1 [POM]).
  /lowstate (unitree_hg/LowState, rate_hz): IMU, 31 przegubów, temperatury, wireless_remote z przyciskami.
  /odommodestate (unitree_go/SportModeState, 50 Hz): pozycja i prędkość w układzie świata, kurs.
Sterowanie makietą (zamiast fizycznego pilota):
  /h2/mock/deadman (SetBool)        - trzymaj / puść przycisk czuwaka (parametr deadman_button, domyślnie R1)
  /h2/mock/remote (String)          - wciśnięte przyciski, np. "R1", "L2+B" (tłumienie), "" (nic)
  /h2/mock/reset (Trigger)          - robot z powrotem w (0, 0), FSM startowy
  /h2/mock/ground_truth (Odometry)  - prawdziwa poza makiety
Wady na zamówienie (parametry): inject_temp_c, inject_fault_s, odom_enabled, pause_lowstate, gesture_code.
"""
import json
import math
import time

from h2_basics import h2_spec as S
from h2_basics.crc import hg_lowcmd_crc
from h2_basics.params import declare_float
from h2_basics.util import clamp, wrap_angle, yaw_to_quat
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from unitree_api.msg import Request, Response
from unitree_go.msg import SportModeState
from unitree_hg.msg import LowCmd, LowState

CODE_BAD_PARAMETER = 3204
CODE_NOT_IMPLEMENTED = 3203
CODE_INVALID_FSM = 7302
GESTURE_FSMS = frozenset({S.FSM_WALK_RUN, S.FSM_STD_LOCO, S.FSM_STD_LOCO_OLD})   # ❓ na robocie: 7404 w innych
# Poza rąk, którą trzyma sterownik robota (waga 0): ręce wzdłuż ciała, łokcie zgięte (pomiar na H2: ok. 1,1-1,2).
DEFAULT_UPPER = {S.JOINT_BY_NAME[n].slot: q for n, q in {**S.POSES['rest'], **S.POSES['head_center']}.items()}
DEFAULT_LEGS = {0: -0.2, 3: 0.4, 4: -0.2, 6: -0.2, 9: 0.4, 10: -0.2}
ALL_FSMS = sorted(S.FSM_NAMES)


class H2Mock(Node):
    def __init__(self, node_name='h2_mock'):
        super().__init__(node_name)
        self.fsm0 = int(self.declare_parameter('fsm', S.FSM_STD_LOCO).value)
        self.fsm = self.fsm0
        self.arm_sdk_status = bool(self.declare_parameter('arm_sdk_status', True).value)
        self.deadman_button = str(self.declare_parameter('deadman_button', 'R1').value)
        self.declare_parameter('gesture_code', 0)            # wymuś kod odpowiedzi gestu (0 = normalnie)
        self.declare_parameter('odom_enabled', True)
        self.declare_parameter('pause_lowstate', False)
        rate_hz = declare_float(self, 'rate_hz', 200.0)       # prawdziwy H2: ok. 1038 Hz [POM]
        self.vel_tau = max(declare_float(self, 'vel_tau', 0.3), 1e-3)
        self.arm_max_speed = declare_float(self, 'arm_max_speed', 3.0)
        self.inject_temp_c = declare_float(self, 'inject_temp_c', 0.0)
        self.inject_fault_s = declare_float(self, 'inject_fault_s', 0.0)
        self.imu_yaw0 = declare_float(self, 'imu_yaw0', 0.4)

        sensor = qos_profile_sensor_data
        self.create_subscription(Request, S.SPORT_REQUEST, self.on_sport, 10)
        self.create_subscription(Request, S.ARM_REQUEST, self.on_arm_request, 10)
        self.create_subscription(LowCmd, '/arm_sdk', self.on_arm_sdk, sensor)
        self.create_subscription(String, '/h2/mock/remote', self.on_remote, 10)
        self.sport_resp = self.create_publisher(Response, S.SPORT_RESPONSE, 10)
        self.arm_resp = self.create_publisher(Response, S.ARM_RESPONSE, 10)
        self.arm_state_pub = self.create_publisher(String, S.ARM_ACTION_STATE, 10)
        self.low_pub = self.create_publisher(LowState, '/lowstate', sensor)
        self.odom_pub = self.create_publisher(SportModeState, '/odommodestate', sensor)
        self.gt_pub = self.create_publisher(Odometry, '/h2/mock/ground_truth', 10)
        self.create_service(SetBool, '/h2/mock/deadman', self.srv_deadman)
        self.create_service(Trigger, '/h2/mock/reset', self.srv_reset)

        self.buttons = set()
        self.reset_pose()
        self.q = {j.slot: DEFAULT_UPPER.get(j.slot, DEFAULT_LEGS.get(j.slot, 0.0)) for j in S.JOINTS}
        self.dq = {s: 0.0 for s in self.q}
        self.q_cmd = dict(self.q)
        self.weight = 0.0
        self.arm_time = None
        self.arm_since = None
        self.stale_warned = False
        self.crc_bad = 0
        self.gesture = None                   # (nazwa_robota, id, t0, czas)
        self.holding = False
        self.state = LowState()
        self.tick = 0
        self.last = time.monotonic()
        self.create_timer(1.0 / max(rate_hz, 1.0), self.step)
        self.create_timer(0.02, self.publish_odom)
        self.create_timer(0.2, self.publish_arm_state)
        self.get_logger().info(
            f'{node_name}: FSM {self.fsm} ({S.fsm_name(self.fsm)}), lowstate {rate_hz:.0f} Hz, zgoda arm_sdk '
            f'{self.arm_sdk_status}, czuwak = {self.deadman_button} (/h2/mock/deadman)')

    def reset_pose(self):
        self.x = self.y = 0.0
        self.yaw = 0.0
        self.v_cmd = (0.0, 0.0, 0.0)
        self.v_act = [0.0, 0.0, 0.0]
        self.v_until = 0.0
        self.fallen = False

    # ---- sterowanie makietą --------------------------------------------------------------------
    def srv_deadman(self, request, response):
        if request.data:
            self.buttons.add(self.deadman_button)
        else:
            self.buttons.discard(self.deadman_button)
        response.success, response.message = True, f'{self.deadman_button} ' + ('trzymany' if request.data else 'puszczony')
        self.get_logger().info(f'pilot: {response.message}')
        return response

    def on_remote(self, msg):
        names = {n.strip().upper() for n in msg.data.replace(',', '+').split('+') if n.strip()}
        unknown = names - set(S.BUTTON_BITS)
        if unknown:
            self.get_logger().warning(f'pilot: nieznane przyciski {sorted(unknown)}')
        self.buttons = names & set(S.BUTTON_BITS)
        if {'L2', 'B'} <= self.buttons:
            self.set_fsm_internal(S.FSM_DAMP, 'pilot L2+B')
        elif {'L2', 'UP'} <= self.buttons:
            self.set_fsm_internal(S.FSM_LOCKED_STAND, 'pilot L2+↑')
        elif {'R1', 'Y'} <= self.buttons:
            self.set_fsm_internal(self.fsm0 if self.fsm0 in S.WALK_FSMS else S.FSM_STD_LOCO, 'pilot R1+Y')
        self.get_logger().info(f'pilot: wciśnięte {sorted(self.buttons) or "nic"}')

    def srv_reset(self, request, response):
        self.reset_pose()
        self.fsm = self.fsm0
        response.success, response.message = True, f'makieta w (0, 0), FSM {self.fsm}'
        return response

    # ---- usługa sport ---------------------------------------------------------------------------
    def reply(self, pub, req, code, data=''):
        resp = Response()
        resp.header.identity.id = req.header.identity.id
        resp.header.identity.api_id = req.header.identity.api_id
        resp.header.status.code = int(code)
        resp.data = data
        pub.publish(resp)

    def on_sport(self, req):
        api = req.header.identity.api_id
        code, data = 0, ''
        try:
            p = json.loads(req.parameter) if req.parameter.strip() else {}
        except ValueError:
            p = None
        if api == S.API_GET_FSM_ID:
            data = json.dumps({'data': self.fsm})
        elif api == S.API_GET_FSM_MODE:
            data = json.dumps({'data': 1 if any(abs(v) > 0.02 for v in self.v_act) else 0})
        elif api == S.API_GET_ARM_SDK_STATUS:
            data = json.dumps({'data': self.arm_sdk_status})
        elif api == S.API_GET_AVAILABLE_FSM_IDS:
            data = json.dumps({'data': [{'id': f, 'name': S.fsm_name(f)} for f in ALL_FSMS]})
        elif p is None:
            code = CODE_BAD_PARAMETER
        elif api == S.API_SET_FSM_ID:
            code = self.set_fsm(p)
        elif api == S.API_SET_VELOCITY:
            code = self.set_velocity(p)
        elif api == S.API_SET_ARM_SDK_STATUS:
            if not isinstance(p.get('data'), bool):
                code = CODE_BAD_PARAMETER
            else:
                self.arm_sdk_status = p['data']
                self.get_logger().info(f'zgoda arm_sdk = {self.arm_sdk_status} (7109)')
        else:
            code = CODE_NOT_IMPLEMENTED
        self.reply(self.sport_resp, req, code, data)

    def set_fsm_internal(self, fsm, why):
        if fsm == self.fsm:
            return
        if fsm in (S.FSM_ZERO_TORQUE, S.FSM_DAMP):
            self.get_logger().warning(f'FSM {fsm} ({S.fsm_name(fsm)}) przez {why}: prawdziwy H2 bez suwnicy upadłby!')
            self.v_until = 0.0
        self.get_logger().info(f'FSM {self.fsm} -> {fsm} ({S.fsm_name(fsm)}) [{why}]')
        self.fsm = fsm

    def set_fsm(self, p):
        try:
            fsm = int(p['data'])
        except (KeyError, TypeError, ValueError):
            return CODE_BAD_PARAMETER
        if fsm not in S.FSM_NAMES:
            return CODE_INVALID_FSM
        self.set_fsm_internal(fsm, 'SetFsmId 7101')
        return 0

    def set_velocity(self, p):
        try:
            vx, vy, wz = (float(v) for v in p['velocity'])
            duration = float(p.get('duration', 1.0))
        except (KeyError, TypeError, ValueError):
            return CODE_BAD_PARAMETER
        moving = abs(vx) > 1e-6 or abs(vy) > 1e-6 or abs(wz) > 1e-6
        if self.fsm not in S.WALK_FSMS:
            if moving:
                self.get_logger().warning(f'SetVelocity zignorowane: FSM {self.fsm} ({S.fsm_name(self.fsm)})',
                                          throttle_duration_sec=2.0)
            return 0
        if moving and self.weight > 0.0:
            self.get_logger().warning(
                f'SetVelocity zignorowane: arm_sdk trzyma ręce z wagą {self.weight:.2f} (na G1 każda waga > 0 '
                'blokuje chód [POM]; na H2 do sprawdzenia)', throttle_duration_sec=2.0)
            return 0
        self.v_cmd = (vx, vy, wz)
        self.v_until = time.monotonic() + max(min(duration, 5.0), 0.0)
        return 0

    # ---- usługa arm (gesty) ---------------------------------------------------------------------
    def on_arm_request(self, req):
        api = req.header.identity.api_id
        code, data = 0, ''
        if api == S.API_ARM_LIST:
            data = json.dumps({'data': [{'id': g.action_id, 'name': g.robot_name} for g in S.GESTURES.values()]})
        elif api == S.API_ARM_EXECUTE:
            code = self.start_gesture(req.parameter)
        else:
            code = CODE_NOT_IMPLEMENTED
        self.reply(self.arm_resp, req, code, data)

    def start_gesture(self, parameter):
        forced = int(self.get_parameter('gesture_code').value)
        if forced:
            return forced
        try:
            action_id = int(json.loads(parameter)['action_id'])
        except (ValueError, KeyError, TypeError):
            self.get_logger().warning(f'gest: zły parametr {parameter!r} (H2 oczekuje {{"action_id": n}})')
            return CODE_BAD_PARAMETER
        name = S.GESTURE_BY_ID.get(action_id)
        if name is None:
            return 7402
        if self.weight > 0.0 and self.gesture is None:
            return 7400                                       # rt/arm_sdk zajęty przez program
        if self.fsm not in GESTURE_FSMS:
            return 7404
        g = S.GESTURES[name]
        if action_id == 99:
            self.gesture = ('release_arm', 99, time.monotonic(), g.seconds)
            return 0
        if self.holding and self.gesture is None:
            return 7401
        self.gesture = (g.robot_name, action_id, time.monotonic(), g.seconds)
        self.holding = True
        self.get_logger().info(f'gest {action_id} {g.robot_name} ({g.seconds:.0f} s)')
        return 0

    def gesture_targets(self, now):
        """Prosty ruch prawej ręki w trakcie gestu (tylko do podglądu w Foxglove)."""
        name, action_id, t0, dur = self.gesture
        s = (now - t0) / dur
        if s >= 1.0:
            self.gesture = None
            self.holding = False                              # robot sam wysyła 99 i zdejmuje wagę [POM]
            return None
        lift = math.sin(math.pi * s)
        tgt = dict(DEFAULT_UPPER)
        if action_id != 99:
            tgt[22] = -1.2 * lift                             # prawy bark do przodu i w górę
            tgt[23] = -0.6 * lift
            tgt[25] = DEFAULT_UPPER[25] * (1 - lift) - 0.3 * lift
            if action_id in (25, 26):
                tgt[26] = 0.5 * math.sin(2 * math.pi * 3 * s) * lift
        return tgt

    def publish_arm_state(self):
        if self.gesture:
            st = {'id': self.gesture[1], 'name': self.gesture[0], 'holding': True}
        else:
            st = {'id': 0, 'name': '', 'holding': False}
        self.arm_state_pub.publish(String(data=json.dumps(st)))

    # ---- arm_sdk -----------------------------------------------------------------------------
    def on_arm_sdk(self, msg):
        if hg_lowcmd_crc(msg) != msg.crc:
            self.crc_bad += 1
            if self.crc_bad in (1, 50, 500):
                self.get_logger().warning(f'arm_sdk: ramka z błędnym CRC odrzucona ({self.crc_bad}); '
                                          'prawdziwy robot też nic nie powie - po prostu stoi')
            return
        w = clamp(float(msg.motor_cmd[S.WEIGHT_SLOT].q), 0.0, 1.0)
        if self.fsm not in S.ARM_SDK_FSMS or not self.arm_sdk_status:
            if w > 0:
                self.get_logger().warning(
                    f'arm_sdk zignorowane: FSM {self.fsm} albo zgoda {self.arm_sdk_status} (działa w 4/701/703 '
                    'przy zgodzie 7109)', throttle_duration_sec=2.0)
            return
        now = time.monotonic()
        if w > 0 and self.arm_since is None:
            self.arm_since = now
            self.get_logger().info(f'arm_sdk: przejęcie rąk i głowy (waga {w:.2f})')
        if w == 0 and self.weight > 0:
            self.get_logger().info('arm_sdk: oddane (waga 0)')
            self.arm_since = None
        for s in S.UPPER_SLOTS:
            m = msg.motor_cmd[s]
            if w > 0 and m.kp > 120:
                self.get_logger().warning(f'arm_sdk: kp {m.kp:.0f} na {S.JOINT_BY_SLOT[s].name} - przykład Unitree '
                                          'używa 80 (ręce) / 30 (głowa)', throttle_duration_sec=5.0)
            self.q_cmd[s] = float(m.q)
        self.weight = w
        self.arm_time = now
        self.stale_warned = False

    # ---- symulacja ---------------------------------------------------------------------------
    def step(self):
        now = time.monotonic()
        dt = min(now - self.last, 0.1)
        self.last = now
        if self.fsm in (S.FSM_ZERO_TORQUE, S.FSM_DAMP):
            self.v_until = 0.0
        target = self.v_cmd if (self.fsm in S.WALK_FSMS and now < self.v_until) else (0.0, 0.0, 0.0)
        a = min(1.0, dt / self.vel_tau)
        for i in range(3):
            self.v_act[i] += (target[i] - self.v_act[i]) * a
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (self.v_act[0] * c - self.v_act[1] * s) * dt
        self.y += (self.v_act[0] * s + self.v_act[1] * c) * dt
        self.yaw = wrap_angle(self.yaw + self.v_act[2] * dt)
        self.step_arms(now, dt)
        self.tick += 1
        if not self.get_parameter('pause_lowstate').value:
            self.publish_lowstate(now)
        if self.tick % 10 == 0:
            self.publish_gt()

    def step_arms(self, now, dt):
        if self.arm_time and self.weight > 0 and now - self.arm_time > 0.5 and not self.stale_warned:
            self.get_logger().warning(f'brak ramek /arm_sdk od 0,5 s przy wadze {self.weight:.2f}: waga ZOSTAJE '
                                      '(jak na G1 [POM]) - robot nie wróci sam do swojej pozy!')
            self.stale_warned = True
        gest = self.gesture_targets(now) if self.gesture else None
        max_step = self.arm_max_speed * dt
        for slot in S.UPPER_SLOTS:
            base = gest[slot] if gest else DEFAULT_UPPER[slot]
            tgt = self.weight * self.q_cmd[slot] + (1.0 - self.weight) * base
            step = clamp(tgt - self.q[slot], -max_step, max_step)
            self.q[slot] += step
            self.dq[slot] = step / dt if dt > 0 else 0.0

    def publish_lowstate(self, now):
        st = self.state
        yaw = wrap_angle(self.yaw + self.imu_yaw0)
        qx, qy, qz, qw = yaw_to_quat(yaw)
        st.mode_machine = 1                                   # egzemplarz H2 EDU z innego projektu [POM]
        st.tick = (self.tick * 5) & 0xFFFFFFFF
        st.imu_state.rpy = [0.0, 0.0, yaw]
        st.imu_state.quaternion = [qw, qx, qy, qz]            # Unitree: w, x, y, z
        st.imu_state.gyroscope = [0.0, 0.0, self.v_act[2]]
        st.imu_state.accelerometer = [0.0, 0.0, 9.81]
        fault = self.inject_fault_s > 0 and self.arm_since is not None and now - self.arm_since > self.inject_fault_s
        for j in S.JOINTS:
            m = st.motor_state[j.slot]
            m.q, m.dq = float(self.q[j.slot]), float(self.dq[j.slot])
            temp = 40 + (int(self.inject_temp_c) if j.slot == 16 else 0)
            m.temperature = [temp, temp]
            m.motorstate = 1 if (fault and j.slot == 25) else 0
        st.wireless_remote = S.remote_with_buttons(self.buttons)
        self.low_pub.publish(st)

    def publish_odom(self):
        if not self.get_parameter('odom_enabled').value:
            return
        o = SportModeState()
        o.position = [float(self.x), float(self.y), 1.0]
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        o.velocity = [float(self.v_act[0] * c - self.v_act[1] * s), float(self.v_act[0] * s + self.v_act[1] * c), 0.0]
        o.yaw_speed = float(self.v_act[2])
        o.imu_state.rpy = [0.0, 0.0, float(self.yaw)]
        qx, qy, qz, qw = yaw_to_quat(self.yaw)
        o.imu_state.quaternion = [qw, qx, qy, qz]
        self.odom_pub.publish(o)

    def publish_gt(self):
        od = Odometry()
        od.header.stamp = self.get_clock().now().to_msg()
        od.header.frame_id, od.child_frame_id = 'odom', 'pelvis'
        od.pose.pose.position.x, od.pose.pose.position.y = self.x, self.y
        qx, qy, qz, qw = yaw_to_quat(self.yaw)
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = qz, qw
        self.gt_pub.publish(od)


def main(args=None):
    rclpy.init(args=args)
    node = H2Mock()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
