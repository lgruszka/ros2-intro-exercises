#!/usr/bin/env python3
"""h2_guard - strażnik H2: jedyny węzeł, który wysyła cokolwiek do robota.

Kod kursanta (W13/W14) używa zwykłych interfejsów ROS 2, a strażnik tłumaczy je na usługi Unitree
i pilnuje bezpieczników (logika: guard_logic.py, kontrakt: docs/h2_plan.md §10 w repo kursu).

Od kursanta:
  /cmd_vel (Twist)                         -> SetVelocity 7105 (limity, czuwak, tylko FSM 601/701/703)
  /h2/stop (Trigger)                       -> prędkość 0 i oddanie rąk
  /h2/gesture/<nazwa> (Trigger)            -> gest Unitree (usługa arm, 7106 {"action_id": n})
  /h2/arm/enable (SetBool)                 -> przejęcie / oddanie rąk i głowy (arm_sdk)
  /h2/arm/goal (JointState)                -> cel dla przegubów rąk i głowy (nazwy z H2.urdf)
  /h2/arm/pose (String)                    -> cel z biblioteki póz (rest, hands_front, right_hand_up, ...)
Dla kursanta:
  /joint_states (50 Hz), /odom + TF odom->pelvis, /h2/state (JSON, 5 Hz), /h2/gesture_state (JSON)
Do robota (nazwy ROS 2 tematów DDS rt/...):
  /api/sport/request, /api/arm/request, /arm_sdk; czyta /lowstate, /odommodestate, /api/*/response,
  /arm/action/state.

Wydajność: /lowstate (ok. 1 kHz na H2 [POM]) i /odommodestate (500 Hz [OFF]) odbierane jako surowe bajty,
dekodowane tylko 50 Hz przez osobny lekki węzeł (H2IO, jednowątkowy executor). Pełne dekodowanie każdej
ramki w Pythonie zjadało cały rdzeń i pętla prędkości zwalniała z 10 do 3-5 Hz (pomiar na makiecie,
docs/qa/h2/h2_verify.md). Pętle strażnika działają w jednej grupie wywołań (po kolei); usługi czekające na
odpowiedź robota mają osobną grupę i wątek, a stan wspólny chroni blokada.

Czuwak: deadman:=remote (domyślnie) - ruch z kodu tylko, gdy operator trzyma deadman_button (R1) na pilocie.
deadman:=off wyłącza czuwak (tylko makieta i symulacja; strażnik przypomina o tym co 10 s).
"""
from collections import deque
import functools
import json
import math
import threading
import time
import traceback

from geometry_msgs.msg import TransformStamped, Twist
from h2_basics import h2_spec as S
from h2_basics.crc import hg_lowcmd_crc
from h2_basics.guard_logic import ArmContext, ArmGate, FREE, VelocityGate
from h2_basics.params import declare_float
from h2_basics.rpc import data_parameter, gesture_parameter, make_request, parse_data, velocity_parameter
from h2_basics.util import integrate_body_velocity, wrap_angle, yaw_to_quat
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster
from unitree_api.msg import Request, Response
from unitree_go.msg import SportModeState
from unitree_hg.msg import LowCmd, LowState


class H2IO(Node):
    """Odbiór szybkich tematów robota jako surowe bajty; strażnik dekoduje najnowszą ramkę 50 Hz."""

    def __init__(self, guard, lowstate_topic):
        super().__init__('h2_guard_io', enable_rosout=False)    # ten węzeł nie loguje
        self.guard = guard
        self.create_subscription(LowState, lowstate_topic, self.on_lowstate, qos_profile_sensor_data, raw=True)
        self.create_subscription(SportModeState, '/odommodestate', self.on_odom, qos_profile_sensor_data, raw=True)

    def on_lowstate(self, data):
        self.guard.low_raw, self.guard.low_time = data, time.monotonic()

    def on_odom(self, data):
        self.guard.odom_raw, self.guard.odom_time = data, time.monotonic()


class H2Guard(Node):
    def __init__(self):
        super().__init__('h2_guard')
        p = self.declare_parameter
        dm = p('deadman', 'remote', ParameterDescriptor(dynamic_typing=True)).value
        # `deadman:=off` z linii poleceń YAML zamienia na false - traktujemy to jak 'off'
        self.deadman = 'off' if dm is False or str(dm).lower() in ('off', 'false', '0', 'no') else 'remote'
        self.deadman_button = str(p('deadman_button', 'R1').value)
        self.duration_s = declare_float(self, 'duration_s', 0.5)
        self.set_arm_sdk_status = bool(p('set_arm_sdk_status', True).value)
        self.odom_source = str(p('odom_source', 'auto').value)
        vel_rate = declare_float(self, 'vel_rate_hz', 10.0)
        arm_rate = declare_float(self, 'arm_rate_hz', 50.0)
        self.vel = VelocityGate(
            max_vx=declare_float(self, 'max_vx', 0.3), max_vx_back=declare_float(self, 'max_vx_back', 0.2),
            max_vy=declare_float(self, 'max_vy', 0.15), max_wz=declare_float(self, 'max_wz', 0.4),
            acc_lin=declare_float(self, 'acc_lin', 0.5), acc_ang=declare_float(self, 'acc_ang', 1.0),
            cmd_timeout_s=declare_float(self, 'cmd_timeout_s', 0.5), deadman=self.deadman,
            deadman_button=self.deadman_button)
        self.arm = ArmGate(
            rate_hz=arm_rate, max_speed=declare_float(self, 'arm_max_speed', 0.5),
            head_max_speed=declare_float(self, 'head_max_speed', 0.8),
            safe_fraction=declare_float(self, 'safe_fraction', S.SAFE_FRACTION),
            max_track_err=declare_float(self, 'max_track_err', 0.35),
            max_tilt_deg=declare_float(self, 'max_tilt_deg', 5.0),
            max_temp_c=declare_float(self, 'max_temp_c', 70.0),
            # świeżość /lowstate: 0,2 s na robocie (CycloneDDS); makieta i symulacja na laptopie: 0,5 s, bo przy
            # domyślnym FastDDS zdarzały się przerwy 0,26-0,35 s (recenzja 15.12.2026) i fałszywe przerwania
            stale_s=declare_float(self, 'lowstate_timeout_s', 0.2))
        self.vel_dt = 1.0 / vel_rate

        self.lock = threading.RLock()
        self.pending = {}
        self.low = None                 # ostatni /lowstate (zdekodowany, 50 Hz)
        self.low_raw = None             # ostatnia ramka /lowstate jako bajty (każda ramka)
        self.low_time = None
        self.odom_raw = None
        self.odom_msg = None
        self.odom_time = None
        self.fsm = None
        self.arm_sdk_status = None
        self.we_enabled_arm_sdk = False
        self.gesture_name = ''
        self.gesture_until = 0.0
        self.gesture_holding = False
        self.our_crcs = deque(maxlen=400)
        self.foreign_arm_sdk_time = None
        self.last_msg = ''
        self.dr = [0.0, 0.0, 0.0]        # odometria zliczeniowa (x, y, kurs) - zapas, gdy brak /odommodestate
        self.dr_yaw0 = None
        self.cmd_sent = (0.0, 0.0, 0.0)
        self.last_deadman_warn = 0.0
        self.last_vel_tick = None
        self.odom_label = None

        sensor = qos_profile_sensor_data
        main = MutuallyExclusiveCallbackGroup()        # pętle + dane z robota: po kolei
        srv = MutuallyExclusiveCallbackGroup()         # usługi czekające na odpowiedź robota
        resp = MutuallyExclusiveCallbackGroup()        # odpowiedzi RPC (muszą przyjść, gdy usługa czeka)
        self.sport_pub = self.create_publisher(Request, S.SPORT_REQUEST, 10)
        self.arm_req_pub = self.create_publisher(Request, S.ARM_REQUEST, 10)
        self.arm_sdk_pub = self.create_publisher(LowCmd, '/arm_sdk', 10)
        self.js_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.state_pub = self.create_publisher(String, '/h2/state', 10)
        self.gesture_state_pub = self.create_publisher(String, '/h2/gesture_state', 10)
        self.tf = TransformBroadcaster(self)

        # /lowstate i /odommodestate odbiera osobny lekki węzeł z własnym jednowątkowym executorem (H2IO):
        # w wielowątkowym executorze rclpy sama obsługa 1 kHz wywołań zjadała prawie cały rdzeń.
        self.lowstate_topic = str(p('lowstate_topic', '/lowstate').value)
        self.io = H2IO(self, self.lowstate_topic)
        self.create_subscription(Response, S.SPORT_RESPONSE, self.on_response, sensor, callback_group=resp)
        self.create_subscription(Response, S.ARM_RESPONSE, self.on_response, sensor, callback_group=resp)
        self.create_subscription(String, S.ARM_ACTION_STATE, self.on_arm_action_state, 10, callback_group=main)
        self.create_subscription(LowCmd, '/arm_sdk', self.on_arm_sdk, sensor, callback_group=main)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10, callback_group=main)
        self.create_subscription(JointState, '/h2/arm/goal', self.on_arm_goal, 10, callback_group=main)
        self.create_subscription(String, '/h2/arm/pose', self.on_arm_pose, 10, callback_group=main)

        self.create_service(Trigger, '/h2/stop', self.srv_stop, callback_group=main)
        self.create_service(SetBool, '/h2/arm/enable', self.srv_arm_enable, callback_group=srv)
        for name in S.GESTURES:
            self.create_service(Trigger, f'/h2/gesture/{name}', functools.partial(self.srv_gesture, name),
                                callback_group=srv)

        self.create_timer(self.vel_dt, self.tick_velocity, callback_group=main)
        self.create_timer(1.0 / arm_rate, self.tick_arms, callback_group=main)
        self.create_timer(0.02, self.tick_outputs, callback_group=main)
        self.create_timer(0.2, self.tick_state, callback_group=main)
        self.create_timer(0.5, self.tick_poll, callback_group=main)
        self.poll_count = 0

        if self.deadman == 'off':
            self.get_logger().warning('CZUWAK WYŁĄCZONY (deadman:=off): robot pójdzie bez trzymanego przycisku. '
                                      'Tylko makieta i symulacja!')
        self.get_logger().info(
            f'h2_guard: czuwak {self.deadman} ({self.deadman_button}), limity vx {self.vel.max_vx}/-{self.vel.max_vx_back}, '
            f'vy {self.vel.max_vy}, wz {self.vel.max_wz}; ręce {self.arm.max_speed} rad/s, głowa '
            f'{self.arm.head_max_speed} rad/s, zakres {self.arm.safe_fraction:.0%} URDF')

    # ---------------------------------------------------------------- RPC
    def send(self, pub, api_id, parameter=''):
        """Wyślij żądanie, nie czekaj (odpowiedzi 7001/7007 aktualizują stan w on_response)."""
        req = make_request(api_id, parameter)
        with self.lock:
            self.pending[req.header.identity.id] = [api_id, None, None]
            if len(self.pending) > 200:                       # porzucone żądania (robot nie odpowiedział)
                for k in list(self.pending)[:100]:
                    del self.pending[k]
        pub.publish(req)
        return req.header.identity.id

    def call(self, pub, api_id, parameter='', timeout_s=3.0):
        """Wyślij i czekaj na odpowiedź (tylko z usług - mają własny wątek). Zwraca (kod, dane); 3104 = brak."""
        req = make_request(api_id, parameter)
        event = threading.Event()
        with self.lock:
            self.pending[req.header.identity.id] = [api_id, event, None]
        pub.publish(req)
        if not event.wait(timeout_s):
            with self.lock:
                self.pending.pop(req.header.identity.id, None)
            return 3104, ''
        with self.lock:
            return self.pending.pop(req.header.identity.id)[2]

    def on_response(self, msg):
        code = int(msg.header.status.code)
        with self.lock:
            item = self.pending.get(msg.header.identity.id)
            if item is None:
                return
            api_id, event = item[0], item[1]
            if event is None:
                del self.pending[msg.header.identity.id]
            else:
                item[2] = (code, msg.data)
            if api_id == S.API_GET_FSM_ID and code == 0:
                fsm = parse_data(msg.data)
                if fsm is not None and fsm != self.fsm:
                    self.get_logger().info(f'FSM robota: {fsm} ({S.fsm_name(fsm)})')
                    self.fsm = int(fsm)
            elif api_id == S.API_GET_ARM_SDK_STATUS and code == 0:
                self.arm_sdk_status = bool(parse_data(msg.data, False))
        if event is not None:
            event.set()

    # ---------------------------------------------------------------- wejścia z robota
    def decode_inputs(self):
        """Dekoduj najnowsze ramki (wołane 50 Hz z tick_arms)."""
        if self.low_raw is not None:
            self.decode_lowstate(deserialize_message(self.low_raw, LowState))
            self.low_raw = None
        if self.odom_raw is not None:
            self.odom_msg = deserialize_message(self.odom_raw, SportModeState)
            self.odom_raw = None

    def decode_lowstate(self, msg):
        q = {j.slot: float(msg.motor_state[j.slot].q) for j in S.JOINTS}
        dq = {j.slot: float(msg.motor_state[j.slot].dq) for j in S.JOINTS}
        temps = {s: float(max(msg.motor_state[s].temperature)) for s in S.UPPER_SLOTS}
        faults = {s: int(msg.motor_state[s].motorstate) for s in S.UPPER_SLOTS}
        buttons = S.buttons_from_remote(list(msg.wireless_remote))
        self.low = {'q': q, 'dq': dq, 'temps': temps, 'faults': faults, 'buttons': buttons,
                    'rpy': tuple(float(v) for v in msg.imu_state.rpy),
                    'gyro_z': float(msg.imu_state.gyroscope[2])}

    def on_arm_action_state(self, msg):
        try:
            st = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.gesture_holding = bool(st.get('holding', False))
            if not self.gesture_holding and time.monotonic() >= self.gesture_until:
                self.gesture_name = ''
        self.gesture_state_pub.publish(msg)

    def on_arm_sdk(self, msg):
        if msg.crc in self.our_crcs:
            return
        if float(msg.motor_cmd[S.WEIGHT_SLOT].q) > 0.0:
            self.foreign_arm_sdk_time = time.monotonic()
        with self.lock:
            if float(msg.motor_cmd[S.WEIGHT_SLOT].q) > 0.0 and self.arm.busy:
                self.get_logger().error('ktoś inny nadaje na /arm_sdk, gdy strażnik trzyma ręce! Oddaję.',
                                        throttle_duration_sec=2.0)
                self.arm.request_release(time.monotonic(), 'drugi nadawca na /arm_sdk', abort=True)

    # ---------------------------------------------------------------- wejścia od kursanta
    def on_cmd_vel(self, msg):
        with self.lock:
            self.vel.on_cmd(msg.linear.x, msg.linear.y, msg.angular.z, time.monotonic())

    def on_arm_goal(self, msg):
        targets = {}
        for name, q in zip(msg.name, msg.position):
            j = S.JOINT_BY_NAME.get(name)
            if j is None or j.slot not in S.UPPER_SLOTS:
                self.say(f'/h2/arm/goal: przegub {name!r} nie jest ręką ani głową - pomijam', warn=True)
                continue
            targets[j.slot] = float(q)
        if targets:
            with self.lock:
                ok, text = self.arm.set_goal(time.monotonic(), targets)
            self.say(f'/h2/arm/goal: {text}', warn=not ok)

    def on_arm_pose(self, msg):
        pose = S.POSES.get(msg.data.strip())
        if pose is None:
            self.say(f'/h2/arm/pose: nie znam pozy {msg.data!r}; znam: {", ".join(S.POSES)}', warn=True)
            return
        with self.lock:
            ok, text = self.arm.set_goal(time.monotonic(), {S.JOINT_BY_NAME[n].slot: q for n, q in pose.items()})
        self.say(f'/h2/arm/pose {msg.data}: {text}', warn=not ok)

    def say(self, text, warn=False):
        self.last_msg = text
        # Osobne linie dla info i warning: rclpy w Humble pamięta poziom logu dla miejsca wywołania i rzuca
        # ValueError, gdy ta sama linia loguje raz info, raz warning (złapane testem na Humble, 14.12.2026).
        if warn:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)

    # ---------------------------------------------------------------- usługi
    def srv_stop(self, request, response):
        with self.lock:
            self.vel.stop()
            releasing = self.arm.busy
            if releasing:
                self.arm.request_release(time.monotonic(), 'usługa /h2/stop')
        response.success, response.message = True, 'prędkość 0' + ('; oddaję ręce' if releasing else '')
        self.say(f'/h2/stop: {response.message}')
        return response

    def srv_gesture(self, name, request, response):
        g = S.GESTURES[name]
        now = time.monotonic()
        why = ''
        with self.lock:
            why = self.gesture_problem(name, now)
        if why:
            response.success, response.message = False, f'odmowa strażnika: {why}'
            self.say(f'gest {name}: {response.message}', warn=True)
            return response
        code, _ = self.call(self.arm_req_pub, S.API_ARM_EXECUTE, gesture_parameter(g.action_id), 3.0)
        if code == 0:
            with self.lock:
                self.gesture_name, self.gesture_until = name, time.monotonic() + g.seconds
        response.success = code == 0
        response.message = f'{name} ({g.action_id}, {g.label}): kod {code} - {S.code_text(code)}'
        self.say(f'gest {response.message}', warn=code != 0)
        return response

    def gesture_problem(self, name, now):
        why = ''
        if self.arm.busy:
            why = 'ręce trzyma arm_sdk (W14) - najpierw /h2/arm/enable false'
        elif self.vel.walking_recently(now) or any(abs(v) > 1e-6 for v in self.vel.out):
            why = 'robot idzie - gest dopiero, gdy stoi'
        elif self.fsm in (S.FSM_ZERO_TORQUE, S.FSM_DAMP):
            why = f'FSM {self.fsm} ({S.fsm_name(self.fsm)})'
        elif (self.gesture_holding or now < self.gesture_until) and name != 'release':
            why = f'trwa gest {self.gesture_name}'
        return why

    def srv_arm_enable(self, request, response):
        if not request.data:
            with self.lock:
                ok, text = self.arm.request_release(time.monotonic(), 'usługa /h2/arm/enable false')
            response.success, response.message = ok, text
            self.say(f'/h2/arm/enable false: {text}', warn=not ok)
            return response
        if self.arm_sdk_status is False and self.set_arm_sdk_status and not self.arm.busy:
            code, _ = self.call(self.sport_pub, S.API_SET_ARM_SDK_STATUS, data_parameter(True), 2.0)
            if code != 0:
                response.success, response.message = False, f'włączenie zgody arm_sdk (7109): kod {code}'
                return response
            self.arm_sdk_status, self.we_enabled_arm_sdk = True, True
            self.say('zgoda arm_sdk włączona (7109 true) - wbudowana usługa ramion wstrzymana do oddania rąk')
        with self.lock:
            self.decode_inputs()
            ok, text = self.arm.request_enable(time.monotonic(), self.arm_context())
        response.success, response.message = ok, text
        self.say(f'/h2/arm/enable true: {text}', warn=not ok)
        return response

    # ---------------------------------------------------------------- pętle
    def arm_context(self):
        now = time.monotonic()
        low = self.low or {}
        return ArmContext(
            fsm=self.fsm, arm_sdk_status=self.arm_sdk_status,
            lowstate_age=(now - self.low_time) if (self.low_time and low) else 1e9,
            q={s: low['q'][s] for s in S.UPPER_SLOTS} if low else {},
            temps=low.get('temps', {}), faults=low.get('faults', {}), rpy=low.get('rpy', (0.0, 0.0, 0.0)),
            walking=self.vel.walking_recently(now),
            gesture_busy=self.gesture_holding or now < self.gesture_until,
            foreign_arm_sdk=self.foreign_arm_sdk_time is not None and now - self.foreign_arm_sdk_time < 0.5)

    def tick_velocity(self):
        with self.lock:
            self._tick_velocity()

    def _tick_velocity(self):
        now = time.monotonic()
        dt = self.vel_dt if self.last_vel_tick is None else min(now - self.last_vel_tick, 0.3)
        self.last_vel_tick = now
        buttons = (self.low or {}).get('buttons', set())
        busy = self.arm.busy or self.gesture_holding or now < self.gesture_until
        had_cmd = any(abs(v) > 1e-6 for v in self.vel.cmd)
        send, v = self.vel.step(now, dt, self.fsm, buttons, busy)
        if self.vel.reason and had_cmd:
            self.get_logger().warning(f'/cmd_vel zatrzymane: {self.vel.reason}', throttle_duration_sec=2.0)
        if self.deadman == 'off' and now - self.last_deadman_warn > 10.0:
            self.last_deadman_warn = now
            self.get_logger().warning('przypomnienie: CZUWAK WYŁĄCZONY (deadman:=off)')
        if send:
            self.send(self.sport_pub, S.API_SET_VELOCITY, velocity_parameter(*v, self.duration_s))
            self.cmd_sent = v

    def tick_arms(self):
        with self.lock:
            self._tick_arms()

    def _tick_arms(self):
        self.decode_inputs()
        now = time.monotonic()
        was_busy = self.arm.busy
        frame = self.arm.step(now, self.arm_context())
        messages, self.arm.log = self.arm.log, []
        for text in messages:
            self.say(f'ręce: {text}', warn=text.startswith('STOP'))
        if frame is not None:
            self.publish_arm_frame(*frame)
        if was_busy and self.arm.state == FREE and self.we_enabled_arm_sdk:
            self.send(self.sport_pub, S.API_SET_ARM_SDK_STATUS, data_parameter(False))
            self.we_enabled_arm_sdk = False
            self.say('zgoda arm_sdk przywrócona (7109 false) - wbudowana usługa ramion znów działa')

    def publish_arm_frame(self, weight, targets):
        msg = LowCmd()
        for slot, q in targets.items():
            kp, kd = S.gains(slot)
            m = msg.motor_cmd[slot]
            m.q, m.dq, m.tau, m.kp, m.kd = float(q), 0.0, 0.0, kp, kd
        msg.motor_cmd[S.WEIGHT_SLOT].q = float(weight)
        msg.crc = hg_lowcmd_crc(msg)
        self.our_crcs.append(msg.crc)
        self.arm_sdk_pub.publish(msg)

    def tick_poll(self):
        self.poll_count += 1
        self.send(self.sport_pub, S.API_GET_FSM_ID, '{}')
        if self.poll_count % 4 == 1:
            self.send(self.sport_pub, S.API_GET_ARM_SDK_STATUS, '{}')

    def tick_outputs(self):
        now = time.monotonic()
        low, odom, odom_time = self.low, self.odom_msg, self.odom_time
        if low is None:
            return
        stamp = self.get_clock().now().to_msg()
        sent = self.cmd_sent if any(abs(v) > 1e-6 for v in self.vel.out) else (0.0, 0.0, 0.0)
        js = JointState()
        js.header.stamp = stamp
        js.name = [j.name for j in S.JOINTS]
        js.position = [low['q'][j.slot] for j in S.JOINTS]
        js.velocity = [low['dq'][j.slot] for j in S.JOINTS]
        self.js_pub.publish(js)
        # odometria: z robota (/odommodestate), a gdy jej brak - zliczeniowa z zadanej prędkości i kursu IMU
        use_robot = self.odom_source == 'robot' or (
            self.odom_source == 'auto' and odom is not None and odom_time is not None and now - odom_time < 1.0)
        if use_robot and odom is not None:
            x, y = float(odom.position[0]), float(odom.position[1])
            yaw = float(odom.imu_state.rpy[2])
            vx_w, vy_w, wz = float(odom.velocity[0]), float(odom.velocity[1]), float(odom.yaw_speed)
            c, s = math.cos(yaw), math.sin(yaw)
            vx, vy = c * vx_w + s * vy_w, -s * vx_w + c * vy_w          # prędkość w ramie robota
            self.dr = [x, y, yaw]
            self.dr_yaw0 = None
            self.odom_label = 'robot'
        else:
            imu_yaw = low['rpy'][2]
            if self.dr_yaw0 is None:
                self.dr_yaw0 = wrap_angle(imu_yaw - self.dr[2])
            yaw = wrap_angle(imu_yaw - self.dr_yaw0)
            vx, vy, wz = sent[0], sent[1], low['gyro_z']
            self.dr[0], self.dr[1] = integrate_body_velocity(self.dr[0], self.dr[1], yaw, vx, vy, 0.02)
            self.dr[2] = yaw
            x, y = self.dr[0], self.dr[1]
            self.odom_label = 'zliczeniowa'
        od = Odometry()
        od.header.stamp, od.header.frame_id, od.child_frame_id = stamp, 'odom', 'pelvis'
        od.pose.pose.position.x, od.pose.pose.position.y = x, y
        qx, qy, qz, qw = yaw_to_quat(yaw)
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = qz, qw
        od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.angular.z = vx, vy, wz
        self.odom_pub.publish(od)
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, 'odom', 'pelvis'
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.translation.z = 1.0                 # orientacyjna wysokość miednicy (podgląd w Foxglove)
        tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
        self.tf.sendTransform(tf)

    def tick_state(self):
        with self.lock:
            self._tick_state()

    def _tick_state(self):
        now = time.monotonic()
        low = self.low or {}
        st = {
            'fsm': self.fsm, 'fsm_name': S.fsm_name(self.fsm) if self.fsm is not None else None,
            'deadman': self.deadman, 'deadman_button': self.deadman_button,
            'deadman_held': self.deadman_button in low.get('buttons', set()),
            'cmd_sent': [round(v, 3) for v in self.vel.out],
            'walking': self.vel.walking_recently(now),
            'velocity_block': self.vel.reason,
            'arms': self.arm.state, 'arm_weight': round(self.arm.weight, 3),
            'arm_block': self.arm.reason,
            'arm_sdk_status': self.arm_sdk_status,
            'arm_temp_max_c': max(low.get('temps', {}).values(), default=None),
            'gesture': self.gesture_name if (self.gesture_holding or now < self.gesture_until) else '',
            'odom': self.odom_label,
            'lowstate_age_s': round(now - self.low_time, 3) if self.low_time else None,
            'last_msg': self.last_msg,
        }
        self.state_pub.publish(String(data=json.dumps(st, ensure_ascii=False)))

    # ---------------------------------------------------------------- zamykanie
    def safe_shutdown(self):
        """Ctrl+C / wyjątek: zatrzymaj chód, oddaj ręce rampą i ogonem ramek z wagą 0 (synchronicznie)."""
        moving = any(abs(v) > 1e-6 for v in self.vel.out)
        self.vel.stop()
        if moving:
            for _ in range(3):
                self.sport_pub.publish(make_request(S.API_SET_VELOCITY,
                                                    velocity_parameter(0.0, 0.0, 0.0, self.duration_s)))
                time.sleep(0.05)
        if not self.arm.busy:
            return
        print('h2_guard: oddaję ręce przed wyjściem (rampa wagi + ramki z wagą 0)...', flush=True)
        self.arm.request_release(time.monotonic(), 'zamykanie strażnika', abort=True)
        deadline = time.monotonic() + 3.0
        while self.arm.busy and time.monotonic() < deadline:
            frame = self.arm.step(time.monotonic(), self.arm_context_for_shutdown())
            if frame is not None:
                self.publish_arm_frame(*frame)
            time.sleep(self.arm.dt)
        if self.we_enabled_arm_sdk:
            self.sport_pub.publish(make_request(S.API_SET_ARM_SDK_STATUS, data_parameter(False)))
        time.sleep(0.3)                               # niech ostatnie ramki zdążą wyjść, zanim zamkniemy DDS

    def arm_context_for_shutdown(self):
        """Przy zamykaniu nie dekodujemy już nic: rampa w dół nie potrzebuje czujników."""
        ctx = self.arm_context()
        ctx.lowstate_age = 0.0
        return ctx


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = H2Guard()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    io_executor = SingleThreadedExecutor()
    io_executor.add_node(node.io)
    io_thread = threading.Thread(target=io_executor.spin, daemon=True)
    io_thread.start()
    code = 0
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 - najpierw bezpieczne zamknięcie
        traceback.print_exc()
        code = 1
    finally:
        try:
            node.safe_shutdown()
        except Exception as exc:  # noqa: BLE001
            print(f'h2_guard: bezpieczne zamknięcie nie powiodło się: {exc} - UŻYJ PILOTA (L2+B)')
            code = 1
        executor.shutdown()
        io_executor.shutdown()
        node.io.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    raise SystemExit(main())
