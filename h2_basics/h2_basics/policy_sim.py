"""Fizyka H2 z wytrenowaną polityką chodu (bez ROS): MuJoCo (CPU) + ONNX Runtime. Warsztat W15.

Model i polityka z treningu w unitree_rl_mjlab (zadanie Unitree-H2-Flat, commit 9a8e131, mjlab 1.6, mujoco 3.11):
  - model: scene/scene.xml zapisany przez tools/export_sim.py (Scene.write) + opcje fizyki z sim_meta.json,
  - polityka: policy.onnx z metadanymi mjlab (joint_names, default_joint_pos, action_scale).
Wejście polityki w kolejności `observation_layout` z sim_meta.json (grupa „actor”, jak w R1):
  base_ang_vel(3, żyroskop IMU), projected_gravity(3), command(3: vx, vy, wz), phase(2: sin, cos fazy kroku
  o okresie 0,6 s; zera, gdy |komenda| < 0,1), joint_pos(N, względem pozy domyślnej), joint_vel(N), actions(N).
Wyjście: N akcji; cel przegubu = default + action_scale * akcja, co decimation kroków fizyki.

Ręce i głowa z arm_sdk: cel = waga * cel_arm_sdk + (1 - waga) * cel_polityki - tak jak sterownik robota miesza
wagę [OFF], ale ze wzmocnieniami modelu z treningu (nie 80 / 1,5 z przykładu) - to uproszczenie symulacji.
Uwaga (sim_check, 14.12.2026): nasza polityka NIE była uczona z rękami sterowanymi z zewnątrz - ręce z wagą 1
w trybie chodu przewracają ją w 2 z 4 póz (próba z ukryciem rąk w obserwacji: 4 z 4, wycofana). Dlatego w symulacji
ręce ćwiczymy w FSM 4 na stojaku (gantry), jak na robocie na suwnicy. Wbudowany sterownik Unitree to inna sprawa (W14).
Tryb 'locked' = FSM 4 (Locked Standing): przeguby trzymane w pozie domyślnej bez polityki, czyli bez kontroli
równowagi - jak na robocie (dokumentacja H2). Do ćwiczeń z rękami - na stojaku (set_fixture).
Szubienica: lina 0,30 m nad tułowiem (wzór z W12 R1) albo stojak (fixture): miednica trzymana kinematycznie w pozie
z chwili włączenia - do ćwiczeń z rękami w FSM 4 (jedna lina pozwalała tułowiowi powoli przechylać się o ponad 5°
nawet bez ruchu rąk, a prawdziwa suwnica trzyma robota za oba barki; sprężysty stojak był niestabilny numerycznie).
"""
import json
import math

import numpy as np

try:
    import mujoco
    import onnxruntime as ort
except ImportError as e:  # pragma: no cover - komunikat dla kursanta
    raise SystemExit(f'Brak pakietu: {e.name}. Zainstaluj: pip install mujoco==3.11.0 onnxruntime') from e

PHASE_PERIOD = 0.6
STAND_THRESHOLD = 0.1


def _floats(s):
    return [float(x) for x in s.split(',')]


def quat_to_rpy(w, x, y, z):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


class H2PolicySim:
    def __init__(self, model_path, policy_path, meta_path):
        with open(meta_path, encoding='utf-8') as f:
            self.meta = json.load(f)
        self.m = mujoco.MjModel.from_xml_path(model_path)
        # mjlab ustawia opcje fizyki dopiero po kompilacji - odtwarzamy je z sim_meta.json
        for k, v in self.meta.get('opt', {}).items():
            if k == 'gravity':
                self.m.opt.gravity[:] = v
            else:
                setattr(self.m.opt, k, v)
        self.d = mujoco.MjData(self.m)
        self.sess = ort.InferenceSession(policy_path, providers=['CPUExecutionProvider'])
        self.inp = self.sess.get_inputs()[0].name
        om = dict(self.sess.get_modelmeta().custom_metadata_map)
        self.joint_names = om['joint_names'].split(',')
        self.default = np.array(_floats(om['default_joint_pos']), dtype=np.float64)
        scale = om['action_scale']
        self.scale = np.array(_floats(scale) if ',' in scale else [float(scale)] * len(self.joint_names))
        layout = self.meta.get('observation_layout') or []
        self.layout = [(t['name'], int(np.prod(t['dim']))) for t in layout] if isinstance(layout, list) else []
        self.decimation = int(self.meta.get('decimation', 4))
        self.step_dt = self.m.opt.timestep * self.decimation
        self.init_height = float(self.meta.get('init_height', 1.0))

        self.jid = {}
        for j in range(self.m.njnt):
            name = mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_JOINT, j) or ''
            self.jid[name.split('/')[-1]] = j
        jids = [self.jid[n] for n in self.joint_names]
        self.qadr = np.array([self.m.jnt_qposadr[j] for j in jids])
        self.vadr = np.array([self.m.jnt_dofadr[j] for j in jids])
        self.act_of_joint = {int(self.m.actuator_trnid[a, 0]): a for a in range(self.m.nu)}
        self.act = np.array([self.act_of_joint[j] for j in jids])
        root = self.jid['floating_base_joint']
        self.root_q, self.root_v = self.m.jnt_qposadr[root], self.m.jnt_dofadr[root]
        self.gyro = self._find(mujoco.mjtObj.mjOBJ_SENSOR, 'imu_ang_vel')
        self.acc = self._find(mujoco.mjtObj.mjOBJ_SENSOR, 'imu_lin_acc')
        self.torso = self._find(mujoco.mjtObj.mjOBJ_BODY, 'torso_link')
        self.gain0 = self.m.actuator_gainprm[:, 0].copy()
        self.bias0 = self.m.actuator_biasprm[:, :3].copy()
        self.policy_index = {n: i for i, n in enumerate(self.joint_names)}
        self.gantry_height = None
        self.fixture = None                               # (pozycja, kwaternion) tułowia trzymane przez stojak
        self.rope_offset = np.array([0.0, 0.0, 0.30])
        self.rope_k, self.rope_c = 20000.0, 1500.0       # [N/m], [N s/m] - lina dla ok. 70 kg
        self.rope_force = 0.0
        self.arm_targets = {}                             # nazwa przegubu -> cel (arm_sdk albo gest)
        self.arm_weight = 0.0
        self.mode = 'policy'
        self.reset()

    def _find(self, objtype, name):
        for prefix in ('robot/', ''):
            i = mujoco.mj_name2id(self.m, objtype, prefix + name)
            if i >= 0:
                return i
        raise KeyError(name)

    # ---- stan ---------------------------------------------------------------------------------
    def reset(self, x=0.0, y=0.0, yaw=0.0):
        mujoco.mj_resetData(self.m, self.d)
        q = self.d.qpos
        q[self.root_q:self.root_q + 3] = (x, y, self.init_height)
        q[self.root_q + 3:self.root_q + 7] = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
        q[self.qadr] = self.default
        self.d.ctrl[self.act] = self.default
        mujoco.mj_forward(self.m, self.d)
        self.last_action = np.zeros(len(self.joint_names))
        self.steps = 0
        self.fixture = None
        self.gantry_height = None
        self.set_mode('policy')

    def set_mode(self, mode):
        """'policy' (chód), 'locked' (FSM 4: poza domyślna bez równowagi), 'damping' (kp = 0), 'zero_torque'."""
        self.mode = mode
        self.m.actuator_gainprm[:, 0] = self.gain0
        self.m.actuator_biasprm[:, :3] = self.bias0
        if mode in ('damping', 'zero_torque'):
            self.m.actuator_gainprm[:, 0] = 0.0
            self.m.actuator_biasprm[:, 1] = 0.0
            if mode == 'zero_torque':
                self.m.actuator_biasprm[:, 2] = 0.0

    def base_pose(self):
        x, y, z = self.d.qpos[self.root_q:self.root_q + 3]
        w, qx, qy, qz = self.d.qpos[self.root_q + 3:self.root_q + 7]
        return float(x), float(y), float(z), (float(w), float(qx), float(qy), float(qz))

    def fallen(self):
        w, x, y, z = self.d.qpos[self.root_q + 3:self.root_q + 7]
        up_z = 1 - 2 * (x * x + y * y)
        return self.d.qpos[self.root_q + 2] < 0.6 * self.init_height or up_z < math.cos(math.radians(60))

    # ---- polityka -----------------------------------------------------------------------------
    def _gravity(self):
        w, x, y, z = self.d.qpos[self.root_q + 3:self.root_q + 7]
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, np.array([w, x, y, z]))
        return R.reshape(3, 3).T @ np.array([0.0, 0.0, -1.0])

    def observation(self, cmd):
        cmd = np.asarray(cmd, dtype=np.float64)
        if np.linalg.norm(cmd) < STAND_THRESHOLD:
            phase = np.zeros(2)
        else:
            ph = (self.steps * self.step_dt) % PHASE_PERIOD / PHASE_PERIOD
            phase = np.array([math.sin(2 * math.pi * ph), math.cos(2 * math.pi * ph)])
        a = self.m.sensor_adr[self.gyro]
        jp = self.d.qpos[self.qadr] - self.default
        jv = self.d.qvel[self.vadr]
        terms = {
            'base_ang_vel': self.d.sensordata[a:a + 3],
            'projected_gravity': self._gravity(),
            'command': cmd,
            'phase': phase,
            'joint_pos': jp,
            'joint_vel': jv,
            'actions': self.last_action,
        }
        names = [n for n, _ in self.layout] or ['base_ang_vel', 'projected_gravity', 'command', 'phase',
                                                'joint_pos', 'joint_vel', 'actions']
        parts = []
        for n in names:
            if n not in terms:
                raise KeyError(f'nieznany składnik obserwacji {n!r} (sim_meta.json)')
            parts.append(np.asarray(terms[n], dtype=np.float64).ravel())
        return np.concatenate(parts).astype(np.float32)

    def attach_point(self):
        R = self.d.xmat[self.torso].reshape(3, 3)
        return self.d.xpos[self.torso] + R @ self.rope_offset

    def physics_step(self):
        self.d.qfrc_applied[:] = 0.0
        self.rope_force = 0.0
        if self.gantry_height is not None:
            p = self.attach_point()
            vel = np.zeros(6)
            mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_BODY, self.torso, vel, 0)
            stretch = self.gantry_height - p[2]
            if stretch > 0:
                self.rope_force = max(0.0, self.rope_k * stretch - self.rope_c * vel[5])
                mujoco.mj_applyFT(self.m, self.d, np.array([0.0, 0.0, self.rope_force]), np.zeros(3), p,
                                  self.torso, self.d.qfrc_applied)
        mujoco.mj_step(self.m, self.d)
        if self.fixture is not None:                      # stojak: miednica przykręcona (pozycja i orientacja)
            self.d.qpos[self.root_q:self.root_q + 7] = self.fixture
            self.d.qvel[self.root_v:self.root_v + 6] = 0.0

    def set_fixture(self, on):
        """Stojak: miednica trzymana kinematycznie w obecnej pozie (W14 w symulacji); ręce ruszają się fizycznie."""
        self.fixture = self.d.qpos[self.root_q:self.root_q + 7].copy() if on else None

    def set_gantry(self, on, slack=0.03):
        """Lina szubienicy: zaczepienie zawieszone `slack` m pod obecną wysokością punktu (luz)."""
        self.gantry_height = float(self.attach_point()[2] - slack) if on else None

    def step(self, cmd=(0.0, 0.0, 0.0)):
        """Jeden krok polityki (step_dt): obserwacja -> ONNX -> cele (z wagą arm_sdk) -> decimation kroków fizyki."""
        if self.mode in ('policy', 'locked'):
            if self.mode == 'policy':
                obs = self.observation(cmd)
                action = self.sess.run(None, {self.inp: obs[None, :]})[0][0].astype(np.float64)
                self.last_action = action
                target = self.default + self.scale * action
            else:
                self.last_action = np.zeros(len(self.joint_names))
                target = self.default.copy()                   # FSM 4: poza domyślna, bez równowagi
            w = self.arm_weight
            if w > 0.0:
                for name, q in self.arm_targets.items():
                    i = self.policy_index.get(name)
                    if i is not None:
                        target[i] = w * q + (1.0 - w) * target[i]
            self.d.ctrl[self.act] = target
            for name in ('head_pitch_joint', 'head_yaw_joint'):     # głowa poza polityką: trzymaj cel
                j = self.jid.get(name)
                a = self.act_of_joint.get(j) if j is not None else None
                if a is not None:
                    self.d.ctrl[a] = w * self.arm_targets.get(name, 0.0) if w > 0 else 0.0
        for _ in range(self.decimation):
            self.physics_step()
        self.steps += 1

    # ---- odczyty --------------------------------------------------------------------------------
    def imu(self):
        _, _, _, quat = self.base_pose()
        a, b = self.m.sensor_adr[self.gyro], self.m.sensor_adr[self.acc]
        return quat, quat_to_rpy(*quat), [float(v) for v in self.d.sensordata[a:a + 3]], \
            [float(v) for v in self.d.sensordata[b:b + 3]]

    def joint(self, name):
        """(q, dq) przegubu po nazwie z H2.urdf albo None, jeśli modelu go nie ma."""
        j = self.jid.get(name)
        if j is None:
            return None
        return float(self.d.qpos[self.m.jnt_qposadr[j]]), float(self.d.qvel[self.m.jnt_dofadr[j]])

    def world_velocity(self):
        v = self.d.qvel[self.root_v:self.root_v + 6]
        return float(v[0]), float(v[1]), float(v[5])
