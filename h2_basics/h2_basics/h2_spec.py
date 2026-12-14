"""Unitree H2 EDU: przeguby, tryby sterownika (FSM), numery API, gesty i pilot. Bez importów ROS.

Źródła (szczegóły i daty: docs/h2_plan.md w repo kursu, docs/qa/h2/h2_docs_facts.md):
- [OFF] dokumentacja H2 (support.unitree.com, przestrzeń H2_developer): joint_motor_sequence,
  sport_services_interface, rpc_routine, remote_control(_data), odometer_service_interface;
- [OFF-kod] unitree_sdk2 / unitree_sdk2_python: h2_loco_api, h2_arm_action_api, h2_arm_sdk_dds_example;
- [POM] pomiary na egzemplarzu H2 EDU (inny projekt LucsRobotics na H2 EDU, 18.11-8.12.2026);
- limity przegubów z H2.urdf (unitree_ros/robots/h2_description).
"""
from collections import namedtuple

NUM_MOTORS = 35            # LowCmd/LowState unitree_hg mają tablice na 35 silników [OFF]
WEIGHT_SLOT = 31           # arm_sdk: motor_cmd[31].q = waga 0.0-1.0 [OFF + POM]

Joint = namedtuple('Joint', 'slot name lower upper')

# Kolejność slotów jak `H2JointIndex` w h2_arm_sdk_dds_example.py (unitree_sdk2_python).
# Kostki: przykład SDK ma 4 = pitch, 5 = roll; strona joint_motor_sequence odwrotnie (❓ na robocie).
# Dotyczy tylko podglądu nóg w /joint_states - kurs nóg nie steruje.
JOINTS = (
    Joint(0, 'left_hip_pitch_joint', -2.4526, 2.7754),
    Joint(1, 'left_hip_roll_joint', -0.4674, 2.1689),
    Joint(2, 'left_hip_yaw_joint', -2.827, 2.827),
    Joint(3, 'left_knee_joint', -0.0873, 2.5303),
    Joint(4, 'left_ankle_pitch_joint', -1.1345, 0.6109),
    Joint(5, 'left_ankle_roll_joint', -0.3491, 0.2967),
    Joint(6, 'right_hip_pitch_joint', -2.4526, 2.7754),
    Joint(7, 'right_hip_roll_joint', -2.1689, 0.4674),
    Joint(8, 'right_hip_yaw_joint', -2.827, 2.827),
    Joint(9, 'right_knee_joint', -0.0873, 2.5303),
    Joint(10, 'right_ankle_pitch_joint', -1.1345, 0.6109),
    Joint(11, 'right_ankle_roll_joint', -0.2967, 0.3491),
    Joint(12, 'waist_yaw_joint', -1.7453, 1.7453),
    Joint(13, 'waist_roll_joint', -0.5236, 0.5236),
    Joint(14, 'waist_pitch_joint', -0.4363, 0.5236),
    Joint(15, 'left_shoulder_pitch_joint', -2.618, 1.833),
    Joint(16, 'left_shoulder_roll_joint', -0.517, 2.494),
    Joint(17, 'left_shoulder_yaw_joint', -2.618, 2.618),
    Joint(18, 'left_elbow_joint', -0.986, 3.071),
    Joint(19, 'left_wrist_roll_joint', -2.618, 2.618),
    Joint(20, 'left_wrist_pitch_joint', -0.576, 0.576),
    Joint(21, 'left_wrist_yaw_joint', -1.22, 1.22),
    Joint(22, 'right_shoulder_pitch_joint', -2.618, 1.833),
    Joint(23, 'right_shoulder_roll_joint', -2.494, 0.517),
    Joint(24, 'right_shoulder_yaw_joint', -2.618, 2.618),
    Joint(25, 'right_elbow_joint', -0.986, 3.071),
    Joint(26, 'right_wrist_roll_joint', -2.618, 2.618),
    Joint(27, 'right_wrist_pitch_joint', -0.576, 0.576),
    Joint(28, 'right_wrist_yaw_joint', -1.22, 1.22),
    Joint(29, 'head_pitch_joint', -0.5236, 0.8378),
    Joint(30, 'head_yaw_joint', -1.7453, 1.7453),
)
JOINT_BY_NAME = {j.name: j for j in JOINTS}
JOINT_BY_SLOT = {j.slot: j for j in JOINTS}

# Przeguby, które arm_sdk przejmuje: ręce 15-28 i głowa 29-30. Talii (12-14) oficjalny przykład H2 nie steruje.
ARM_SLOTS = tuple(range(15, 29))
HEAD_SLOTS = (29, 30)
UPPER_SLOTS = ARM_SLOTS + HEAD_SLOTS
UPPER_NAMES = tuple(JOINT_BY_SLOT[s].name for s in UPPER_SLOTS)

# Wzmocnienia z oficjalnego przykładu (h2_arm_sdk_dds_example): ręce 80 / 1.5, głowa 30 / 1.0.
ARM_KP, ARM_KD = 80.0, 1.5
HEAD_KP, HEAD_KD = 30.0, 1.0

# Kurs: własne cele najwyżej w 50% zakresu URDF (liczone od zera; 0 leży w zakresie każdego przegubu).
# R1 miał 70%; H2 ma cięższe ręce (ok. 6,4 kg, moment na łokciu 5,46 Nm wobec 1,88 Nm w G1).
SAFE_FRACTION = 0.5


def gains(slot):
    return (HEAD_KP, HEAD_KD) if slot in HEAD_SLOTS else (ARM_KP, ARM_KD)


def safe_limits(slot, fraction=SAFE_FRACTION):
    j = JOINT_BY_SLOT[slot]
    return j.lower * fraction, j.upper * fraction


# ---- tryby sterownika ruchu (FSM) [OFF: sport_services_interface, tabela FSM ID] ----------------
FSM_ZERO_TORQUE = 0        # bez kontroli równowagi - robot upada
FSM_DAMP = 1               # tłumienie - robot powoli opada (bez kontroli równowagi)
FSM_LOCKED_STAND = 4       # Locked Standing / Ready - bez kontroli równowagi (robot na suwnicy!)
FSM_WALK_RUN = 601         # Walk/Run Locomotion = LocoClient.Start(); ręce prowadzi sterownik
FSM_STD_LOCO = 701         # Standard Locomotion (ai sport >= 2.5.4.11); ręce NIE prowadzone przez sterownik
FSM_STD_LOCO_OLD = 703     # to samo dla ai sport < 2.5.4.11 (egzemplarz H2 EDU z innego projektu zgłaszał 703) [POM]
FSM_STAND_UP = 802         # wstawanie (ai sport >= 2.5.4.88)
FSM_LIE_DOWN = 803         # kładzenie się

FSM_NAMES = {
    FSM_ZERO_TORQUE: 'zero momentu (robot upada)',
    FSM_DAMP: 'tłumienie (robot opada)',
    FSM_LOCKED_STAND: 'stanie zablokowane (bez równowagi)',
    FSM_WALK_RUN: 'chód/bieg (ręce prowadzi sterownik)',
    FSM_STD_LOCO: 'chód standardowy (ręce wolne)',
    FSM_STD_LOCO_OLD: 'chód standardowy (ręce wolne, starszy firmware)',
    FSM_STAND_UP: 'wstawanie',
    FSM_LIE_DOWN: 'kładzenie się',
}
# SetVelocity działa „w trybie lokomocji” [OFF]; które dokładnie ID - do sprawdzenia na robocie.
WALK_FSMS = frozenset({FSM_WALK_RUN, FSM_STD_LOCO, FSM_STD_LOCO_OLD})
# arm_sdk: przykład SDK przyjmuje 4 i 703; 701 to ten sam tryb w nowszym firmware [OFF].
ARM_SDK_FSMS = frozenset({FSM_LOCKED_STAND, FSM_STD_LOCO, FSM_STD_LOCO_OLD})


def fsm_name(fsm):
    return FSM_NAMES.get(fsm, 'nieznany')


# ---- usługa "sport" (LocoClient) [OFF-kod: h2_loco_api] -----------------------------------------
SPORT_REQUEST = '/api/sport/request'
SPORT_RESPONSE = '/api/sport/response'
API_GET_FSM_ID = 7001
API_GET_FSM_MODE = 7002            # 0 = stoi, 1 = idzie
API_GET_ARM_SDK_STATUS = 7007      # zgoda na rt/arm_sdk
API_GET_AVAILABLE_FSM_IDS = 7008
API_SET_FSM_ID = 7101              # {"data": id}
API_SET_VELOCITY = 7105            # {"velocity": [vx, vy, wz], "duration": s}
API_SET_ARM_SDK_STATUS = 7109      # {"data": true|false}; true wyłącza wbudowaną usługę ramion [OFF]

# ---- usługa "arm" (gotowe gesty) [OFF-kod: h2_arm_action_api; POM 8.12.2026] --------------------
ARM_REQUEST = '/api/arm/request'
ARM_RESPONSE = '/api/arm/response'
ARM_ACTION_STATE = '/arm/action/state'   # JSON {"id", "name", "holding"} [POM]
API_ARM_EXECUTE = 7106                   # {"action_id": n} - format oficjalnego klienta H2 (C++)
API_ARM_LIST = 7107

Gesture = namedtuple('Gesture', 'action_id robot_name label seconds')
# Nazwy po lewej = nazwy usług /h2/gesture/<nazwa> w kursie; robot_name = nazwa zwracana przez API 7107 [POM].
# seconds: czas trwania (machanie i całus zmierzone na H2 [POM], reszta - wartość robocza makiety).
GESTURES = {
    'wave': Gesture(26, 'wave_above_head', 'machanie nad głową', 6.0),
    'wave_low': Gesture(25, 'wave_under_head', 'machanie przy twarzy', 5.0),
    'shake_hand': Gesture(27, 'shake_hand', 'uścisk dłoni', 6.0),
    'high_five': Gesture(18, 'high_five', 'piątka', 4.0),
    'clap': Gesture(17, 'clamp', 'klaskanie', 4.0),
    'hands_up': Gesture(15, 'both_hands_up', 'ręce w górę', 4.0),
    'hug': Gesture(19, 'hug', 'przytulenie', 5.0),
    'kiss': Gesture(11, 'blow_kiss_with_both_hands', 'całus', 3.0),
    'refuse': Gesture(22, 'refuse', 'odmowa', 4.0),
    'right_hand_up': Gesture(23, 'right_hand_up', 'prawa ręka w górę', 4.0),
    'release': Gesture(99, 'release_arm', 'opuść ręce', 1.0),
}
GESTURE_BY_ID = {g.action_id: name for name, g in GESTURES.items()}

# ---- kody odpowiedzi --------------------------------------------------------------------------
CODES = {
    0: 'OK',
    3104: 'brak odpowiedzi w czasie (timeout RPC)',
    3203: 'API nieobsługiwane przez robota',
    3204: 'zły parametr',
    7301: 'stan lokomocji niedostępny',
    7302: 'niepoprawny FSM',
    7400: 'rt/arm_sdk zajęty (ktoś inny steruje rękami)',
    7401: 'ręka trzymana - wyślij gest release (99)',
    7402: 'niepoprawny numer gestu',
    7404: 'ten tryb sterownika nie obsługuje gestów',
}


def code_text(code):
    return CODES.get(int(code), 'kod nieopisany')


# ---- pilot: LowState.wireless_remote (40 B) [OFF: remote_control_data] ---------------------------
# Bajty 0-1 nagłówek, 2-3 przyciski (uint16, bit 0 = najmłodszy), potem floaty lx, rx, ry, L2, ly.
BUTTON_BITS = {
    'R1': 0, 'L1': 1, 'START': 2, 'SELECT': 3, 'R2': 4, 'L2': 5, 'F1': 6, 'F2': 7,
    'A': 8, 'B': 9, 'X': 10, 'Y': 11, 'UP': 12, 'RIGHT': 13, 'DOWN': 14, 'LEFT': 15,
}


def buttons_from_remote(raw):
    """Zbiór nazw wciśniętych przycisków z 40 bajtów wireless_remote (lista intów albo bytes)."""
    if raw is None or len(raw) < 4:
        return set()
    btn = int(raw[2]) | (int(raw[3]) << 8)
    return {name for name, bit in BUTTON_BITS.items() if btn & (1 << bit)}


def remote_with_buttons(names, head=(0x55, 0x51)):
    """40 bajtów wireless_remote z wciśniętymi przyciskami `names` (makieta, testy)."""
    btn = 0
    for n in names:
        btn |= 1 << BUTTON_BITS[n]
    raw = [0] * 40
    raw[0], raw[1] = head
    raw[2], raw[3] = btn & 0xFF, (btn >> 8) & 0xFF
    return raw


# ---- biblioteka póz (W14) ----------------------------------------------------------------------
# Kąty bezwzględne [rad] w konwencji H2.urdf (taka sama jak G1, policzona w innym projekcie LucsRobotics):
#   łokieć 0 = przedramię poziomo do przodu, +1.57 = pionowo w dół, ujemny = przedramię w górę;
#   shoulder_pitch ujemny = ręka do przodu; shoulder_roll lewy dodatni / prawy ujemny = na zewnątrz;
#   head_pitch dodatni = w dół, head_yaw dodatni = w lewo (osie z H2.urdf, sprawdzone obrotem w widżecie 3D).
# Wszystkie pozy mieszczą się w 50% zakresu URDF i są sprawdzone na kolizje w modelu MuJoCo H2
# (docs/qa/h2/h2_verify.md). NIGDY nie były wykonane na prawdziwym robocie.
_ARMS_DOWN = {
    'left_shoulder_pitch_joint': 0.0, 'left_shoulder_roll_joint': 0.15, 'left_shoulder_yaw_joint': 0.0,
    'left_elbow_joint': 1.2, 'left_wrist_roll_joint': 0.0, 'left_wrist_pitch_joint': 0.0,
    'left_wrist_yaw_joint': 0.0,
    'right_shoulder_pitch_joint': 0.0, 'right_shoulder_roll_joint': -0.15, 'right_shoulder_yaw_joint': 0.0,
    'right_elbow_joint': 1.2, 'right_wrist_roll_joint': 0.0, 'right_wrist_pitch_joint': 0.0,
    'right_wrist_yaw_joint': 0.0,
}


def _arms(**changes):
    p = dict(_ARMS_DOWN)
    p.update(changes)
    return p


def _head(pitch=0.0, yaw=0.0):
    return {'head_pitch_joint': pitch, 'head_yaw_joint': yaw}


# Pozy głowy ruszają tylko głową, pozy rąk tylko rękami - reszta zostaje tam, gdzie jest.
POSES = {
    'head_center': _head(),
    'nod': _head(pitch=0.3),
    'look_left': _head(yaw=0.6),
    'look_right': _head(yaw=-0.6),
    'rest': _arms(),
    'hands_front': _arms(left_shoulder_pitch_joint=-0.5, right_shoulder_pitch_joint=-0.5,
                         left_elbow_joint=0.6, right_elbow_joint=0.6),
    'right_hand_up': _arms(right_shoulder_pitch_joint=-0.7, right_shoulder_roll_joint=-0.5,
                           right_elbow_joint=-0.4),
    'left_hand_up': _arms(left_shoulder_pitch_joint=-0.7, left_shoulder_roll_joint=0.5,
                          left_elbow_joint=-0.4),
    'arms_open': _arms(left_shoulder_roll_joint=0.9, right_shoulder_roll_joint=-0.9,
                       left_elbow_joint=0.8, right_elbow_joint=0.8),
}
HEAD_POSES = ('head_center', 'nod', 'look_left', 'look_right')
