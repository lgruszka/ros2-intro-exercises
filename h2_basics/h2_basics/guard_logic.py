"""Logika strażnika H2 bez ROS: wszystkie bezpieczniki w jednym miejscu, testowane zwykłym pytest.

Węzeł `h2_guard` tylko podłącza tę logikę do tematów ROS 2. Kod kursanta nigdy nie mówi do robota
bezpośrednio: wysyła /cmd_vel, woła usługi gestów i podaje cele rąk, a o tym, co trafi do robota,
decyduje ta logika.

VelocityGate - chód (/cmd_vel -> SetVelocity 7105):
  - limity prędkości i przyspieszenia, cisza na /cmd_vel > cmd_timeout_s -> zero;
  - czuwak: ruch tylko przy trzymanym przycisku pilota (deadman='remote'); deadman='off' wyłącza
    tę ochronę (pokazane w kursie, ale tylko do symulacji i makiety);
  - chód tylko w trybach lokomocji (601/701/703) i tylko, gdy ręce są wolne;
  - po zatrzymaniu kilka komend zerowych i CISZA: pilot i API działają na robocie równocześnie [OFF],
    więc strażnik nie zasypuje robota zerami, kiedy operator steruje drążkami.
ArmGate - ręce i głowa przez arm_sdk (rt/arm_sdk, waga w motor_cmd[31]):
  - przejęcie tylko w FSM 4/701/703, przy zgodzie arm_sdk, świeżym /lowstate, chłodnych i sprawnych
    napędach, gdy robot nie idzie, nie wykonuje gestu i nikt inny nie nadaje na rt/arm_sdk;
  - cele przycięte do 50% zakresu URDF (poszerzone o pozę zmierzoną przy przejęciu), ruch kosinusowy
    z limitem prędkości (ręce 0,5 rad/s, głowa 0,8 rad/s);
  - przerwanie przy uchybie stawu > 0,35 rad, zmianie pochylenia > 5°, napędzie > 70 °C, błędzie
    silnika albo nieświeżym /lowstate (progi z prób ramion H2 w innym projekcie LucsRobotics);
  - oddanie: powrót do pozy z przejęcia, rampa wagi do 0, potem ramki z wagą 0 przez tail_s i cisza.
    Brak ramek NIE zeruje wagi w sterowniku robota [POM, G1] - dlatego ogon z zerami.
"""
import math

from h2_basics import h2_spec as S


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def _approach(cur, target, max_step):
    return cur + clamp(target - cur, -max_step, max_step)


class VelocityGate:
    """Decyduje, co strażnik wysyła jako SetVelocity. Czas `now` w sekundach (monotoniczny)."""

    def __init__(self, max_vx=0.3, max_vx_back=0.2, max_vy=0.15, max_wz=0.4, acc_lin=0.5, acc_ang=1.0,
                 cmd_timeout_s=0.5, deadman='remote', deadman_button='R1', stop_burst=3, walk_hold_s=1.0):
        if deadman not in ('remote', 'off'):
            raise ValueError("deadman: 'remote' albo 'off'")
        if deadman_button not in S.BUTTON_BITS:
            raise ValueError(f'nieznany przycisk pilota: {deadman_button}')
        self.max_vx, self.max_vx_back, self.max_vy, self.max_wz = max_vx, max_vx_back, max_vy, max_wz
        self.acc_lin, self.acc_ang = acc_lin, acc_ang
        self.cmd_timeout_s = cmd_timeout_s
        self.deadman, self.deadman_button = deadman, deadman_button
        self.stop_burst = stop_burst
        self.walk_hold_s = walk_hold_s
        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_time = None
        self.out = [0.0, 0.0, 0.0]
        self.zeros_left = 0
        self.last_moving = None
        self.reason = ''

    def on_cmd(self, vx, vy, wz, now):
        self.cmd = (float(vx), float(vy), float(wz))
        self.cmd_time = now

    def stop(self):
        """Natychmiastowe zero (usługa /h2/stop): skasuj komendę, wyślij serię zer."""
        self.cmd, self.cmd_time = (0.0, 0.0, 0.0), None
        self.out = [0.0, 0.0, 0.0]
        self.zeros_left = self.stop_burst

    def deadman_ok(self, buttons):
        return self.deadman == 'off' or self.deadman_button in buttons

    def walking_recently(self, now):
        return self.last_moving is not None and now - self.last_moving < self.walk_hold_s

    def limited(self, vx, vy, wz):
        return (clamp(vx, -self.max_vx_back, self.max_vx), clamp(vy, -self.max_vy, self.max_vy),
                clamp(wz, -self.max_wz, self.max_wz))

    def step(self, now, dt, fsm, buttons, arms_busy):
        """Zwraca (wyślij?, (vx, vy, wz)). `reason` = dlaczego robot nie dostał żądanej prędkości."""
        fresh = self.cmd_time is not None and now - self.cmd_time <= self.cmd_timeout_s
        want = self.limited(*self.cmd) if fresh else (0.0, 0.0, 0.0)
        wants_motion = any(abs(v) > 1e-6 for v in want)
        reason = ''
        if wants_motion:
            if fsm not in S.WALK_FSMS:
                reason = f'FSM {fsm} ({S.fsm_name(fsm)}): chód z kodu tylko w 601/701/703'
            elif arms_busy:
                reason = 'ręce zajęte (arm_sdk albo gest): najpierw oddaj ręce'
            elif not self.deadman_ok(buttons):
                reason = f'czuwak puszczony: trzymaj {self.deadman_button} na pilocie'
        self.reason = reason
        if reason:
            if any(abs(v) > 1e-6 for v in self.out):
                self.zeros_left = self.stop_burst
            self.out = [0.0, 0.0, 0.0]          # blokada = natychmiastowe zero, bez rampy
        else:
            self.out[0] = _approach(self.out[0], want[0], self.acc_lin * dt)
            self.out[1] = _approach(self.out[1], want[1], self.acc_lin * dt)
            self.out[2] = _approach(self.out[2], want[2], self.acc_ang * dt)
        moving = any(abs(v) > 1e-6 for v in self.out)
        if moving:
            self.last_moving = now
            self.zeros_left = self.stop_burst
            return True, tuple(self.out)
        if self.zeros_left > 0:
            self.zeros_left -= 1
            return True, (0.0, 0.0, 0.0)
        return False, (0.0, 0.0, 0.0)


# ---- ręce i głowa ----------------------------------------------------------------------------------
FREE, TAKING, HELD, RETURNING, RELEASING, TAIL = 'wolne', 'przejmowanie', 'trzymane', 'powrót', 'oddawanie', 'ogon'


def cosine(s):
    s = clamp(s, 0.0, 1.0)
    return 0.5 - 0.5 * math.cos(math.pi * s)


class ArmContext:
    """Migawka stanu robota potrzebna ArmGate (wypełnia ją węzeł z /lowstate i odpowiedzi usług)."""

    def __init__(self, fsm=None, arm_sdk_status=None, lowstate_age=1e9, q=None, temps=None, faults=None,
                 rpy=(0.0, 0.0, 0.0), walking=False, gesture_busy=False, foreign_arm_sdk=False):
        self.fsm = fsm
        self.arm_sdk_status = arm_sdk_status
        self.lowstate_age = lowstate_age
        self.q = q or {}                 # slot -> zmierzony kąt
        self.temps = temps or {}         # slot -> temperatura [°C]
        self.faults = faults or {}       # slot -> motorstate (0 = OK)
        self.rpy = rpy
        self.walking = walking
        self.gesture_busy = gesture_busy
        self.foreign_arm_sdk = foreign_arm_sdk


class ArmGate:
    def __init__(self, rate_hz=50.0, ramp_up_s=0.5, release_s=1.5, abort_release_s=1.0, tail_s=0.5,
                 max_speed=0.5, head_max_speed=0.8, min_move_s=1.0, safe_fraction=S.SAFE_FRACTION,
                 max_track_err=0.35, max_tilt_deg=5.0, max_temp_c=70.0, stale_s=0.2,
                 allowed_fsms=S.ARM_SDK_FSMS):
        self.dt = 1.0 / rate_hz
        self.ramp_up_s, self.release_s, self.abort_release_s, self.tail_s = ramp_up_s, release_s, \
            abort_release_s, tail_s
        self.max_speed, self.head_max_speed, self.min_move_s = max_speed, head_max_speed, min_move_s
        self.safe_fraction = safe_fraction
        self.max_track_err, self.max_tilt = max_track_err, math.radians(max_tilt_deg)
        self.max_temp_c, self.stale_s = max_temp_c, stale_s
        self.allowed_fsms = frozenset(allowed_fsms)
        self.state = FREE
        self.weight = 0.0
        self.q_cmd = {}
        self.seed = {}
        self.limits = {}
        self.move = None                 # (t0, duration, q_from, q_to)
        self.phase_t0 = 0.0
        self.weight_from = 0.0
        self.rpy0 = (0.0, 0.0)
        self.reason = ''
        self.log = []                    # komunikaty dla węzła (lista, opróżniana przez węzeł)

    # -- pomocnicze --
    @property
    def busy(self):
        return self.state != FREE

    def _say(self, text):
        self.log.append(text)

    def enable_problem(self, ctx):
        """Pusty tekst = wolno przejąć ręce. Każdy warunek ma swój komunikat dla kursanta."""
        if self.state != FREE:
            return f'ręce już w stanie: {self.state}'
        if ctx.lowstate_age > self.stale_s:
            return 'brak świeżego /lowstate (robot niepołączony?)'
        if ctx.fsm not in self.allowed_fsms:
            return (f'FSM {ctx.fsm} ({S.fsm_name(ctx.fsm)}): arm_sdk tylko w '
                    f'{sorted(self.allowed_fsms)} - postaw robota (L2+↑ na suwnicy)')
        if ctx.arm_sdk_status is False:
            return 'zgoda arm_sdk wyłączona (API 7007 = false)'
        if ctx.walking:
            return 'robot przed chwilą szedł: odczekaj, aż stanie'
        if ctx.gesture_busy:
            return 'trwa gest Unitree (usługa arm trzyma ręce)'
        if ctx.foreign_arm_sdk:
            return 'ktoś inny nadaje na /arm_sdk: dwóch nadawców = drgania i buczenie silników'
        missing = [s for s in S.UPPER_SLOTS if s not in ctx.q]
        if missing:
            return f'brak pozycji przegubów {missing[:3]}...'
        hot = [s for s in S.UPPER_SLOTS if ctx.temps.get(s, 0.0) > self.max_temp_c]
        if hot:
            return f'napęd {S.JOINT_BY_SLOT[hot[0]].name} cieplejszy niż {self.max_temp_c:.0f} °C'
        bad = [s for s in S.UPPER_SLOTS if ctx.faults.get(s, 0)]
        if bad:
            return f'błąd silnika {S.JOINT_BY_SLOT[bad[0]].name} (motorstate {ctx.faults[bad[0]]})'
        return ''

    def _effective_limits(self, seed):
        limits = {}
        for s in S.UPPER_SLOTS:
            lo, hi = S.safe_limits(s, self.safe_fraction)
            limits[s] = (min(lo, seed[s]), max(hi, seed[s]))
        return limits

    # -- polecenia --
    def request_enable(self, now, ctx):
        problem = self.enable_problem(ctx)
        if problem:
            self.reason = problem
            return False, problem
        self.seed = {s: float(ctx.q[s]) for s in S.UPPER_SLOTS}
        self.q_cmd = dict(self.seed)
        self.limits = self._effective_limits(self.seed)
        self.rpy0 = (ctx.rpy[0], ctx.rpy[1])
        self.state, self.phase_t0, self.weight = TAKING, now, 0.0
        self.move = None
        self.reason = ''
        self._say('przejmuję ręce i głowę: rampa wagi 0 -> 1, cele = zmierzona poza')
        return True, 'przejmuję ręce (rampa wagi)'

    def request_release(self, now, reason='na prośbę', abort=False):
        if self.state in (FREE, RELEASING, TAIL):
            return False, f'ręce w stanie: {self.state}'
        if abort or self.state == TAKING:
            self._start_ramp_down(now, self.abort_release_s if abort else self.release_s, reason)
        else:
            self._plan_move(now, self.seed)
            self.state = RETURNING
            self._say(f'oddaję ręce ({reason}): powrót do pozy z przejęcia, potem rampa wagi')
        return True, 'oddaję ręce'

    def set_goal(self, now, targets):
        """targets: {slot: kąt}. Zwraca (ok, komunikat). Przeguby spoza celu zostają na swoim miejscu."""
        if self.state != HELD:
            return False, f'najpierw przejmij ręce (/h2/arm/enable), stan: {self.state}'
        goal = dict(self._current_target())
        clipped = []
        for slot, q in targets.items():
            if slot not in S.UPPER_SLOTS:
                return False, f'slot {slot} nie należy do rąk ani głowy'
            if not math.isfinite(q):
                return False, f'{S.JOINT_BY_SLOT[slot].name}: kąt nie jest liczbą'
            lo, hi = self.limits[slot]
            qc = clamp(q, lo, hi)
            if abs(qc - q) > 1e-6:
                clipped.append(f'{S.JOINT_BY_SLOT[slot].name} {q:+.2f} -> {qc:+.2f}')
            goal[slot] = qc
        dur = self._plan_move(now, goal)
        msg = f'ruch {dur:.1f} s'
        if clipped:
            msg += '; przycięte do zakresu bezpiecznego: ' + ', '.join(clipped)
        return True, msg

    # -- planowanie ruchu --
    def _speed(self, slot):
        return self.head_max_speed if slot in S.HEAD_SLOTS else self.max_speed

    def _current_target(self):
        return self.move[3] if self.move else self.q_cmd

    def _plan_move(self, now, goal):
        q_from = dict(self.q_cmd)
        need = max(abs(goal[s] - q_from[s]) / self._speed(s) for s in S.UPPER_SLOTS)
        duration = max(self.min_move_s, 1.05 * (math.pi / 2.0) * need)   # szczyt prędkości kosinusa = pi/2 * średnia
        self.move = (now, duration, q_from, dict(goal))
        return duration

    def _sample_move(self, now):
        t0, duration, q_from, q_to = self.move
        a = cosine((now - t0) / duration)
        self.q_cmd = {s: q_from[s] + (q_to[s] - q_from[s]) * a for s in S.UPPER_SLOTS}
        return now - t0 >= duration

    def _start_ramp_down(self, now, duration, reason):
        self.state, self.phase_t0, self.weight_from = RELEASING, now, self.weight
        self.release_duration = max(duration * self.weight_from, self.dt)
        self.move = None
        self._say(f'oddaję ręce ({reason}): rampa wagi {self.weight_from:.2f} -> 0')

    # -- bezpieczniki w trakcie trzymania --
    def safety_problem(self, ctx):
        if ctx.lowstate_age > self.stale_s:
            return f'/lowstate nieświeży ({ctx.lowstate_age:.2f} s)'
        if ctx.fsm is not None and ctx.fsm not in self.allowed_fsms:
            return f'robot zmienił tryb na {ctx.fsm} ({S.fsm_name(ctx.fsm)})'
        for s in S.UPPER_SLOTS:
            if ctx.faults.get(s, 0):
                return f'błąd silnika {S.JOINT_BY_SLOT[s].name}'
            if ctx.temps.get(s, 0.0) > self.max_temp_c:
                return f'{S.JOINT_BY_SLOT[s].name} cieplejszy niż {self.max_temp_c:.0f} °C'
        if self.weight > 0.9:
            for s in S.UPPER_SLOTS:
                if s in ctx.q and abs(ctx.q[s] - self.q_cmd[s]) > self.max_track_err:
                    return (f'uchyb {S.JOINT_BY_SLOT[s].name} {abs(ctx.q[s] - self.q_cmd[s]):.2f} rad '
                            f'(> {self.max_track_err}) - przeszkoda albo kolizja?')
        tilt = max(abs(ctx.rpy[0] - self.rpy0[0]), abs(ctx.rpy[1] - self.rpy0[1]))
        if tilt > self.max_tilt:
            return f'korpus pochylił się o {math.degrees(tilt):.1f}°'
        return ''

    # -- krok pętli (rate_hz) --
    def step(self, now, ctx):
        """Zwraca (waga, {slot: cel}) do wysłania albo None (nic nie wysyłać)."""
        if self.state == FREE:
            return None
        if self.state in (TAKING, HELD, RETURNING):
            problem = self.safety_problem(ctx)
            if problem:
                self.reason = problem
                self._say(f'STOP: {problem}')
                self._start_ramp_down(now, self.abort_release_s, problem)
        if self.state == TAKING:
            self.weight = clamp((now - self.phase_t0) / self.ramp_up_s, 0.0, 1.0)
            if self.weight >= 1.0:
                self.state = HELD
                self._say('ręce przejęte (waga 1.0)')
        elif self.state == HELD:
            if self.move and self._sample_move(now):
                self.q_cmd = dict(self.move[3])
                self.move = None
        elif self.state == RETURNING:
            if self._sample_move(now):
                self.q_cmd = dict(self.seed)
                self._start_ramp_down(now, self.release_s, 'po powrocie do pozy z przejęcia')
        elif self.state == RELEASING:
            s = (now - self.phase_t0) / self.release_duration
            self.weight = clamp(self.weight_from * (1.0 - s), 0.0, 1.0)
            if self.weight <= 0.0:
                self.state, self.phase_t0 = TAIL, now
        elif self.state == TAIL:
            self.weight = 0.0
            if now - self.phase_t0 >= self.tail_s:
                self.state = FREE
                self._say('ręce oddane sterownikowi robota (ostatnie ramki z wagą 0 wysłane)')
                return (0.0, dict(self.q_cmd))
        return (self.weight, dict(self.q_cmd))
