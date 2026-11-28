"""Toy robot physics and state machines for the simulator.

Not a faithful dynamics model: just enough to make telemetry look like the
real robot (level when idle, tipping to nose-down, a PID-stabilised nose-down
balance whose quality depends on ``nd.kp/ki/kd``, exit sweep, self-right) so
that closed-loop experiments and parameter sweeps give meaningful differences.
"""

from __future__ import annotations

import math
import random
from typing import Callable

from ..protocol import Status
from ..schema import Schema
from .params import ParamStore

DT = 0.01  # 100 Hz control tick

# Plant constants for the nose-down inverted pendulum (error e = pitch - setpoint).
UNSTABLE_GAIN = 8.0  # e'' grows with +A*e
CONTROL_GAIN = 20.0  # arm offset effect on e''
DAMPING = 0.6
BIAS = 0.25  # constant disturbance -> needs integral action
PROCESS_NOISE = 0.8


class RobotModel:
    """Modes, state machines and a pitch/arm model advanced at 100 Hz."""

    def __init__(
        self,
        schema: Schema,
        params: ParamStore,
        rng: random.Random,
        on_event: Callable[[str, float, float, str], None],
        on_log: Callable[[str, str], None],
    ) -> None:
        self.schema = schema
        self.params = params
        self.rng = rng
        self.on_event = on_event
        self.on_log = on_log
        self.M = {name: value for value, name in schema.enums.get("mode", {}).items()}
        self.mode = self.M.get("idle", 0)
        self.state_ms = 0  # time in current mode
        self.pitch = 0.02
        self.pitch_rate = 0.0
        self.arm_pos = [0.0, 0.0]
        self.arm_vel = [0.0, 0.0]
        self.arm_tgt = [0.0, 0.0]
        self.arm_tau = [0.0, 0.0]
        self.arm_override: tuple[float, float] | None = None
        self.arm_offset = (0.0, 0.0)  # ACT_BALANCE_ARM_OFFSET
        self.motors_enabled = False
        self.temps = [28.0, 27.5]
        self.drive = [0.0, 0.0]
        self.drive_cmd = [0.0, 0.0]
        self.drive_override = False
        self.estopped = False
        self.upside_down = False
        self.confirm = 0
        self.pid_i = 0.0
        self.bal_err = 0.0
        self.bal_out = 0.0
        self.ramp = 0.0
        self.exit_start = (0.0, 0.0)

    # ---- helpers --------------------------------------------------------------
    def p(self, name: str) -> float:
        return self.params.get(name)

    def mode_name(self, mode: int | None = None) -> str:
        return str(self.schema.mode_name(self.mode if mode is None else mode))

    def set_mode(self, name: str, why: str = "") -> None:
        new = self.M[name]
        if new == self.mode:
            return
        old = self.mode
        self.mode = new
        self.state_ms = 0
        self.on_event("mode_change", float(old), float(new), "")
        if why:
            self.on_log("NoseDown" if name.startswith("nd_") or self.mode_name(old).startswith("nd_") else "Mode", why)

    @property
    def busy(self) -> bool:
        """A state machine is running."""
        return self.mode_name() not in ("idle", "estop", "ota")

    def enable_motors(self) -> None:
        if not self.motors_enabled:
            self.motors_enabled = True
            self.arm_tgt = list(self.arm_pos)
            self.on_event("motor_init", 127.0, 0.0, "")
            self.on_event("motor_init", 126.0, 0.0, "")

    def motors_off(self) -> None:
        self.motors_enabled = False
        self.arm_override = None

    # ---- commands (return a Status) ---------------------------------------------
    def start_balance(self) -> int:
        if self.estopped:
            return Status.ESTOPPED
        name = self.mode_name()
        if name in ("nd_tipping", "nd_balancing", "nd_self_right"):
            return Status.OK
        if name != "idle":
            return Status.BUSY
        self.enable_motors()
        self.arm_override = None
        self.confirm = 0
        if self.upside_down:
            self.set_mode("nd_self_right", "Starting from upside-down -- self-righting first")
        else:
            self.set_mode("nd_tipping", "Starting -- tipping forward (arms only)")
        return Status.OK

    def stop_balance(self) -> int:
        if self.estopped:
            return Status.ESTOPPED
        name = self.mode_name()
        if name in ("nd_balancing", "nd_tipping", "nd_self_right"):
            nl, nr = self._nominal()
            self.exit_start = (nl, nr) if name == "nd_balancing" else tuple(self.arm_tgt)  # type: ignore[assignment]
            self.pid_i = 0.0
            self.set_mode("nd_exiting", f"Exiting -- sweeping arms to Front (ramp was {self.ramp * 100:.0f}%)")
        return Status.OK

    def self_right(self) -> int:
        if self.estopped:
            return Status.ESTOPPED
        if self.mode_name() != "idle":
            return Status.BUSY
        self.enable_motors()
        self.set_mode("self_right_prep", "Starting -- arms to prep (-1.79)")
        return Status.OK

    def arms_home(self) -> int:
        if self.estopped:
            return Status.ESTOPPED
        self.arm_override = None
        if self.mode_name() == "idle":
            self.enable_motors()
            self.arm_tgt = [0.0, 0.0]
        return Status.OK

    def abort(self, reason: str) -> None:
        """Input lost / released: abort state machines and stop the arm motors (slack)."""
        if self.busy:
            self.on_log("NoseDown", f"Aborted -- {reason}")
            self.set_mode("idle")
        self.motors_off()
        self.drive_cmd = [0.0, 0.0]
        self.drive_override = False
        self.pid_i = self.ramp = 0.0

    def estop(self) -> None:
        self.estopped = True
        self.motors_off()
        self.drive_cmd = [0.0, 0.0]
        self.drive_override = False
        self.pid_i = self.ramp = 0.0
        self.set_mode("estop")

    def clear_estop(self) -> None:
        if self.estopped:
            self.estopped = False
            self.set_mode("idle")

    # ---- physics ----------------------------------------------------------------
    def _nominal(self) -> tuple[float, float]:
        tl, tr = self.p("nd.tip_l"), self.p("nd.tip_r")
        bl, br = self.p("nd.bal_l") + self.arm_offset[0], self.p("nd.bal_r") + self.arm_offset[1]
        return tl + (bl - tl) * self.ramp, tr + (br - tr) * self.ramp

    def _relax_pitch(self, target: float, tau: float) -> None:
        new = self.pitch + (target - self.pitch) * min(1.0, DT / tau) + self.rng.gauss(0, 0.002)
        self.pitch_rate = (new - self.pitch) / DT
        self.pitch = new

    def step(self) -> None:
        """Advance one 10 ms tick."""
        self.state_ms += 10
        name = self.mode_name()
        handler = getattr(self, f"_step_{name}", None)
        if handler is not None:
            handler()
        else:
            self._relax_pitch(0.02 if not self.upside_down else -3.1, 0.4)
            if self.arm_override is not None and self.motors_enabled:
                self.arm_tgt = list(self.arm_override)
        self._step_arms()
        self._step_drive()
        self._step_thermal()

    def _step_nd_self_right(self) -> None:
        if self.state_ms < 500:
            self.arm_tgt = [-1.79, -1.79]
        elif self.state_ms < 1300:
            self.arm_tgt = [0.5, 0.5]
            self._relax_pitch(0.0, 0.2)
        else:
            self.upside_down = False
            self.confirm = 0
            self.set_mode("nd_tipping", "Self-right complete -- now tipping forward (arms only)")

    def _step_self_right_prep(self) -> None:
        self.arm_tgt = [-1.79, -1.79]
        self._relax_pitch(self.pitch, 1.0)
        if self.state_ms >= 500:
            self.set_mode("self_right_push", "Pushing -- arms to 0.50 (arms only)")

    def _step_self_right_push(self) -> None:
        self.arm_tgt = [0.5, 0.5]
        self._relax_pitch(0.0, 0.2)
        if self.state_ms >= 800:
            self.upside_down = False
            self.arm_tgt = [0.0, 0.0]
            self.set_mode("idle", "Done -- arms to Front, back to idle")

    def _step_nd_tipping(self) -> None:
        self.arm_tgt = [self.p("nd.tip_l"), self.p("nd.tip_r")]
        progress = min(1.0, max(0.0, (self.state_ms - 200) / 700.0))
        self._relax_pitch(self.p("nd.setpoint") * 1.02 * progress, 0.15)
        nose_down_deg = -math.degrees(self.pitch)
        if self.state_ms < 800:
            return
        if nose_down_deg > self.p("nd.engage_deg"):
            self.confirm += 1
            if self.confirm >= 10:
                self.ramp = 0.0
                self.pid_i = 0.0
                self.on_event("balance_engaged", self.pitch, 0.0, "")
                self.set_mode("nd_balancing", f"Pitch {nose_down_deg:.1f} deg confirmed -- PID engaged, ramping arms slowly")
                return
        else:
            self.confirm = 0
        if self.state_ms >= self.p("nd.tip_timeout_ms"):
            self.on_event("tip_timeout", self.pitch, 0.0, "")
            self.arm_tgt = [0.0, 0.0]
            self.set_mode("idle", f"Timeout -- aborting, pitch was {nose_down_deg:.1f} deg")

    def _step_nd_balancing(self) -> None:
        sp = self.p("nd.setpoint")
        nose_down_deg = -math.degrees(self.pitch)
        if nose_down_deg < self.p("nd.lost_deg"):
            self.on_event("balance_lost", self.pitch, 0.0, "")
            self.confirm = 0
            self.ramp = self.pid_i = self.bal_err = self.bal_out = 0.0
            self.set_mode("nd_tipping", f"Lost balance (noseDown={nose_down_deg:.1f} deg) -- re-entering tipping")
            return
        err = sp - self.pitch
        if abs(math.degrees(err)) < 15.0 and self.p("nd.ramp_ms") > 0:
            self.ramp = min(1.0, self.ramp + 10.0 / self.p("nd.ramp_ms"))
        lim_i = self.p("nd.i_limit")
        self.pid_i = max(-lim_i, min(lim_i, self.pid_i + err * DT))
        u = self.p("nd.kp") * err + self.p("nd.ki") * self.pid_i + self.p("nd.kd") * (-self.pitch_rate)
        lim = self.p("nd.out_limit")
        u = max(-lim, min(lim, u))
        self.bal_err, self.bal_out = err, u
        # Gain-scheduled offset distribution (as in the firmware).
        nl, nr = self._nominal()
        sens = -math.cos(-(nl + math.pi)) - math.cos(-(nr + math.pi))
        max_off = self.p("nd.max_arm_offset")
        off = max(-max_off, min(max_off, u / sens)) if abs(sens) > 0.2 else 0.0
        self.arm_tgt = [nl + off, nr + off]
        # Plant (e = pitch - setpoint): e'' = A e + B u - C e' + bias + noise.
        # With u = -kp e - kd e' + ki I this is stable when B * kp > A.
        # The arms realise the command with lag, so the effective control comes from
        # measured positions (high gains oscillate, as on the real robot).
        e = self.pitch - sp
        realised = ((self.arm_pos[0] - nl) + (self.arm_pos[1] - nr)) / 2.0
        u_eff = realised * sens if self.motors_enabled else 0.0
        acc = UNSTABLE_GAIN * e + CONTROL_GAIN * u_eff - DAMPING * self.pitch_rate + BIAS
        acc += self.rng.gauss(0, PROCESS_NOISE)
        self.pitch_rate += acc * DT
        self.pitch += self.pitch_rate * DT
        if self.pitch < -2.9:
            self.pitch, self.pitch_rate = -2.9, 0.0

    def _step_nd_exiting(self) -> None:
        exit_ms = 1200.0
        prog = min(1.0, self.state_ms / exit_ms)
        if prog < 0.5:
            t = prog * 2
            self.arm_tgt = [s + (-1.79 - s) * t for s in self.exit_start]
        else:
            t = (prog - 0.5) * 2
            self.arm_tgt = [-1.79 + 1.79 * t] * 2
        self._relax_pitch(0.02, 0.35)
        self.bal_err = self.bal_out = 0.0
        if prog >= 1.0:
            self.ramp = 0.0
            self.arm_tgt = [0.0, 0.0]
            self.set_mode("idle", "Exit complete -- back to idle")

    def _step_estop(self) -> None:
        self._relax_pitch(0.02 if self.pitch > -1.0 else self.pitch, 0.8)

    def _step_ota(self) -> None:
        self._relax_pitch(self.pitch, 1.0)

    def _step_arms(self) -> None:
        for i in range(2):
            if self.motors_enabled:
                vel = max(-8.0, min(8.0, (self.arm_tgt[i] - self.arm_pos[i]) / 0.08))
                tau = 2.5 * (self.arm_tgt[i] - self.arm_pos[i]) - 0.3 * vel + 1.2 * math.sin(self.arm_pos[i])
            else:
                vel = self.arm_vel[i] * 0.8
                tau = 0.0
                self.arm_tgt[i] = self.arm_pos[i]
            self.arm_vel[i] = vel + self.rng.gauss(0, 0.01)
            self.arm_pos[i] += vel * DT
            self.arm_tau[i] = tau + self.rng.gauss(0, 0.02)

    def _step_drive(self) -> None:
        a = self.p("drive.smoothing")
        for i in range(2):
            self.drive[i] += (self.drive_cmd[i] - self.drive[i]) * a

    def _step_thermal(self) -> None:
        for i in range(2):
            self.temps[i] += DT * (0.02 * self.arm_tau[i] ** 2 - 0.01 * (self.temps[i] - 28.0))
