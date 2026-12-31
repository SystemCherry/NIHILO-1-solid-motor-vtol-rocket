"""Realistic hardware servo & linkage dynamics (AeroVECTOR + Kukovic real-flight lessons):
- 2nd-order electromechanical spring-damper with step-size load scaling
- Digital PWM transport delay + asynchronous MCU-to-PWM phase jitter
- Angular encoder/PWM resolution quantization
- Mechanical linkage backlash / hysteresis deadband
- Battery bus voltage sag scaling max speed/torque"""

from collections import deque
from .environment import clamp


class HardwareServoModel:
    """Realistic loaded HV brushless servo + mechanical linkage."""

    def __init__(
        self,
        x0: float,
        wn: float,
        zeta: float,
        vmax: float,
        amax: float,
        delay_steps: int,
        resolution: float = 0.0,
        backlash_half: float = 0.0,
        pwm_period_s: float = 0.003,
    ):
        self.x_motor = x0      # Internal servo spline position
        self.x_load = x0       # Output linkage position after mechanical backlash!
        self.v = 0.0
        self.wn = wn
        self.zeta = zeta
        self.vmax = vmax
        self.amax = amax
        self.resolution = resolution
        self.backlash_half = abs(backlash_half)
        self.pwm_period_s = pwm_period_s
        self.pwm_timer = 0.0
        self.latched_cmd = x0
        self.buf = deque([x0] * max(1, delay_steps + 1), maxlen=max(1, delay_steps + 1))

    def step(self, cmd: float, dt: float, lo: float, hi: float, vbat_scale: float = 1.0) -> float:
        # Asynchronous 333 Hz / 200 Hz PWM latch + resolution quantization
        self.pwm_timer += dt
        if self.pwm_timer >= self.pwm_period_s:
            self.pwm_timer -= self.pwm_period_s
            q_cmd = round(cmd / self.resolution) * self.resolution if self.resolution > 1e-9 else cmd
            self.latched_cmd = clamp(q_cmd, lo, hi)

        self.buf.append(self.latched_cmd)
        u = self.buf[0]

        # Voltage-scaled speed & acceleration (LiPo sag slows servos slightly!)
        vs = clamp(vbat_scale, 0.70, 1.10)
        vmax_eff = self.vmax * vs
        amax_eff = self.amax * vs

        # Subtle step-size load softening (large rapid slews under plume load have slightly lower effective wn)
        err = u - self.x_motor
        wn_eff = self.wn * (1.0 / (1.0 + 0.015 * abs(err)))

        a = clamp(wn_eff * wn_eff * err - 2.0 * self.zeta * wn_eff * self.v, -amax_eff, amax_eff)
        self.v = clamp(self.v + a * dt, -vmax_eff, vmax_eff)
        self.x_motor += self.v * dt

        if self.x_motor < lo:
            self.x_motor = lo
            self.v = max(0.0, self.v)
        elif self.x_motor > hi:
            self.x_motor = hi
            self.v = min(0.0, self.v)

        # Mechanical linkage backlash (hysteresis deadband of width 2 * backlash_half)
        if self.backlash_half > 0.0:
            if self.x_motor > self.x_load + self.backlash_half:
                self.x_load = self.x_motor - self.backlash_half
            elif self.x_motor < self.x_load - self.backlash_half:
                self.x_load = self.x_motor + self.backlash_half
        else:
            self.x_load = self.x_motor

        return clamp(self.x_load, lo, hi)
