"""Discrete PID with feed-forward, derivative-on-measurement and anti-windup."""


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class PID:

    def __init__(self, kp=0.0, ki=0.0, kd=0.0, kff=1.0, i_limit=1.0, out_limit=1.0,
                 d_alpha=0.3):
        """Create a PID.

        kff       : feed-forward gain on the reference (u_ff = kff * ref)
        i_limit   : clamp for the integral contribution (same units as output)
        out_limit : symmetric output saturation
        d_alpha   : low-pass factor for the derivative term (1 = no filtering)
        """
        self.kp, self.ki, self.kd, self.kff = kp, ki, kd, kff
        self.i_limit, self.out_limit, self.d_alpha = i_limit, out_limit, d_alpha
        self.reset()

    def reset(self):
        self.i_term = 0.0
        self.d_term = 0.0
        self.prev_meas = None

    def step(self, ref, meas, dt):
        """Return (command, error)."""
        error = ref - meas
        if dt <= 0.0:
            return clamp(self.kff * ref, -self.out_limit, self.out_limit), error

        # Derivative on measurement avoids a kick when the reference steps.
        if self.prev_meas is not None:
            d_raw = -(meas - self.prev_meas) / dt
            self.d_term += self.d_alpha * (d_raw - self.d_term)
        self.prev_meas = meas

        i_candidate = clamp(self.i_term + self.ki * error * dt, -self.i_limit, self.i_limit)
        u_unsat = self.kff * ref + self.kp * error + i_candidate + self.kd * self.d_term
        u = clamp(u_unsat, -self.out_limit, self.out_limit)

        # Conditional integration: only integrate when not saturated, or when the
        # error would pull the output back out of saturation.
        saturated_high = u_unsat > self.out_limit
        saturated_low = u_unsat < -self.out_limit
        if not (saturated_high and error > 0.0) and not (saturated_low and error < 0.0):
            self.i_term = i_candidate

        return u, error
