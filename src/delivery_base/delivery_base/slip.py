"""Direction-independent, normalized longitudinal slip. SI units throughout."""
import math

SCHEMA = "wheel-direction-v2"
MIN_SPEED = 0.05
MAX_BETA = 0.55


def wheel_label(wheel, ground, threshold=MIN_SPEED):
    """Positive for traction, negative for braking, either direction.

    A locked wheel or opposite signs have no unique finite ratio. Keep the
    measured speeds in the CSV but exclude that channel from regression.
    """
    if abs(wheel) < threshold or wheel * ground < 0:
        return 0.0, False
    return (abs(wheel) - abs(ground)) / max(abs(wheel), abs(ground)), True


def slip_gain(s):
    """Ground / wheel ratio where valid, including complete spin (s=1)."""
    if not -1.0 < s <= 1.0:
        raise ValueError("slip outside (-1, 1]")
    return 1.0 - s if s >= 0 else 1.0 / (1.0 + s)


def bounded_gain(wheel, s):
    """Online estimate only. Limit braking amplification, ignore untrained low speeds."""
    return slip_gain(max(-0.5, min(1.0, s))) if abs(wheel) >= MIN_SPEED else 1.0


def wheel_command(desired, measured, gain):
    """Do not boost a reversal or extrapolate through the singularity at spin."""
    if desired * measured <= 0 or abs(desired) < MIN_SPEED:
        return desired
    return desired / max(0.25, gain)


def beta_label(vx, vy, threshold=MIN_SPEED):
    if abs(vx) < threshold:
        return 0.0, False
    beta = math.atan(vy / vx)
    return beta, abs(beta) <= MAX_BETA
