"""Continuous flight patterns (circle, sine, figure-8) in the home-relative frame.

Every pattern starts and ends at the drone's home point (above its spawn),
using the same frame as waypoints: `forward` along the drone's spawn heading
and `right` 90 degrees clockwise from that. Each pattern is a function of a
phase `u` returning (forward, right, d_forward/du, d_right/du); the follower
advances `u` at `rate` units/s after a smooth speed ramp.
"""

import math
from dataclasses import dataclass
from typing import Callable

MAX_RADIUS = 28.0   # keeps the whole path inside the 30 m home-relative limit
DEFAULT_SPEED = 2.0  # m/s along the path, gentle enough for a lagging simulator


@dataclass(frozen=True)
class Pattern:
    name: str
    describe: str
    shape: Callable[[float], tuple]  # u -> (fwd, right, dfwd/du, dright/du)
    u_end: float                     # phase at which the path is complete
    rate: float                      # du/dt once up to speed
    length: float                    # approximate path length in metres


def circle(radius, laps=1, speed=DEFAULT_SPEED):
    """Circle of `radius` that starts at home, heading forward, turning right."""
    def shape(u):
        return (radius * math.sin(u), radius * (1 - math.cos(u)),
                radius * math.cos(u), radius * math.sin(u))
    return Pattern('circle', f'circle r={radius:g} m x{laps}', shape,
                   2 * math.pi * laps, speed / radius,
                   2 * math.pi * radius * laps)


def figure8(half_width, laps=1, speed=DEFAULT_SPEED):
    """Figure-8 (lemniscate of Gerono): long axis forward, `half_width` each side."""
    a = half_width

    def shape(u):
        return (a * math.sin(u), a / 2 * math.sin(2 * u),
                a * math.cos(u), a * math.cos(2 * u))
    return Pattern('figure8', f'figure-8 half-width={a:g} m x{laps}', shape,
                   2 * math.pi * laps, speed / (a * math.sqrt(2)), 5.3 * a * laps)


def sine(amplitude, wavelength, cycles=2, speed=DEFAULT_SPEED):
    """Sine wave: forward at constant speed, weaving `amplitude` m left/right."""
    k = 2 * math.pi / wavelength

    def shape(u):
        return (u, amplitude * math.sin(k * u), 1.0,
                amplitude * k * math.cos(k * u))
    length = wavelength * cycles
    return Pattern('sine', f'sine amp={amplitude:g} m wavelength={wavelength:g} m x{cycles}',
                   shape, length, speed / math.hypot(1, amplitude * k), length * 1.2)


def phase_at(pattern, t, ramp=3.0):
    """Phase after t seconds, accelerating smoothly to full rate over `ramp` s.

    Returns (u, du/dt) so the velocity feed-forward matches the position.
    """
    if t < ramp:
        return pattern.rate * t * t / (2 * ramp), pattern.rate * t / ramp
    return pattern.rate * (t - ramp / 2), pattern.rate


def duration(pattern, ramp=3.0):
    return pattern.u_end / pattern.rate + ramp / 2


# ---------------------------------------------------------------------------
# Wave: a ripple of altitude travelling down a straight line of drones.
# ---------------------------------------------------------------------------

MAX_WAVE_VSPEED = 1.2  # m/s; ArduCopter's default guided descent limit is 1.5 m/s


@dataclass(frozen=True)
class Wave:
    """Each drone repeats the same raised-cosine bump, delayed by its index.

    height_i(t) = A/2 * (1 - cos(w * s)),  s = t - i*lag,  0 <= s <= cycles*T,  w = 2*pi/T
    Outside that window the drone sits at its base altitude.
    """
    amplitude: float  # crest height above the base altitude, m
    period: float     # seconds for one up-and-down bump
    cycles: int       # bumps per drone
    lag: float        # seconds between neighbours starting
    count: int        # drones in the line
    describe: str
    length: float = 0.0  # no horizontal path; kept so it prints like a Pattern


def wave(amplitude, period, cycles, count):
    if amplitude * math.pi / period > MAX_WAVE_VSPEED:
        raise ValueError(
            f'Peak vertical speed {amplitude * math.pi / period:.2f} m/s exceeds '
            f'{MAX_WAVE_VSPEED} m/s; use a longer period or a smaller amplitude.')
    lag = period / count  # one crest spans the whole line
    return Wave(amplitude, period, cycles, lag, count,
                f'wave amp={amplitude:g} m period={period:g} s x{cycles}')


def wave_height(w, index, t):
    """(height above base altitude, climb rate) for drone `index` at time t."""
    s = t - index * w.lag
    if s <= 0 or s >= w.cycles * w.period:
        return 0.0, 0.0
    omega = 2 * math.pi / w.period
    return (w.amplitude / 2 * (1 - math.cos(omega * s)),
            w.amplitude / 2 * omega * math.sin(omega * s))


def wave_duration(w, settle=1.0):
    return (w.count - 1) * w.lag + w.cycles * w.period + settle
