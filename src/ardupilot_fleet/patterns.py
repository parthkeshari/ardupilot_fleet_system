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
