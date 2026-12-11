"""Open-loop estimates and coordinated speed limits for a new drag target."""

from dataclasses import dataclass
from math import copysign, sqrt

SPEED_STEP = 50  # Encoder ticks/s, even when the STS speed register uses finer units.
ACCELERATION_STEP = 100  # Encoder ticks/s² per ACC register step.
ESTIMATE_STEP = .008


@dataclass(frozen=True)
class JointMotion:
    started: float
    position: float
    velocity: float
    goal: int
    speed: int
    acceleration: int

    def advance(self, position, velocity, duration):
        acceleration = self.acceleration * ACCELERATION_STEP
        while duration > 0:
            remaining = self.goal - position
            if abs(remaining) < .05:
                return float(self.goal), 0.
            step = min(duration, ESTIMATE_STEP)
            desired = copysign(min(self.speed, sqrt(2 * acceleration * abs(remaining))), remaining)
            change = acceleration * step
            updated = min(velocity + change, max(velocity - change, desired))
            position += (velocity + updated) * step / 2
            if remaining * (self.goal - position) <= 0:
                return float(self.goal), 0.
            velocity = updated
            duration -= step
        return position, velocity

    def estimate(self, now, joint):
        observed_at = joint.get('feedback_at', 0.)
        if self.started < observed_at <= now and joint['ticks'] is not None:
            _, velocity = self.advance(self.position, self.velocity, observed_at - self.started)
            if joint['speed'] == 0:
                velocity = 0.
            return self.advance(float(joint['ticks']), velocity, now - observed_at)
        return self.advance(self.position, self.velocity, now - self.started)


def coordinated_limits(positions, velocities, goals, max_speed, max_acceleration):
    # A common scale for velocity and acceleration preserves the same progress
    # curve from rest. The largest move retains the full available limits.
    cap = max_speed // SPEED_STEP
    changes = [goal - position for position, goal in zip(positions, goals)]
    longest = max(abs(change) for change in changes)
    speeds, accelerations = [], []
    for change, velocity in zip(changes, velocities):
        fraction = abs(change) / longest if longest else 1.
        speed = SPEED_STEP * max(1, round(cap * fraction))
        speeds.append(speed)
        accelerations.append(max_acceleration if change * velocity < 0 or abs(velocity) > speed else
                             max(1, round(max_acceleration * fraction)))
    return speeds, accelerations
