"""Boids steering from immutable local observations only."""
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class Neighbor:
    id: int
    offset: tuple[float, float]
    velocity: tuple[float, float]
    heading: float


@dataclass(frozen=True)
class Surface:
    offset: tuple[float, float]
    normal: tuple[float, float]
    clearance: float


@dataclass(frozen=True)
class Observation:
    velocity: tuple[float, float]
    neighbors: tuple[Neighbor, ...]
    surfaces: tuple[Surface, ...]


def limited(vector, maximum):
    length = np.linalg.norm(vector)
    return vector * min(1.0, maximum / max(length, 1e-12))


def terms(observation: Observation):
    separation = np.zeros(2)
    alignment = np.zeros(2)
    cohesion = np.zeros(2)
    avoidance = np.zeros(2)
    neighbors = observation.neighbors
    if neighbors:
        for peer in neighbors:
            offset = np.asarray(peer.offset)
            distance = np.linalg.norm(offset)
            # Personal space extends to 1.8 m; reciprocal repulsion increases near contact.
            if distance < 1.8:
                separation -= offset / max(distance, .01) * (1.8-distance) / max(distance-.64, .05)
        alignment = np.mean([peer.velocity for peer in neighbors], axis=0)-observation.velocity
        cohesion = limited(np.mean([peer.offset for peer in neighbors], axis=0), 1.2)
    velocity = np.asarray(observation.velocity)
    for surface in observation.surfaces:
        if surface.clearance < 1.4:
            normal = np.asarray(surface.normal)
            approach = max(0.0, -float(np.dot(velocity, normal)))
            avoidance += normal*(1.4-surface.clearance)*(1+approach)/max(surface.clearance,.08)
    return separation, alignment, cohesion, avoidance


def decide(observation: Observation, separation_weight, alignment_weight, cohesion_weight, dt):
    separation, alignment, cohesion, avoidance = terms(observation)
    acceleration = (separation_weight*limited(separation, 4)
                    + alignment_weight*limited(alignment, 2)
                    + cohesion_weight*cohesion + 3*limited(avoidance, 6))
    acceleration = limited(acceleration, 5.0)
    velocity = np.asarray(observation.velocity)
    # A local cruising term prevents isolated robots from losing speed.
    length = np.linalg.norm(velocity)
    if length > 1e-10:
        acceleration += velocity/length*(1.2-length)*.5
    return limited(velocity+acceleration*dt, 1.2)
