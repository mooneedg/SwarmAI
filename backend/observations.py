"""World-to-controller boundary: expose only permitted local data."""
import numpy as np
from .algorithms import Neighbor, Observation, Surface
from .geometry import closest as obstacle_closest


def observe(robot_id, positions, velocities, headings, obstacles, config, radio, radius):
    origin = positions[robot_id]
    peers = {}
    # Radio data can extend beyond sensor range, but only within communication range.
    for packet in radio.receive(robot_id, positions, config.communication_range):
        peers[packet.sender] = Neighbor(packet.sender, tuple(np.asarray(packet.position)-origin), packet.velocity, packet.heading)
    for j, target in enumerate(positions):
        if j != robot_id and np.linalg.norm(target-origin) <= config.sensor_range:
            peers[j] = Neighbor(j, tuple(target-origin), tuple(velocities[j]), float(headings[j]))
    surfaces = []
    for obstacle in obstacles:
        offset = obstacle_closest(origin,obstacle)-origin
        distance = float(np.linalg.norm(offset))
        if distance <= config.sensor_range and distance > 1e-10:
            surfaces.append(Surface(tuple(offset), tuple(-offset/distance), max(0, distance-radius)))
    for axis, extent in enumerate((config.width, config.depth)):
        for coordinate, sign in ((0,1),(extent,-1)):
            offset = np.zeros(2)
            offset[axis] = coordinate-origin[axis]
            distance = abs(offset[axis])
            if distance <= config.sensor_range:
                normal = [0.0,0.0]
                normal[axis] = sign
                surfaces.append(Surface(tuple(offset), tuple(normal), max(0,distance-radius)))
    return Observation(tuple(velocities[robot_id]), tuple(peers[k] for k in sorted(peers)), tuple(surfaces))
