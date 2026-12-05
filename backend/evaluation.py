"""Observer-only metrics; never passed into a robot controller."""
import numpy as np


def swarm_metrics(positions, velocities):
    count = len(positions)
    if count < 2:
        separation = None
    else:
        delta = positions[:, None, :]-positions[None, :, :]
        distances = np.linalg.norm(delta, axis=2)
        separation = float(distances[np.triu_indices(count,1)].mean())
    center = positions.mean(axis=0)
    cohesion = float(np.linalg.norm(positions-center, axis=1).mean())
    speeds = np.linalg.norm(velocities, axis=1)
    unit = velocities/np.maximum(speeds[:,None],1e-12)
    alignment = float(np.clip(np.linalg.norm(unit.mean(axis=0)),0,1))
    return {'average_separation': separation, 'cohesion_radius': cohesion, 'alignment': alignment}
