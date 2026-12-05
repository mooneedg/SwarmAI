"""Fixed, local quick-start worlds for the simulation dashboard."""
from dataclasses import asdict
from .simulation import Config


MAPS = (
    ('open', 'Open field', 16, 16, 4, 0, 101),
    ('warehouse', 'Warehouse', 22, 18, 4, 4, 202),
    ('maze', 'Maze', 22, 20, 3, 3, 303),
    ('random', 'Random obstacles', 20, 18, 5, 4, 404),
    ('blocks', 'Distributed blocks', 18, 18, 4, 4, 505),
    ('corridor', 'Parallel corridors', 22, 18, 4, 2, 606),
    ('empty', 'Open ground', 16, 16, 6, 0, 707),
)


def entry(identifier, label, group, layout, mission='none', **changes):
    _, _, width, depth, robots, obstacles, seed = next(item for item in MAPS if item[0] == layout)
    values = dict(width=width, depth=depth, robot_count=robots, obstacle_count=obstacles,
                  seed=seed, layout=layout, mission=mission,
                  mode='independent' if mission == 'none' else 'mission',
                  task_count=robots if mission == 'formation' else 3,
                  sensor_range=4, communication_range=8)
    values.update(changes)
    return {'id': identifier, 'label': label, 'group': group,
            'config': asdict(Config(**values))}


def catalog():
    rows = [entry('map-' + layout, label, 'Maps', layout)
            for layout, label, *_ in MAPS]
    rows += [
        entry('destination', 'Destination navigation', 'Missions', 'open', 'destination', seed=111),
        entry('logistics', 'Warehouse logistics', 'Missions', 'warehouse', 'warehouse', seed=222),
        entry('resources', 'Resource collection', 'Missions', 'random', 'resource', seed=333),
        entry('formation-line', 'Line formation', 'Missions', 'open', 'formation', seed=444),
        entry('formation-v', 'V formation', 'Missions', 'blocks', 'formation', seed=445, formation='v'),
        entry('formation-circle', 'Circle formation', 'Missions', 'open', 'formation', seed=446, formation='circle'),
        entry('rescue', 'Search and rescue', 'Missions', 'warehouse', 'search_rescue', seed=555),
        entry('exploration', 'Collective exploration', 'Missions', 'maze', 'exploration', seed=666),
        entry('moving-obstacles', 'Moving obstacles', 'Disturbance challenges', 'random', 'destination',
              seed=778, dynamic_count=2),
        entry('robot-failure', 'Robot failure recovery', 'Disturbance challenges', 'warehouse', 'warehouse',
              seed=779, failure_after=3, failure_robot=0),
        entry('radio-blackout', 'Radio blackout', 'Disturbance challenges', 'open', 'search_rescue',
              seed=780, packet_loss=.2, blackout_period=10, blackout_duration=2),
        entry('combined-recovery', 'Combined rescue recovery', 'Disturbance challenges', 'random',
              'search_rescue', seed=781, dynamic_count=1, failure_after=3,
              failure_robot=0, packet_loss=.2, blackout_period=10, blackout_duration=2),
    ]
    return rows
