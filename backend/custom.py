"""Validate user-authored geometry before any simulation state is replaced."""
import math
from .geometry import corners,disc_overlap,rectangles_overlap


def points(value,name,count,width,depth):
    if not isinstance(value,(list,tuple)) or len(value)>80 or (value and len(value)!=count):
        raise ValueError(f'{name} must contain {count} points')
    for point in value:
        if not isinstance(point,(list,tuple)) or len(point)!=2 or any(type(x) not in (int,float) or not math.isfinite(x) for x in point):
            raise ValueError(f'{name} has an invalid point')
        if not all(.32<=v<=limit-.32 for v,limit in zip(point,(width,depth))):raise ValueError(f'{name} is outside the world')


def validate(config):
    obstacles=config.custom_obstacles
    if not isinstance(obstacles,(list,tuple)) or len(obstacles)>40:raise ValueError('Custom obstacles must be a list of at most 40 boxes')
    for obstacle in obstacles:
        if not isinstance(obstacle,dict) or set(obstacle) not in ({'x','z','width','depth'},{'x','z','width','depth','rotation'}):
            raise ValueError('Custom obstacle needs x, z, width, depth, and optional rotation')
        if any(type(v) not in (int,float) or not math.isfinite(v) for v in obstacle.values()):raise ValueError('Custom obstacle numbers must be finite')
        if obstacle['width']<.5 or obstacle['depth']<.5 or obstacle['width']>config.width or obstacle['depth']>config.depth or abs(obstacle.get('rotation',0))>180:
            raise ValueError('Custom obstacle size or rotation is invalid')
        if any(x<0 or z<0 or x>config.width or z>config.depth for x,z in corners(obstacle)):
            raise ValueError('Rotated obstacle extends beyond the world')
    for index,obstacle in enumerate(obstacles):
        if any(rectangles_overlap(obstacle,other) for other in obstacles[:index]):raise ValueError('Custom obstacles overlap')
    points(config.custom_spawns,'Robot spawns',config.robot_count,config.width,config.depth)
    count=config.robot_count if config.mission=='formation' else config.task_count
    points(config.custom_targets,'Mission targets',count,config.width,config.depth)
    points(config.custom_deliveries,'Delivery stations',config.task_count,config.width,config.depth)
    if config.custom_base is not None:
        points((config.custom_base,),'Delivery base',1,config.width,config.depth)
    for index,p in enumerate(config.custom_spawns):
        if any(disc_overlap(p,.32,o) for o in obstacles):raise ValueError('Robot spawn overlaps an obstacle')
        if any(math.dist(p,q)<.74 for q in config.custom_spawns[:index]):raise ValueError('Robot spawns overlap')
