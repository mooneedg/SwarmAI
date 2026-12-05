"""Planar rectangle geometry shared by collision, sensors, and map inflation."""
import math
import numpy as np


def rotation(obstacle):
    return math.radians(obstacle.get('rotation',0.))


def corners(obstacle):
    if not obstacle.get('rotation',0):
        x,z,w,d=(obstacle[k] for k in ('x','z','width','depth'))
        return np.array([[x,z],[x,z+d],[x+w,z+d],[x+w,z]],dtype=float)
    center=np.array([obstacle['x']+obstacle['width']/2,obstacle['z']+obstacle['depth']/2],dtype=float)
    half=np.array([obstacle['width']/2,obstacle['depth']/2],dtype=float)
    angle=rotation(obstacle);c,s=math.cos(angle),math.sin(angle)
    basis=np.array([[c,-s],[s,c]])
    return np.array([center+basis@np.array([u*half[0],v*half[1]]) for u,v in ((-1,-1),(-1,1),(1,1),(1,-1))])


def bounds(obstacle):
    if not obstacle.get('rotation',0):
        return np.array([obstacle['x'],obstacle['z']]),np.array([obstacle['x']+obstacle['width'],obstacle['z']+obstacle['depth']])
    points=corners(obstacle)
    return points.min(axis=0),points.max(axis=0)


def closest(point,obstacle):
    point=np.asarray(point,dtype=float)
    if not obstacle.get('rotation',0):
        return np.clip(point,[obstacle['x'],obstacle['z']],[obstacle['x']+obstacle['width'],obstacle['z']+obstacle['depth']])
    center=np.array([obstacle['x']+obstacle['width']/2,obstacle['z']+obstacle['depth']/2])
    angle=rotation(obstacle);c,s=math.cos(angle),math.sin(angle)
    inverse=np.array([[c,s],[-s,c]]);forward=inverse.T
    local=inverse@(point-center)
    half=np.array([obstacle['width']/2,obstacle['depth']/2])
    near=np.clip(local,-half,half)
    return center+forward@near


def disc_overlap(point,radius,obstacle):
    if not obstacle.get('rotation',0):
        dx=max(obstacle['x']-point[0],0,point[0]-obstacle['x']-obstacle['width'])
        dz=max(obstacle['z']-point[1],0,point[1]-obstacle['z']-obstacle['depth'])
        return dx*dx+dz*dz<(radius+1e-9)**2
    return float(np.linalg.norm(np.asarray(point)-closest(point,obstacle)))<radius+1e-9


def rectangles_overlap(a,b):
    if not a.get('rotation',0) and not b.get('rotation',0):
        return a['x']<b['x']+b['width'] and a['x']+a['width']>b['x'] and a['z']<b['z']+b['depth'] and a['z']+a['depth']>b['z']
    pa,pb=corners(a),corners(b)
    for polygon in (pa,pb):
        for edge in (polygon[1]-polygon[0],polygon[2]-polygon[1]):
            axis=np.array([-edge[1],edge[0]])
            va,vb=pa@axis,pb@axis
            if va.max()<=vb.min()+1e-8 or vb.max()<=va.min()+1e-8:return False
    return True
