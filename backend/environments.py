"""Seeded layouts. Mission generation selects one clearance-connected component."""
import math


def generate(config, rng):
    w,d,n=config.width,config.depth,config.obstacle_count
    if config.layout=='custom':return [dict(o) for o in config.custom_obstacles]
    if config.layout in ('empty','open'):return []
    if config.layout=='blocks':
        return [{'x':w*x,'z':d*z,'width':w*.12,'depth':d*.14} for x,z in ((.24,.24),(.64,.24),(.24,.64),(.64,.64))]
    if config.layout=='corridor':
        return [{'x':w*.3,'z':d*.15,'width':w*.12,'depth':d*.7},{'x':w*.58,'z':d*.15,'width':w*.12,'depth':d*.7}]
    if config.layout=='warehouse':
        if n==0:return []
        cols=math.ceil(math.sqrt(n*w/d));rows=math.ceil(n/cols)
        sx,sz=w/(cols+1),d/(rows+1)
        a,b=min(2.2,sx-2),min(3.5,sz-2)
        if min(a,b)<.5:raise ValueError('Too many warehouse racks for these dimensions')
        return [{'x':sx*(i%cols+1)-a/2,'z':sz*(i//cols+1)-b/2,'width':a,'depth':b} for i in range(n)]
    if config.layout=='maze':
        if n and w/(n+1)<2:raise ValueError('Maze walls need at least 2 m spacing; reduce obstacle count')
        gap=max(3,d*.25)
        return [{'x':w*(i+1)/(n+1)-.25,'z':0 if i%2==0 else gap,'width':.5,'depth':d-gap} for i in range(n)]
    result=[]
    for _ in range(n):
        for _ in range(3000):
            a,b=rng.uniform(.7,2.2,2)
            x,z=rng.uniform([1.4,1.4],[w-a-1.4,d-b-1.4])
            if all(x+a+1<o['x'] or o['x']+o['width']+1<x or z+b+1<o['z'] or o['z']+o['depth']+1<z for o in result):
                result.append({'x':float(x),'z':float(z),'width':float(a),'depth':float(b)});break
        else:raise ValueError('Cannot fit this obstacle count; reduce count or enlarge the map')
    return result
