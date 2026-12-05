"""Clearance-aware grid A*, local mapping, waypoint following, and recovery."""
import heapq
import math
import numpy as np
from .algorithms import limited
from .geometry import bounds,closest


class Grid:
    resolution = .5

    def __init__(self, width, depth, radius=.32):
        self.width, self.depth, self.radius = width, depth, radius
        self.nx, self.nz = int(width/self.resolution), int(depth/self.resolution)
        self.blocked = set()
        self.known = set()
        self.observed_at={}

    def cell(self, point):
        return (int(math.floor(point[0]/self.resolution)),int(math.floor(point[1]/self.resolution)))

    def point(self, cell):
        return ((cell[0]+.5)*self.resolution,(cell[1]+.5)*self.resolution)

    def inside(self, cell):
        x,z=self.point(cell)
        margin=self.radius+self.resolution*math.sqrt(2)/2+.02
        return margin<=x<=self.width-margin and margin<=z<=self.depth-margin

    def neighbors(self, cell):
        x,z=cell
        return ((x+1,z),(x,z+1),(x-1,z),(x,z-1))

    def occupancy(self, obstacles):
        result=set()
        inflation=self.radius+self.resolution*math.sqrt(2)/2+.02
        for o in obstacles:
            minimum,maximum=bounds(o)
            low=self.cell(minimum-inflation)
            high=self.cell(maximum+inflation)
            for x in range(max(0,low[0]),min(self.nx-1,high[0])+1):
                for z in range(max(0,low[1]),min(self.nz-1,high[1])+1):
                    p=self.point((x,z))
                    if not o.get('rotation',0):
                        dx=max(o['x']-p[0],0,p[0]-o['x']-o['width'])
                        dz=max(o['z']-p[1],0,p[1]-o['z']-o['depth'])
                        blocked=dx*dx+dz*dz<=inflation*inflation
                    else:blocked=math.dist(p,closest(p,o))<=inflation
                    if blocked:result.add((x,z))
        return result

    def valid(self, point):
        if len(point)!=2 or not all(math.isfinite(float(v)) for v in point):return False
        cell=self.cell(point)
        return self.inside(cell) and cell not in self.blocked

    def connected(self, start):
        if not self.inside(start) or start in self.blocked:return set()
        seen={start};queue=[start]
        for cell in queue:
            for other in self.neighbors(cell):
                if self.inside(other) and other not in self.blocked and other not in seen:
                    seen.add(other);queue.append(other)
        return seen

    def path(self, start, goal):
        if not self.valid(start) or not self.valid(goal):return []
        source,target=self.cell(start),self.cell(goal)
        frontier=[(0,0,source)];cost={source:0};parent={}
        while frontier:
            _,g,cell=heapq.heappop(frontier)
            if g!=cost[cell]:continue
            if cell==target:
                cells=[cell]
                while cell!=source:cell=parent[cell];cells.append(cell)
                route=[self.point(c) for c in reversed(cells)]
                # Cell-center connectors stay inside the conservative free-cell envelope.
                route.append(tuple(float(v) for v in goal))
                return route
            for other in self.neighbors(cell):
                if not self.inside(other) or other in self.blocked:continue
                value=g+1
                if value<cost.get(other,float('inf')):
                    cost[other]=value;parent[other]=cell
                    h=abs(other[0]-target[0])+abs(other[1]-target[1])
                    heapq.heappush(frontier,(value+h,value,other))
        return []

    def reveal(self, point, sensor_range, truth, tick=0):
        """Sensor gateway copies occupancy only inside the permitted radial footprint."""
        center=self.cell(point);reach=math.ceil(sensor_range/self.resolution)
        # Inflation may inspect obstacle geometry up to this far from a cell center.
        # Observe a cell only if that complete clearance envelope is inside the sensor.
        observed_radius=max(0,sensor_range-self.radius-self.resolution*math.sqrt(2)/2-.02)
        changed=False
        for x in range(max(0,center[0]-reach),min(self.nx,center[0]+reach+1)):
            for z in range(max(0,center[1]-reach),min(self.nz,center[1]+reach+1)):
                cell=(x,z)
                if math.dist(self.point(cell),point)>observed_radius:continue
                self.known.add(cell)
                self.observed_at[cell]=tick
                occupied=cell in truth
                if occupied!=(cell in self.blocked):changed=True
                if occupied:self.blocked.add(cell)
                else:self.blocked.discard(cell)
        return changed


class Navigator:
    def __init__(self, robot_id, width, depth):
        self.id=robot_id;self.map=Grid(width,depth)
        self.route=[];self.goal=None;self.replans=0;self.deadlocks=0
        self.anchor=None;self.anchor_tick=0;self.recovery_until=0;self.recovery=np.zeros(2)
        self.recovering=False;self.unreachable=False;self.last_plan=-1000
        self.trail=[]
        self.recovery_route=[];self.resolved=0

    def local_detour(self, position, goal, observation):
        """Temporary robot exclusions use only locally observed/communicated peers."""
        grid=Grid(self.map.width,self.map.depth,self.map.radius)
        grid.blocked=set(self.map.blocked)
        clearance=2*self.map.radius+self.map.resolution*math.sqrt(2)/2+.02
        for peer in observation.neighbors:
            center=np.asarray(position)+peer.offset
            cell=grid.cell(center);reach=math.ceil(clearance/grid.resolution)
            for x in range(cell[0]-reach,cell[0]+reach+1):
                for z in range(cell[1]-reach,cell[1]+reach+1):
                    if math.dist(grid.point((x,z)),center)<clearance:grid.blocked.add((x,z))
        source=grid.cell(position)
        if source not in self.map.blocked:grid.blocked.discard(source)
        return grid.path(position,goal)

    def command(self, position, goal, observation, tick, dt):
        p=np.asarray(position)
        goal=tuple(goal)
        if math.dist(p,goal)<.15:
            self.route=[];self.goal=goal;self.anchor=p.copy();self.anchor_tick=tick;self.recovering=False
            return np.zeros(2)
        new_goal=self.goal!=goal
        blocked=any(self.map.cell(point) in self.map.blocked for point in self.route)
        # Avoid a diagonal shortcut after peer avoidance displaces a robot from
        # its last waypoint. A* guarantees clearance only along cardinal edges.
        source=self.map.cell(p)
        gap=bool(self.route) and sum(abs(a-b) for a,b in zip(source,self.map.cell(self.route[0])))>1
        if new_goal or blocked or gap or (not self.route and tick-self.last_plan>=30):
            self.route=self.map.path(p,goal);self.goal=goal;self.last_plan=tick;self.replans+=1
            self.unreachable=not bool(self.route)
            if new_goal:self.anchor=p.copy();self.anchor_tick=tick;self.recovering=False
        while self.route and math.dist(p,self.route[0])<.13:self.route.pop(0)
        if self.anchor is None:self.anchor=p.copy();self.anchor_tick=tick
        if tick%30==0:
            self.trail.append(tuple(p));self.trail=self.trail[-12:]
        if math.dist(p,self.anchor)>.25:
            if self.recovering:self.resolved+=1
            self.anchor=p.copy();self.anchor_tick=tick;self.recovering=False
        elif tick-self.anchor_tick>=180 and tick>=self.recovery_until:
            self.deadlocks+=1;self.recovering=True;self.anchor_tick=tick
            detour=self.local_detour(p,goal,observation) if observation.neighbors else []
            if observation.neighbors:self.replans+=1
            while detour and math.dist(p,detour[0])<.13:detour.pop(0)
            if detour and detour!=self.route:
                self.route=detour;self.last_plan=tick
                return self.command(p,goal,observation,tick,dt)
            # Deterministic backtracking to an observed free point, followed by replanning.
            candidates=list(reversed(self.trail[:-1]))
            phase=(self.id+self.deadlocks)%4
            candidates += [(p[0]+dx,p[1]+dz) for dx,dz in ((1,0),(0,1),(-1,0),(0,-1))[phase:]+((1,0),(0,1),(-1,0),(0,-1))[:phase]]
            for candidate in candidates:
                if .4<math.dist(p,candidate)<2 and self.map.cell(candidate) in self.map.known and self.map.valid(candidate):
                    escape=self.map.path(p,candidate)
                    if escape:
                        self.recovery=np.asarray(candidate);self.recovery_route=escape;self.recovery_until=tick+90;break
            else:
                self.recovery=p.copy();self.recovery_until=tick+30
            self.route=[]
        if tick<self.recovery_until:
            while self.recovery_route and math.dist(p,self.recovery_route[0])<.13:self.recovery_route.pop(0)
            target=np.asarray(self.recovery_route[0]) if self.recovery_route else self.recovery
        elif self.route:
            target=np.asarray(self.route[0])
        else:
            return np.zeros(2)
        desired=limited((target-p)*2,1.2)
        for peer in observation.neighbors:
            offset=np.asarray(peer.offset);distance=np.linalg.norm(offset)
            if 1e-6<distance<1.5:
                towards=offset/distance
                closing=float(np.dot(desired,towards))
                relative=desired-np.asarray(peer.velocity)
                horizon=float(np.clip(np.dot(offset,relative)/max(np.dot(relative,relative),1e-9),0,1.2))
                predicted=float(np.linalg.norm(offset-relative*horizon))
                if closing>.05 and predicted<.85:
                    # Both oncoming robots keep right; close peers also receive braking priority.
                    right=np.array([towards[1],-towards[0]])
                    desired += right*max(0,1.5-distance)*.9
                    desired -= towards*closing*max(0,1.1-distance)/.5
                    if peer.id<self.id and distance<1.3:
                        desired=-towards*.55+right*.8
        for surface in observation.surfaces:
            if surface.clearance<.35:
                normal=np.asarray(surface.normal)
                approach=float(np.dot(desired,normal))
                if approach<0:desired-=normal*approach*(1-surface.clearance/.35)
        # Limit the next command to free known cells; unseen cells remain optimistic.
        next_point=p+limited(desired,1.2)*dt
        if not self.map.valid(next_point):
            # A blocked neighboring cell must not turn a valid current cell
            # into a permanent zero-command state. Move back to its center.
            center=np.asarray(self.map.point(self.map.cell(p)))
            if self.map.valid(p) and np.linalg.norm(center-p)>.02:
                fallback=limited((center-p)*2,1.2)
                if self.map.valid(p+fallback*dt):return fallback
            return np.zeros(2)
        return limited(desired,1.2)
