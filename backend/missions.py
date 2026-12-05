"""Mission resources, task-local auctions, and robot-local mission agents."""
from dataclasses import dataclass, asdict
import json
import math
import numpy as np
from .navigation import Grid, Navigator


@dataclass(frozen=True)
class Offer:
    id: int
    kind: str
    pickup: tuple[float,float] | None
    destination: tuple[float,float]


@dataclass
class Task:
    id: int
    kind: str
    pickup: tuple[float,float] | None
    destination: tuple[float,float]
    beacon: tuple[float,float]
    status: str = 'pending'
    owner: int | None = None
    completed_at: float | None = None
    hold_ticks: int = 0
    discovered: bool = True

    def grant(self, bids):
        """Task-local atomic claim. There is no global allocation optimizer."""
        if self.status!='pending' or not bids:return None
        _,robot=min(bids)
        self.owner=robot;self.status='assigned'
        return robot

    def offer(self):return Offer(self.id,self.kind,self.pickup,self.destination)


def choose_bid(position, offers, local_map):
    """Pure robot bid: own pose, received offers, own observed map only."""
    candidates=sorted(offers,key=lambda o:(math.dist(position,o.pickup or o.destination),o.id))[:3]
    bids=[]
    for offer in candidates:
        target=offer.pickup or offer.destination
        route=local_map.path(position,target)
        if route:
            cost=math.dist(position,route[0])+sum(math.dist(a,b) for a,b in zip(route,route[1:]))
            bids.append((cost,offer.id))
    return min(bids) if bids else None


class Agent:
    def __init__(self, robot_id, config):
        self.navigator=Navigator(robot_id,config.width,config.depth)
        self.sensor_range=config.sensor_range
        self.mission=config.mission;self.population=config.robot_count
        self.assignment=None
        self.search_index=robot_id*7
        self.search_goal=None
        self.discoveries=set()
        self.target_positions={}
        self.share_cursor=0
        # A public search pattern uses world dimensions, never unseen obstacles/tasks.
        self.search_points=[]
        for row,z in enumerate(range(2,self.navigator.map.nz-2,6)):
            xs=list(range(2,self.navigator.map.nx-2,6))
            if row%2:xs.reverse()
            self.search_points.extend(self.navigator.map.point((x,z)) for x in xs)

    def explore(self, position):
        nav=self.navigator
        if self.search_goal is None or math.dist(position,self.search_goal)<.3 or not nav.map.valid(self.search_goal) or nav.unreachable:
            for _ in range(len(self.search_points)):
                point=self.search_points[self.search_index%len(self.search_points)];self.search_index+=1
                if nav.map.valid(point):self.search_goal=point;break
        return self.search_goal or tuple(position)

    def frontier(self,position):
        grid=self.navigator.map
        def edge(cell):return any(grid.inside(n) and n not in grid.known for n in grid.neighbors(cell))
        # Keep a reachable frontier goal until arrival. Cancelling it as sensing expands
        # causes goal churn and repeated A* starts before the robot reaches new ground.
        if self.search_goal is not None and math.dist(position,self.search_goal)>.3 and grid.valid(self.search_goal) and not self.navigator.unreachable:return self.search_goal
        candidates=[cell for cell in grid.known if grid.inside(cell) and cell not in grid.blocked and edge(cell) and math.dist(position,grid.point(cell))>.4]
        if candidates:
            reach=max(1,round(self.sensor_range/grid.resolution))
            def score(cell):
                unknown=sum(grid.inside((x,z)) and (x,z) not in grid.known for x in range(cell[0]-reach,cell[0]+reach+1) for z in range(cell[1]-reach,cell[1]+reach+1) if (x-cell[0])**2+(z-cell[1])**2<=reach**2)
                direction=math.atan2(grid.point(cell)[1]-position[1],grid.point(cell)[0]-position[0])
                sector=2*math.pi*self.navigator.id/max(1,self.population)
                spread=1+.25*math.cos(direction-sector) if self.mission=='search_rescue' else 1
                return -(spread*unknown/(1+math.dist(position,grid.point(cell)))),(cell[0]*31+cell[1]+self.navigator.id*7)%97,cell
            selected=min(candidates,key=score)
            self.search_goal=grid.point(selected);self.navigator.unreachable=False
            return self.search_goal
        return self.explore(position)


def component(grid):
    remaining={(x,z) for x in range(grid.nx) for z in range(grid.nz) if grid.inside((x,z)) and (x,z) not in grid.blocked}
    largest=set()
    while remaining:
        group=grid.connected(min(remaining));remaining-=group
        if len(group)>len(largest):largest=group
    return largest


def formation_slots(kind,count,center,spacing):
    if kind=='line':return [(center[0]+(i-(count-1)/2)*spacing,center[1]) for i in range(count)]
    if kind=='v':
        return [(center[0]+(0 if i==0 else (-1 if i%2 else 1))*math.ceil(i/2)*spacing*.75,
                 center[1]+math.ceil(i/2)*spacing*.75) for i in range(count)]
    radius=max(spacing,spacing*count/(2*math.pi))
    return [(center[0]+radius*math.cos(2*math.pi*i/count),center[1]+radius*math.sin(2*math.pi*i/count)) for i in range(count)]


class MissionSystem:
    def __init__(self, config, obstacles, rng):
        self.config=config;self.full_map=Grid(config.width,config.depth)
        self._last_obstacles=obstacles
        self.full_map.blocked=self.full_map.occupancy(obstacles)
        self._truth_signature=None;self._truth=None
        self.cells=component(self.full_map)
        if not self.cells:raise ValueError('No clearance-connected mission area')
        self.points=[self.full_map.point(c) for c in sorted(self.cells)]
        self.starts=[tuple(p) for p in config.custom_spawns] if config.layout=='custom' and config.custom_spawns else self.sample(rng,config.robot_count,.85)
        for point in self.starts:
            if not self.full_map.valid(point) or self.full_map.cell(point) not in self.cells:
                raise ValueError('Custom robot spawn is not reachable with robot clearance')
        self.agents=[Agent(i,config) for i in range(config.robot_count)]
        anchor=(config.objective_x,config.objective_z) if config.objective_x is not None else None
        if anchor is not None:self.validate_objective(anchor)
        self.base=tuple(config.custom_base) if config.layout=='custom' and config.custom_base is not None else anchor or min(self.points,key=lambda p:math.dist(p,(config.width*.18,config.depth*.18)))
        self.validate_objective(self.base)
        self.tasks=[];self.events=[];self.completion_time=None;self.mission_steps=0
        self.active=np.ones(config.robot_count,dtype=bool)
        self.recoveries=[];self.map_shares=0;self.shared_cells=0;self.discovery_count=0
        if config.mission=='formation':
            centers=[self.base] if config.layout=='custom' and config.custom_targets else [anchor] if anchor else sorted(self.points,key=lambda p:math.dist(p,(config.width/2,config.depth/2)))
            for center in centers:
                slots=[tuple(p) for p in config.custom_targets] if config.layout=='custom' and config.custom_targets else formation_slots(config.formation,config.robot_count,center,config.formation_spacing)
                if all(self.full_map.valid(p) and self.full_map.cell(p) in self.cells for p in slots):
                    self.base=center;break
            else:raise ValueError('Formation does not fit this free area; reduce population/spacing or change layout')
            self.tasks=[Task(i,'formation',None,tuple(p),tuple(self.base)) for i,p in enumerate(slots)]
        elif config.mission!='exploration':
            points=[tuple(p) for p in config.custom_targets] if config.layout=='custom' and config.custom_targets else self.sample(rng,config.task_count,1.1)
            for point in points:self.validate_objective(point)
            if config.mission=='destination' and anchor and not (config.layout=='custom' and config.custom_targets):
                chosen=[]
                for point in [anchor]+sorted(self.points,key=lambda p:math.dist(p,anchor)):
                    if all(math.dist(point,q)>=1.1 for q in chosen):chosen.append(point)
                    if len(chosen)==config.task_count:break
                if len(chosen)<config.task_count:raise ValueError('Cannot fit the destination count')
                points=chosen
            for i,p in enumerate(points):
                kind=config.mission
                pickup=tuple(p) if kind in ('warehouse','resource','search_rescue') else None
                destination=tuple(config.custom_deliveries[i]) if pickup and config.layout=='custom' and config.custom_deliveries else tuple(self.base) if pickup else tuple(p)
                self.validate_objective(destination)
                self.tasks.append(Task(i,kind,pickup,destination,tuple(p),discovered=kind!='search_rescue'))

    def disable(self,robot,positions,tick):
        agent=self.agents[robot]
        for task in self.tasks:
            if task.owner!=robot or (task.status=='completed' and task.kind!='formation'):continue
            if task.pickup is not None and task.status=='active':
                grid=Grid(self.config.width,self.config.depth)
                p=positions[robot]
                failed_body={'x':p[0]-.32,'z':p[1]-.32,'width':.64,'depth':.64}
                grid.blocked=grid.occupancy([*self._last_obstacles,failed_body])
                candidates=sorted(self.points,key=lambda p:math.dist(p,positions[robot]))
                drop=next((p for p in candidates if .9<=math.dist(p,positions[robot])<=2 and grid.valid(p) and all(math.dist(p,q)>.8 for q in positions)),None)
                # A dropped load stays at its real position if no safe adjacent release cell exists.
                task.pickup=tuple(drop or positions[robot]);task.beacon=task.pickup
            task.owner=None;task.status='pending';task.hold_ticks=0
            self.recoveries.append({'robot':robot,'task':task.id,'failed_at':tick/60,'reassigned_at':None,'recovery_seconds':None})
            self.event('released',task,robot,tick)
        agent.assignment=None;agent.navigator.route=[];agent.navigator.recovery_route=[]

    def coverage(self):
        surveyed=set().union(*(a.navigator.map.known for a in self.agents))
        return len(surveyed & self.cells)/len(self.cells)

    def finished(self):
        if self.config.mission=='exploration':return self.coverage()>=self.config.coverage_goal
        return all(t.status=='completed' for t in self.tasks)

    def validate_objective(self, point):
        if not self.full_map.valid(point) or self.full_map.cell(point) not in self.cells:
            raise ValueError('Objective is outside the reachable clearance-connected area')

    def sample(self,rng,count,separation):
        order=rng.permutation(len(self.points));chosen=[]
        for index in order:
            point=self.points[int(index)]
            if all(math.dist(point,other)>=separation for other in chosen):chosen.append(point)
            if len(chosen)==count:return chosen
        raise ValueError('Not enough reachable space for the requested population/objectives')

    def event(self,kind,task,robot,tick):
        self.events.append({'event':kind,'task':task.id,'robot':robot,'time':tick/60})
        self.events=self.events[-256:]

    @staticmethod
    def transmit(radio, content):
        payload=json.dumps(content,separators=(',',':'),sort_keys=True).encode('utf-8')
        radio.messages+=1;radio.payload_bytes+=len(payload)

    def auctions(self, positions, tick, radio, communication_range):
        if tick%10:return
        received=[[] for _ in self.agents]
        # Each task resource publishes locally. The router alone sees the world geometry.
        for task in self.tasks:
            if task.status!='pending' or not task.discovered:continue
            for robot,p in enumerate(positions):
                if self.active[robot] and self.agents[robot].assignment is None and math.dist(p,task.beacon)<=communication_range and radio.deliver(f'task-{task.id}',robot,tick):
                    offer=task.offer();received[robot].append(offer)
                    self.transmit(radio,{'type':'offer',**asdict(offer)})
        bids={}
        for robot,offers in enumerate(received):
            bid=choose_bid(positions[robot],offers,self.agents[robot].navigator.map)
            if bid:
                cost,task_id=bid
                if radio.deliver(robot,f'task-{task_id}',tick):
                    bids.setdefault(task_id,[]).append((cost,robot))
                    self.transmit(radio,{'type':'bid','task':task_id,'robot':robot,'cost':cost})
        for task_id,proposals in sorted(bids.items()):
            task=self.tasks[task_id]
            proposal=min(proposals)
            if not radio.deliver(f'task-{task_id}',proposal[1],tick):continue
            winner=task.grant([proposal])
            if winner is not None:
                self.agents[winner].assignment=task.id
                self.transmit(radio,{'type':'grant','task':task.id,'owner':winner})
                self.event('assigned',task,winner,tick)
                for recovery in self.recoveries:
                    if recovery['task']==task.id and recovery['reassigned_at'] is None:
                        recovery['reassigned_at']=tick/60;recovery['recovery_seconds']=(tick/60)-recovery['failed_at']

    def prepare(self, positions, tick, radio, sensor_range, communication_range, obstacles):
        self._last_obstacles=obstacles
        signature=tuple((o['x'],o['z'],o['width'],o['depth'],o.get('rotation',0)) for o in obstacles)
        if signature!=self._truth_signature:
            self._truth=self.full_map.occupancy(obstacles);self._truth_signature=signature
        truth=self._truth
        for robot,(agent,p) in enumerate(zip(self.agents,positions)):
            if not self.active[robot]:continue
            agent.navigator.map.reveal(p,sensor_range,truth,tick)
            if self.config.mission=='search_rescue':
                for task in self.tasks:
                    if math.dist(p,task.pickup)<=sensor_range:
                        agent.discoveries.add(task.id)
                        agent.target_positions[task.id]=tuple(task.pickup)
                        if not task.discovered:
                            task.discovered=True;self.discovery_count+=1;self.event('discovered',task,robot,tick)
        if self.config.mission in ('search_rescue','exploration') and tick%30==0:
            self.share_discoveries(positions,tick,radio,communication_range)
        self.auctions(positions,tick,radio,communication_range)

    def share_discoveries(self,positions,tick,radio,communication_range):
        snapshots=[]
        for agent in self.agents:
            grid=agent.navigator.map;cells=sorted(grid.known)
            start=agent.share_cursor%max(1,len(cells));selected=(cells[start:]+cells[:start])[:64]
            agent.share_cursor+=64
            snapshots.append(([(cell,grid.observed_at.get(cell,0),cell in grid.blocked) for cell in selected],set(agent.discoveries),dict(agent.target_positions)))
        for sender,(cells,targets,target_positions) in enumerate(snapshots):
            if not self.active[sender]:continue
            for receiver,agent in enumerate(self.agents):
                if sender==receiver or not self.active[receiver] or math.dist(positions[sender],positions[receiver])>communication_range:continue
                if not radio.deliver(sender,receiver,tick):continue
                payload={'type':'map','sender':sender,'cells':cells,'targets':[{'id':i,'position':target_positions.get(i)} for i in sorted(targets)]}
                self.transmit(radio,payload);self.map_shares+=1
                grid=agent.navigator.map
                for cell,stamp,blocked in cells:
                    if stamp>grid.observed_at.get(cell,-1):
                        if cell not in grid.known:self.shared_cells+=1
                        grid.known.add(cell);grid.observed_at[cell]=stamp
                        if blocked:grid.blocked.add(cell)
                        else:grid.blocked.discard(cell)
                agent.discoveries.update(targets)
                agent.target_positions.update(target_positions)

    def target(self, robot, position):
        agent=self.agents[robot]
        if agent.assignment is not None:
            task=self.tasks[agent.assignment]
            return task.pickup if task.pickup is not None and task.status=='assigned' else task.destination
        if self.finished():return tuple(position)
        if self.config.mission in ('search_rescue','exploration'):return agent.frontier(position)
        return agent.explore(position)

    def commands(self, positions, observations, tick, radio, sensor_range, communication_range, obstacles):
        velocities=[]
        finished=self.finished()
        for robot,(agent,p,observation) in enumerate(zip(self.agents,positions,observations)):
            if not self.active[robot]:velocities.append(np.zeros(2));continue
            if agent.assignment is not None:
                task=self.tasks[agent.assignment]
                target=task.pickup if task.pickup is not None and task.status=='assigned' else task.destination
            elif finished:
                agent.navigator.route=[]
                velocities.append(np.zeros(2));continue
            else:target=agent.frontier(p) if self.config.mission in ('search_rescue','exploration') else agent.explore(p)
            velocities.append(agent.navigator.command(p,target,observation,tick,1/60))
        return np.asarray(velocities)

    def after_step(self, positions, velocities, tick):
        self.mission_steps+=1
        for robot,agent in enumerate(self.agents):
            if not self.active[robot]:continue
            if agent.assignment is None:continue
            task=self.tasks[agent.assignment]
            if task.owner!=robot:raise RuntimeError('Task ownership invariant violated')
            speed=np.linalg.norm(velocities[robot])
            if task.pickup is not None and task.status=='assigned':
                if math.dist(positions[robot],task.pickup)<=.35 and speed<=.3:
                    task.status='active';self.event('pickup',task,robot,tick);agent.navigator.route=[]
            else:
                if task.status=='assigned':task.status='active';self.event('active',task,robot,tick)
                close=math.dist(positions[robot],task.destination)<=.25 and speed<=.3
                task.hold_ticks=task.hold_ticks+1 if close else 0
                ready=task.hold_ticks>=60 if task.kind=='formation' else close
                if ready and task.status!='completed':
                    task.status='completed';task.completed_at=tick/60
                    agent.navigator.route=[]
                    self.event('delivered' if task.pickup else 'completed',task,robot,tick)
                    if task.kind!='formation':agent.assignment=None
        if self.completion_time is None and self.finished():self.completion_time=self.mission_steps/60

    def state(self, positions):
        counts={status:sum(t.status==status for t in self.tasks) for status in ('pending','assigned','active','completed')}
        surveyed=set().union(*(a.navigator.map.known for a in self.agents)) & self.cells
        coverage=len(surveyed)/len(self.cells)
        success=coverage>=self.config.coverage_goal if self.config.mission=='exploration' else self.finished()
        error=None
        if self.config.mission=='formation':
            errors=[math.dist(positions[t.owner],t.destination) for t in self.tasks if t.owner is not None]
            error=float(np.sqrt(np.mean(np.square(errors)))) if errors else None
            success=success and len(errors)==len(self.tasks) and all(e<=.25 for e in errors) and all(t.owner is not None and self.active[t.owner] for t in self.tasks)
        recovered=[r['recovery_seconds'] for r in self.recoveries if r['recovery_seconds'] is not None]
        return {'type':self.config.mission,'tasks':[asdict(t) for t in self.tasks if t.discovered],
                'exploration_coverage':coverage,'coverage_goal':self.config.coverage_goal,
                'discovered_targets':self.discovery_count,'target_count':len(self.tasks) if self.config.mission=='search_rescue' else 0,
                'map_shares':self.map_shares,'shared_cells':self.shared_cells,
                'recoveries':self.recoveries,'recovery_time':float(np.mean(recovered)) if recovered else None,
                'pending_recoveries':sum(r['reassigned_at'] is None for r in self.recoveries),
                'explored_cells':[list(c) for c in sorted(surveyed)] if self.config.mission in ('exploration','search_rescue') else [],
                'base':self.base,'counts':counts,'success':success,'completion_time':self.completion_time,
                'elapsed_time':self.mission_steps/60,
                'completion_fraction':min(1,coverage/self.config.coverage_goal) if self.config.mission=='exploration' else counts['completed']/max(1,len(self.tasks)),'formation_error':error,
                'deadlocks':sum(a.navigator.deadlocks for a in self.agents),
                'deadlocks_resolved':sum(a.navigator.resolved for a in self.agents),
                'replans':sum(a.navigator.replans for a in self.agents),
                'blocked_routes':sum(a.navigator.unreachable for a in self.agents),
                'routes':[a.navigator.route for a in self.agents],
                'assignments':[a.assignment for a in self.agents], 'events':self.events}
