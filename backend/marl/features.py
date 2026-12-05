"""The actor sees only own pose/goal and permitted sensing/radio features."""
import math
import numpy as np

OBS_VERSION=1
OBS_SIZE=51
CRITIC_SIZE=OBS_SIZE*2+6
ACTION_REPEAT=6
ACTIONS=np.array([[0,0],[1,0],[1,1],[0,1],[-1,1],[-1,0],[-1,-1],[0,-1],[1,-1]],dtype=np.float64)
ACTIONS[1:]/=np.linalg.norm(ACTIONS[1:],axis=1,keepdims=True)
ACTIONS*=1.2
FINE_ACTIONS=np.concatenate((ACTIONS,ACTIONS[1:]*.2))


def action_table(mode):
    if mode=='legacy':return ACTIONS
    if mode=='fine':return FINE_ACTIONS
    raise ValueError('Unknown action mode')


def goal_for(sim,robot,mode='legacy'):
    if sim.missions:
        destination=np.asarray(sim.missions.target(robot,sim.positions[robot]),dtype=float)
        if mode=='waypoint' and sim.missions.agents[robot].assignment is not None:
            agent=sim.missions.agents[robot];nav=agent.navigator;goal=tuple(destination)
            blocked=any(nav.map.cell(p) in nav.map.blocked for p in getattr(agent,'policy_route',()))
            if getattr(agent,'policy_goal',None)!=goal or blocked or not getattr(agent,'policy_route',[]):
                agent.policy_route=nav.map.path(sim.positions[robot],goal);agent.policy_goal=goal
            while agent.policy_route and np.linalg.norm(sim.positions[robot]-agent.policy_route[0])<.18:
                agent.policy_route.pop(0)
            if agent.policy_route:return np.asarray(agent.policy_route[0],dtype=float)
        return destination
    return sim.positions[robot].copy()


def actor_row(position,velocity,heading,goal,assigned,cargo,mission,sensor_range,communication_range,observation,width,depth,mode='legacy'):
    mission={'search_rescue':'warehouse','exploration':'destination'}.get(mission,mission)
    delta=np.asarray(goal)-position;distance=float(np.linalg.norm(delta));direction=delta/max(distance,1e-9)
    distance_scale=math.hypot(width,depth) if mode=='legacy' else max(1.,sensor_range*1.5)
    relative_distance=distance/(distance+distance_scale) if mode=='waypoint' else min(distance/distance_scale,1)
    row=[velocity[0]/1.2,velocity[1]/1.2,math.sin(heading),math.cos(heading),*direction,relative_distance,float(assigned),float(cargo)]
    row += [float(mission==name) for name in ('destination','warehouse','resource','formation')]
    row += [sensor_range/10,communication_range/15]
    sectors=np.ones(8,dtype=np.float32)
    for surface in observation.surfaces:
        angle=math.atan2(surface.offset[1],surface.offset[0]);index=int((angle+math.pi)/(2*math.pi)*8)%8
        sectors[index]=min(sectors[index],max(0,surface.clearance)/sensor_range)
    row.extend(sectors)
    peers=sorted(observation.neighbors,key=lambda p:(math.hypot(*p.offset),p.id))[:4]
    for peer in peers:
        scale=max(sensor_range,communication_range)
        row += [peer.offset[0]/scale,peer.offset[1]/scale,peer.velocity[0]/1.2,peer.velocity[1]/1.2,math.sin(peer.heading),math.cos(peer.heading),1]
    row += [0.]*(7*(4-len(peers)))
    result=np.asarray(row,dtype=np.float32)
    assert result.shape==(OBS_SIZE,)
    return result


def observations(sim,mode='legacy'):
    sim.prepare_step()
    rows=[]
    for robot in range(sim.config.robot_count):
        assignment=sim.missions.agents[robot].assignment if sim.missions else None
        task=sim.missions.tasks[assignment] if assignment is not None else None
        rows.append(actor_row(sim.positions[robot],sim.velocities[robot],sim.headings[robot],goal_for(sim,robot,mode),
                              task is not None,task is not None and task.pickup is not None and task.status=='active',
                              sim.config.mission,sim.config.sensor_range,sim.config.communication_range,sim.observation(robot),sim.config.width,sim.config.depth,mode))
    return np.asarray(rows)


def critic_observations(sim,local,episode_steps):
    """Privileged context is training-only. It is never an argument to the actor."""
    completed=sum(t.status=='completed' for t in sim.missions.tasks)/max(1,len(sim.missions.tasks))
    centroid=sim.positions.mean(axis=0)
    cohesion=np.linalg.norm(sim.positions-centroid,axis=1).mean()/math.hypot(sim.config.width,sim.config.depth)
    speeds=np.linalg.norm(sim.velocities,axis=1)
    alignment=np.linalg.norm((sim.velocities/np.maximum(speeds[:,None],1e-9)).mean(axis=0))
    cargo=sum(t.pickup is not None and t.status=='active' for t in sim.missions.tasks)/sim.config.robot_count
    context=np.array([completed,min(sim.steps/(episode_steps*ACTION_REPEAT),1),cohesion,alignment,cargo,sim.config.robot_count/80],dtype=np.float32)
    return np.concatenate([local,np.broadcast_to(local.mean(axis=0),local.shape),np.broadcast_to(context,(len(local),6))],axis=1).astype(np.float32)


class StallTracker:
    def __init__(self):self.sim_id=None;self.anchors=None;self.ticks=None

    def update(self,sim):
        if self.sim_id!=id(sim):
            self.sim_id=id(sim);self.anchors=sim.positions.copy();self.ticks=np.full(len(sim.positions),sim.steps)
        counts=np.zeros(len(sim.positions),dtype=np.float32)
        for i,p in enumerate(sim.positions):
            if not sim.active[i]:continue
            nav=sim.missions.agents[i].navigator
            if np.linalg.norm(p-self.anchors[i])>.25 or np.linalg.norm(p-goal_for(sim,i))<.25:
                if nav.recovering and np.linalg.norm(p-self.anchors[i])>.25:nav.resolved+=1
                self.anchors[i]=p;self.ticks[i]=sim.steps;nav.recovering=False
            elif sim.steps-self.ticks[i]>=180:
                nav.deadlocks+=1;nav.recovering=True;counts[i]=1;self.ticks[i]=sim.steps
        return counts
