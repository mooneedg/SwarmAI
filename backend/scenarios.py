"""Fixed-step scenario disturbances. No rendering or controller dependencies."""
import math
import numpy as np
from .geometry import rectangles_overlap


def boxes_overlap(a,b):
    return rectangles_overlap(a,b)


class ScenarioSystem:
    def __init__(self,sim):
        self.movers=[];self.events=[];self.contacts=set();self.last_tick=-1;self.scheduled=False
        rng=np.random.default_rng(np.random.SeedSequence([sim.config.seed,501]))
        c=sim.config
        for index in range(c.dynamic_count):
            for _ in range(4000):
                margin=c.dynamic_amplitude+1
                center=rng.uniform([margin,margin],[c.width-margin,c.depth-margin])
                box={'x':float(center[0]-.5),'z':float(center[1]-.5),'width':1.,'depth':1.,'dynamic_id':index}
                if any(boxes_overlap(box,o) for o in sim.obstacles) or any(sim._disc_box(p,box) for p in sim.positions):continue
                if sim.missions and any(math.dist(center,p)<1.5 for t in sim.missions.tasks for p in (t.destination,t.pickup) if p is not None):continue
                sim.obstacles.append(box)
                self.movers.append({'box':box,'anchor':center,'phase':0.,'direction':1,'index':len(sim.obstacles)-1});break
            else:raise ValueError('Cannot place moving obstacles; reduce count/amplitude or change layout')

    def advance(self,sim):
        if self.last_tick==sim.steps:return
        self.last_tick=sim.steps;self.contacts=set();c=sim.config
        if c.failure_after and not self.scheduled and sim.time>=c.failure_after:
            self.scheduled=True;sim.set_robot_active(c.failure_robot,False)
        for mover in self.movers:
            phase=mover['phase']+mover['direction']*c.dynamic_speed*sim.dt
            anchor=mover['anchor'];amplitude=c.dynamic_amplitude
            if c.dynamic_pattern=='circle':
                # Starts at the anchor and traces a circle of radius amplitude/2.
                angle=phase/(amplitude/2)
                offset=np.array([math.sin(angle),1-math.cos(angle)])*amplitude/2
            else:
                offset=np.zeros(2);offset[0 if c.dynamic_pattern=='linear_x' else 1]=amplitude*math.sin(phase/amplitude)
            previous=mover['box'];candidate={**previous,'x':float(anchor[0]+offset[0]-.5),'z':float(anchor[1]+offset[1]-.5)}
            hit=[i for i,p in enumerate(sim.positions) if sim._disc_box(p,candidate)]
            blocked=bool(hit) or candidate['x']<0 or candidate['z']<0 or candidate['x']+1>c.width or candidate['z']+1>c.depth or any(o is not previous and boxes_overlap(candidate,o) for o in sim.obstacles)
            if blocked:
                self.contacts.update(('obstacle',i,mover['index']) for i in hit)
                mover['direction']*=-1
            else:
                previous.update(candidate);mover['phase']=phase
        self.events=self.events[-128:]

    def state(self,sim):
        return {'disabled_robots':int((~sim.active).sum()),'moving_obstacles':len(self.movers),
                'radio_blackout':sim.radio.blackout,'packet_attempts':sim.radio.attempts,'dropped_messages':sim.radio.dropped,
                'events':self.events[-10:]}
