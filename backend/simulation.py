"""Deterministic, planar disc simulation. No UI or networking dependencies."""
from dataclasses import dataclass, asdict
import math
import numpy as np
from .algorithms import decide
from .communication import Radio
from .observations import observe
from .evaluation import swarm_metrics
from .environments import generate
from .missions import MissionSystem
from .geometry import closest,disc_overlap


@dataclass(frozen=True)
class Config:
    robot_count: int = 16
    seed: int = 42
    width: float = 30.0
    depth: float = 24.0
    layout: str = "blocks"
    sensor_range: float = 2.0
    communication_range: float = 4.0
    mode: str = 'independent'
    separation_weight: float = 1.5
    alignment_weight: float = 1.0
    cohesion_weight: float = 0.5
    mission: str = 'none'
    task_count: int = 8
    obstacle_count: int = 8
    formation: str = 'line'
    formation_spacing: float = 1.4
    objective_x: float | None = None
    objective_z: float | None = None
    dynamic_count: int = 0
    dynamic_pattern: str = 'linear_x'
    dynamic_speed: float = .4
    dynamic_amplitude: float = 1.5
    failure_after: float = 0
    failure_robot: int = 0
    packet_loss: float = 0
    blackout_period: float = 0
    blackout_duration: float = 0
    coverage_goal: float = .9
    custom_obstacles: tuple = ()
    custom_spawns: tuple = ()
    custom_targets: tuple = ()
    custom_deliveries: tuple = ()
    custom_base: tuple | None = None

    def __post_init__(self):
        if any(type(v) is not int for v in (self.robot_count,self.seed,self.task_count,self.obstacle_count)):
            raise ValueError("Robot count and seed must be integers")
        for value in (self.width, self.depth, self.sensor_range, self.communication_range, self.separation_weight, self.alignment_weight, self.cohesion_weight):
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError("Dimensions and ranges must be finite numbers")
        if not 1 <= self.robot_count <= 80:
            raise ValueError("Robot count must be 1–80")
        if not 12 <= self.width <= 60 or not 12 <= self.depth <= 60:
            raise ValueError("World dimensions must be 12–60 m")
        if not 0 <= self.seed <= 2**32 - 1:
            raise ValueError("Seed must be an unsigned 32-bit integer")
        if self.layout not in ("empty", "blocks", "corridor"):
            if self.layout not in ('open','warehouse','maze','random','custom'):raise ValueError("Unknown layout")
        if not 0.5 <= self.sensor_range <= 10 or not 0.5 <= self.communication_range <= 15:
            raise ValueError("Range is outside supported limits")
        if self.mode not in ('independent','swarm','mission'):
            raise ValueError('Unknown movement mode')
        if any(not 0 <= weight <= 5 for weight in (self.separation_weight,self.alignment_weight,self.cohesion_weight)):
            raise ValueError('Behavior weights must be 0–5')
        if self.mission not in ('none','destination','warehouse','resource','formation','search_rescue','exploration'):
            raise ValueError('Unknown mission')
        if self.mode=='mission' and self.mission=='none':raise ValueError('Select a mission before mission mode')
        if self.mode=='mission' and self.sensor_range<1:raise ValueError('Mission navigation requires at least 1 m sensor range')
        if not 1<=self.task_count<=80 or not 0<=self.obstacle_count<=40:raise ValueError('Tasks must be 1–80 and obstacles 0–40')
        if self.formation not in ('line','v','circle'):raise ValueError('Unknown formation')
        if type(self.formation_spacing) not in (int,float) or not math.isfinite(self.formation_spacing) or not 1<=self.formation_spacing<=3:
            raise ValueError('Formation spacing must be 1–3 m')
        if (self.objective_x is None)!=(self.objective_z is None):raise ValueError('Specify both objective coordinates or neither')
        if self.objective_x is not None:
            if any(type(v) not in (int,float) or not math.isfinite(v) for v in (self.objective_x,self.objective_z)):
                raise ValueError('Objective coordinates must be finite numbers')
            if not 0<self.objective_x<self.width or not 0<self.objective_z<self.depth:raise ValueError('Objective lies outside boundaries')
        if type(self.dynamic_count) is not int or not 0<=self.dynamic_count<=8:raise ValueError('Moving obstacles must be 0–8')
        if self.dynamic_pattern not in ('linear_x','linear_z','circle'):raise ValueError('Unknown obstacle movement pattern')
        if type(self.failure_robot) is not int or not 0<=self.failure_robot<80:raise ValueError('Failure robot must be 0–79')
        for key,low,high in [('dynamic_speed',.05,.8),('dynamic_amplitude',.25,3),('failure_after',0,3600),('packet_loss',0,1),('blackout_period',0,600),('blackout_duration',0,600),('coverage_goal',.1,1)]:
            value=getattr(self,key)
            if type(value) not in (int,float) or not math.isfinite(value) or not low<=value<=high:raise ValueError(f'Invalid {key}')
        if self.blackout_duration and (not self.blackout_period or self.blackout_duration>self.blackout_period):raise ValueError('Blackout duration must not exceed its period')
        if self.failure_after and self.failure_robot>=self.robot_count:raise ValueError('Scheduled failure robot is outside the population')
        if self.layout=='custom':
            from .custom import validate
            validate(self)


class Simulation:
    dt = 1 / 60
    radius = 0.32
    cruise_speed = 1.2

    def __init__(self, config: Config = Config()):
        self.config = config
        self.rng = np.random.default_rng(config.seed)
        self.obstacles = self._obstacles()
        positions = []
        for _ in range(0 if config.layout=='custom' and config.custom_spawns else config.robot_count):
            for _ in range(20000):
                p = self.rng.uniform([self.radius, self.radius], [config.width-self.radius, config.depth-self.radius])
                if not any(self._disc_box(p, o) for o in self.obstacles) and all(np.linalg.norm(p-q) > 2*self.radius+0.1 for q in positions):
                    positions.append(p)
                    break
            else:
                raise ValueError("Cannot place robots in this environment")
        self.positions = np.array(config.custom_spawns if config.layout=='custom' and config.custom_spawns else positions,dtype=float)
        self.missions = MissionSystem(config,self.obstacles,self.rng) if config.mission!='none' else None
        if self.missions:self.positions=np.array(self.missions.starts)
        angles = self.rng.uniform(-math.pi, math.pi, config.robot_count)
        self.velocities = np.column_stack((np.cos(angles), np.sin(angles))) * self.cruise_speed
        self.headings = angles
        self.time = 0.0
        self.steps = 0
        self.distance = 0.0
        self.collisions = {"robot": 0, "obstacle": 0, "boundary": 0}
        self.active_contacts = set()
        self.radio = Radio(config.robot_count,config.seed)
        self.paths = [[(float(p[0]),float(p[1]))] for p in self.positions]
        self._prepared_tick=-1
        self.last_new_contacts=frozenset()
        self.active=np.ones(config.robot_count,dtype=bool)
        self.radio.configure(self.active,config,0)
        from .scenarios import ScenarioSystem
        self.scenarios=ScenarioSystem(self)

    def set_robot_active(self,robot,active):
        if type(robot) is not int or not 0<=robot<self.config.robot_count or type(active) is not bool:raise ValueError('Select a valid robot and enabled state')
        if bool(self.active[robot])==active:return
        if not active and self.missions:self.missions.disable(robot,self.positions,self.steps)
        self.active[robot]=active;self.velocities[robot]=0
        if active and self.config.mode=='independent':self.velocities[robot]=self.cruise_speed*np.array([math.cos(self.headings[robot]),math.sin(self.headings[robot])])
        if self.missions:self.missions.active=self.active.copy()
        self.radio.configure(self.active,self.config,self.steps)
        self._prepared_tick=-1
        self.scenarios.events.append({'event':'repaired' if active else 'disabled','robot':robot,'time':self.time})

    def observation(self, robot_id):
        return observe(robot_id, self.positions, self.velocities, self.headings,
                       self.obstacles, self.config, self.radio, self.radius)

    def _obstacles(self):
        return generate(self.config,self.rng)

    def add_obstacle(self, obstacle):
        if not isinstance(obstacle,dict) or set(obstacle)!={'x','z','width','depth'}:raise ValueError('Obstacle needs x, z, width, depth')
        if any(type(v) not in (int,float) or not math.isfinite(v) for v in obstacle.values()):raise ValueError('Invalid obstacle numbers')
        if obstacle['width']<.5 or obstacle['depth']<.5 or obstacle['x']<0 or obstacle['z']<0 or obstacle['x']+obstacle['width']>self.config.width or obstacle['z']+obstacle['depth']>self.config.depth:raise ValueError('Obstacle lies outside the supported world')
        if any(self._disc_box(p,obstacle) for p in self.positions):raise ValueError('Obstacle overlaps a robot')
        self.obstacles.append(dict(obstacle))
        self._prepared_tick=-1

    def _disc_box(self, p, o):
        return disc_overlap(p,self.radius,o)

    def prepare_step(self):
        if self._prepared_tick==self.steps:return
        self.scenarios.advance(self)
        self.radio.configure(self.active,self.config,self.steps)
        self.radio.update(self.positions,self.velocities,self.headings,self.steps,self.config.communication_range)
        if self.config.mode=='mission' and self.missions:
            disabled=[{'x':p[0]-.32,'z':p[1]-.32,'width':.64,'depth':.64} for i,p in enumerate(self.positions) if not self.active[i]]
            self.missions.active=self.active.copy()
            self.missions.prepare(self.positions,self.steps,self.radio,self.config.sensor_range,self.config.communication_range,self.obstacles+disabled)
        self._prepared_tick=self.steps

    def step(self, external_velocities=None):
        if external_velocities is not None:
            external_velocities=np.asarray(external_velocities,dtype=float)
            if external_velocities.shape!=self.velocities.shape or not np.isfinite(external_velocities).all() or np.any(np.linalg.norm(external_velocities,axis=1)>self.cruise_speed+1e-8):
                raise ValueError('Policy velocities must be finite, robot-shaped, and speed-limited')
        self.prepare_step()
        if external_velocities is not None:
            self.velocities=external_velocities.copy()
        elif self.config.mode == 'swarm':
            # Compute all actions from the same pre-step state; then apply together.
            self.velocities = np.array([decide(self.observation(i),self.config.separation_weight,
                                       self.config.alignment_weight,self.config.cohesion_weight,self.dt)
                                       for i in range(self.config.robot_count)])
        elif self.config.mode=='mission' and self.missions:
            observations=[self.observation(i) for i in range(self.config.robot_count)]
            self.velocities=self.missions.commands(self.positions,observations,self.steps,self.radio,
                                                  self.config.sensor_range,self.config.communication_range,self.obstacles)
        # Small bounded displacement prevents tunnelling at the supported speed.
        self.velocities[~self.active]=0
        old = self.positions.copy()
        proposed = old + self.velocities * self.dt
        contacts = set(self.scenarios.contacts)
        for i, p in enumerate(proposed):
            for axis, extent in enumerate((self.config.width, self.config.depth)):
                if p[axis] < self.radius or p[axis] > extent-self.radius:
                    contacts.add(("boundary", i, axis))
                    p[axis] = np.clip(p[axis], self.radius, extent-self.radius)
                    self.velocities[i, axis] *= -1
            for j, o in enumerate(self.obstacles):
                if self._disc_box(p, o):
                    contacts.add(("obstacle", i, j))
                    normal = p-closest(p,o)
                    norm = np.linalg.norm(normal)
                    if norm > 1e-10:
                        normal /= norm
                        dot = np.dot(self.velocities[i], normal)
                        if dot < 0:
                            self.velocities[i] -= 2*dot*normal
                    else:
                        self.velocities[i] *= -1
                    proposed[i] = old[i]
                    break
        # Roll back both participants. Repeat to catch conflicts with rolled-back robots.
        stopped = set()
        for _ in range(self.config.robot_count):
            changed = False
            delta = proposed[:, None, :] - proposed[None, :, :]
            overlaps = np.triu(np.sum(delta*delta, axis=2) < (2*self.radius)**2, 1)
            for i, j in np.argwhere(overlaps):
                contacts.add(("robot", int(i), int(j)))
                for k in (int(i), int(j)):
                    if k not in stopped:
                        stopped.add(k)
                        proposed[k] = old[k]
                        self.velocities[k] *= -1
                        changed = True
            if not changed:
                break
        self.positions = proposed
        self.velocities[~self.active]=0
        self.distance += float(np.linalg.norm(proposed-old, axis=1).sum())
        self.headings = np.where(self.active,np.arctan2(self.velocities[:,1], self.velocities[:,0]),self.headings)
        self.last_new_contacts=frozenset(contacts-self.active_contacts)
        for contact in self.last_new_contacts:
            self.collisions[contact[0]] += 1
        self.active_contacts = contacts
        self.steps += 1
        self.time = self.steps*self.dt
        if self.config.mode=='mission' and self.missions:self.missions.after_step(self.positions,self.velocities,self.steps)
        if self.steps % 6 == 0:
            for path, p in zip(self.paths,self.positions):
                path.append((float(p[0]),float(p[1])))
                del path[:-101]

    def state(self):
        return {"config": asdict(self.config), "time": self.time, "steps": self.steps,
                'scenario':self.scenarios.state(self),
                "distance": self.distance, "collisions": dict(self.collisions), "obstacles": self.obstacles,
                'metrics': {**swarm_metrics(self.positions,self.velocities), 'messages':self.radio.messages,
                            'communication_bytes':self.radio.payload_bytes,
                            'message_rate':self.radio.messages/self.time if self.time else 0,
                            'byte_rate':self.radio.payload_bytes/self.time if self.time else 0},
                'communication_links':self.radio.active_links(self.positions,self.config.communication_range),
                'paths':self.paths,
                'mission':self.missions.state(self.positions) if self.missions else None,
                "robots": [{"id": i, "x": float(p[0]), "z": float(p[1]), "vx": float(v[0]), "vz": float(v[1]),
                            "heading": float(self.headings[i]), "radius": self.radius, "speed": float(np.linalg.norm(v)), 'enabled':bool(self.active[i])}
                           for i, (p, v) in enumerate(zip(self.positions, self.velocities))]}
