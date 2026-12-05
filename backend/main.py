"""Local API and wall-clock scheduler. Simulation time always uses fixed steps."""
import asyncio
from contextlib import asynccontextmanager
import math
import time
import json
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles
from pathlib import Path
from .simulation import Config, Simulation
from dataclasses import asdict
from .marl.manager import TrainingManager
from .marl.api import create_router
from .science_api import create_science_router,ScienceJobs
from .custom_api import router as custom_router
from .presets import catalog as scenario_catalog


class Runtime:
    def __init__(self):
        self.sim = Simulation()
        self.running = False
        self.speed = 1.0
        self.revision = 0
        self.algorithm='classical';self.policy=None;self.model_reference=None

    def state(self):
        return {"type": "state", "revision": self.revision, "running": self.running, "speed": self.speed,
                'algorithm':self.algorithm,'loaded_model':self.model_reference,**self.sim.state()}

    def command(self, message):
        action = message.get("command")
        if action == "start":
            self.running = True
        elif action == "pause":
            self.running = False
        elif action == "speed":
            value = float(message["value"])
            if not math.isfinite(value) or not .25 <= value <= 4:
                raise ValueError("Speed must be 0.25–4")
            self.speed = value
        elif action == "reset":
            config = Config(**message.get("config", self.sim.state()["config"]))
            self.sim = Simulation(config)
            self.running = False
            self.revision += 1
            if config.mode!='mission':self.algorithm='classical'
        elif action == 'tune':
            changes = message.get('config')
            allowed = {'mode','sensor_range','communication_range','separation_weight','alignment_weight','cohesion_weight'}
            if not isinstance(changes,dict) or not set(changes) <= allowed:
                raise ValueError('Tune accepts mode, ranges, and behavior weights only')
            self.sim.config = Config(**{**asdict(self.sim.config),**changes})
            # Discard old radio samples when the communication policy changes.
            self.sim.radio.inboxes = [() for _ in range(self.sim.config.robot_count)]
            self.sim.radio.last_links = []
            self.sim._prepared_tick=-1
            if self.sim.config.mode!='mission':self.algorithm='classical'
        elif action=='obstacle':
            self.sim.add_obstacle(message.get('obstacle'))
        elif action=='robot':
            self.sim.set_robot_active(message.get('robot'),message.get('enabled'))
        elif action=='disruption':
            changes=message.get('config')
            allowed={'packet_loss','blackout_period','blackout_duration'}
            if not isinstance(changes,dict) or not set(changes)<=allowed:raise ValueError('Disruption accepts packet loss and blackout timing only')
            self.sim.config=Config(**{**asdict(self.sim.config),**changes})
            self.sim.radio.inboxes=[() for _ in self.sim.active];self.sim.radio.last_links=[]
            self.sim.radio.configure(self.sim.active,self.sim.config,self.sim.steps)
            self.sim._prepared_tick=-1
        elif action=='algorithm':
            value=message.get('value')
            if value not in ('classical','learned'):raise ValueError('Unknown algorithm')
            if value=='learned' and (self.policy is None or self.sim.config.mode!='mission'):
                raise ValueError('Load a checkpoint and select Mission navigation before learned execution')
            self.algorithm=value
        else:
            raise ValueError("Unknown command")

    async def loop(self):
        previous = time.perf_counter()
        accumulator = 0.0
        while True:
            await asyncio.sleep(1/120)
            now = time.perf_counter()
            elapsed = min(now-previous, .1)
            previous = now
            if self.running:
                accumulator += elapsed*self.speed
                while accumulator >= self.sim.dt:
                    velocities=self.policy.velocities(self.sim) if self.algorithm=='learned' and self.sim.config.mode=='mission' else None
                    self.sim.step(velocities)
                    accumulator -= self.sim.dt
            else:
                accumulator = 0.0


runtime = Runtime()
training=TrainingManager()
science=ScienceJobs()


@asynccontextmanager
async def lifespan(app):
    task = asyncio.create_task(runtime.loop())
    yield
    task.cancel()
    await asyncio.to_thread(training.close)
    await asyncio.to_thread(science.close)
    try:
        await task
    except asyncio.CancelledError:
        pass


app = FastAPI(title="SwarmAI local simulator", lifespan=lifespan)


@app.get("/api/health")
def health():
    return {"status": "ok", "application": "swarm-ai"}


@app.get("/api/state")
async def state():
    return runtime.state()


@app.get('/api/scenarios')
def scenarios():
    return scenario_catalog()


@app.get('/api/robots/{robot_id}/observation')
async def robot_observation(robot_id:int):
    if not 0<=robot_id<runtime.sim.config.robot_count:
        from fastapi import HTTPException
        raise HTTPException(404,'Robot not found')
    sim=runtime.sim;observed=sim.observation(robot_id)
    agent=sim.missions.agents[robot_id] if sim.missions else None
    assignment=agent.assignment if agent else None
    task=sim.missions.tasks[assignment] if assignment is not None else None
    return {'id':robot_id,'enabled':bool(sim.active[robot_id]),'pose':sim.positions[robot_id].tolist(),
            'velocity':sim.velocities[robot_id].tolist(),'heading':float(sim.headings[robot_id]),
            'assignment':assignment,'task_status':task.status if task else None,
            'route':agent.navigator.route if agent else [],'known_cells':len(agent.navigator.map.known) if agent else 0,
            'neighbors':[{'id':n.id,'offset':n.offset,'velocity':n.velocity,'heading':n.heading} for n in observed.neighbors],
            'surfaces':[{'offset':s.offset,'normal':s.normal,'clearance':s.clearance} for s in observed.surfaces]}


@app.websocket("/ws")
async def socket(ws: WebSocket):
    # Reject remote browser origins; all application traffic stays on loopback.
    origin = ws.headers.get("origin")
    if origin and origin not in ("http://127.0.0.1:8000", "http://localhost:8000", "http://127.0.0.1:5173", "http://localhost:5173"):
        await ws.close(code=1008)
        return
    await ws.accept()
    async def publish():
        while True:
            await ws.send_json(runtime.state())
            await asyncio.sleep(1/20)
    sender = asyncio.create_task(publish())
    try:
        while True:
            try:
                message = await ws.receive_json()
                if not isinstance(message, dict):
                    raise ValueError("Command must be an object")
                runtime.command(message)
            except (ValueError, TypeError, KeyError, json.JSONDecodeError) as exc:
                await ws.send_json({"type": "error", "message": str(exc)})
    except WebSocketDisconnect:
        pass
    finally:
        sender.cancel()
        try:
            await sender
        except (asyncio.CancelledError, WebSocketDisconnect, RuntimeError):
            pass


app.include_router(create_router(runtime,training))
app.include_router(create_science_router(science))
app.include_router(custom_router())

dist = Path(__file__).resolve().parents[1] / "frontend" / "dist"
if dist.exists():
    app.mount("/", StaticFiles(directory=dist, html=True), name="frontend")
