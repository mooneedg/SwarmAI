"""Deterministic, range-limited simulated radio. No controller has world access."""
from dataclasses import dataclass
import struct
import numpy as np

WIRE = struct.Struct('<IIddddd')  # sender, simulation tick, x, z, vx, vz, heading


@dataclass(frozen=True)
class Packet:
    sender: int
    tick: int
    position: tuple[float, float]
    velocity: tuple[float, float]
    heading: float


class Radio:
    period = 6  # 10 Hz at a 60 Hz simulation step

    def __init__(self, count, seed=0):
        self.inboxes = [() for _ in range(count)]
        self.messages = 0
        self.payload_bytes = 0
        self.last_links = []
        self.active=np.ones(count,dtype=bool);self.loss=0.;self.blackout=False
        self.attempts=0;self.dropped=0;self.rng=np.random.default_rng(seed)

    def configure(self,active,config,tick):
        self.active=np.asarray(active,dtype=bool).copy();self.loss=config.packet_loss
        period=round(config.blackout_period*60);duration=round(config.blackout_duration*60)
        self.blackout=bool(period and tick%period<duration)
        self.inboxes=[tuple(p for p in box if self.active[i] and self.active[p.sender] and not self.blackout) for i,box in enumerate(self.inboxes)]
        self.last_links=[(i,j) for i,j in self.last_links if self.active[i] and self.active[j] and not self.blackout]

    def deliver(self,sender,receiver,tick):
        self.attempts+=1
        allowed=not self.blackout and all(not isinstance(i,(int,np.integer)) or self.active[i] for i in (sender,receiver))
        if allowed and self.loss:allowed=self.rng.random()>=self.loss
        if not allowed:self.dropped+=1
        return allowed

    def update(self, positions, velocities, headings, tick, radius):
        if tick % self.period:
            return
        inboxes = [[] for _ in positions]
        self.last_links = []
        delivered=set()
        for sender, (p, v) in enumerate(zip(positions, velocities)):
            if not self.active[sender]:continue
            payload = WIRE.pack(sender, tick, *p, *v, float(headings[sender]))
            values = WIRE.unpack(payload)
            packet = Packet(values[0], values[1], (values[2], values[3]), (values[4], values[5]), values[6])
            for receiver, target in enumerate(positions):
                if sender != receiver and self.active[receiver] and np.linalg.norm(p-target) <= radius and self.deliver(sender,receiver,tick):
                    inboxes[receiver].append(packet)
                    self.messages += 1
                    self.payload_bytes += len(payload)
                    delivered.add((sender,receiver))
        self.last_links=sorted((i,j) for i,j in delivered if i<j and (j,i) in delivered)
        self.inboxes = [tuple(box) for box in inboxes]

    def receive(self, receiver, positions, radius):
        # Drop packets from peers that have since left radio range. No forwarding.
        return tuple(packet for packet in self.inboxes[receiver]
                     if self.active[receiver] and self.active[packet.sender] and not self.blackout and np.linalg.norm(positions[packet.sender]-positions[receiver]) <= radius)

    def active_links(self, positions, radius):
        return [(i, j) for i, j in self.last_links if np.linalg.norm(positions[i]-positions[j]) <= radius]
