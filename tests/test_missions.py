import math
import numpy as np
import pytest
from backend.missions import Task, Offer, choose_bid, formation_slots
from backend.simulation import Config, Simulation
from tests.test_simulation import assert_valid


def make(mission='destination',**kwargs):
    args=dict(robot_count=3,width=12,depth=12,layout='open',mission=mission,mode='mission',task_count=3,sensor_range=10,communication_range=15)
    args.update(kwargs)
    return Simulation(Config(**args))


@pytest.mark.parametrize('layout,count',[('open',0),('warehouse',4),('maze',3),('random',6)])
def test_generated_layout_objectives_and_starts_are_reachable(layout,count):
    sim=make(layout=layout,obstacle_count=count)
    mission=sim.missions
    assert len(sim.obstacles)==count
    assert_valid(sim)
    for point in list(sim.positions)+[t.destination for t in mission.tasks]:
        assert mission.full_map.cell(point) in mission.cells
        assert mission.full_map.path(sim.positions[0],point)


def test_task_claim_is_atomic_and_never_reassigned_by_another_bid():
    task=Task(0,'destination',None,(5,5),(5,5))
    assert task.grant([(3.,2),(2.,1),(2.,0)])==0
    assert task.owner==0 and task.status=='assigned'
    assert task.grant([(1.,2)]) is None and task.owner==0


def test_task_auction_cannot_reach_outside_radio_range():
    sim=make(robot_count=1,task_count=1,communication_range=.5)
    task=sim.missions.tasks[0];task.beacon=(2.25,2.25)
    sim.positions[:]=[9.25,9.25]
    sim.missions.auctions(sim.positions,0,sim.radio,.5)
    assert task.owner is None and sim.radio.messages==0
    sim.positions[:]=[2.25,2.25]
    sim.missions.auctions(sim.positions,30,sim.radio,.5)
    assert task.owner==0 and sim.radio.messages==3  # offer, bid, grant


def test_one_active_task_per_robot_after_competing_auctions():
    sim=make(task_count=8)
    sim.missions.auctions(sim.positions,0,sim.radio,15)
    owned=[t.owner for t in sim.missions.tasks if t.status!='pending']
    assert len(owned)==len(set(owned))


@pytest.mark.parametrize('mission',['destination','warehouse','resource'])
def test_actual_mission_completes_from_navigation_events(mission):
    sim=make(mission)
    for _ in range(2400):
        sim.step()
        if sim.missions.completion_time is not None:break
    report=sim.state()['mission']
    assert report['success'] and report['counts']['completed']==3
    assert report['completion_time']==sim.time
    assert sim.distance>0
    if mission!='destination':
        assert sum(e['event']=='pickup' for e in report['events'])==3
        assert sum(e['event']=='delivered' for e in report['events'])==3
        for task in sim.missions.tasks:
            events=[e['event'] for e in report['events'] if e['task']==task.id]
            assert events.index('pickup')<events.index('delivered')


def test_pickup_delivery_require_owner_proximity_and_low_speed():
    sim=make('warehouse',robot_count=1,task_count=1)
    task=sim.missions.tasks[0];task.owner=0;task.status='assigned';sim.missions.agents[0].assignment=0
    p=np.array([task.destination]);v=np.zeros((1,2))
    sim.missions.after_step(p,v,1)
    assert task.status=='assigned'  # cannot deliver an uncollected package
    sim.missions.after_step(np.array([task.pickup]),np.array([[1.2,0]]),2)
    assert task.status=='assigned'
    sim.missions.after_step(np.array([task.pickup]),v,3)
    assert task.status=='active'
    sim.missions.after_step(np.array([task.destination]),np.array([[1.2,0]]),4)
    assert task.status=='active'
    sim.missions.after_step(np.array([task.destination]),v,5)
    assert task.status=='completed' and task.completed_at==5/60


@pytest.mark.parametrize('shape',['line','v','circle'])
def test_formation_acquires_and_maintains_slots(shape):
    sim=make('formation',formation=shape)
    for _ in range(2400):
        sim.step()
        if sim.state()['mission']['success']:break
    report=sim.state()['mission']
    assert report['success'] and report['counts']['completed']==3
    positions=sim.positions.copy()
    for _ in range(60):sim.step()
    assert sim.state()['mission']['success']
    assert np.max(np.linalg.norm(sim.positions-positions,axis=1))<.2
    owner=sim.missions.tasks[0].owner
    sim.positions[owner]+=[0,.6]
    assert not sim.state()['mission']['success']
    for _ in range(600):sim.step()
    assert sim.state()['mission']['success']


def test_formation_shapes_have_safe_slot_spacing():
    for shape in ('line','v','circle'):
        slots=formation_slots(shape,8,(15,15),1.4)
        assert min(math.dist(a,b) for i,a in enumerate(slots) for b in slots[:i])>.64


def test_invalid_blocked_and_unreachable_objectives_rejected():
    with pytest.raises(ValueError):make(objective_x=-1,objective_z=3)
    with pytest.raises(ValueError):make(layout='warehouse',obstacle_count=1,objective_x=6,objective_z=6)
    sim=make()
    with pytest.raises(ValueError):sim.missions.validate_objective((100,100))


def test_mission_seed_reproducibility_includes_bids_routes_and_events():
    a,b=make('warehouse'),make('warehouse')
    for _ in range(120):a.step();b.step()
    assert a.state()==b.state()


def test_dynamic_obstacle_is_sensed_then_replanned():
    sim=make(robot_count=1,task_count=1)
    sim.positions[:]=[2.25,6.25]
    task=sim.missions.tasks[0];task.owner=0;task.status='active';task.destination=(9.25,6.25)
    sim.missions.agents[0].assignment=0
    sim.step();nav=sim.missions.agents[0].navigator;before=nav.replans
    sim.add_obstacle({'x':5,'z':4,'width':1,'depth':4})
    sim.step()
    assert nav.replans>before
    for point in nav.route:assert nav.map.cell(point) not in nav.map.blocked


def test_maze_navigation_with_only_local_obstacle_knowledge():
    sim=make(robot_count=1,task_count=1,layout='maze',obstacle_count=3,sensor_range=3,
             objective_x=10.25,objective_z=6.25)
    sim.positions[:]=[1.75,6.25]
    for _ in range(4800):
        sim.step()
        if sim.missions.completion_time is not None:break
    assert sim.state()['mission']['success']
    assert sim.missions.agents[0].navigator.replans>1
    assert sim.collisions['obstacle']==0


def test_mission_clock_excludes_independent_mode_steps():
    sim=make(mode='independent',robot_count=1,task_count=1)
    for _ in range(20):sim.step()
    assert sim.state()['mission']['elapsed_time']==0


def test_unreachable_after_dynamic_block_is_reported_without_motion():
    from backend.navigation import Navigator
    from backend.algorithms import Observation
    nav=Navigator(0,12,12)
    nav.map.blocked=nav.map.occupancy([{'x':5,'z':0,'width':1,'depth':12}])
    velocity=nav.command((2.25,6.25),(9.25,6.25),Observation((0,0),(),()),0,1/60)
    assert nav.unreachable
    np.testing.assert_equal(velocity,[0,0])


@pytest.mark.parametrize('kwargs',[{'mission':'unknown'},{'obstacle_count':-1},{'task_count':0},{'formation_spacing':.1},{'objective_x':3},{'mode':'mission','mission':'none'},{'mode':'mission','mission':'destination','sensor_range':.5}])
def test_invalid_mission_config(kwargs):
    with pytest.raises(ValueError):Config(**kwargs)
