import math
import numpy as np
import pytest
from backend.navigation import Grid, Navigator
from backend.algorithms import Observation
from backend.simulation import Config, Simulation


def test_astar_routes_around_inflated_obstacle_with_clearance():
    grid=Grid(12,12)
    obstacle={'x':5,'z':3,'width':2,'depth':6}
    grid.blocked=grid.occupancy([obstacle])
    route=grid.path((2.25,6.25),(9.25,6.25))
    assert route and route[-1]==(9.25,6.25)
    for a,b in zip([(2.25,6.25)]+route,route):
        for t in np.linspace(0,1,20):
            p=np.array(a)*(1-t)+np.array(b)*t
            closest=np.clip(p,[5,3],[7,9])
            assert np.linalg.norm(p-closest)>.32
            assert .32<p[0]<11.68 and .32<p[1]<11.68


def test_astar_shortest_manhattan_route_and_stable_ties():
    grid=Grid(12,12)
    a=grid.path((2.25,2.25),(4.25,4.25))
    b=grid.path((2.25,2.25),(4.25,4.25))
    assert a==b
    assert sum(math.dist(x,y) for x,y in zip(a,a[1:]))==pytest.approx(4)


@pytest.mark.parametrize('goal',[(-1,5),(12,5),(.1,5),(float('nan'),5)])
def test_invalid_destinations(goal):
    assert not Grid(12,12).path((2.25,2.25),goal)


def test_unreachable_and_narrow_corridor_rejected():
    grid=Grid(12,12)
    grid.blocked=grid.occupancy([{'x':5,'z':0,'width':2,'depth':12}])
    assert not grid.path((2.25,6.25),(9.25,6.25))
    grid.blocked=grid.occupancy([{'x':4,'z':0,'width':1,'depth':5.8},{'x':4,'z':6.2,'width':1,'depth':5.8}])
    assert not grid.path((2.25,6.25),(9.25,6.25))


def test_map_reveal_does_not_leak_distant_obstacles():
    nav=Navigator(0,12,12)
    truth={(4,4),(18,18)}
    nav.map.reveal((2.25,2.25),1,truth)
    assert (4,4) in nav.map.blocked
    assert (18,18) not in nav.map.known and (18,18) not in nav.map.blocked


def test_replan_after_a_route_cell_becomes_observed_blocked():
    nav=Navigator(0,12,12);obs=Observation((0,0),(),())
    p=(2.25,6.25);goal=(9.25,6.25)
    nav.command(p,goal,obs,0,1/60)
    initial=nav.route.copy();old_replans=nav.replans
    changed=nav.map.cell((4.25,6.25));assert changed in [nav.map.cell(q) for q in initial]
    nav.map.blocked.add(changed)
    nav.command(p,goal,obs,1,1/60)
    assert nav.replans==old_replans+1
    assert changed not in [nav.map.cell(q) for q in nav.route]


def test_waypoint_navigation_arrives_and_stops():
    nav=Navigator(0,12,12);p=np.array([2.25,2.25]);goal=(4.25,4.25)
    for tick in range(600):
        velocity=nav.command(p,goal,Observation((0,0),(),()),tick,1/60)
        p+=velocity/60
    assert math.dist(p,goal)<.16
    np.testing.assert_equal(velocity,[0,0])


def test_deadlock_detection_and_observed_recovery():
    nav=Navigator(2,12,12);p=np.array([5.25,5.25]);goal=(8.25,5.25);obs=Observation((0,0),(),())
    nav.map.known={(x,z) for x in range(7,15) for z in range(7,15)}
    for tick in range(181):nav.command(p,goal,obs,tick,1/60)
    assert nav.deadlocks==1 and nav.recovery_until>180
    for tick in range(181,300):
        velocity=nav.command(p,goal,obs,tick,1/60);p+=velocity/60
    assert nav.resolved>=1 and math.dist(p,(5.25,5.25))>.25


def test_displaced_robot_replans_before_diagonal_corner_cut():
    nav=Navigator(0,12,12);obs=Observation((0,0),(),())
    nav.map.blocked.add((6,14))
    p=np.array([3.508371396585121,7.465093066594184]);goal=(2.25,2.25)
    nav.goal=goal;nav.route=[(3.25,6.75),(3.25,6.25)];nav.last_plan=1000
    velocity=nav.command(p,goal,obs,1088,1/60)
    assert np.linalg.norm(velocity)>0
    assert nav.replans==1
    assert nav.map.valid(p+velocity/60)


def test_finished_waypoint_does_not_leave_a_visible_route():
    nav=Navigator(0,12,12);obs=Observation((0,0),(),())
    nav.route=[(4.25,4.25)];nav.goal=(4.25,4.25)
    velocity=nav.command((4.2,4.25),(4.25,4.25),obs,10,1/60)
    np.testing.assert_equal(velocity,[0,0])
    assert nav.route==[]


def test_seeded_warehouse_robot_does_not_freeze_with_visible_route():
    sim=Simulation(Config(robot_count=4,width=12,depth=12,layout='random',
                          mission='warehouse',mode='mission',seed=7,task_count=3,
                          obstacle_count=3,sensor_range=4,communication_range=8))
    stopped=[0]*4
    for _ in range(1200):
        sim.step()
        for i,agent in enumerate(sim.missions.agents):
            navigator=agent.navigator
            stalled=(agent.assignment is not None and navigator.route and navigator.goal is not None
                     and math.dist(sim.positions[i],navigator.goal)>.4
                     and np.linalg.norm(sim.velocities[i])<.001)
            stopped[i]=stopped[i]+1 if stalled else 0
            assert stopped[i]<120, f'R{i+1} stopped with a visible route at step {sim.steps}'
