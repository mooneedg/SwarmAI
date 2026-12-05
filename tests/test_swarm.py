"""Local behavior, information boundaries, radio accounting, and system invariants."""
from dataclasses import FrozenInstanceError
import numpy as np
import pytest
from backend.algorithms import Neighbor, Observation, Surface, decide, terms
from backend.communication import Radio, WIRE
from backend.evaluation import swarm_metrics
from backend.simulation import Config, Simulation
from tests.test_simulation import assert_valid


def local(velocity=(0,1.2), offset=(1,0), peer_velocity=(0,1.2)):
    return Observation(velocity,(Neighbor(1,offset,peer_velocity,0),),())


def test_separation_steers_away():
    obs=local(offset=(.8,0))
    assert terms(obs)[0][0] < 0
    assert decide(obs,2,0,0,1/60)[0] < 0


def test_alignment_steers_toward_neighbor_velocity():
    obs=local(offset=(3,0),peer_velocity=(1.2,0))
    before=np.linalg.norm(np.asarray(obs.velocity)-obs.neighbors[0].velocity)
    after=decide(obs,0,2,0,1/60)
    assert np.linalg.norm(after-obs.neighbors[0].velocity)<before


def test_cohesion_steers_toward_local_center():
    obs=local(offset=(3,0))
    assert decide(obs,0,0,2,1/60)[0] > 0


def test_zero_weights_leave_free_cruising_unchanged():
    obs=local(offset=(.8,0),peer_velocity=(1.2,0))
    np.testing.assert_allclose(decide(obs,0,0,0,1/60),obs.velocity)


def test_obstacle_avoidance_opposes_approach():
    obs=Observation((1.2,0),(),(Surface((.5,0),(-1,0),.18),))
    assert decide(obs,0,0,0,1/60)[0] < 1.2


def test_sensor_limit_and_no_hidden_world_dependence():
    sim=Simulation(Config(robot_count=3,layout='empty',sensor_range=2,communication_range=.5,mode='swarm'))
    sim.positions[:]=[[5,5],[6,5],[12,12]]
    sim.velocities[:]=[[0,1.2],[1.2,0],[-1.2,0]]
    first=sim.observation(0)
    assert [p.id for p in first.neighbors]==[1]
    sim.positions[2]=[20,20]
    sim.velocities[2]=[0,-1.2]
    second=sim.observation(0)
    assert first==second
    np.testing.assert_equal(decide(first,1,1,1,sim.dt),decide(second,1,1,1,sim.dt))
    assert not hasattr(first,'positions') and not hasattr(first,'obstacles')
    with pytest.raises(FrozenInstanceError):
        first.velocity=(0,0)


def test_outside_sensor_obstacle_is_hidden():
    sim=Simulation(Config(robot_count=1,layout='empty',sensor_range=1,communication_range=.5))
    sim.positions[:]=[5,5]
    sim.obstacles=[{'x':7,'z':4,'width':4,'depth':4}]
    assert not sim.observation(0).surfaces
    sim.obstacles[0]['x']=5.8
    surfaces=sim.observation(0).surfaces
    assert len(surfaces)==1
    assert surfaces[0].offset==pytest.approx((.8,0))
    assert not hasattr(surfaces[0],'width')


def test_radio_reaches_only_permitted_peers_and_drops_leavers():
    sim=Simulation(Config(robot_count=3,layout='empty',sensor_range=.5,communication_range=3))
    sim.positions[:]=[[5,5],[8,5],[8.01,5]]
    sim.radio.update(sim.positions,sim.velocities,sim.headings,0,3)
    obs=sim.observation(0)
    assert [p.id for p in obs.neighbors]==[1]
    assert sim.radio.receive(0,sim.positions,3)[0].position==(8,5)
    assert sim.radio.receive(0,sim.positions,3)[0].velocity==tuple(sim.velocities[1])
    assert sim.radio.receive(0,sim.positions,3)[0].heading==sim.headings[1]
    sim.positions[1]=[8.1,5]
    assert not sim.radio.receive(0,sim.positions,3)
    assert not sim.observation(0).neighbors


def test_radio_does_not_forward_remote_packets():
    sim=Simulation(Config(robot_count=3,layout='empty',sensor_range=.5,communication_range=2))
    sim.positions[:]=[[5,5],[7,5],[9,5]]
    sim.radio.update(sim.positions,sim.velocities,sim.headings,0,2)
    assert [p.sender for p in sim.radio.receive(0,sim.positions,2)]==[1]
    assert [p.sender for p in sim.radio.receive(1,sim.positions,2)]==[0,2]


def test_radio_fixed_rate_and_exact_payload_volume():
    radio=Radio(2)
    positions=np.array([[5.,5.],[6.,5.]])
    velocities=np.array([[1.2,0],[0,1.2]])
    for tick in range(60):
        radio.update(positions,velocities,[0,np.pi/2],tick,2)
    assert radio.messages==20
    assert radio.payload_bytes==20*WIRE.size==960
    assert radio.last_links==[(0,1)]
    assert radio.inboxes[0][0].tick==54


def test_no_radio_messages_out_of_range():
    radio=Radio(2)
    radio.update(np.array([[0.,0.],[3,0]]),np.zeros((2,2)),[0,0],0,2)
    assert radio.messages==radio.payload_bytes==0


@pytest.mark.parametrize('layout',['empty','blocks','corridor'])
def test_swarm_motion_preserves_collision_invariants(layout):
    sim=Simulation(Config(robot_count=16,layout=layout,width=12,depth=12,mode='swarm'))
    for _ in range(180):
        sim.step()
        assert_valid(sim)
        assert np.max(np.linalg.norm(sim.velocities,axis=1)) <= 1.2+1e-9


def test_avoidance_before_contact():
    sim=Simulation(Config(robot_count=1,layout='blocks',mode='swarm'))
    o=sim.obstacles[0]
    sim.positions[:]=[o['x']-1.,o['z']+.5]
    sim.velocities[:]=[1.2,0]
    for _ in range(100):
        sim.step()
    assert sim.collisions['obstacle']==0
    assert sim.positions[0,0]<o['x']-sim.radius


def test_peer_avoidance_before_contact():
    sim=Simulation(Config(robot_count=2,layout='empty',mode='swarm'))
    sim.positions[:]=[[5,5],[7,5]]
    sim.velocities[:]=[[1.2,0],[-1.2,0]]
    sim.headings[:]=[0,np.pi]
    for _ in range(120):sim.step()
    assert sim.collisions['robot']==0
    assert np.linalg.norm(sim.positions[0]-sim.positions[1])>2*sim.radius


def test_radio_alignment_improves_over_time_without_remote_sensor_access():
    sim=Simulation(Config(robot_count=2,layout='empty',mode='swarm',sensor_range=.5,
                          communication_range=10,separation_weight=0,cohesion_weight=0,alignment_weight=3))
    sim.positions[:]=[[10,10],[14,10]]
    sim.velocities[:]=[[1.2,0],[0,1.2]]
    before=swarm_metrics(sim.positions,sim.velocities)['alignment']
    for _ in range(100):sim.step()
    assert swarm_metrics(sim.positions,sim.velocities)['alignment']>before+.1
    assert len(sim.observation(0).neighbors)==1
    assert np.linalg.norm(sim.positions[1]-sim.positions[0])>sim.config.sensor_range


def test_cohesion_reduces_pair_distance_in_free_space():
    sim=Simulation(Config(robot_count=2,layout='empty',mode='swarm',sensor_range=.5,
                          communication_range=10,separation_weight=0,alignment_weight=0,cohesion_weight=2))
    sim.positions[:]=[[10,10],[14,10]]
    sim.velocities[:]=[[0,1.2],[0,1.2]]
    for _ in range(100):sim.step()
    assert np.linalg.norm(sim.positions[1]-sim.positions[0])<4


def test_swarm_seed_and_packets_are_reproducible():
    a,b=Simulation(Config(mode='swarm')),Simulation(Config(mode='swarm'))
    for _ in range(100):
        a.step();b.step()
    assert a.state()==b.state()


def test_metrics_have_defined_units_and_edge_cases():
    positions=np.array([[0.,0.],[4.,0.]])
    aligned=np.array([[1.,0.],[1.,0.]])
    metrics=swarm_metrics(positions,aligned)
    assert metrics=={'average_separation':4.,'cohesion_radius':2.,'alignment':1.}
    assert swarm_metrics(positions,np.array([[1.,0.],[-1.,0.]]))['alignment']==0
    single=swarm_metrics(positions[:1],aligned[:1])
    assert single['average_separation'] is None and single['cohesion_radius']==0


def test_path_history_is_bounded_and_resettable():
    sim=Simulation(Config(robot_count=1,layout='empty'))
    for _ in range(700):sim.step()
    assert len(sim.paths[0])==101
    assert len(Simulation(sim.config).paths[0])==1


@pytest.mark.parametrize('kwargs',[{'mode':'leader'},{'separation_weight':-1},{'alignment_weight':float('nan')},{'cohesion_weight':6}])
def test_invalid_swarm_configuration(kwargs):
    with pytest.raises(ValueError):Config(**kwargs)
