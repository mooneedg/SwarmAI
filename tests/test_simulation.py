import math
import numpy as np
import pytest
from backend.simulation import Config, Simulation


def assert_valid(sim):
    for i, p in enumerate(sim.positions):
        assert sim.radius-1e-9 <= p[0] <= sim.config.width-sim.radius+1e-9
        assert sim.radius-1e-9 <= p[1] <= sim.config.depth-sim.radius+1e-9
        assert not any(sim._disc_box(p, o) for o in sim.obstacles)
        for q in sim.positions[:i]:
            assert np.linalg.norm(p-q) >= 2*sim.radius-1e-9


@pytest.mark.parametrize('layout', ['empty', 'blocks', 'corridor'])
def test_initialization_and_motion_remain_valid(layout):
    sim = Simulation(Config(robot_count=40, width=12, depth=12, layout=layout))
    assert_valid(sim)
    for _ in range(400):
        sim.step()
        assert_valid(sim)


def test_free_movement():
    sim = Simulation(Config(robot_count=1, layout='empty'))
    sim.positions[:] = [5,5]
    sim.velocities[:] = [1.2,0]
    for _ in range(60):
        sim.step()
    np.testing.assert_allclose(sim.positions[0], [6.2,5])
    assert sim.time == 1
    assert sim.distance == pytest.approx(1.2)
    assert sim.state()['robots'][0]['heading'] == 0


def test_boundary_reflection():
    sim = Simulation(Config(robot_count=1, layout='empty'))
    sim.positions[:] = [.321,5]
    sim.velocities[:] = [-1.2,0]
    sim.step()
    assert sim.velocities[0,0] > 0
    assert sim.collisions['boundary'] == 1
    assert_valid(sim)


def test_obstacle_response():
    sim = Simulation(Config(robot_count=1))
    o = sim.obstacles[0]
    sim.positions[:] = [o['x']-sim.radius-.001, o['z']+.5]
    sim.velocities[:] = [1.2,0]
    old = sim.positions.copy()
    sim.step()
    np.testing.assert_equal(sim.positions, old)
    assert sim.velocities[0,0] < 0
    assert sim.distance == 0
    assert sim.collisions['obstacle'] == 1
    assert_valid(sim)


def test_robot_response():
    sim = Simulation(Config(robot_count=2, layout='empty'))
    sim.positions[:] = [[5,5], [5.65,5]]
    sim.velocities[:] = [[1.2,0], [-1.2,0]]
    old = sim.positions.copy()
    sim.step()
    np.testing.assert_equal(sim.positions, old)
    assert sim.velocities[0,0] < 0 and sim.velocities[1,0] > 0
    assert sim.collisions['robot'] == 1
    assert_valid(sim)


def test_reproducibility():
    a, b = Simulation(Config(seed=123)), Simulation(Config(seed=123))
    for _ in range(100):
        a.step()
        b.step()
    assert a.state() == b.state()
    assert Simulation(Config(seed=124)).state()['robots'] != a.state()['robots']


@pytest.mark.parametrize('kwargs', [{'robot_count':0},{'robot_count':81},{'width':10},{'seed':-1},{'layout':'unknown'},{'sensor_range':0},{'width':float('nan')},{'seed':1.5},{'robot_count':True},{'depth':'30'}])
def test_invalid_config(kwargs):
    with pytest.raises(ValueError):
        Config(**kwargs)


def test_chain_rollback_preserves_separation():
    sim = Simulation(Config(robot_count=3, layout='empty'))
    sim.positions[:] = [[5,5],[5.65,5],[6.30,5]]
    sim.velocities[:] = [[1.2,0],[1.2,0],[-1.2,0]]
    sim.step()
    assert_valid(sim)


def test_maximum_population():
    sim = Simulation(Config(robot_count=80, width=12, depth=12, layout='corridor'))
    for _ in range(120):
        sim.step()
    assert_valid(sim)
