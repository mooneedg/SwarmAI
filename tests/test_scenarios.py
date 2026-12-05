"""Scenario tests use real motion, radio routing, mission events, and models."""
import math
import numpy as np
import pytest
from backend.simulation import Config,Simulation
from tests.test_simulation import assert_valid


def world(**changes):
    config=dict(robot_count=3,seed=7,width=12,depth=12,layout='open',mode='mission',mission='destination',task_count=3,sensor_range=4,communication_range=15,obstacle_count=2)
    config.update(changes)
    return Simulation(Config(**config))


@pytest.mark.parametrize('seed',[7,19])
@pytest.mark.parametrize('count',[2,4])
@pytest.mark.parametrize('pattern',['linear_x','linear_z','circle'])
def test_dynamic_obstacle_patterns_preserve_collision_checks(seed,count,pattern):
    sim=world(seed=seed,robot_count=count,dynamic_count=1,dynamic_pattern=pattern)
    initial=dict(sim.obstacles[-1])
    for _ in range(180):sim.step();assert_valid(sim)
    assert initial!=sim.obstacles[-1]


def test_moving_obstacle_stops_before_robot_overlap():
    sim=world(robot_count=1,dynamic_count=1)
    obstacle=sim.obstacles[-1]
    sim.positions[0]=[obstacle['x']+obstacle['width']+sim.radius+.001,obstacle['z']+.5]
    before=dict(obstacle)
    sim.step(np.zeros((1,2)))
    assert obstacle==before and sim.collisions['obstacle']==1
    assert_valid(sim)


@pytest.mark.parametrize('seed',[7,19])
@pytest.mark.parametrize('count',[2,4])
def test_disabled_robot_is_solid_and_task_is_reassigned(seed,count):
    sim=world(seed=seed,robot_count=count,task_count=1)
    sim.prepare_step()
    task=next(t for t in sim.missions.tasks if t.owner is not None);owner=task.owner
    sim.set_robot_active(owner,False);position=sim.positions[owner].copy()
    assert task.owner is None and task.status=='pending'
    for _ in range(61):sim.step();assert_valid(sim)
    np.testing.assert_equal(position,sim.positions[owner])
    assert not sim.state()['robots'][owner]['enabled']
    assert task.owner is not None and task.owner!=owner
    recovery=sim.missions.recoveries[0]
    assert recovery['recovery_seconds']==pytest.approx(recovery['reassigned_at']-recovery['failed_at'])
    assert all(p.sender!=owner for box in sim.radio.inboxes for p in box)
    sim.set_robot_active(owner,True)
    assert sim.active[owner]


def test_carried_load_is_released_at_a_safe_adjacent_location():
    sim=world(mission='warehouse',robot_count=2,task_count=1)
    task=sim.missions.tasks[0];task.owner=0;task.status='active';sim.missions.agents[0].assignment=0
    sim.set_robot_active(0,False)
    assert task.owner is None and task.status=='pending' and task.pickup==task.beacon
    assert .9<=math.dist(task.pickup,sim.positions[0])<=2
    assert all(math.dist(task.pickup,p)>.8 for p in sim.positions)
    for _ in range(3600):
        sim.step();assert_valid(sim)
        if sim.missions.finished():break
    assert task.status=='completed' and task.owner==1
    history=[event['event'] for event in sim.missions.events]
    assert history.index('released')<history.index('assigned')<history.index('pickup')<history.index('delivered')


def test_all_failed_robots_cannot_complete_tasks():
    sim=world()
    for i in range(3):sim.set_robot_active(i,False)
    before=sim.positions.copy()
    for _ in range(180):sim.step()
    np.testing.assert_equal(before,sim.positions)
    assert not sim.missions.state(sim.positions)['success']
    assert sim.radio.messages==0


def test_scheduled_failure_uses_simulation_time():
    sim=world(failure_after=.5,failure_robot=1)
    for _ in range(30):sim.step()
    assert sim.active[1]
    sim.step();assert not sim.active[1]
    assert sim.scenarios.events[0]['time']==.5


@pytest.mark.parametrize('loss',[0,.5,1])
@pytest.mark.parametrize('seed',[7,19])
def test_communication_disruption_is_deterministic_and_affects_task_messages(loss,seed):
    a,b=world(packet_loss=loss,seed=seed),world(packet_loss=loss,seed=seed)
    for _ in range(61):a.step();b.step()
    assert a.state()==b.state()
    if loss==1:
        assert a.radio.messages==0 and a.radio.dropped>0
        assert not a.radio.active_links(a.positions,15)
        assert all(t.owner is None for t in a.missions.tasks)
    elif loss==0:assert a.radio.messages>0 and a.radio.dropped==0
    else:assert a.radio.messages>0 and a.radio.dropped>0


def test_periodic_blackout_blocks_all_protocols_and_recovers():
    sim=world(blackout_period=2,blackout_duration=1)
    for _ in range(60):sim.step()
    assert sim.radio.messages==0 and all(t.owner is None for t in sim.missions.tasks)
    for _ in range(31):sim.step()
    assert sim.radio.messages>0 and any(t.owner is not None for t in sim.missions.tasks)


def test_hidden_targets_are_not_published_before_sensor_discovery():
    sim=world(mission='search_rescue',robot_count=1,task_count=1,sensor_range=1,communication_range=15)
    task=sim.missions.tasks[0];task.pickup=(9.25,9.25);task.beacon=task.pickup;sim.positions[:]=[2.25,2.25]
    sim.prepare_step();report=sim.missions.state(sim.positions)
    assert not task.discovered and report['tasks']==[] and task.owner is None
    assert sim.missions.agents[0].discoveries==set()
    sim.positions[:]=[9.25,9.25];sim._prepared_tick=-1;sim.prepare_step()
    assert task.discovered and sim.missions.discovery_count==1
    assert any(e['event']=='discovered' for e in sim.missions.events)


def test_maps_and_targets_share_only_over_permitted_radio():
    sim=world(mission='search_rescue',robot_count=3,task_count=1,sensor_range=1,communication_range=2)
    sim.positions[:]=[[2.25,2.25],[3.25,2.25],[10.25,10.25]]
    agents=sim.missions.agents
    agents[0].navigator.map.known.add((5,5));agents[0].navigator.map.observed_at[(5,5)]=10
    agents[0].navigator.map.blocked.add((5,5));agents[0].discoveries.add(0)
    sim.missions.share_discoveries(sim.positions,30,sim.radio,2)
    assert (5,5) in agents[1].navigator.map.blocked and agents[1].discoveries=={0}
    assert (5,5) not in agents[2].navigator.map.known and not agents[2].discoveries
    assert sim.missions.shared_cells>0 and sim.radio.payload_bytes>0


def test_stale_shared_map_does_not_override_fresh_sensor_data():
    sim=world(mission='exploration',robot_count=2,communication_range=15)
    a,b=sim.missions.agents
    for agent,stamp in ((a,10),(b,20)):
        agent.navigator.map.known.add((5,5));agent.navigator.map.observed_at[(5,5)]=stamp
    a.navigator.map.blocked.add((5,5))
    sim.missions.share_discoveries(sim.positions,30,sim.radio,15)
    assert (5,5) not in b.navigator.map.blocked


@pytest.mark.parametrize('mission',['search_rescue','exploration'])
@pytest.mark.parametrize('seed',[7,19])
@pytest.mark.parametrize('count',[2,4])
def test_new_missions_use_seeded_local_discovery_and_safe_motion(mission,seed,count):
    a,b=world(mission=mission,seed=seed,robot_count=count),world(mission=mission,seed=seed,robot_count=count)
    assert a.missions.completion_time is None
    for _ in range(180):a.step();b.step();assert_valid(a)
    assert a.state()==b.state()
    state=a.missions.state(a.positions)
    known=set().union(*(agent.navigator.map.known for agent in a.missions.agents))
    assert state['exploration_coverage']==len(known & a.missions.cells)/len(a.missions.cells)
    assert state['exploration_coverage']>0 and a.distance>0
    assert state['map_shares']>0


@pytest.mark.parametrize('settings',[{'dynamic_count':9},{'dynamic_speed':float('nan')},{'dynamic_pattern':'teleport'},{'packet_loss':1.1},{'blackout_duration':2,'blackout_period':1},{'failure_after':1,'failure_robot':79},{'coverage_goal':0}])
def test_invalid_scenario_config_rejected(settings):
    with pytest.raises(ValueError):Config(**settings)


def test_phase4_actor_schema_supports_new_mission_adapters(tmp_path):
    from backend.marl.model import SharedPPO,save_checkpoint,PolicyExecutor
    from backend.marl.config import TrainConfig
    from backend.marl.features import observations,OBS_SIZE
    path=tmp_path/'compatible.pt';save_checkpoint(path,SharedPPO(16),None,TrainConfig(hidden_size=16),1)
    for mission in ('search_rescue','exploration'):
        sim=world(mission=mission,dynamic_count=1)
        driver=PolicyExecutor(path)
        for _ in range(12):sim.step(driver.velocities(sim));assert_valid(sim)
        assert observations(sim).shape==(3,OBS_SIZE)


@pytest.mark.parametrize('seed',[7,19])
@pytest.mark.parametrize('count',[2,4])
@pytest.mark.parametrize('mission',['search_rescue','exploration'])
def test_new_missions_can_finish_from_real_events(mission,seed,count):
    sim=world(mission=mission,seed=seed,robot_count=count,task_count=2)
    for _ in range(7200):
        sim.step();assert_valid(sim)
        if sim.missions.finished():break
    report=sim.missions.state(sim.positions)
    assert report['success'] and report['completion_time'] is not None
    if mission=='search_rescue':
        assert report['discovered_targets']==2 and report['counts']['completed']==2
        for task in sim.missions.tasks:
            history=[event['event'] for event in sim.missions.events if event['task']==task.id]
            assert history.index('discovered')<history.index('pickup')<history.index('delivered')
    else:assert report['exploration_coverage']>=sim.config.coverage_goal


def test_runtime_scenario_commands_are_validated_and_keep_radio_controls_independent():
    from backend.main import Runtime
    runtime=Runtime();runtime.command({'command':'reset','config':{'robot_count':2,'mission':'exploration','mode':'mission','layout':'open'}})
    runtime.command({'command':'robot','robot':0,'enabled':False})
    assert not runtime.sim.active[0]
    runtime.command({'command':'disruption','config':{'packet_loss':1}})
    for _ in range(30):runtime.sim.step()
    assert runtime.sim.radio.messages==0
    for command in ({'command':'robot','robot':99,'enabled':False},{'command':'robot','robot':1,'enabled':'false'},{'command':'disruption','config':{'robot_count':5}},{'command':'disruption','config':{'packet_loss':2}}):
        with pytest.raises(ValueError):runtime.command(command)
    assert len(runtime.sim.positions)==2 and runtime.sim.config.packet_loss==1


def test_no_discovery_exchange_during_blackout():
    sim=world(mission='exploration',blackout_period=10,blackout_duration=2)
    sim.prepare_step()
    assert sim.missions.map_shares==0 and sim.radio.payload_bytes==0 and sim.radio.dropped>0


def test_failed_formation_slot_returns_to_auction_even_after_first_completion():
    sim=world(mission='formation',robot_count=2)
    task=sim.missions.tasks[0];task.owner=0;task.status='completed';sim.missions.agents[0].assignment=0
    sim.set_robot_active(0,False)
    assert task.status=='pending' and task.owner is None
    assert not sim.missions.state(sim.positions)['success']


def test_repaired_independent_robot_resumes_motion_without_teleport():
    sim=world(mode='independent',mission='none',robot_count=1)
    sim.set_robot_active(0,False);before=sim.positions.copy()
    for _ in range(10):sim.step()
    np.testing.assert_equal(before,sim.positions)
    sim.set_robot_active(0,True);sim.step()
    assert 0<np.linalg.norm(sim.positions-before)<=sim.cruise_speed*sim.dt+1e-9
    assert_valid(sim)


@pytest.mark.parametrize('visible',[True,False])
def test_failed_body_triggers_replanning_only_after_local_observation(visible):
    sim=world(robot_count=2,task_count=1,sensor_range=2)
    sim.positions[:]=[[3.25,3.25],[4.75 if visible else 9.25,3.25]]
    task=sim.missions.tasks[0];task.owner=0;task.status='active';task.destination=(8.25,3.25)
    sim.missions.agents[0].assignment=0
    sim.prepare_step()
    agent=sim.missions.agents[0]
    agent.navigator.command(sim.positions[0],task.destination,sim.observation(0),0,sim.dt)
    before=agent.navigator.replans
    sim.set_robot_active(1,False);sim.step()
    if visible:
        assert agent.navigator.replans>before
        assert agent.navigator.map.cell((4.25,3.25)) in agent.navigator.map.blocked
    else:assert agent.navigator.map.cell(sim.positions[1]) not in agent.navigator.map.known
    assert_valid(sim)


@pytest.mark.parametrize('mission',['search_rescue','exploration'])
def test_new_missions_train_with_the_existing_ppo_contract(tmp_path,mission):
    from backend.marl.config import TrainConfig
    from backend.marl.trainer import train
    config=TrainConfig(updates=1,rollout_steps=8,environments=1,robots=2,episode_steps=16,epochs=1,minibatch_size=8,hidden_size=16,missions=(mission,),layouts=('open',))
    result=train(config,tmp_path/mission)
    assert result['status']=='completed' and result['actor_parameter_change']>0
    assert result['agent_steps']==16 and np.isfinite(result['history'][0]['value_loss'])


@pytest.mark.parametrize('seed',[7,19])
@pytest.mark.parametrize('count',[2,4])
@pytest.mark.parametrize('mission',['search_rescue','exploration'])
def test_new_missions_work_in_maze_presets(seed,count,mission):
    sim=world(seed=seed,robot_count=count,mission=mission,layout='maze',obstacle_count=2,dynamic_count=1)
    for _ in range(120):sim.step();assert_valid(sim)
    assert sim.missions.coverage()>0 and sim.distance>0
