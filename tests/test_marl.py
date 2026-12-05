import json
import numpy as np
import pytest
import torch
from backend.simulation import Config,Simulation
from backend.marl.config import TrainConfig
from backend.marl.environment import MultiRobotEnv,ScenarioFactory
from backend.marl.features import OBS_SIZE,CRITIC_SIZE,ACTIONS,actor_row,observations,critic_observations
from backend.marl.model import SharedPPO,deterministic,save_checkpoint,load_checkpoint,PolicyExecutor
from backend.marl.ppo import gae,update


def scene(**changes):
    values=dict(robot_count=2,width=12,depth=12,layout='open',mission='destination',mode='mission',task_count=2,sensor_range=2,communication_range=3)
    values.update(changes)
    return Config(**values)


def test_observation_dimensions_and_finiteness():
    sim=Simulation(scene());local=observations(sim);central=critic_observations(sim,local,128)
    assert local.shape==(2,OBS_SIZE) and central.shape==(2,CRITIC_SIZE)
    assert np.isfinite(local).all() and np.isfinite(central).all()


def test_hidden_robot_changes_cannot_change_actor_features():
    sim=Simulation(scene(sensor_range=1,communication_range=1))
    sim.positions[:]=[[3,3],[10,10]]
    def own_row():
        return actor_row(sim.positions[0],sim.velocities[0],sim.headings[0],np.array([5,5]),True,False,'destination',1,1,sim.observation(0),12,12)
    before=own_row();sim.positions[1]=[9,10];sim.velocities[1]=[-1.2,0]
    np.testing.assert_equal(before,own_row())


def test_actor_has_no_centralized_context_input():
    deterministic(3);model=SharedPPO(32);sim=Simulation(scene());local=observations(sim)
    with torch.no_grad():before=model.actor(torch.from_numpy(local)).clone()
    central=critic_observations(sim,local,128);central[:,OBS_SIZE:]=999
    with torch.no_grad():after=model.actor(torch.from_numpy(local))
    assert model.actor[0].in_features==OBS_SIZE and model.critic[0].in_features==CRITIC_SIZE
    torch.testing.assert_close(before,after,rtol=0,atol=0)


def test_preparation_is_idempotent_and_external_actions_do_not_use_classical_motor():
    sim=Simulation(scene(communication_range=15));sim.prepare_step();messages=sim.radio.messages;events=list(sim.missions.events)
    sim.prepare_step();assert sim.radio.messages==messages and sim.missions.events==events
    positions=sim.positions.copy()
    for _ in range(20):sim.step(np.zeros((2,2)))
    np.testing.assert_equal(positions,sim.positions)


@pytest.mark.parametrize('velocities',[np.zeros((1,2)),np.full((2,2),float('nan')),np.full((2,2),2)])
def test_invalid_policy_velocities_rejected(velocities):
    sim=Simulation(scene())
    with pytest.raises(ValueError):sim.step(velocities)
    assert sim.steps==0


def test_actions_are_bounded_and_include_stop():
    assert ACTIONS.shape==(9,2)
    assert np.max(np.linalg.norm(ACTIONS,axis=1))<=1.2+1e-9
    np.testing.assert_equal(ACTIONS[0],[0,0])


def test_fine_actions_and_local_distance_scaling():
    from backend.marl.features import action_table
    fine=action_table('fine')
    assert fine.shape==(17,2)
    assert np.max(np.linalg.norm(fine[9:],axis=1))==pytest.approx(.24)
    sim=Simulation(scene(robot_count=1,task_count=1,sensor_range=4))
    local=observations(sim,'local');legacy=observations(sim)
    assert local.shape==legacy.shape==(1,OBS_SIZE)
    assert np.isfinite(local).all()
    assert local[0,6]>=legacy[0,6]
    env=MultiRobotEnv(sim.config,16,'fine','local')
    assert env.observe()[0].shape==(1,OBS_SIZE)
    assert np.isfinite(env.step(np.array([9]))[0]).all()


def test_fine_checkpoint_is_separate_from_legacy(tmp_path):
    config=TrainConfig(action_mode='fine',observation_mode='local',hidden_size=32)
    model=SharedPPO(32,17,'local');path=tmp_path/'fine.pt'
    save_checkpoint(path,model,None,config,3)
    loaded,payload=load_checkpoint(path)
    assert loaded.action_count==17 and loaded.observation_mode=='local'
    assert payload['observation_version']==2
    driver=PolicyExecutor(path)
    assert driver.velocities(Simulation(scene())).shape==(2,2)


def test_waypoint_actor_uses_local_map_and_versioned_checkpoint(tmp_path):
    config=TrainConfig(action_mode='fine',observation_mode='waypoint',hidden_size=16)
    sim=Simulation(scene(robot_count=1,task_count=1,layout='warehouse',obstacle_count=2,sensor_range=4))
    row=observations(sim,'waypoint')
    assert row.shape==(1,OBS_SIZE) and np.isfinite(row).all() and 0<=row[0,6]<1
    model=SharedPPO(16,17,'waypoint');path=tmp_path/'waypoint.pt'
    save_checkpoint(path,model,None,config,1)
    loaded,payload=load_checkpoint(path)
    assert payload['observation_version']==3 and loaded.observation_mode=='waypoint'


def test_validation_checkpoint_and_cpu_fallback(tmp_path,monkeypatch):
    from backend.marl.trainer import train
    monkeypatch.setattr(torch.cuda,'is_available',lambda:False)
    config=TrainConfig(updates=1,rollout_steps=8,environments=1,robots=1,episode_steps=16,
                       epochs=1,minibatch_size=8,hidden_size=16,device='cuda',
                       action_mode='fine',observation_mode='local',validation_episodes=1)
    report=train(config,tmp_path/'run')
    assert report['status']=='completed' and report['device']=='cpu' and report['cuda_fallback']
    assert (tmp_path/'run/checkpoints/best.pt').is_file()
    outcome=report['best_validation']['outcomes'][0]
    assert outcome['seed']>=config.seed+100000
    assert outcome['seed']<config.seed+110000


def test_final_test_seeds_are_untouched(tmp_path):
    from backend.marl.evaluation import evaluate
    config=TrainConfig(robots=1,hidden_size=16,missions=('destination',),layouts=('open',),seed=713)
    path=tmp_path/'model.pt';save_checkpoint(path,SharedPPO(16),None,config,1)
    report=evaluate(path,tmp_path/'test',episodes=1,episode_steps=16)
    assert report['status']=='completed'
    assert report['cases'][0]['seed']>=config.seed+2000000


def test_reward_uses_real_completion_event():
    env=MultiRobotEnv(scene(robot_count=1,task_count=1));sim=env.sim
    task=sim.missions.tasks[0];task.owner=0;task.status='active';task.destination=tuple(sim.positions[0]);sim.missions.agents[0].assignment=0
    reward,terminal,truncated,info=env.step(np.array([0]))
    assert terminal and not truncated and info['success'] and info['task_completion']==1
    assert reward[0]==pytest.approx(19.995,abs=1e-4)
    assert any(event['event']=='completed' for event in sim.missions.events)


def test_collision_penalty_is_from_actual_physics():
    env=MultiRobotEnv(scene(robot_count=1,task_count=1));env.sim.positions[:]=[.321,5]
    reward,_,_,info=env.step(np.array([5]))
    assert info['collisions']>=1 and reward[0]<-1.8


def test_time_limit_bootstraps_value_but_terminal_does_not():
    r=np.array([[1]],dtype=np.float32);v=np.array([[2]],dtype=np.float32);nv=np.array([[3]],dtype=np.float32)
    advantage,returns=gae(r,v,nv,np.zeros_like(r),np.ones_like(r),.9,.95)
    assert advantage[0,0]==pytest.approx(1.7) and returns[0,0]==pytest.approx(3.7)
    _,terminal_returns=gae(r,v,nv,np.ones_like(r),np.ones_like(r),.9,.95)
    assert terminal_returns[0,0]==pytest.approx(1)


def test_gae_does_not_leak_across_resets():
    r=np.array([[1],[100]],dtype=np.float32);zeros=np.zeros_like(r)
    advantage,_=gae(r,zeros,zeros,zeros,np.ones_like(r),.99,.95)
    np.testing.assert_equal(advantage,r)


def test_ppo_update_changes_actor_weights_with_finite_losses():
    deterministic(9);config=TrainConfig(updates=1,rollout_steps=8,environments=1,robots=1,epochs=2,minibatch_size=8,hidden_size=32)
    model=SharedPPO(32);optimizer=torch.optim.Adam(model.parameters(),lr=config.learning_rate)
    local=torch.randn(16,OBS_SIZE);central=torch.randn(16,CRITIC_SIZE)
    with torch.no_grad():
        dist=model.distribution(local);actions=dist.sample();logs=dist.log_prob(actions);values=model.value(central)
    before=[p.detach().clone() for p in model.actor.parameters()]
    batch={'local':local.numpy(),'central':central.numpy(),'actions':actions.numpy(),'log_probs':logs.numpy(),'values':values.numpy(),
           'advantages':np.linspace(-1,1,16,dtype=np.float32),'returns':np.linspace(-2,2,16,dtype=np.float32)}
    losses=update(model,optimizer,batch,config)
    assert all(np.isfinite(value) for value in losses.values())
    assert any(not torch.equal(a,b) for a,b in zip(before,model.actor.parameters()))


def test_checkpoint_roundtrip_and_decentralized_execution(tmp_path):
    deterministic(10);model=SharedPPO(32);path=tmp_path/'model.pt';config=TrainConfig(hidden_size=32)
    save_checkpoint(path,model,None,config,2)
    loaded,payload=load_checkpoint(path);assert payload['update']==2
    x=torch.randn(3,OBS_SIZE)
    torch.testing.assert_close(model.actor(x),loaded.actor(x),rtol=0,atol=0)
    driver=PolicyExecutor(path)
    driver.model.critic.forward=lambda *_: (_ for _ in ()).throw(AssertionError('Critic must not run during execution'))
    velocities=driver.velocities(Simulation(scene(robot_count=5)))
    assert velocities.shape==(5,2) and np.max(np.linalg.norm(velocities,axis=1))<=1.2+1e-9


def test_incompatible_checkpoint_rejected(tmp_path):
    path=tmp_path/'bad.pt';torch.save({'format_version':1,'observation_version':1,'observation_size':999},path)
    with pytest.raises(ValueError):load_checkpoint(path)


def test_scenario_rotation_uses_different_layouts_and_reserved_training_seed_pool():
    factory=ScenarioFactory(TrainConfig(robots=2))
    envs=[factory.create() for _ in range(3)]
    assert [env.sim.config.layout for env in envs]==['open','warehouse','random']
    assert all(env.sim.config.seed in factory.seeds for env in envs)


def test_identical_actions_and_seed_reproduce_rollouts():
    a,b=MultiRobotEnv(scene()),MultiRobotEnv(scene());rng=np.random.default_rng(7)
    for _ in range(30):
        actions=rng.integers(0,9,2)
        result_a=a.step(actions);result_b=b.step(actions)
        np.testing.assert_equal(result_a[0],result_b[0])
    assert a.sim.state()==b.sim.state()


@pytest.mark.parametrize('settings',[{'learning_rate':float('nan')},{'updates':0},{'robots':True},{'layouts':'open'},{'missions':[]},{'episode_steps':2}])
def test_bad_hyperparameters(settings):
    with pytest.raises((ValueError,TypeError)):TrainConfig.parse(settings)


def test_model_path_limits_and_job_controls(tmp_path,monkeypatch):
    import backend.marl.manager as module
    monkeypatch.setattr(module,'RUNS',tmp_path)
    with pytest.raises(ValueError):module.safe_checkpoint('../outside.pt')
    manager=module.TrainingManager()
    class Process:
        def poll(self):return None
    monkeypatch.setattr(manager,'_launch',lambda arguments,folder:Process())
    manager.start({'updates':1})
    with pytest.raises(ValueError):manager.start({'updates':1})
    manager.control('pause');assert json.loads((manager.run/'control.json').read_text())['action']=='pause'
    manager.control('resume');assert json.loads((manager.run/'control.json').read_text())['action']=='run'
    manager.control('save');assert 'save_request' in json.loads((manager.run/'control.json').read_text())
    manager.control('stop');assert json.loads((manager.run/'control.json').read_text())['action']=='stop'


def test_training_is_reproducible_and_can_resume(tmp_path):
    from backend.marl.trainer import train
    config=TrainConfig(updates=1,rollout_steps=8,environments=1,robots=1,episode_steps=16,epochs=1,minibatch_size=8,hidden_size=16)
    a=train(config,tmp_path/'a');b=train(config,tmp_path/'b')
    assert a['history']==b['history'] and a['actor_parameter_change']>0
    first,_=load_checkpoint(tmp_path/'a/checkpoints/latest.pt');second,_=load_checkpoint(tmp_path/'b/checkpoints/latest.pt')
    for x,y in zip(first.parameters(),second.parameters()):torch.testing.assert_close(x,y,rtol=0,atol=0)
    resumed=train(config,tmp_path/'resumed',tmp_path/'a/checkpoints/latest.pt')
    assert resumed['status']=='completed' and resumed['actor_parameter_change']>0


def test_atomic_progress_retries_windows_sharing_lock(tmp_path,monkeypatch):
    from backend.marl import storage
    original=storage.os.replace;attempts=[]
    def locked_then_available(source,destination):
        attempts.append(1)
        if len(attempts)<3:raise PermissionError('Reader temporarily holds the file')
        original(source,destination)
    monkeypatch.setattr(storage.os,'replace',locked_then_available)
    monkeypatch.setattr(storage.time,'sleep',lambda _:None)
    path=tmp_path/'progress.json';storage.atomic_json(path,{'status':'completed'})
    assert len(attempts)==3 and json.loads(path.read_text())=={'status':'completed'}


def test_worker_pause_save_resume_stop(tmp_path,monkeypatch):
    import time
    import backend.marl.manager as module
    monkeypatch.setattr(module,'RUNS',tmp_path)
    manager=module.TrainingManager()
    def until(predicate):
        deadline=time.monotonic()+45
        while time.monotonic()<deadline:
            status=manager.status()
            assert status['progress']['status']!='failed',status
            if predicate(status):return status
            time.sleep(.1)
        raise AssertionError(manager.status())
    try:
        manager.start({'updates':100,'rollout_steps':128,'environments':1,'robots':1,'episode_steps':128,'hidden_size':16})
        manager.control('pause');until(lambda s:s['progress']['status']=='paused')
        manager.control('save');until(lambda s:bool(s['models']))
        manager.control('resume');until(lambda s:s['progress']['status']=='running' and s['progress']['environment_steps']>0)
        manager.control('stop');until(lambda s:s['progress']['status']=='stopped')
        manager.process.wait(timeout=10)
        assert (manager.run/'checkpoints/latest.pt').is_file()
    finally:manager.close()


def test_model_api_load_save_download_and_algorithm_guards(tmp_path,monkeypatch):
    from fastapi import FastAPI
    from fastapi.testclient import TestClient
    from backend.main import Runtime
    from backend.marl.api import create_router
    import backend.marl.manager as module
    monkeypatch.setattr(module,'RUNS',tmp_path)
    checkpoint=tmp_path/'train-test/checkpoints/latest.pt'
    save_checkpoint(checkpoint,SharedPPO(16),None,TrainConfig(hidden_size=16),1)
    runtime=Runtime();manager=module.TrainingManager();app=FastAPI();app.include_router(create_router(runtime,manager))
    reference='train-test/checkpoints/latest.pt'
    with TestClient(app) as client:
        assert client.post('/api/algorithm',json={'value':'learned'}).status_code==400
        assert client.post('/api/models/load',json={'checkpoint':'../outside.pt'}).status_code==400
        assert client.post('/api/training/start',json={'config':{'updates':0}}).status_code==400
        loaded=client.post('/api/models/load',json={'checkpoint':reference})
        assert loaded.status_code==200 and loaded.json()['algorithm']=='classical'
        assert client.get('/api/models/download',params={'checkpoint':reference}).content==checkpoint.read_bytes()
        saved=client.post('/api/models/save',json={'checkpoint':reference,'name':'test-policy'})
        assert saved.status_code==200 and module.safe_checkpoint(saved.json()['checkpoint']).is_file()
        runtime.command({'command':'reset','config':{'robot_count':2,'mode':'mission','mission':'destination','layout':'open'}})
        assert client.post('/api/algorithm',json={'value':'learned'}).json()['algorithm']=='learned'
        before=runtime.sim.steps
        runtime.sim.step(runtime.policy.velocities(runtime.sim))
        assert runtime.sim.steps==before+1
        assert client.get('/api/training').json()['loaded_model']==reference
        assert client.post('/api/algorithm',json={'value':'classical'}).json()['algorithm']=='classical'
