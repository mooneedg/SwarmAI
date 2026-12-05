import pytest
from fastapi.testclient import TestClient
from backend.simulation import Config,Simulation
from backend.geometry import disc_overlap
from backend.main import app


def custom(**changes):
    values=dict(layout='custom',mode='mission',mission='warehouse',robot_count=2,task_count=2,width=12,depth=12,
                custom_obstacles=({'x':5,'z':5,'width':2,'depth':.6,'rotation':35},),
                custom_spawns=((2,2),(3,2)),custom_targets=((9,2),(9,9)),
                custom_deliveries=((2,9),(3,9)),custom_base=(2,9),sensor_range=4)
    values.update(changes);return Config(**values)


def test_rotated_collision_sensor_and_clearance():
    sim=Simulation(custom())
    box=sim.obstacles[0]
    assert disc_overlap((6,5.3),sim.radius,box)
    assert not disc_overlap((4.5,8),sim.radius,box)
    assert sim.missions.full_map.blocked
    assert sim.missions.full_map.valid(sim.positions[0])


def test_custom_positions_targets_and_delivery():
    sim=Simulation(custom())
    assert sim.positions.tolist()==[[2,2],[3,2]]
    assert [t.pickup for t in sim.missions.tasks]==[(9,2),(9,9)]
    assert [t.destination for t in sim.missions.tasks]==[(2,9),(3,9)]


@pytest.mark.parametrize('change',[{'custom_spawns':((2,2),(2.2,2))},
                                   {'custom_targets':((6,5.3),(9,9))},
                                   {'custom_obstacles':({'x':11,'z':11,'width':2,'depth':1,'rotation':40},)},
                                   {'custom_base':(6,5.3)},
                                   {'custom_targets':((9,2),)}])
def test_invalid_custom_world_rejected(change):
    with pytest.raises(ValueError):Simulation(custom(**change))


def test_custom_api_validate_save_load_export(tmp_path,monkeypatch):
    import backend.custom_api as module
    monkeypatch.setattr(module,'FOLDER',tmp_path)
    with TestClient(app) as client:
        data=custom().__dict__
        assert client.post('/api/environments/validate',json=data).status_code==200
        assert client.post('/api/environments/save',json={'name':'bench_1','config':data}).status_code==200
        assert client.get('/api/environments/bench_1').json()['layout']=='custom'
        assert client.get('/api/environments/bench_1/export').status_code==200
        assert client.post('/api/environments/save',json={'name':'My Rescue Map','config':data}).status_code==200
        assert 'My Rescue Map' in [row['name'] for row in client.get('/api/environments').json()]
        assert client.get('/api/environments/My%20Rescue%20Map').json()['layout']=='custom'
        assert client.post('/api/environments/save',json={'name':'Warehouse #1 (test)','config':data}).status_code==200
        assert client.post('/api/environments/save',json={'name':'../escape','config':data}).status_code==400
        assert client.post('/api/environments/save',json={'name':'CON','config':data}).status_code==400


def test_static_occupancy_reused_until_geometry_changes(monkeypatch):
    sim=Simulation(custom());grid=sim.missions.full_map;original=grid.occupancy;calls=[]
    def count(obstacles):
        calls.append(1);return original(obstacles)
    monkeypatch.setattr(grid,'occupancy',count)
    for _ in range(4):sim.step()
    assert len(calls)==1
    sim.add_obstacle({'x':.5,'z':8,'width':.5,'depth':.5})
    sim.step()
    assert len(calls)==2
