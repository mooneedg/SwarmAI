from fastapi.testclient import TestClient
from backend.main import app


def next_state(ws, predicate=lambda s: True):
    for _ in range(80):
        data = ws.receive_json()
        if data.get('type') == 'state' and predicate(data):
            return data
    raise AssertionError('Expected state not received')


def test_api_and_websocket_commands():
    with TestClient(app) as client:
        assert client.get('/api/health').json() == {'status':'ok','application':'swarm-ai'}
        assert client.get('/api/state').status_code == 200
        with client.websocket_connect('/ws') as ws:
            ws.send_json({'command':'reset','config':{'robot_count':5,'seed':8}})
            initial = next_state(ws, lambda s: len(s['robots']) == 5 and s['time'] == 0)
            ws.send_json({'command':'speed','value':2})
            assert next_state(ws, lambda s:s['speed']==2)['speed']==2
            ws.send_json({'command':'start'})
            running = next_state(ws, lambda s:s['time']>.05)
            assert running['running']
            assert running['distance'] > 0
            ws.send_json({'command':'pause'})
            paused = next_state(ws, lambda s:not s['running'])
            assert next_state(ws)['time'] == paused['time']
            ws.send_json({'command':'reset','config':initial['config']})
            reset = next_state(ws, lambda s:s['time']==0)
            assert reset['robots'] == initial['robots']
            ws.send_json({'command':'speed','value':100})
            for _ in range(10):
                data=ws.receive_json()
                if data['type']=='error':
                    break
            assert data['type']=='error'


def test_reject_remote_origin():
    from starlette.websockets import WebSocketDisconnect
    import pytest
    with TestClient(app) as client:
        with pytest.raises(WebSocketDisconnect):
            with client.websocket_connect('/ws',headers={'origin':'https://remote.example'}):
                pass


def test_bad_commands_preserve_world_and_connection():
    with TestClient(app) as client:
        with client.websocket_connect('/ws') as ws:
            ws.send_json({'command':'reset','config':{'robot_count':3}})
            initial = next_state(ws,lambda s: len(s['robots'])==3 and s['time']==0)
            for bad in [[], {'command':'unknown'}, {'command':'reset','config':{'width':None}}, {'command':'reset','config':{'robot_count':2.5}}, {'command':'speed','value':None}]:
                ws.send_json(bad)
                for _ in range(20):
                    data=ws.receive_json()
                    if data['type']=='error':
                        break
                assert data['type']=='error'
                assert next_state(ws)['robots']==initial['robots']
            ws.send_text('{bad json')
            for _ in range(20):
                data=ws.receive_json()
                if data['type']=='error':
                    break
            assert data['type']=='error'
            assert next_state(ws)['robots']==initial['robots']


def test_live_swarm_tuning_preserves_state_and_exposes_metrics():
    with TestClient(app) as client:
        with client.websocket_connect('/ws') as ws:
            ws.send_json({'command':'reset','config':{'robot_count':4}})
            initial=next_state(ws,lambda s:len(s['robots'])==4 and s['time']==0)
            ws.send_json({'command':'tune','config':{'mode':'swarm','separation_weight':2.1,'sensor_range':3,'communication_range':5}})
            tuned=next_state(ws,lambda s:s['config']['mode']=='swarm')
            assert tuned['time']==0 and tuned['robots']==initial['robots']
            assert tuned['config']['separation_weight']==2.1
            assert tuned['config']['sensor_range']==3
            assert tuned['config']['communication_range']==5
            assert tuned['revision']==initial['revision']
            ws.send_json({'command':'start'})
            running=next_state(ws,lambda s:s['time']>.2)
            assert running['metrics']['messages']>=0
            assert 0<=running['metrics']['alignment']<=1
            assert len(running['paths'][0])>1
            ws.send_json({'command':'pause'})
            next_state(ws,lambda s:not s['running'])
            ws.send_json({'command':'tune','config':{'width':50}})
            for _ in range(20):
                data=ws.receive_json()
                if data['type']=='error':break
            assert data['type']=='error'


def test_mission_api_configuration_routes_and_dynamic_obstacles():
    with TestClient(app) as client:
        with client.websocket_connect('/ws') as ws:
            ws.send_json({'command':'reset','config':{'robot_count':2,'width':12,'depth':12,'layout':'open','mode':'mission','mission':'destination','task_count':2,'sensor_range':10,'communication_range':15}})
            initial=next_state(ws,lambda s:s.get('mission') is not None and s['time']==0)
            assert len(initial['mission']['tasks'])==2
            ws.send_json({'command':'start'})
            running=next_state(ws,lambda s:s['time']>.2)
            assert running['mission']['replans']>0
            assert any(t['owner'] is not None for t in running['mission']['tasks'])
            ws.send_json({'command':'pause'})
            paused=next_state(ws,lambda s:not s['running'])
            ws.send_json({'command':'obstacle','obstacle':{'x':.1,'z':.1,'width':.5,'depth':.5}})
            changed=next_state(ws,lambda s:len(s['obstacles'])==1)
            assert changed['time']==paused['time']
            ws.send_json({'command':'reset','config':{'mission':'destination','mode':'mission','objective_x':100,'objective_z':1}})
            for _ in range(20):
                data=ws.receive_json()
                if data['type']=='error':break
            assert data['type']=='error'
            assert next_state(ws)['mission']['type']=='destination'


def test_scenario_websocket_controls_and_discovery_metrics():
    with TestClient(app) as client:
        with client.websocket_connect('/ws') as ws:
            ws.send_json({'command':'reset','config':{'robot_count':3,'layout':'open','width':12,'depth':12,'mission':'exploration','mode':'mission','dynamic_count':1,'communication_range':15}})
            initial=next_state(ws,lambda s:s['config']['mission']=='exploration' and s['time']==0)
            assert initial['scenario']['moving_obstacles']==1
            ws.send_json({'command':'robot','robot':1,'enabled':False})
            failed=next_state(ws,lambda s:s['scenario']['disabled_robots']==1)
            assert not failed['robots'][1]['enabled']
            ws.send_json({'command':'disruption','config':{'packet_loss':1}})
            next_state(ws,lambda s:s['config']['packet_loss']==1)
            ws.send_json({'command':'start'})
            running=next_state(ws,lambda s:s['time']>.1)
            assert running['mission']['exploration_coverage']>0
            assert running['metrics']['messages']==0 and running['scenario']['dropped_messages']>0
            ws.send_json({'command':'robot','robot':1,'enabled':True})
            next_state(ws,lambda s:s['scenario']['disabled_robots']==0)
            ws.send_json({'command':'pause'})
            next_state(ws,lambda s:not s['running'])
