import json
from fastapi.testclient import TestClient

from backend.main import app
from backend.presets import catalog
from backend.simulation import Config, Simulation


def test_fixed_scenarios_initialize_and_reproduce():
    rows = catalog()
    assert len({row['id'] for row in rows}) == len(rows)
    assert {row['config']['layout'] for row in rows} >= {
        'open', 'warehouse', 'maze', 'random', 'blocks', 'corridor', 'empty'}
    assert {row['config']['mission'] for row in rows} >= {
        'destination', 'warehouse', 'resource', 'formation', 'search_rescue', 'exploration'}
    assert {row['config']['formation'] for row in rows if row['config']['mission'] == 'formation'} == {
        'line', 'v', 'circle'}
    for row in rows:
        config = Config(**row['config'])
        first, second = Simulation(config), Simulation(config)
        assert first.positions.tolist() == second.positions.tolist(), row['id']
        assert first.state()['obstacles'] == second.state()['obstacles'], row['id']
        assert first.state()['mission'] == second.state()['mission'], row['id']


def test_scenario_api_returns_fixed_configs():
    with TestClient(app) as client:
        response = client.get('/api/scenarios')
        assert response.status_code == 200
        assert response.json() == json.loads(json.dumps(catalog()))
