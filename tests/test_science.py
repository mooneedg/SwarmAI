import csv
import json
import pytest
from fastapi.testclient import TestClient

from backend.science import run,summary,validate
from backend.main import app


def settings():
    return {'algorithms':['independent','classical'],'seeds':[71,82],'steps':60,
            'config':{'robot_count':2,'width':12,'depth':12,'layout':'open','mission':'destination',
                      'task_count':2,'obstacle_count':0}}


def test_paired_headless_batch_and_exports(tmp_path):
    result=run(settings(),tmp_path)
    assert result['status']=='completed' and result['completed']==result['total']==4
    assert {(r['algorithm'],r['seed']) for r in result['cases']}=={(a,s) for a in ('independent','classical') for s in (71,82)}
    for row in result['cases']:
        assert row['configuration']['seed']==row['seed']
        assert row['status'] in ('success','unfinished')
        assert row['collisions']>=0 and row['travel_distance']>=0
        assert (row['completion_time'] is None)==(not row['success'])
    assert len(list(csv.DictReader((tmp_path/'cases.csv').open(encoding='utf-8'))))==4
    assert json.loads((tmp_path/'config.json').read_text(encoding='utf-8'))['seeds']==[71,82]


def test_summary_includes_failed_and_missing_times():
    rows=[{'algorithm':'classical','success':False,'collisions':2,'deadlocks':0,'completion_time':None,
           'travel_distance':3,'throughput':0,'communication_bytes':4,'recovery_time':None,'task_completion':.5},
          {'algorithm':'classical','success':True,'collisions':0,'deadlocks':1,'completion_time':8,
           'travel_distance':5,'throughput':.2,'communication_bytes':6,'recovery_time':2,'task_completion':1}]
    stats=summary(rows)['classical']
    assert stats['success']['n']==2 and stats['success']['mean']==.5
    assert stats['completion_time']['n']==1 and stats['completion_time']['mean']==8
    assert stats['collisions']['std']>0 and stats['collisions']['ci95'] is not None


@pytest.mark.parametrize('change',[{'algorithms':['bad']},{'seeds':[True]},{'steps':20},{'config':{'seed':3}}])
def test_invalid_batch_rejected(change):
    with pytest.raises((ValueError,TypeError)):
        validate({**settings(),**change})


def test_experiment_api_available():
    with TestClient(app) as client:
        assert client.get('/api/experiments').status_code==200
        assert client.post('/api/experiments/start',json={**settings(),'steps':2}).status_code==400
