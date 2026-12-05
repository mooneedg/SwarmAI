"""Local validated environment documents."""
from dataclasses import asdict
import re
from pathlib import Path
from fastapi import APIRouter,HTTPException
from fastapi.responses import FileResponse
from .simulation import Config,Simulation
from .marl.manager import RUNS,read_json
from .marl.storage import atomic_json

FOLDER=RUNS/'environments'


def path_for(name):
    if (not isinstance(name,str) or name != name.strip()
            or name.endswith('.')
            or not re.fullmatch(r'[^<>:"/\\|?*\x00-\x1f]{1,48}',name)
            or name.upper().split('.')[0] in {'CON','PRN','AUX','NUL',*(f'COM{i}' for i in range(1,10)),*(f'LPT{i}' for i in range(1,10))}):
        raise ValueError('Use 1–48 filename-safe characters; avoid / \\ : * ? " < > | and trailing dots or spaces')
    return FOLDER/(name+'.json')


def check(value):
    if not isinstance(value,dict):raise ValueError('Environment must be an object')
    config=Config(**value)
    if config.layout!='custom':raise ValueError('Select the custom layout')
    sim=Simulation(config)
    return {'config':asdict(config),'robot_count':len(sim.positions),'obstacles':len(sim.obstacles),
            'targets':len(sim.missions.tasks) if sim.missions else 0}


def router():
    api=APIRouter(prefix='/api/environments')
    @api.post('/validate')
    def validate(body:dict):
        try:return check(body)
        except (ValueError,TypeError) as exc:raise HTTPException(400,str(exc)) from exc
    @api.get('')
    def list_saved():
        return [{'name':p.stem,'bytes':p.stat().st_size} for p in sorted(FOLDER.glob('*.json'))] if FOLDER.exists() else []
    @api.post('/save')
    def save(body:dict):
        try:
            path=path_for(body.get('name'));record=check(body.get('config'))
            FOLDER.mkdir(parents=True,exist_ok=True);atomic_json(path,record['config'])
            return {'name':path.stem,**record}
        except (ValueError,TypeError) as exc:raise HTTPException(400,str(exc)) from exc
    @api.get('/{name}')
    def load(name:str):
        try:path=path_for(name)
        except ValueError as exc:raise HTTPException(400,str(exc)) from exc
        value=read_json(path)
        if value is None:raise HTTPException(404,'Environment not found')
        return value
    @api.get('/{name}/export')
    def export(name:str):
        try:path=path_for(name)
        except ValueError as exc:raise HTTPException(400,str(exc)) from exc
        if not path.is_file():raise HTTPException(404,'Environment not found')
        return FileResponse(path,filename=path.name,media_type='application/json')
    return api
