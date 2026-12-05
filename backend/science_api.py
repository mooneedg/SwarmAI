"""Local batch job lifecycle and exports."""
import json,os,subprocess,sys,uuid
from pathlib import Path
from fastapi import APIRouter,HTTPException
from fastapi.responses import FileResponse
from .marl.manager import ROOT,RUNS,read_json
from .marl.storage import atomic_json
from .science import validate


class ScienceJobs:
    def __init__(self):self.process=None;self.folder=None
    def start(self,settings):
        if self.process and self.process.poll() is None:raise ValueError('An experiment is already active')
        validate(settings)
        if 'ppo' in settings.get('algorithms',[]):
            from .marl.manager import safe_checkpoint
            safe_checkpoint(settings.get('checkpoint'))
        self.folder=RUNS/f'experiment-{uuid.uuid4().hex[:12]}';self.folder.mkdir(parents=True)
        atomic_json(self.folder/'request.json',settings);atomic_json(self.folder/'control.json',{'action':'run'})
        kwargs={'creationflags':subprocess.CREATE_NO_WINDOW} if os.name=='nt' else {}
        with (self.folder/'worker.log').open('w') as log:
            self.process=subprocess.Popen([sys.executable,'-m','backend.science','--config',str(self.folder/'request.json'),'--output',str(self.folder)],cwd=ROOT,stdin=subprocess.DEVNULL,stdout=log,stderr=log,close_fds=True,**kwargs)
        return self.status()
    def status(self):
        folder=self.folder
        if folder is None and RUNS.exists():
            previous=sorted(RUNS.glob('experiment-*'),key=lambda p:p.stat().st_mtime,reverse=True)
            folder=previous[0] if previous else None
        result=read_json(folder/'result.json',{'status':'starting','completed':0,'total':0,'cases':[],'summary':{}}) if folder else {'status':'idle','completed':0,'total':0,'cases':[],'summary':{}}
        if self.process and self.process.poll() is not None and result['status'] in ('running','starting'):result={**result,'status':'failed','error':'Worker exited; see worker.log'}
        elif self.process is None and result['status'] in ('running','starting'):result={**result,'status':'not_attached'}
        return {**result,'run':folder.name if folder else None}
    def stop(self):
        if not self.process or self.process.poll() is not None:raise ValueError('No active experiment')
        atomic_json(self.folder/'control.json',{'action':'stop'});return self.status()
    def export(self,format):
        if format not in ('json','csv'):raise ValueError('Use json or csv')
        folder=self.folder
        if folder is None and RUNS.exists():
            previous=sorted(RUNS.glob('experiment-*'),key=lambda p:p.stat().st_mtime,reverse=True)
            folder=previous[0] if previous else None
        if folder is None:raise ValueError('No experiment selected')
        path=folder/('result.json' if format=='json' else 'cases.csv')
        if not path.is_file():raise ValueError('Export is available after results exist')
        return path
    def close(self):
        if self.process and self.process.poll() is None:
            self.stop()
            try:self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:self.process.terminate();self.process.wait(timeout=5)


def create_science_router(jobs):
    router=APIRouter(prefix='/api/experiments')
    @router.get('')
    def status():return jobs.status()
    @router.post('/start')
    def start(body:dict):
        try:return jobs.start(body)
        except (ValueError,TypeError) as exc:raise HTTPException(400,str(exc)) from exc
    @router.post('/stop')
    def stop():
        try:return jobs.stop()
        except ValueError as exc:raise HTTPException(400,str(exc)) from exc
    @router.get('/export/{format}')
    def export(format:str):
        try:path=jobs.export(format)
        except ValueError as exc:raise HTTPException(400,str(exc)) from exc
        return FileResponse(path,filename=path.name)
    return router
