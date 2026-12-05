"""Lightweight API-side job management. Training runs in separate CPU processes."""
from pathlib import Path
import importlib.util
import os
import re
import shutil
import subprocess
import sys
import uuid
from .config import TrainConfig
from .storage import atomic_json as write_json

ROOT=Path(__file__).resolve().parents[2]
RUNS=ROOT/'runs'


def read_json(path,default=None):
    import json
    try:return json.loads(Path(path).read_text(encoding='utf-8'))
    except (OSError,ValueError):return default


def safe_checkpoint(value):
    if not isinstance(value,str) or not value:raise ValueError('Select a model checkpoint')
    candidate=(RUNS/value).resolve()
    if not candidate.is_relative_to(RUNS.resolve()) or candidate.suffix!='.pt' or not candidate.is_file():raise ValueError('Checkpoint must be an existing .pt file inside runs/')
    return candidate


class TrainingManager:
    def __init__(self):self.process=None;self.run=None;self.eval_process=None;self.eval_run=None

    def _launch(self,arguments,folder):
        env=dict(os.environ,OMP_NUM_THREADS='1',MKL_NUM_THREADS='1')
        kwargs={'creationflags':subprocess.CREATE_NO_WINDOW} if os.name=='nt' else {}
        with (folder/'worker.log').open('w') as log:
            return subprocess.Popen([sys.executable,'-m','backend.marl.worker',*arguments],cwd=ROOT,stdin=subprocess.DEVNULL,stdout=log,stderr=log,env=env,close_fds=True,**kwargs)

    def start(self,settings,resume=None):
        if self.process and self.process.poll() is None:raise ValueError('A training run is already active')
        if importlib.util.find_spec('torch') is None:raise ValueError('Install the local CPU PyTorch requirements first')
        config=TrainConfig.parse(settings)
        resume=safe_checkpoint(resume) if resume else None
        run=RUNS/f'train-{uuid.uuid4().hex[:12]}';run.mkdir(parents=True)
        write_json(run/'config.json',config.dictionary());write_json(run/'control.json',{'action':'run'})
        arguments=['--config',str(run/'config.json'),'--run-dir',str(run)]
        if resume:arguments+=['--resume',str(resume)]
        self.process=self._launch(arguments,run);self.run=run
        return self.status()

    def control(self,action):
        if action not in ('pause','resume','stop','save'):raise ValueError('Unknown training control')
        if not self.run or not self.process or self.process.poll() is not None:raise ValueError('No active training run')
        instruction=read_json(self.run/'control.json',{})
        if action=='save':instruction['save_request']=uuid.uuid4().hex
        else:instruction['action']='run' if action=='resume' else action
        write_json(self.run/'control.json',instruction)
        return self.status()

    def evaluate(self,checkpoint,episodes=8,episode_steps=384):
        checkpoint=safe_checkpoint(checkpoint)
        if type(episodes) is not int or not 1<=episodes<=64 or type(episode_steps) is not int or not 16<=episode_steps<=4096:raise ValueError('Invalid evaluation limits')
        if self.eval_process and self.eval_process.poll() is None:raise ValueError('Evaluation is already active')
        self.eval_run=RUNS/f'evaluation-{uuid.uuid4().hex[:12]}';self.eval_run.mkdir(parents=True)
        self.eval_process=self._launch(['--evaluate',str(checkpoint),'--run-dir',str(self.eval_run),'--episodes',str(episodes),'--episode-steps',str(episode_steps)],self.eval_run)
        return self.status()

    def models(self):
        if not RUNS.exists():return []
        return [{'path':str(p.relative_to(RUNS)).replace('\\','/'),'bytes':p.stat().st_size} for p in sorted(RUNS.glob('*/checkpoints/*.pt'),key=lambda p:p.stat().st_mtime,reverse=True)[:200]]

    def save_copy(self,checkpoint,name='model'):
        source=safe_checkpoint(checkpoint)
        if not isinstance(name,str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,40}',name):raise ValueError('Model name must use 1–40 letters, digits, underscores, or hyphens')
        folder=RUNS/'saved'/'checkpoints';folder.mkdir(parents=True,exist_ok=True)
        target=folder/f'{name}-{uuid.uuid4().hex[:8]}.pt';shutil.copy2(source,target)
        return str(target.relative_to(RUNS)).replace('\\','/')

    def status(self):
        run=self.run
        if run is None and RUNS.exists():
            candidates=sorted(RUNS.glob('train-*'),key=lambda p:p.stat().st_mtime,reverse=True)
            run=candidates[0] if candidates else None
        progress=read_json(run/'progress.json',{'status':'starting'} if self.process and self.process.poll() is None else {'status':'idle'}) if run else {'status':'idle'}
        if self.process and self.process.poll() is not None and progress.get('status') in ('running','paused','starting'):
            progress={**progress,'status':'failed','error':'Worker exited. See worker.log.'}
        elif self.process is None and progress.get('status') in ('running','paused','starting'):progress={**progress,'status':'not_attached'}
        evaluation=read_json(self.eval_run/'evaluation.json',{'status':'starting'}) if self.eval_run else None
        if evaluation is None and RUNS.exists():
            previous=sorted(RUNS.glob('evaluation-*'),key=lambda p:p.stat().st_mtime,reverse=True)
            if previous:evaluation=read_json(previous[0]/'evaluation.json')
        if self.eval_process and self.eval_process.poll() is not None and evaluation and evaluation.get('status') in ('running','starting'):
            evaluation={**evaluation,'status':'failed','error':'Evaluation worker exited. See worker.log.'}
        return {'progress':progress,'run':str(run.relative_to(RUNS)) if run else None,'config':read_json(run/'config.json',{}) if run else {},'models':self.models(),'evaluation':evaluation,'torch_available':importlib.util.find_spec('torch') is not None}

    def close(self):
        for process,folder in ((self.process,self.run),(self.eval_process,self.eval_run)):
            if process and process.poll() is None:
                write_json(folder/'control.json',{'action':'stop'})
                try:process.wait(timeout=5)
                except subprocess.TimeoutExpired:process.terminate();process.wait(timeout=5)
