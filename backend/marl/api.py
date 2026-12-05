from fastapi import APIRouter,HTTPException
from fastapi.responses import FileResponse
import asyncio
from .manager import safe_checkpoint


def create_router(runtime,manager):
    router=APIRouter(prefix='/api')

    def guarded(call,*args):
        try:return call(*args)
        except (ValueError,TypeError,OSError,RuntimeError) as exc:raise HTTPException(400,str(exc)) from exc

    @router.get('/training')
    async def status():
        return {**manager.status(),'algorithm':runtime.algorithm,'loaded_model':runtime.model_reference}

    @router.post('/training/start')
    async def start(body:dict):return guarded(manager.start,body.get('config',{}),body.get('resume'))

    @router.post('/training/control')
    async def control(body:dict):return guarded(manager.control,body.get('action'))

    @router.post('/training/evaluate')
    async def evaluation(body:dict):return guarded(manager.evaluate,body.get('checkpoint'),body.get('episodes',8),body.get('episode_steps',384))

    @router.post('/models/load')
    async def load(body:dict):
        path=guarded(safe_checkpoint,body.get('checkpoint'))
        try:
            from .model import PolicyExecutor
            driver=await asyncio.to_thread(PolicyExecutor,path)
        except Exception as exc:raise HTTPException(400,f'Model load failed: {exc}') from exc
        runtime.policy=driver;runtime.model_reference=body['checkpoint']
        return {'loaded_model':runtime.model_reference,'algorithm':runtime.algorithm,'update':driver.metadata['update']}

    @router.post('/models/save')
    async def save(body:dict):return {'checkpoint':guarded(manager.save_copy,body.get('checkpoint'),body.get('name','model'))}

    @router.get('/models/download')
    async def download(checkpoint:str):
        path=guarded(safe_checkpoint,checkpoint)
        return FileResponse(path,filename=path.name,media_type='application/octet-stream')

    @router.post('/algorithm')
    async def algorithm(body:dict):
        guarded(runtime.command,{'command':'algorithm','value':body.get('value')})
        return {'algorithm':runtime.algorithm,'loaded_model':runtime.model_reference}

    return router
