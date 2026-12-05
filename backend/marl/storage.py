"""Atomic local files, with bounded retries for Windows reader sharing locks."""
import json
import os
from pathlib import Path
import time


def replace(temporary,path):
    for attempt in range(50):
        try:
            os.replace(temporary,path)
            return
        except PermissionError:
            if attempt==49:raise
            time.sleep(min(.005*(attempt+1),.05))


def atomic_json(path,value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    temporary=path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value,indent=2,allow_nan=False),encoding='utf-8')
    replace(temporary,path)
