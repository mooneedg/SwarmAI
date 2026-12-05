"""Windows launcher integration tests. Port 8000 must be free."""
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
from urllib.request import urlopen
import pytest

pytestmark = pytest.mark.skipif(os.name != 'nt', reason='Windows launcher')
ROOT = Path(__file__).resolve().parents[1]


def port_open():
    with socket.socket() as sock:
        sock.settimeout(.2)
        return sock.connect_ex(('127.0.0.1',8000)) == 0


def wait_closed():
    for _ in range(60):
        if not port_open():
            return
        time.sleep(.1)
    raise AssertionError('Launcher left a service on port 8000')


def test_startup_script_and_normal_cleanup():
    assert not port_open(), 'Port 8000 must be free for startup tests'
    result = subprocess.run(['powershell.exe','-NoProfile','-ExecutionPolicy','Bypass','-File',str(ROOT/'start.ps1'),'-NoBrowser','-SmokeTestSeconds','1'],cwd=ROOT,capture_output=True,text=True,timeout=40)
    assert result.returncode == 0, result.stderr
    assert 'SwarmAI is ready: http://127.0.0.1:8000' in result.stdout
    wait_closed()
    assert not (ROOT/'.runtime/server.pid').exists()


def test_forced_launcher_exit_cleans_server():
    assert not port_open(), 'Port 8000 must be free for startup tests'
    launcher = subprocess.Popen([sys.executable,'-m','backend.launcher','--no-browser'],cwd=ROOT,stdout=subprocess.PIPE,stderr=subprocess.PIPE,creationflags=subprocess.CREATE_NO_WINDOW)
    try:
        for _ in range(100):
            if launcher.poll() is not None:
                raise AssertionError(launcher.communicate()[1].decode())
            try:
                with urlopen('http://127.0.0.1:8000/api/health',timeout=.3) as response:
                    assert response.status == 200
                with urlopen('http://127.0.0.1:8000',timeout=.3) as response:
                    assert b'SwarmAI' in response.read()
                break
            except OSError:
                time.sleep(.1)
        else:
            raise AssertionError('Readiness timeout')
        launcher.kill()
        launcher.wait(timeout=10)
        wait_closed()
    finally:
        if launcher.poll() is None:
            launcher.kill()
            launcher.wait(timeout=10)


def test_background_start_survives_reopens_and_stops():
    import asyncio
    import json
    import re
    import websockets
    assert not port_open(), 'Port 8000 must be free for startup tests'
    command=['powershell.exe','-NoProfile','-ExecutionPolicy','Bypass','-File',str(ROOT/'start.ps1'),'-Background','-NoBrowser']
    try:
        started=subprocess.run(command,cwd=ROOT,capture_output=True,text=True,timeout=40)
        assert started.returncode==0, started.stderr
        assert 'SwarmAI is running:' in started.stdout
        # The parent script is gone. Check the service remains available independently.
        time.sleep(1)
        with urlopen('http://127.0.0.1:8000',timeout=2) as response:
            assert response.status==200
            html=response.read().decode()
        script=re.search(r'src="([^"]+\.js)"',html).group(1)
        with urlopen('http://127.0.0.1:8000'+script,timeout=2) as response:
            assert response.status==200 and len(response.read())>1000
        pid=(ROOT/'.runtime/server.pid').read_text()
        reopened=subprocess.run(command,cwd=ROOT,capture_output=True,text=True,timeout=15)
        assert reopened.returncode==0 and 'already running' in reopened.stdout
        assert (ROOT/'.runtime/server.pid').read_text()==pid
        async def exchange():
            async with websockets.connect('ws://127.0.0.1:8000/ws',open_timeout=3) as ws:
                await ws.send(json.dumps({'command':'reset','config':{'mode':'swarm','robot_count':6,'communication_range':15}}))
                await ws.send(json.dumps({'command':'start'}))
                for _ in range(60):
                    snapshot=json.loads(await asyncio.wait_for(ws.recv(),3))
                    if snapshot.get('time',0)>.2:
                        assert snapshot['metrics']['messages']>0
                        assert snapshot['metrics']['communication_bytes']==snapshot['metrics']['messages']*48
                        break
                else:raise AssertionError('No advancing WebSocket state')
                await ws.send(json.dumps({'command':'pause'}))
        asyncio.run(exchange())
    finally:
        subprocess.run([sys.executable,'-m','backend.launcher','--stop'],cwd=ROOT,capture_output=True,timeout=10)
        wait_closed()
