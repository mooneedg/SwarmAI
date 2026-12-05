"""Foreground launcher integration test. Port 8000 must be free."""
from pathlib import Path
import socket
import subprocess
import sys
import time
from urllib.request import urlopen


ROOT = Path(__file__).resolve().parents[1]


def port_open():
    with socket.socket() as sock:
        sock.settimeout(.2)
        return sock.connect_ex(('127.0.0.1', 8000)) == 0


def test_portable_launcher_serves_and_cleans_up():
    assert not port_open(), 'Port 8000 must be free for startup tests'
    process = subprocess.Popen(
        [sys.executable, '-m', 'backend.portable_launcher', '--no-browser', '--smoke-test-seconds', '2'],
        cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
    )
    try:
        for _ in range(80):
            if process.poll() is not None:
                raise AssertionError(process.communicate()[1])
            try:
                with urlopen('http://127.0.0.1:8000/api/health', timeout=.3) as response:
                    assert response.status == 200
                with urlopen('http://127.0.0.1:8000/', timeout=.3) as response:
                    assert b'SwarmAI' in response.read()
                break
            except OSError:
                time.sleep(.1)
        else:
            raise AssertionError('Portable launcher did not become ready')
        out, err = process.communicate(timeout=20)
        assert process.returncode == 0, err
        assert 'SwarmAI is ready: http://127.0.0.1:8000' in out
        for _ in range(60):
            if not port_open():
                break
            time.sleep(.1)
        assert not port_open(), 'Portable launcher left a server process'
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=10)
