"""Foreground launcher for macOS and Linux. The child exits with this process."""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
from urllib.request import urlopen
import webbrowser


URL = 'http://127.0.0.1:8000'


def healthy():
    try:
        with urlopen(URL + '/api/health', timeout=1) as response:
            return json.load(response) == {'status': 'ok', 'application': 'swarm-ai'}
    except (OSError, ValueError):
        return False


def stop_child(child):
    if child.poll() is not None:
        return
    if os.name != 'nt':
        os.killpg(child.pid, signal.SIGTERM)
    else:
        child.terminate()
    try:
        child.wait(timeout=10)
    except subprocess.TimeoutExpired:
        if os.name != 'nt':
            os.killpg(child.pid, signal.SIGKILL)
        else:
            child.kill()
        child.wait(timeout=10)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--no-browser', action='store_true')
    parser.add_argument('--smoke-test-seconds', type=float, default=0)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    if healthy():
        print(f'SwarmAI is already running: {URL}', flush=True)
        if not args.no_browser:
            webbrowser.open(URL)
        return
    if not (root / 'frontend/dist/index.html').is_file():
        raise RuntimeError('Build the frontend first. See README.md.')
    with socket.socket() as probe:
        try:
            probe.bind(('127.0.0.1', 8000))
        except OSError as exc:
            raise RuntimeError('Port 8000 is in use. Stop the other service.') from exc
    child = subprocess.Popen(
        [sys.executable, '-m', 'uvicorn', 'backend.main:app', '--host', '127.0.0.1', '--port', '8000'],
        cwd=root, start_new_session=os.name != 'nt',
    )
    try:
        for _ in range(80):
            if child.poll() is not None:
                raise RuntimeError('SwarmAI server exited during startup.')
            if healthy():
                with urlopen(URL, timeout=2) as response:
                    if response.status == 200:
                        break
            time.sleep(.25)
        else:
            raise RuntimeError('SwarmAI readiness timeout.')
        print(f'SwarmAI is ready: {URL}', flush=True)
        if not args.no_browser:
            webbrowser.open(URL)
        if args.smoke_test_seconds:
            time.sleep(args.smoke_test_seconds)
        else:
            print('Keep this terminal open. Press Ctrl+C to stop.', flush=True)
            while child.poll() is None:
                time.sleep(.2)
            if child.returncode:
                raise RuntimeError(f'SwarmAI server stopped with status {child.returncode}.')
    except KeyboardInterrupt:
        pass
    finally:
        stop_child(child)


if __name__ == '__main__':
    main()
