"""Windows launcher. An OS job terminates the server when this process exits."""
import argparse
import ctypes
from ctypes import wintypes
import json
import msvcrt
from pathlib import Path
import socket
import subprocess
import sys
import time
from urllib.request import urlopen
import webbrowser


class BasicLimit(ctypes.Structure):
    _fields_ = [('ProcessTime', ctypes.c_int64), ('JobTime', ctypes.c_int64),
                ('Flags', wintypes.DWORD), ('MinWorkingSet', ctypes.c_size_t),
                ('MaxWorkingSet', ctypes.c_size_t), ('ActiveProcesses', wintypes.DWORD),
                ('Affinity', ctypes.c_size_t), ('Priority', wintypes.DWORD), ('Scheduling', wintypes.DWORD)]


class IoCounters(ctypes.Structure):
    _fields_ = [(name, ctypes.c_uint64) for name in ('ReadOps', 'WriteOps', 'OtherOps', 'ReadBytes', 'WriteBytes', 'OtherBytes')]


class ExtendedLimit(ctypes.Structure):
    _fields_ = [('Basic', BasicLimit), ('Io', IoCounters), ('ProcessMemory', ctypes.c_size_t),
                ('JobMemory', ctypes.c_size_t), ('PeakProcessMemory', ctypes.c_size_t), ('PeakJobMemory', ctypes.c_size_t)]


class ProcessJob:
    def __init__(self):
        self.kernel = ctypes.WinDLL('kernel32', use_last_error=True)
        self.kernel.CreateJobObjectW.argtypes = [ctypes.c_void_p, wintypes.LPCWSTR]
        self.kernel.CreateJobObjectW.restype = wintypes.HANDLE
        self.kernel.SetInformationJobObject.argtypes = [wintypes.HANDLE, ctypes.c_int, ctypes.c_void_p, wintypes.DWORD]
        self.kernel.AssignProcessToJobObject.argtypes = [wintypes.HANDLE, wintypes.HANDLE]
        self.kernel.CloseHandle.argtypes = [wintypes.HANDLE]
        self.handle = self.kernel.CreateJobObjectW(None, None)
        if not self.handle:
            raise ctypes.WinError(ctypes.get_last_error())
        limits = ExtendedLimit()
        limits.Basic.Flags = 0x2000  # JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE
        if not self.kernel.SetInformationJobObject(self.handle, 9, ctypes.byref(limits), ctypes.sizeof(limits)):
            self.close()
            raise ctypes.WinError(ctypes.get_last_error())

    def assign(self, process):
        if not self.kernel.AssignProcessToJobObject(self.handle, wintypes.HANDLE(int(process._handle))):
            raise ctypes.WinError(ctypes.get_last_error())

    def close(self):
        if self.handle:
            self.kernel.CloseHandle(self.handle)
            self.handle = None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--no-browser', action='store_true')
    parser.add_argument('--smoke-test-seconds', type=int, default=0)
    parser.add_argument('--detached', action='store_true')
    parser.add_argument('--background', action='store_true')
    parser.add_argument('--stop', action='store_true')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    url = 'http://127.0.0.1:8000'
    stop_request = root/'.runtime/stop.request'
    if args.stop:
        stop_request.parent.mkdir(exist_ok=True)
        stop_request.touch()
        for _ in range(50):
            with socket.socket() as probe:
                probe.settimeout(.2)
                if probe.connect_ex(('127.0.0.1',8000)) != 0:
                    print('SwarmAI is stopped.',flush=True)
                    return
            time.sleep(.1)
        raise RuntimeError('Stop timeout. See .runtime/launcher.err.log.')
    try:
        with urlopen(url+'/api/health', timeout=1) as response:
            existing = json.load(response)
        if existing.get('application') == 'swarm-ai' and existing.get('status') == 'ok':
            print(f'SwarmAI is already running: {url}', flush=True)
            if not args.no_browser:
                webbrowser.open(url)
            return
    except (OSError, ValueError):
        pass
    if not (root/'frontend/dist/index.html').exists():
        raise RuntimeError('Build the frontend first. See README.md.')
    with socket.socket() as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        try:
            probe.bind(('127.0.0.1', 8000))
        except OSError as exc:
            raise RuntimeError('Port 8000 is in use. Stop the other service.') from exc
    logs = root/'.runtime'
    logs.mkdir(exist_ok=True)
    if args.background:
        command = [sys.executable, '-m', 'backend.launcher', '--detached']
        if args.no_browser:
            command.append('--no-browser')
        with (logs/'launcher.out.log').open('w') as out, (logs/'launcher.err.log').open('w') as err:
            child = subprocess.Popen(command,cwd=root,stdin=subprocess.DEVNULL,stdout=out,stderr=err,
                                     close_fds=True,creationflags=subprocess.DETACHED_PROCESS | subprocess.CREATE_NEW_PROCESS_GROUP)
        for _ in range(100):
            if child.poll() is not None:
                raise RuntimeError('Background startup failed. See .runtime/launcher.err.log.')
            try:
                with urlopen(url+'/api/health',timeout=1) as response:
                    status=json.load(response)
                if status.get('application')=='swarm-ai' and status.get('status')=='ok':
                    print(f'SwarmAI is running: {url}',flush=True)
                    print('The startup window can close. Use stop.cmd to stop.',flush=True)
                    return
            except (OSError,ValueError):
                pass
            time.sleep(.2)
        child.terminate()
        child.wait(timeout=10)
        raise RuntimeError('Background readiness timeout. See launcher logs.')
    stop_request.unlink(missing_ok=True)
    job = ProcessJob()
    server = None
    try:
        with (logs/'server.out.log').open('w') as out, (logs/'server.err.log').open('w') as err:
            server = subprocess.Popen([sys.executable, '-m', 'uvicorn', 'backend.main:app', '--host', '127.0.0.1', '--port', '8000'], cwd=root, stdout=out, stderr=err, creationflags=subprocess.CREATE_NO_WINDOW)
            job.assign(server)
            (logs/'server.pid').write_text(str(server.pid))
            for _ in range(80):
                if server.poll() is not None:
                    raise RuntimeError('Server exited. See .runtime/server.err.log.')
                try:
                    with urlopen(url+'/api/health', timeout=1) as response:
                        ready = json.load(response).get('status') == 'ok'
                    if ready:
                        with urlopen(url, timeout=2) as response:
                            if response.status == 200:
                                break
                except OSError:
                    pass
                time.sleep(.25)
            else:
                raise RuntimeError('Server readiness timeout. See .runtime/server.err.log.')
            print(f'SwarmAI is ready: {url}', flush=True)
            if not args.no_browser:
                webbrowser.open(url)
            if args.smoke_test_seconds:
                time.sleep(args.smoke_test_seconds)
            else:
                print('Use stop.cmd to stop.' if args.detached else 'Keep this window open. Press Q or Ctrl+C to stop.', flush=True)
                while server.poll() is None:
                    if stop_request.exists():
                        break
                    if not args.detached and msvcrt.kbhit() and msvcrt.getwch().lower() == 'q':
                        break
                    time.sleep(.1)
                if server.poll() not in (None, 0):
                    raise RuntimeError('Server stopped unexpectedly. See logs.')
    except KeyboardInterrupt:
        pass
    finally:
        job.close()
        if server:
            if server.poll() is None:
                server.terminate()
            server.wait(timeout=10)
        (logs/'server.pid').unlink(missing_ok=True)
        stop_request.unlink(missing_ok=True)


if __name__ == '__main__':
    main()
