"""Start the production guard process with dummy ROS and SocketCAN boundaries."""
import json
import os
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path


HARNESS = '''
import json
import os
import sys
from types import SimpleNamespace as NS
from unittest.mock import patch
from app import drive_worker

def publish(message):
    with open(sys.argv[2], 'a') as stream:
        stream.write(json.dumps([message.linear.x, message.angular.z]) + '\\n')

class Master:
    def __init__(self, *args, **kwargs): pass
    def __enter__(self): return self
    def __exit__(self, *args): pass
    def getSystemState(self, caller):
        return 1, '', [[['/unit/final', [caller]]], [['/scout_base_node', []]], []]

rospy = NS(init_node=lambda *args, **kwargs: None,
           Publisher=lambda *args, **kwargs: NS(publish=publish, get_num_connections=lambda: 1),
           get_name=lambda: '/console_drive', is_shutdown=lambda: False)
twist = lambda: NS(linear=NS(x=0), angular=NS(z=0))
feedback = NS(sample=lambda now: 'v2', close=lambda: None,
              runtime_validated=os.environ.get('QA_RUNTIME_VALIDATED', '1') == '1')
os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:1'
with patch.dict(sys.modules, {'rospy': rospy, 'geometry_msgs.msg': NS(Twist=twist)}):
    with patch('xmlrpc.client.ServerProxy', Master), patch.object(drive_worker, 'CanFeedback', return_value=feedback):
        drive_worker.main(sys.argv[1], '/unit/final', '/scout_base_node', sys.argv[3])
'''


class WorkerTest(unittest.TestCase):
    def test_unverified_runtime_never_reports_healthy_or_resets(self):
        with tempfile.TemporaryDirectory(prefix='guard-unverified-') as directory:
            guard, output = Path(directory) / 'guard', Path(directory) / 'output'
            with subprocess.Popen([sys.executable, '-c', HARNESS, str(guard), str(output),
                                   str(os.getpid())], env=dict(os.environ, QA_RUNTIME_VALIDATED='0'),
                                  stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True) as worker:
                try:
                    deadline = time.monotonic() + 4
                    while not guard.exists() and worker.poll() is None and time.monotonic() < deadline:
                        time.sleep(.015)
                    self.assertTrue(guard.exists(), worker.poll())
                    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as client:
                        client.bind(str(Path(directory) / 'client'))
                        client.connect(str(guard))
                        client.settimeout(.6)
                        for action in ('reset', 'acquire'):
                            client.send(json.dumps({'action': action}).encode())
                            self.assertIn('error', json.loads(client.recv(2048)))
                    worker.kill()
                    stdout, _ = worker.communicate(timeout=3)
                    states = [json.loads(line) for line in stdout.splitlines()]
                    self.assertTrue(states)
                    self.assertTrue(all(not state['ready'] for state in states))
                    self.assertTrue(all(json.loads(line) == [0, 0] for line in output.read_text().splitlines()))
                finally:
                    if worker.poll() is None:
                        worker.kill()
                        worker.wait(timeout=3)

    def test_parent_exit_signals_the_supervised_process(self):
        from app import hardware_process

        child = """
import signal
import sys
import time
from pathlib import Path
def record(*_):
    Path(sys.argv[1]).write_text('SIGINT')
    raise SystemExit(0)
signal.signal(signal.SIGINT, record)
print('ready', flush=True)
time.sleep(3)
"""
        launcher = """
import os
import subprocess
import sys
p = subprocess.Popen([sys.executable, sys.argv[1], str(os.getpid()),
                      sys.executable, '-c', sys.argv[2], sys.argv[3]],
                     stdout=subprocess.PIPE, text=True, start_new_session=True)
print(p.stdout.readline().strip(), flush=True)
sys.stdin.readline()
"""
        # The simulated child records whether it received SIGINT after its parent died.
        with tempfile.TemporaryDirectory() as directory:
            event = Path(directory) / 'event'
            with subprocess.Popen([sys.executable, '-c', launcher, hardware_process.__file__, child, str(event)],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as parent:
                self.assertEqual(parent.stdout.readline().strip(), 'ready')
                parent.kill()
                parent.wait(timeout=3)
                deadline = time.monotonic() + 2
                while not event.exists() and time.monotonic() < deadline:
                    time.sleep(.01)
                self.assertTrue(event.exists())
                self.assertEqual(event.read_text(), 'SIGINT')

    def test_real_ipc_and_guard_failure_zero_only(self):
        with tempfile.TemporaryDirectory(prefix='guard-test-') as directory:
            guard = Path(directory) / 'guard'
            output = Path(directory) / 'output'
            with subprocess.Popen([sys.executable, '-c', HARNESS, str(guard), str(output),
                                   str(os.getpid())], stdout=subprocess.DEVNULL,
                                  stderr=subprocess.PIPE, text=True) as worker:
                try:
                    deadline = time.monotonic() + 4
                    while not guard.exists() and worker.poll() is None and time.monotonic() < deadline:
                        time.sleep(.015)
                    self.assertTrue(guard.exists(), worker.poll())
                    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as client:
                        client.bind(str(Path(directory) / 'client'))
                        client.connect(str(guard))
                        client.settimeout(.6)
                        def command(action):
                            client.send(json.dumps({'action': action}).encode())
                            return json.loads(client.recv(2048))
                        self.assertTrue(command('estop')['estopped'])
                        deadline = time.monotonic() + 1
                        while True:
                            result = command('reset')
                            if 'error' not in result or time.monotonic() >= deadline:
                                break
                            time.sleep(.015)
                        self.assertEqual(result, {'estopped': False})
                        self.assertIn('error', command('acquire'))
                        self.assertIn('error', command('drive'))
                    worker.kill()
                    worker.wait(timeout=3)
                    samples = [json.loads(line) for line in output.read_text().splitlines()]
                    self.assertGreaterEqual(len(samples), 4)
                    self.assertTrue(all(sample == [0, 0] for sample in samples))
                finally:
                    if worker.poll() is None:
                        worker.kill()
                        worker.wait(timeout=3)
