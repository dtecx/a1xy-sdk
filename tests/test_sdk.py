"""The communication package remains usable independently of the application."""
import subprocess
import sys


def test_sdk_import_has_no_application_dependencies():
    subprocess.run([sys.executable, '-c', '''
import sys
from a1xy_sdk import Command, protocol
from a1xy_sdk.transport import Frame, XcanTransport
assert not any(n.split('.')[0] in {'a1xy_teleop', 'mujoco', 'fastapi', 'usb'} for n in sys.modules)
'''], check=True)


def test_receive_only_example_closes_without_motor_commands(monkeypatch):
    import importlib.util
    from pathlib import Path
    import struct
    from a1xy_sdk.transport import Frame
    spec = importlib.util.spec_from_file_location('sdk_example', Path(__file__).parents[1] / 'examples/read_state.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    clock = [0.0]
    class Bus:
        closed = False
        def recv(self, timeout=0):
            clock[0] += .01
            return Frame(0x52, struct.pack('>21h', *([0]*21)) + bytes(6), received_at=clock[0])
        def send(self, frame):
            raise AssertionError('motor frame')
        def shutdown(self):
            self.closed = True
    bus = Bus()
    monkeypatch.setattr(module, 'XcanTransport', lambda channel: bus)
    monkeypatch.setattr(module.time, 'perf_counter', lambda: clock[0])
    module.main(['--channel', 'usb:1.2', '--seconds', '.02'])
    assert bus.closed
