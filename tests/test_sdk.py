"""The communication package remains usable independently of the application."""
import subprocess
import sys


def test_sdk_import_has_no_application_dependencies():
    subprocess.run([sys.executable, '-c', '''
import sys
from a1xy_sdk import Arm, ArmError, Command, State, protocol
from a1xy_sdk.transport import Frame, XcanTransport
assert not any(n.split('.')[0] in {'a1xy_teleop', 'mujoco', 'fastapi', 'usb'} for n in sys.modules)
'''], check=True)


def test_receive_only_example_closes_without_motor_commands(monkeypatch):
    import importlib.util
    from pathlib import Path
    import struct
    from a1xy_sdk.transport import Frame
    import a1xy_sdk.arm as arm_module
    spec = importlib.util.spec_from_file_location('sdk_example', Path(__file__).parents[1] / 'examples/read_state.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    clock = [0.0]
    class Bus:
        closed = False
        def recv(self, timeout=0):
            clock[0] += .01
            if round(clock[0] * 100) % 2:
                return Frame(0x54, bytes(16), received_at=clock[0])
            return Frame(0x52, bytes(48), received_at=clock[0])
        def send(self, frame):
            raise AssertionError('motor frame')
        def shutdown(self):
            self.closed = True
    bus = Bus()
    monkeypatch.setattr(arm_module, 'XcanTransport', lambda channel: bus)
    monkeypatch.setattr(module.time, 'perf_counter', lambda: clock[0])
    assert module.main(['--channel', 'usb:1.2', '--seconds', '.02']) == 0
    assert bus.closed


def load_example(name):
    import importlib.util
    from pathlib import Path
    spec = importlib.util.spec_from_file_location('sdk_' + name, Path(__file__).parents[1] / f'examples/{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_offline_example_validates_without_usb(tmp_path, monkeypatch, capsys):
    import json
    import a1xy_sdk.arm as arm_module
    module = load_example('check_command')
    def forbid_usb(channel):
        raise AssertionError('offline example opened USB')
    monkeypatch.setattr(arm_module, 'XcanTransport', forbid_usb)
    calibration = tmp_path / 'calibration.json'
    command = tmp_path / 'command.json'
    calibration.write_text(json.dumps(dict(channel='usb:2.7', park=[0.] * 7,
                                          joint_lower=[-1.] * 6, joint_upper=[1.] * 6)))
    command.write_text(json.dumps(dict(q=[0.] * 7)))
    assert module.main(['--calibration', str(calibration), '--command', str(command)]) == 0
    output = json.loads(capsys.readouterr().out)
    assert len(bytes.fromhex(output['arm'])) == 64
    assert len(bytes.fromhex(output['gripper'])) == 12


def test_receive_only_example_reports_open_failure_without_traceback(monkeypatch, capsys):
    import json
    import a1xy_sdk.arm as arm_module
    from a1xy_sdk.transport import TransportError
    module = load_example('read_state')
    def fail(channel):
        raise TransportError('adapter is busy')
    monkeypatch.setattr(arm_module, 'XcanTransport', fail)
    assert module.main(['--channel', 'usb:2.7']) == 1
    report = json.loads(capsys.readouterr().out)
    assert report['error'] == 'adapter is busy' and report['hint']


def test_receive_only_example_reports_missing_status_and_fails(monkeypatch, capsys):
    import json
    import a1xy_sdk.arm as arm_module
    from a1xy_sdk.transport import Frame
    module = load_example('read_state')
    clock = [0.]
    class Bus:
        closed = False
        def recv(self, timeout=0):
            clock[0] += .01
            return Frame(0x62, bytes(48), received_at=clock[0])
        def shutdown(self):
            self.closed = True
    bus = Bus()
    monkeypatch.setattr(arm_module, 'XcanTransport', lambda channel: bus)
    monkeypatch.setattr(module.time, 'perf_counter', lambda: clock[0])
    assert module.main(['--channel', 'usb:2.7', '--can-base-id', '0x60', '--seconds', '.02']) == 1
    report = json.loads(capsys.readouterr().out.splitlines()[-1])
    assert report['feedback_frames'] > 0 and report['status'] is None
    assert report['status_age_ms'] is None and not report['status_fresh']
    assert report['feedback_hz'] is not None and report['issues'] and report['hints']
    assert bus.closed
