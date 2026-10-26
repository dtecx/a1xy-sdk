"""Recorded USB layouts and failure cases from the two-adapter bench."""
import struct

import pytest

from a1xy_sdk.transport import Frame, StreamDecoder, TransportError, encode_frame


def rx(counter=100, can_id=0x52, payload=bytes(48), flags=0x30):
    dlc = [*range(9), 12, 16, 20, 24, 32, 48, 64].index(len(payload))
    return struct.pack('<HHQII BBHI', 28 + len(payload), 1, counter, 0, 0,
                       dlc << 4, 0, flags, can_id) + payload


def test_split_76_byte_feedback_is_retained():
    decoder = StreamDecoder()
    data = rx()
    assert decoder.feed(data[:64], 10) == []
    frames = decoder.feed(data[64:], 10.002)
    assert len(frames) == 1 and frames[0].data == bytes(48)
    assert frames[0].received_at == 10.002


def test_identical_timestamp_cannot_refresh_freshness():
    d = StreamDecoder()
    assert len(d.feed(rx(), 10)) == 1
    assert d.feed(rx(), 20) == []
    assert d.feed(rx(90), 30) == []
    assert d.feed(rx(110), 40)[0].received_at == pytest.approx(10.00001)


def test_counter_rollover_and_delayed_packet_from_other_id():
    d = StreamDecoder()
    d.feed(rx(0xfffffff0), 10)
    d.feed(rx(0xfffffff1, 0x54, bytes(16)), 10)
    assert d.feed(rx(0x20), 10.000048)[0].received_at == pytest.approx(10.000048)
    assert d.feed(rx(0xfffffff0), 11) == []
    assert d.feed(rx(0xfffffff2, 0x54, bytes(16)), 11)[0].received_at < 10.000048


def test_flags_are_preserved_for_backend_rejection():
    f = StreamDecoder().feed(rx(flags=0x33), 1)[0]
    assert f.is_extended_id and f.is_remote_frame and f.is_fd


@pytest.mark.parametrize('data', [struct.pack('<HH', 3, 1), struct.pack('<HH', 4096, 1),
                                  struct.pack('<HH', 28, 1) + rx(payload=bytes(8))[4:28], rx(flags=0) ])
def test_malformed_length_and_classic_fd_mismatch_fail_closed(data):
    with pytest.raises(TransportError):
        StreamDecoder().feed(data, 1)


def test_controller_bus_off_is_latched_as_failure():
    data = struct.pack('<HHQ', 16, 3, 100) + bytes([0x80, 0, 0, 0])
    with pytest.raises(TransportError, match='controller'):
        StreamDecoder().feed(data, 1)


def test_tx_64_and_12_bytes_are_full_records():
    for length, size, dlc in [(64, 84, 15), (12, 32, 9)]:
        raw = encode_frame(Frame(0x50, bytes(length)))
        assert struct.unpack_from('<HH', raw) == (size, 0x1000)
        assert raw[12] == dlc << 4
        assert struct.unpack_from('<H', raw, 14)[0] == 0x30
        assert raw[-4:] == bytes(4) and len(raw) == size + 4


@pytest.mark.parametrize('frame', [Frame(0x800, b''), Frame(-1, b''),
                                   Frame(0x50, bytes(65)), Frame(0x50, bytes(9), is_fd=False),
                                   Frame(0x50, b'', is_extended_id=True),
                                   Frame(0x50, b'', is_remote_frame=True)])
def test_tx_rejects_invalid_frames(frame):
    with pytest.raises(ValueError):
        encode_frame(frame)


@pytest.fixture
def usb_rig(monkeypatch, tmp_path):
    import queue
    from types import SimpleNamespace
    from a1xy_sdk import transport
    monkeypatch.setattr(transport.tempfile, 'tempdir', str(tmp_path))
    monkeypatch.setenv('TMPDIR', str(tmp_path))

    class Timeout(Exception):
        pass

    class Device:
        port_numbers, bus, address = (1, 2), 1, 5
        def __init__(self):
            self.incoming = queue.Queue()
            self.writes = []
        def get_active_configuration(self):
            return object()
        def set_configuration(self):
            pass
        def ctrl_transfer(self, direction, *args, **kw):
            if direction == 0xc3:
                data = bytearray(36)
                data[9:12] = bytes([3, 2, 0])
                for i, v in zip((28, 29, 30, 32), (1, 0x81, 2, 0x82)):
                    data[i] = v
                return data
        def read(self, endpoint, size, timeout):
            try:
                data = self.incoming.get(timeout=timeout/1000)
            except queue.Empty:
                raise Timeout()
            if isinstance(data, Exception):
                raise data
            return data
        def write(self, endpoint, data, **kw):
            self.writes.append((endpoint, bytes(data)))
            return len(data)

    device = Device()
    released = []
    usb = SimpleNamespace(core=SimpleNamespace(find=lambda **kw: [device], USBTimeoutError=Timeout),
                          util=SimpleNamespace(claim_interface=lambda *a: None,
                          release_interface=lambda *a: released.append(True), dispose_resources=lambda *a: None))
    monkeypatch.setattr(transport, '_usb', lambda: (usb, None))
    return SimpleNamespace(module=transport, device=device, released=released)


def test_usb_worker_receives_without_application_polling_and_open_never_sends_can(usb_rig):
    import time
    r = usb_rig
    bus = r.module.XcanTransport('usb:1.2')
    try:
        assert bus.firmware == '3.2.0'
        assert all(endpoint == 1 for endpoint, _ in r.device.writes)
        r.device.incoming.put(rx()[:64])
        r.device.incoming.put(rx()[64:])
        time.sleep(.03)
        f = bus.recv()
        assert f is not None and f.arbitration_id == 0x52
        with pytest.raises(TransportError, match='already open'):
            r.module.XcanTransport('usb:1.2')
        bus.send(Frame(0x50, bytes(64)))
        assert r.device.writes[-1][0] == 2
    finally:
        bus.shutdown()
    assert r.released and not bus._worker.is_alive()
    assert 'usb:1.2' not in bus._owners


def test_worker_disconnect_latches_for_receive_and_send(usb_rig):
    r = usb_rig
    bus = r.module.XcanTransport('usb:1.2')
    try:
        r.device.incoming.put(OSError('unplugged'))
        with pytest.raises(TransportError, match='unplugged'):
            bus.recv(.2)
        with pytest.raises(TransportError, match='unplugged'):
            bus.send(Frame(0x50, bytes(64)))
    finally:
        bus.shutdown()


def test_adapter_ownership_is_exclusive_across_processes_before_usb_access(usb_rig):
    import subprocess
    import sys
    r = usb_rig
    code = """
from a1xy_sdk import transport
def forbid_usb():
    raise RuntimeError('USB access attempted')
transport._usb = forbid_usb
transport.XcanTransport('usb:1.2')
"""
    bus = r.module.XcanTransport('usb:1.2')
    try:
        other = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, timeout=5)
        assert other.returncode != 0 and 'already open' in other.stderr
        assert 'USB access attempted' not in other.stderr
    finally:
        bus.shutdown()
    reopened = r.module.XcanTransport('usb:1.2')
    reopened.shutdown()


@pytest.mark.parametrize('channel', ['PCAN_USBBUS1', 'usb:01.2', 'usb:', 'usb:1.0'])
def test_topology_has_one_canonical_spelling(channel):
    from a1xy_sdk.transport import XcanTransport
    with pytest.raises(ValueError, match='topology'):
        XcanTransport(channel)


def test_transient_write_error_allows_next_hold_without_reopening(usb_rig):
    r = usb_rig
    bus = r.module.XcanTransport('usb:1.2')
    write = r.device.write
    failed = [False]
    def flaky(endpoint, data, **kw):
        if endpoint == 2 and not failed[0]:
            failed[0] = True
            raise OSError('transient write timeout')
        return write(endpoint, data, **kw)
    r.device.write = flaky
    try:
        with pytest.raises(TransportError, match='timeout'):
            bus.send(Frame(0x50, bytes(64)))
        bus.send(Frame(0x50, bytes(64)))
        assert r.device.writes[-1][0] == 2
    finally:
        bus.shutdown()


def test_end_marker_ignores_uninitialized_transfer_padding():
    d = StreamDecoder()
    assert len(d.feed(rx() + bytes(4) + b'\xff\x12\x34\x56', 1)) == 1
    assert len(d.feed(rx(101), 2)) == 1


def test_queued_frames_catching_up_are_not_mistaken_for_a_clock_jump():
    d = StreamDecoder()
    d.feed(rx(100), 10.)
    delayed = d.feed(rx(5100), 10.2)[0]
    assert delayed.received_at == pytest.approx(10.005)
    fresh = d.feed(rx(200100), 10.201)[0]
    assert fresh.received_at == pytest.approx(10.2)


def test_small_adapter_clock_drift_does_not_accumulate_into_a_false_fault():
    d = StreamDecoder()
    for i in range(1201):
        frames = d.feed(rx(100 + i*50_100), 10 + i*.05)
        assert len(frames) == 1
        assert 0 <= 10 + i*.05 - frames[0].received_at < .01


def test_abrupt_clock_jump_is_not_accepted_as_normal_drift():
    d = StreamDecoder()
    d.feed(rx(100), 10)
    with pytest.raises(TransportError, match='timestamp'):
        d.feed(rx(1_000_100), 10.005)


def test_windows_ownership_locks_first_byte_and_releases_on_close(usb_rig, monkeypatch):
    import sys
    from types import SimpleNamespace
    r = usb_rig
    calls = []
    def locking(fd, mode, count):
        import os
        calls.append((os.lseek(fd, 0, os.SEEK_CUR), mode, count))
    monkeypatch.setattr(r.module, 'sys', SimpleNamespace(platform='win32'), raising=False)
    monkeypatch.setitem(sys.modules, 'msvcrt', SimpleNamespace(LK_NBLCK=2, locking=locking))
    bus = r.module.XcanTransport('usb:1.2')
    owner_file = bus._owner_file
    try:
        assert calls == [(0, 2, 1)]
        assert owner_file.seek(0, 2) >= 1
    finally:
        bus.shutdown()
    assert owner_file.closed and 'usb:1.2' not in bus._owners


def test_windows_lock_contention_fails_before_usb_and_cleans_owner(usb_rig, monkeypatch):
    import errno
    import sys
    from types import SimpleNamespace
    r = usb_rig
    def busy(*args):
        raise OSError(errno.EACCES, 'locked')
    monkeypatch.setattr(r.module, 'sys', SimpleNamespace(platform='win32'), raising=False)
    monkeypatch.setitem(sys.modules, 'msvcrt', SimpleNamespace(LK_NBLCK=2, locking=busy))
    def forbid_usb():
        raise RuntimeError('USB accessed before ownership')
    monkeypatch.setattr(r.module, '_usb', forbid_usb)
    with pytest.raises(TransportError, match='already open in another process'):
        r.module.XcanTransport('usb:1.2')
    assert 'usb:1.2' not in r.module.XcanTransport._owners


def test_failed_initialization_releases_process_lock_for_retry(usb_rig, monkeypatch):
    r = usb_rig
    usb = r.module._usb
    def fail():
        raise TransportError('missing libusb')
    monkeypatch.setattr(r.module, '_usb', fail)
    with pytest.raises(TransportError, match='missing libusb'):
        r.module.XcanTransport('usb:1.2')
    monkeypatch.setattr(r.module, '_usb', usb)
    r.module.XcanTransport('usb:1.2').shutdown()


def test_dispose_failure_still_releases_process_lock(usb_rig, monkeypatch):
    r = usb_rig
    bus = r.module.XcanTransport('usb:1.2')
    owner_file = bus._owner_file
    def fail(*args):
        raise OSError('dispose failed')
    monkeypatch.setattr(bus._usb.util, 'dispose_resources', fail)
    with pytest.raises(OSError, match='dispose failed'):
        bus.shutdown()
    assert owner_file.closed and 'usb:1.2' not in bus._owners
    assert bus.closed
