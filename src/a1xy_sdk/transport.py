"""Native XCAN USB FD transport for the tested 0c72:0012 adapters.

Wire definitions: Linux peak_usb/pcan_usb_fd.c and peak_canfd.h (PEAK-System).
This implementation owns USB only; it never selects a motor mode or enables an arm.
The receiver acknowledges CAN traffic and keeps device time across USB fragments.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, replace
import errno
import re
import sys
import tempfile
from pathlib import Path
import struct
import threading
import time

DLC_LENGTHS = (*range(9), 12, 16, 20, 24, 32, 48, 64)
VID, PID = 0x0C72, 0x0012


class TransportError(RuntimeError):
    """A missing, busy, disconnected or unhealthy adapter."""


@dataclass(frozen=True)
class Frame:
    arbitration_id: int
    data: bytes
    is_fd: bool = True
    bitrate_switch: bool = True
    received_at: float = 0.0
    is_extended_id: bool = False
    is_remote_frame: bool = False
    is_error_frame: bool = False


def encode_frame(frame: Frame) -> bytes:
    data = bytes(frame.data)
    if (not 0 <= frame.arbitration_id <= 0x7ff or frame.is_extended_id
            or frame.is_remote_frame or frame.is_error_frame):
        raise ValueError('only standard CAN data frames can be transmitted')
    if len(data) > (64 if frame.is_fd else 8):
        raise ValueError('payload exceeds CAN frame length')
    if not frame.is_fd and frame.bitrate_switch:
        raise ValueError('BRS requires CAN FD')
    dlc = next(i for i, size in enumerate(DLC_LENGTHS) if size >= len(data))
    data = data.ljust(DLC_LENGTHS[dlc], b'\0')
    size = (20 + len(data) + 3) & ~3
    flags = (0x10 | (0x20 if frame.bitrate_switch else 0)) if frame.is_fd else 0
    return (struct.pack('<HHIIBBHI', size, 0x1000, 0, 0, dlc << 4, 0,
                        flags, frame.arbitration_id) + data).ljust(size, b'\0') + bytes(4)


class StreamDecoder:
    """Retain fragmented records; map the adapter's low 32-bit microsecond clock."""
    def __init__(self):
        self.pending = bytearray()
        self.latest = None
        self.offset = None
        self.clock_anchor = None
        self.last_by_id = {}

    def _stamp(self, counter: int, key: tuple, now: float) -> float | None:
        counter &= 0xffffffff
        if self.latest is None:
            tick = counter
        else:
            delta = ((counter - self.latest + 0x80000000) & 0xffffffff) - 0x80000000
            tick = self.latest + delta
        # Delayed/duplicate packets must not refresh age or be mistaken for a clock reset.
        if tick <= self.last_by_id.get(key, -1):
            return None
        if self.clock_anchor is not None and tick > self.latest:
            device_step = (tick - self.clock_anchor[0]) / 1e6
            host_step = max(0.0, now - self.clock_anchor[1])
            if device_step > host_step * 1.01 + .05:
                raise TransportError(f'adapter timestamp jumped forward ({device_step:.6f}s device, '
                                     f'{host_step:.6f}s host); reopen explicitly')
        # The tested clones run about0.2% fast. Only lower the offset: queued
        # or delayed packets must never move the time origin forward.
        observed_offset = now - tick / 1e6
        if self.offset is None or observed_offset < self.offset:
            # Anchor the rate check at the least delayed sample, not the latest
            # dequeued one: buffered traffic can catch up faster than wall time.
            self.clock_anchor = (tick, now)
        self.offset = observed_offset if self.offset is None else min(self.offset, observed_offset)
        stamp = self.offset + tick / 1e6
        self.last_by_id[key] = tick
        if self.latest is None or tick > self.latest:
            self.latest = tick
        return stamp

    def feed(self, data: bytes, now: float) -> list[Frame]:
        self.pending.extend(data)
        out = []
        while len(self.pending) >= 4:
            size, kind = struct.unpack_from('<HH', self.pending)
            if size == 0:
                # The terminator ends the transfer; remaining padding is undefined.
                self.pending.clear()
                break
            if size < 12 or size > 2048 or size % 4:
                raise TransportError(f'invalid USB record size {size}')
            if len(self.pending) < size:
                break
            record = bytes(self.pending[:size])
            del self.pending[:size]
            if kind == 1:
                if size < 28:
                    raise TransportError('short CAN receive header')
                channel_dlc, _, flags, can_id = struct.unpack_from('<BBHI', record, 20)
                length = DLC_LENGTHS[channel_dlc >> 4]
                if channel_dlc & 15 or size != ((28 + length + 3) & ~3):
                    raise TransportError('CAN receive channel or DLC length mismatch')
                if not flags & 0x10 and (length > 8 or flags & 0x20):
                    raise TransportError('invalid classic CAN receive flags/length')
                extended, remote = bool(flags & 2), bool(flags & 1)
                if can_id > (0x1fffffff if extended else 0x7ff):
                    raise TransportError('invalid CAN identifier')
                counter = struct.unpack_from('<Q', record, 4)[0]
                stamp = self._stamp(counter, (can_id, flags), now)
                if stamp is not None:
                    out.append((Frame(can_id, record[28:28+length], bool(flags & 0x10),
                                      bool(flags & 0x20), stamp, extended, remote, bool(flags & 0x40)), self.offset))
            elif kind in (2, 3):
                if size < 16:
                    raise TransportError('short controller status record')
                if (kind == 3 and record[12] & 0xe0) or (kind == 2 and any(record[13:16])):
                    raise TransportError(f'CAN controller error: {record[12:16].hex()}')
            elif kind == 0x101:
                raise TransportError('CAN receive overrun')
            elif kind not in (4, 0x100):
                raise TransportError(f'unknown USB record type {kind:#x}')
        # Normalize a whole transfer with its final offset so several queued
        # frames retain their ordering instead of sharing the same host time.
        return [replace(frame, received_at=min(now, frame.received_at + self.offset - offset))
                for frame, offset in out]


def _usb():
    try:
        import usb.core
        import usb.util
        import libusb_package
    except ImportError as exc:
        raise TransportError('install native USB dependencies: pip install "a1xy-sdk[usb]"') from exc
    return usb, libusb_package.get_libusb1_backend()


def _channel(device) -> str:
    return 'usb:' + '.'.join(map(str, device.port_numbers or ()))


def list_adapters() -> list[dict]:
    """Enumerate supported USB devices without opening a CAN channel."""
    usb, backend = _usb()
    return [dict(channel=_channel(d), bus=d.bus, address=d.address)
            for d in usb.core.find(find_all=True, idVendor=VID, idProduct=PID, backend=backend)]


class XcanTransport:
    """One exclusive adapter, independent receive worker, 1 Mbit/s / 5 Mbit/s ISO FD.

    USB topology survives ordinary close/open. Moving a dongle requires updating its
    configured channel. Open sends adapter configuration only, never arm commands.
    """
    _owners = set()
    _owners_lock = threading.Lock()

    def __init__(self, channel: str):
        if not re.fullmatch(r'usb:[1-9]\d*(?:\.[1-9]\d*)*', channel):
            raise ValueError('channel must be a USB topology such as usb:1.2')
        self.channel = channel
        self._condition = threading.Condition()
        self._write_lock = threading.Lock()
        self._frames = deque()
        self._error = None
        self._closed = False
        self._stop = threading.Event()
        self._worker = None
        self._device = None
        self._claimed = False
        self._owner_file = None
        with self._owners_lock:
            if channel in self._owners:
                raise TransportError(f'{channel} is already open')
            self._owners.add(channel)
        try:
            self._owner_file = (Path(tempfile.gettempdir()) / f'a1xy-{channel.replace(":", "-")}.lock').open('a+b')
            try:
                if sys.platform == 'win32':
                    import msvcrt
                    # Lock a real byte at a fixed offset; closing the file releases it.
                    self._owner_file.seek(0, 2)
                    if self._owner_file.tell() == 0:
                        self._owner_file.write(b'\0')
                        self._owner_file.flush()
                    self._owner_file.seek(0)
                    msvcrt.locking(self._owner_file.fileno(), msvcrt.LK_NBLCK, 1)
                else:
                    import fcntl
                    fcntl.flock(self._owner_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError as exc:
                if exc.errno in (errno.EACCES, errno.EAGAIN, errno.EDEADLK):
                    raise TransportError(f'{channel} is already open in another process; '
                                         'close its owning application before retrying') from exc
                raise
            self._usb, backend = _usb()
            devices = [d for d in self._usb.core.find(find_all=True, idVendor=VID, idProduct=PID,
                                                     backend=backend) if _channel(d) == channel]
            if len(devices) != 1:
                raise TransportError(f'{channel}: expected one XCAN FD adapter, found {len(devices)}')
            self._device = devices[0]
            try:
                self._device.get_active_configuration()
            except self._usb.core.USBError:
                self._device.set_configuration()
            self._usb.util.claim_interface(self._device, 0)
            self._claimed = True
            info = bytes(self._device.ctrl_transfer(0xc3, 0, 1, 0, 36, timeout=1000))
            if len(info) < 33 or tuple(info[i] for i in (28, 29, 30, 32)) != (1, 0x81, 2, 0x82):
                raise TransportError('unsupported USB firmware endpoint layout')
            self.firmware = '.'.join(map(str, info[9:12]))
            self._device.ctrl_transfer(0x43, 2, 5, 0, bytes([0, 1]) + bytes(14), timeout=1000)
            self._commands([self._command(1)])
            # Discard USB backlog while the CAN controller is reset, before anchoring time.
            deadline = time.perf_counter() + 1
            while True:
                try:
                    self._device.read(0x82, 2048, timeout=20)
                except self._usb.core.USBTimeoutError:
                    break
                if time.perf_counter() > deadline:
                    raise TransportError('adapter did not drain during reset')
            self._commands([self._command(0x80), self._command(0x86),
                            self._command(4, bytes([96, 9, 9, 68, 0, 0])),
                            self._command(5, bytes([0, 1, 1, 12, 0, 0]))])
            self._commands([self._command(8, struct.pack('<HI', row, 0xffffffff)) for row in range(64)])
            self._commands([self._command(0xb, struct.pack('<HHH', 1, 0, 0x8000)),
                            self._command(0xa, struct.pack('<HBBH', 0xc000, 0, 0, 0)),
                            self._command(0xb, struct.pack('<HI', 4, 0)), self._command(2)])
            self._worker = threading.Thread(target=self._receive, name=f'xcan-{channel}', daemon=True)
            self._worker.start()
        except Exception:
            self.shutdown()
            raise

    @staticmethod
    def _command(opcode: int, payload: bytes = bytes(6)) -> bytes:
        return struct.pack('<H', opcode) + payload

    def _commands(self, commands: list[bytes]):
        data = b''.join(commands)
        if len(data) <= 504:
            data += b'\xff' * 8
        for offset in range(0, len(data), 64):
            chunk = data[offset:offset+64]
            if self._device.write(1, chunk, timeout=1000) != len(chunk):
                raise TransportError('short USB configuration write')

    def _receive(self):
        decoder = StreamDecoder()
        try:
            while not self._stop.is_set():
                try:
                    data = bytes(self._device.read(0x82, 2048, timeout=50))
                except self._usb.core.USBTimeoutError:
                    continue
                frames = decoder.feed(data, time.perf_counter())
                with self._condition:
                    if len(self._frames) + len(frames) > 2048:
                        raise TransportError('host receive queue overrun')
                    self._frames.extend(frames)
                    self._condition.notify_all()
        except Exception as exc:
            with self._condition:
                self._error = TransportError(f'{self.channel}: receive failed: {exc}')
                self._condition.notify_all()

    @property
    def closed(self) -> bool:
        """True after shutdown releases ownership, including cleanup-error paths."""
        return self._closed

    def recv(self, timeout: float = 0) -> Frame | None:
        deadline = time.perf_counter() + timeout
        with self._condition:
            while True:
                if self._error:
                    raise self._error
                if self._closed:
                    raise TransportError('adapter is closed')
                if self._frames:
                    return self._frames.popleft()
                remaining = deadline - time.perf_counter()
                if remaining <= 0:
                    return None
                self._condition.wait(remaining)

    def send(self, frame: Frame) -> None:
        data = encode_frame(frame)
        with self._write_lock:
            if self._error:
                raise self._error
            if self._closed:
                raise TransportError('adapter is closed')
            try:
                if self._device.write(2, data, timeout=100) != len(data):
                    raise TransportError('short USB CAN write')
            except Exception as exc:
                # A partial command may already hold the arm; let its owner retry
                # that hold. Fatal receive/controller errors remain latched.
                raise TransportError(f'{self.channel}: transmit failed: {exc}') from exc

    def shutdown(self) -> None:
        """Close USB only. The application must arrange safe motor holding/release."""
        if self._closed:
            return
        self._stop.set()
        if self._worker:
            self._worker.join(1)
            if self._worker.is_alive():
                raise TransportError('USB receive worker did not stop')
        with self._write_lock:
            try:
                if self._claimed:
                    try:
                        self._commands([self._command(1), self._command(0xc, struct.pack('<HHH', 1, 0, 0x8000))])
                        self._device.ctrl_transfer(0x43, 2, 5, 0, bytes(16), timeout=1000)
                    finally:
                        self._usb.util.release_interface(self._device, 0)
            finally:
                try:
                    if self._device is not None:
                        self._usb.util.dispose_resources(self._device)
                finally:
                    with self._owners_lock:
                        self._owners.discard(self.channel)
                    try:
                        if self._owner_file is not None:
                            self._owner_file.close()
                    finally:
                        with self._condition:
                            self._closed = True
                            self._condition.notify_all()
