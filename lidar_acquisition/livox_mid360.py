"""Livox Mid-360 / Mid-360S driver: discovery, control and 1-second point clouds.

Pure Python + numpy, no Livox SDK needed. Runs on Windows and Raspberry Pi 5.
Protocol: https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html
All multi-byte fields are little-endian.
"""
import binascii
import collections
import select
import socket
import struct
import sys
import threading
import time
import zlib

import numpy as np

from recording import Recorder

DISCOVERY_PORT, CMD_PORT, POINT_PORT, IMU_PORT = 56000, 56100, 56300, 56400
HOST_CMD_PORT, HOST_POINT_PORT, HOST_IMU_PORT = 56101, 56301, 56401

CMD_DISCOVER, CMD_SET, CMD_GET = 0x0000, 0x0100, 0x0101
KEY_PCL_TYPE, KEY_POINT_HOST, KEY_WORK_MODE = 0x0000, 0x0006, 0x001A
KEY_IMU_HOST, KEY_IMU_ON = 0x0007, 0x001C
KEY_SERIAL, KEY_WORK_STATE, KEY_FAULTS = 0x8000, 0x8006, 0x8011
WORK_STATES = {1: "sampling", 2: "idle", 4: "error", 5: "self-check",
               6: "motor starting", 8: "upgrade", 9: "ready"}

FRAME = struct.Struct("<BBHIHBB6sHI")            # control frame header, 24 bytes
POINT_HEADER = struct.Struct("<BHHHHBBB12sIQ")   # point packet header, 36 bytes

# data_type -> (sample layout, metres per unit)
CARTESIAN = {
    1: (np.dtype([("xyz", "<i4", 3), ("refl", "u1"), ("tag", "u1")]), 0.001),
    2: (np.dtype([("xyz", "<i2", 3), ("refl", "u1"), ("tag", "u1")]), 0.01),
}
SPHERICAL = np.dtype([("depth", "<u4"), ("theta", "<u2"), ("phi", "<u2"),
                      ("refl", "u1"), ("tag", "u1")])
# Bytes per sample. Type 0 is the IMU: gyro x, y, z [rad/s] and acceleration x, y, z [g], float32.
SAMPLE_SIZE = {0: 24, 1: 14, 2: 8, 3: 10}


def describe_fault(code):
    """Text for one HMS code: fault id in the upper 16 bits, level in the lowest byte.

    https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/hms_code_mid360.html
    """
    fault, level = code >> 16, code & 0xFF
    name = {1: "info", 2: "warning", 3: "error", 4: "fatal"}.get(level, f"level {level}")
    if 0x0210 <= fault <= 0x0219:
        text = "scan module (rotating part) abnormal, restart the lidar"
    else:
        text = "see the Livox HMS code table"
    return f"0x{fault:04X} {name}: {text}"


class LidarError(RuntimeError):
    pass


# --- Control protocol ------------------------------------------------------

def build_frame(cmd_id, data=b"", seq=0, ack=False, from_lidar=False):
    head = struct.pack("<BBHIHBB6s", 0xAA, 0, 24 + len(data), seq, cmd_id,
                       int(ack), int(from_lidar), b"")
    # crc_hqx with init 0xFFFF is CRC-16/CCITT-FALSE.
    return (head + struct.pack("<HI", binascii.crc_hqx(head, 0xFFFF),
                               zlib.crc32(data) if data else 0) + data)


def parse_frame(raw):
    """Return (cmd_id, seq, is_ack, data), or None if the frame is not valid."""
    if len(raw) < 24 or raw[0] != 0xAA:
        return None
    _, _, length, seq, cmd_id, cmd_type, _, _, crc16, crc32 = FRAME.unpack_from(raw)
    data = raw[24:length]
    if length != len(raw) or crc16 != binascii.crc_hqx(raw[:18], 0xFFFF):
        return None
    if data and crc32 != zlib.crc32(data):
        return None
    return cmd_id, seq, cmd_type == 1, data


def pack_values(values):
    body = b"".join(struct.pack("<HH", k, len(v)) + v for k, v in values.items())
    return struct.pack("<HH", len(values), 0) + body


def unpack_values(data, count):
    values, pos = {}, 0
    for _ in range(count):
        key, size = struct.unpack_from("<HH", data, pos)
        values[key] = data[pos + 4:pos + 4 + size]
        pos += 4 + size
    return values


def discover(host_ip, timeout=1.0):
    """Broadcast a query from host_ip. Return [{ip, serial, dev_type, cmd_port}]."""
    found = {}
    with (socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as out,
          socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as listener):
        out.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        sockets = [out]
        if sys.platform != "win32":
            # The reply is a broadcast. Unlike Windows, Linux does not deliver broadcasts to a
            # socket bound to one address, so also listen on all addresses with a second socket.
            sockets.append(listener)
            for each in sockets:
                each.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind(("", HOST_CMD_PORT))
        out.bind((host_ip, HOST_CMD_PORT))
        out.sendto(build_frame(CMD_DISCOVER), ("255.255.255.255", DISCOVERY_PORT))
        deadline = time.monotonic() + timeout
        while (left := deadline - time.monotonic()) > 0:
            ready = select.select(sockets, [], [], left)[0]
            if not ready:
                break
            try:
                frame = parse_frame(ready[0].recvfrom(2048)[0])
            except ConnectionResetError:
                continue
            if frame and frame[0] == CMD_DISCOVER and frame[2] and len(frame[3]) >= 24:
                _, dev, serial, ip, port = struct.unpack_from("<BB16s4sH", frame[3])
                ip = socket.inet_ntoa(ip)
                found[ip] = {"ip": ip, "serial": serial.rstrip(b"\0").decode("ascii", "replace"),
                             "dev_type": dev, "cmd_port": port}
    return list(found.values())


class Control:
    """Request/acknowledge channel to one lidar."""

    def __init__(self, lidar_ip, host_ip):
        self.address, self.seq = (lidar_ip, CMD_PORT), 0
        self.lock = threading.Lock()    # one request at a time
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host_ip, HOST_CMD_PORT))

    def close(self):
        self.sock.close()

    def request(self, cmd_id, data, tries=3, timeout=1.0):
        with self.lock:
            return self._request(cmd_id, data, tries, timeout)

    def _request(self, cmd_id, data, tries, timeout):
        for _ in range(tries):
            self.seq += 1
            self.sock.sendto(build_frame(cmd_id, data, self.seq), self.address)
            deadline = time.monotonic() + timeout
            while (left := deadline - time.monotonic()) > 0:
                self.sock.settimeout(left)
                try:
                    raw, sender = self.sock.recvfrom(2048)
                except (TimeoutError, ConnectionResetError):
                    continue
                frame = parse_frame(raw)
                if (sender[0] == self.address[0] and frame and frame[2]
                        and frame[0] == cmd_id and frame[1] == self.seq):
                    return frame[3]
        raise LidarError(f"The lidar at {self.address[0]} does not answer. "
                         "Check its power, the cable and the network setup.")

    def get(self, *keys):
        ack = self.request(CMD_GET, struct.pack(f"<HH{len(keys)}H", len(keys), 0, *keys))
        code, count = struct.unpack_from("<BH", ack)
        if code:
            raise LidarError(f"The lidar refused a query (code 0x{code:02X})")
        return unpack_values(ack[3:], count)

    def set(self, values):
        code, key = struct.unpack_from("<BH", self.request(CMD_SET, pack_values(values)))
        if code:
            raise LidarError(f"The lidar refused setting 0x{key:04X} (code 0x{code:02X})")


# --- Point data ------------------------------------------------------------

Packet = collections.namedtuple("Packet", "timestamp udp_cnt interval_ns count data_type payload")


def parse_packet(raw):
    """Check and split a point or IMU packet. Return Packet, or None if it is corrupt."""
    if len(raw) < 36:
        return None
    (_, length, interval, count, udp_cnt, _, data_type, _, _, crc,
     timestamp) = POINT_HEADER.unpack_from(raw)
    # The Mid-360S (firmware 35.1.1.8) sends crc = 0, meaning "not computed".
    # Such packets are still covered by the UDP checksum and the size checks here.
    if length != len(raw) or (crc and crc != zlib.crc32(raw[28:])):
        return None
    if data_type not in SAMPLE_SIZE or len(raw) != 36 + count * SAMPLE_SIZE[data_type]:
        return None
    return Packet(timestamp, udp_cnt, interval * 100, count, data_type, raw[36:])


def decode_points(payload, data_type):
    """Return xyz in metres (n, 3), reflectivity (n,) and tag (n,)."""
    if data_type in CARTESIAN:
        dtype, scale = CARTESIAN[data_type]
        a = np.frombuffer(payload, dtype)
        return (a["xyz"] * scale).astype("<f4"), a["refl"], a["tag"]
    a = np.frombuffer(payload, SPHERICAL)
    r, theta, phi = a["depth"] * 0.001, np.radians(a["theta"] * 0.01), np.radians(a["phi"] * 0.01)
    xyz = np.stack([r * np.sin(theta) * np.cos(phi), r * np.sin(theta) * np.sin(phi),
                    r * np.cos(theta)], axis=1)
    return xyz.astype("<f4"), a["refl"], a["tag"]


Cloud = collections.namedtuple("Cloud", "seq start_ns xyz refl tag sampled lost_packets corrupt")


class FrameBuilder:
    """Group packets into clouds of period_ns, timed by the lidar's own clock."""

    def __init__(self, period_ns=1_000_000_000):
        self.period, self.seq, self.start = period_ns, 0, None
        self.last_cnt, self.corrupt = None, 0
        self._clear()

    def restart(self):
        """Forget the unfinished cloud, so a pause is not counted as packet loss."""
        self.start = self.last_cnt = None
        self._clear()

    def _clear(self):
        self.packets, self.lost = [], 0

    def add(self, raw):
        """Add one datagram. Return a finished Cloud, or None."""
        p = parse_packet(raw)
        if p is None or p.data_type == 0:
            self.corrupt += 1
            return None
        done = None
        if self.start is None:
            self.start = p.timestamp
        offset = p.timestamp - self.start
        if offset >= self.period or offset < -self.period:
            done = self._finish()
            # Keep a regular grid unless there was a gap or the clock was reset.
            self.start = self.start + self.period if 0 < offset < 2 * self.period else p.timestamp
        if self.last_cnt is not None:
            # A backward step (large modulo difference) is a restart or reordering, not loss.
            missing = (p.udp_cnt - self.last_cnt - 1) & 0xFFFF
            if missing < 0x8000:
                self.lost += missing
        self.last_cnt = p.udp_cnt
        self.packets.append(p)
        return done

    def _finish(self):
        parts = []
        for data_type in sorted({p.data_type for p in self.packets}):
            payload = b"".join(p.payload for p in self.packets if p.data_type == data_type)
            parts.append(decode_points(payload, data_type))
        xyz, refl, tag = (np.concatenate(c) for c in zip(*parts))
        hit = xyz.any(axis=1)   # (0, 0, 0) means "no echo"
        self.seq += 1
        cloud = Cloud(self.seq, self.start, xyz[hit], refl[hit], tag[hit],
                      len(xyz), self.lost, self.corrupt)
        self.corrupt = 0
        self._clear()
        return cloud


class Lidar:
    """Starts the lidar and keeps the latest 1-second cloud available."""

    def __init__(self, lidar_ip, host_ip):
        self.ip, self.host_ip = lidar_ip, host_ip
        self.serial, self.cloud, self.last_packet = "", None, 0.0
        self.state, self.faults = "", []
        self.recorder = None
        self._record_lock = threading.Lock()
        self.new_cloud = threading.Condition()
        self._stop = threading.Event()
        self._restart = threading.Event()

    def _open(self, port):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
        s.bind((self.host_ip, port))
        s.settimeout(0.5)
        return s

    def start(self):
        # Open the data socket first so that the first packets are not refused.
        self.sock = self._open(HOST_POINT_PORT)
        self.imu_sock = self._open(HOST_IMU_PORT)
        self.control = control = Control(self.ip, self.host_ip)
        try:
            before = control.get(KEY_SERIAL, KEY_PCL_TYPE, KEY_POINT_HOST, KEY_IMU_HOST, KEY_IMU_ON,
                                 KEY_WORK_MODE, KEY_WORK_STATE)
            self.serial = before.get(KEY_SERIAL, b"").rstrip(b"\0").decode("ascii", "replace")
            ip = socket.inet_aton(self.host_ip)
            wanted = {KEY_PCL_TYPE: b"\x01",
                      KEY_POINT_HOST: ip + struct.pack("<HH", HOST_POINT_PORT, POINT_PORT),
                      KEY_IMU_HOST: ip + struct.pack("<HH", HOST_IMU_PORT, IMU_PORT),
                      KEY_IMU_ON: b"\x01", KEY_WORK_MODE: b"\x01"}
            # The lidar remembers these settings, so write only the ones that differ.
            changes = {k: v for k, v in wanted.items() if before.get(k) != v}
            if changes:
                control.set(changes)
        except Exception:
            self.stop()
            raise
        threading.Thread(target=self._receive, daemon=True).start()
        threading.Thread(target=self._receive_imu, daemon=True).start()
        threading.Thread(target=self._watch, daemon=True).start()
        return before, changes

    def set_scanning(self, on):
        """Start scanning, or put the lidar in idle mode. Starting takes several seconds."""
        if on:
            self._restart.set()
        else:
            self.stop_recording()
        self.control.set({KEY_WORK_MODE: b"\x01" if on else b"\x02"})
        # The lidar acknowledges first and changes state a moment later.
        deadline = time.monotonic() + 4
        self._read_state()
        while (self.state == "idle") == on and time.monotonic() < deadline:
            time.sleep(0.1)
            self._read_state()

    def start_recording(self, folder):
        with self._record_lock:
            if self.recorder and self.recorder.active:
                return
            if not self.streaming:
                raise LidarError("Start the scan before recording.")
            self.recorder = Recorder(folder, self.serial)

    def stop_recording(self):
        with self._record_lock:
            if self.recorder and self.recorder.active:
                self.recorder.stop()
                if not self.recorder.counts.get(HOST_IMU_PORT):
                    self.recorder.error = self.recorder.error or "No IMU data received: FAST-LIO2 cannot use this file"

    def _record(self, port, raw):
        if self.recorder:
            self.recorder.add(port, raw)

    def _receive_imu(self):
        while not self._stop.is_set():
            try:
                raw, sender = self.imu_sock.recvfrom(2048)
            except (TimeoutError, ConnectionResetError):
                continue
            except OSError:
                return
            if sender[0] == self.ip:
                self._record(HOST_IMU_PORT, raw)

    def _read_state(self):
        now = self.control.get(KEY_WORK_STATE, KEY_FAULTS)
        self.state = WORK_STATES.get(now[KEY_WORK_STATE][0], "unknown")
        self.faults = [describe_fault(c) for c in struct.unpack("<8I", now[KEY_FAULTS]) if c]

    def _watch(self):
        """Read the work state and active faults every 2 seconds."""
        while not self._stop.is_set():
            try:
                self._read_state()
            except LidarError:
                self.state, self.faults = "not answering", []
            except OSError:
                return      # socket closed by stop()
            self._stop.wait(2)

    def _receive(self):
        builder = FrameBuilder()
        while not self._stop.is_set():
            try:
                raw, sender = self.sock.recvfrom(2048)
            except (TimeoutError, ConnectionResetError):
                continue
            except OSError:
                return
            if sender[0] != self.ip:
                continue
            self._record(HOST_POINT_PORT, raw)
            if self._restart.is_set():
                self._restart.clear()
                builder.restart()
            bad = builder.corrupt
            cloud = builder.add(raw)
            if cloud or builder.corrupt == bad:
                self.last_packet = time.monotonic()
            if cloud:
                with self.new_cloud:
                    self.cloud = cloud
                    self.new_cloud.notify_all()

    def wait_cloud(self, after=0, timeout=3.0):
        """Return the latest cloud once its number differs from `after`, else None."""
        with self.new_cloud:
            ready = self.new_cloud.wait_for(lambda: self.cloud and self.cloud.seq != after, timeout)
            return self.cloud if ready else None

    @property
    def streaming(self):
        return time.monotonic() - self.last_packet < 2.0

    def stop(self):
        self.stop_recording()
        self._stop.set()
        self.sock.close()
        self.imu_sock.close()
        self.control.close()
