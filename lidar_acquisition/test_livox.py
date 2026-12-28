"""Tests with known answers. Run: python -m unittest test_livox  (no lidar needed)"""
import binascii
import http.client
import json
import pathlib
import socket
import struct
import tempfile
import threading
import time
import unittest
import zlib
from http.server import ThreadingHTTPServer

import numpy as np

import convert_to_ros
import livox_mid360 as lx
import recording
import viewer

# Real discovery reply captured from Mid-360S ARMCP6P0035296 on 2026-12-24.
REAL_REPLY = bytes.fromhex(
    "AA003000010000000000010100000000000 08AB74C6CEF8900".replace(" ", "")
    + "2341524D4350365030303335323936 0000C0A801C424DB".replace(" ", ""))
STEP_NS = 480_000   # 96 points at 200,000 points/s


def packet(t, cnt, xyz_mm, data_type=1, refl=7, tag=0, crc=True):
    if data_type == 3:
        a = np.zeros(len(xyz_mm), lx.SPHERICAL)
        a["depth"], a["theta"], a["phi"] = np.asarray(xyz_mm).T
    else:
        a = np.zeros(len(xyz_mm), lx.CARTESIAN[data_type][0])
        a["xyz"] = xyz_mm
    a["refl"], a["tag"] = refl, tag
    tail = struct.pack("<Q", t) + a.tobytes()
    return struct.pack("<BHHHHBBB12sI", 0, 28 + len(tail), 4750, len(a), cnt & 0xFFFF, 0,
                       data_type, 0, b"", zlib.crc32(tail) if crc else 0) + tail


def imu_packet(t, cnt, values):
    tail = struct.pack("<Q6f", t, *values)
    return struct.pack("<BHHHHBBB12sI", 0, 28 + len(tail), 0, 1, cnt & 0xFFFF, 0, 0, 0, b"", 0) + tail


class Protocol(unittest.TestCase):
    def test_crc_reference_values(self):
        self.assertEqual(binascii.crc_hqx(b"123456789", 0xFFFF), 0x29B1)
        self.assertEqual(zlib.crc32(b"123456789"), 0xCBF43926)

    def test_real_discovery_reply(self):
        cmd, seq, ack, data = lx.parse_frame(REAL_REPLY)
        self.assertEqual((cmd, seq, ack, len(data)), (0, 1, True, 24))
        self.assertEqual(data[2:18].rstrip(b"\0"), b"ARMCP6P0035296")
        self.assertEqual(socket.inet_ntoa(data[18:22]), "192.168.1.196")

    def test_damaged_frames_are_refused(self):
        for i in range(len(REAL_REPLY)):
            bad = bytearray(REAL_REPLY)
            bad[i] ^= 0x10
            self.assertIsNone(lx.parse_frame(bytes(bad)), f"byte {i}")

    def test_key_values_round_trip(self):
        values = {0x0000: b"\x01", 0x0006: bytes(range(8)), 0x001A: b"\x01"}
        body = lx.pack_values(values)
        self.assertEqual(lx.unpack_values(body[4:], 3), values)


class LinuxAddresses(unittest.TestCase):
    def test_ip_command_output(self):
        text = """[{"ifname":"lo","addr_info":[{"family":"inet","local":"127.0.0.1","prefixlen":8}]},{},
                   {"ifname":"eth0","addr_info":[{"family":"inet","local":"192.168.1.50","prefixlen":32}]},
                   {"ifname":"wlan0","addr_info":[{"family":"inet","local":"10.0.0.7","prefixlen":24}]}]"""
        self.assertEqual(viewer.parse_ip_json(text), ["10.0.0.7", "192.168.1.50"])


class Points(unittest.TestCase):
    def test_units(self):
        for data_type, raw in ((1, [[1234, -5678, 90]]), (2, [[123, -567, 9]])):
            xyz, refl, tag = lx.decode_points(packet(0, 0, raw, data_type, 200, 5)[36:], data_type)
            scale = {1: 1000, 2: 100}[data_type]
            np.testing.assert_allclose(xyz, np.array(raw) / scale, rtol=1e-6)
            self.assertEqual((refl[0], tag[0]), (200, 5))

    def test_spherical(self):
        raw = [[2000, 9000, 0], [2000, 9000, 9000], [2000, 0, 0], [2000, 18000, 0]]
        xyz, _, _ = lx.decode_points(packet(0, 0, raw, 3)[36:], 3)
        np.testing.assert_allclose(xyz, [[2, 0, 0], [0, 2, 0], [0, 0, 2], [0, 0, -2]], atol=1e-6)

    def test_real_lidar_sends_zero_checksum(self):
        self.assertIsNotNone(lx.parse_packet(packet(5, 0, [[1, 2, 3]] * 96, crc=False)))

    def test_corrupt_packet_is_refused(self):
        good = packet(5, 0, [[1, 2, 3]] * 96)
        self.assertIsNotNone(lx.parse_packet(good))
        self.assertIsNone(lx.parse_packet(good[:-1]))
        self.assertIsNone(lx.parse_packet(good[:50] + b"\xff" + good[51:]))


class Frames(unittest.TestCase):
    def run_stream(self, packets):
        b = lx.FrameBuilder()
        return [c for c in map(b.add, packets) if c]

    def test_one_second_clouds(self):
        clouds = self.run_stream(packet(i * STEP_NS, i, [[1000, 0, 0]] * 96) for i in range(6300))
        self.assertEqual(len(clouds), 3)
        self.assertEqual([c.start_ns for c in clouds], [0, 10**9, 2 * 10**9])
        for c in clouds:
            self.assertAlmostEqual(len(c.xyz), 200_000, delta=96)
            self.assertEqual(c.lost_packets, 0)

    def test_loss_no_echo_and_counter_wrap(self):
        first = 65536 - 1000
        stream = [packet(i * STEP_NS, first + i, [[0, 0, 0]] * 40 + [[1000, 0, 0]] * 56)
                  for i in range(2100) if i not in (5, 6, 1500)]
        (c,) = self.run_stream(stream)
        self.assertEqual(c.lost_packets, 3)
        self.assertEqual(len(c.xyz) * 96, c.sampled * 56)

    def test_clock_reset_and_gap(self):
        times = [0, STEP_NS, 50 * 10**9, 50 * 10**9 + STEP_NS, 1000]
        clouds = self.run_stream(packet(t, i, [[1, 1, 1]]) for i, t in enumerate(times))
        self.assertEqual([(c.start_ns, len(c.xyz)) for c in clouds], [(0, 2), (50 * 10**9, 2)])


class Conversion(unittest.TestCase):
    """Record known data, convert it, and read the bags back with the rosbags decoder."""
    T0 = 702_123_456_789
    PACKETS, MISSING = 730, 400

    def record(self, folder, extra=()):
        rec = recording.Recorder(folder, "SIM")
        for i in range(self.PACKETS):
            t = self.T0 + i * STEP_NS
            if i % 10 == 0:
                rec.add(lx.HOST_IMU_PORT, imu_packet(t, i, (.1, .2, .3, i / 1000, -.5, 1)))
            if i != self.MISSING:
                xyz = np.stack([np.full(96, i), np.arange(96), np.full(96, -7)], axis=1)
                xyz[95] = 0                         # one sample without echo
                rec.add(lx.HOST_POINT_PORT, packet(t, i, xyz, refl=i % 256, tag=i % 4, crc=False))
        for port, raw in extra:
            rec.add(port, raw)
        rec.stop()
        self.assertEqual((rec.error, rec.bytes), ("", rec.path.stat().st_size))
        return rec.path

    def check_bag(self, ros):
        from rosbags.rosbag1 import Reader as Reader1
        from rosbags.rosbag2 import Reader as Reader2
        with tempfile.TemporaryDirectory() as folder:
            source, target = self.record(folder), pathlib.Path(folder) / ("a.bag" if ros == 1 else "a")
            c = convert_to_ros.convert(source, target, ros)
            self.assertEqual((c.lost, c.bad, c.stopped), (1, 0, ""))
            package = {1: "livox_ros_driver", 2: "livox_ros_driver2"}[ros]
            store = convert_to_ros.make_typestore(ros, package)
            decode = store.deserialize_ros1 if ros == 1 else store.deserialize_cdr
            rows, imu, filed = [], [], []
            with (Reader1 if ros == 1 else Reader2)(target) as reader:
                self.assertEqual({(x.topic, x.msgtype) for x in reader.connections},
                                 {("/livox/lidar", f"{package}/msg/CustomMsg"),
                                  ("/livox/imu", "sensor_msgs/msg/Imu")})
                for connection, stamp, raw in reader.messages():
                    m = decode(raw, connection.msgtype)
                    t = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
                    self.assertEqual(m.header.frame_id, "livox_frame")
                    if connection.topic == "/livox/imu":
                        a, g = m.linear_acceleration, m.angular_velocity
                        imu.append((t - c.shift, g.x, g.y, g.z, a.x, a.y, a.z))
                        continue
                    self.assertEqual((m.timebase, m.point_num), (t, len(m.points)))
                    filed.append((t, stamp))
                    rows += [(t - c.shift + p.offset_time, p.x, p.y, p.z, p.reflectivity, p.tag, p.line)
                             for p in m.points]
            expected = [(self.T0 + i * STEP_NS + k * 5000, *((0, 0, 0) if k == 95 else (i / 1000, k / 1000, -.007)),
                         i % 256, i % 4, k % 4)
                        for i in range(self.PACKETS) if i != self.MISSING for k in range(96)]
            rows, expected = np.array(rows), np.array(expected)
            np.testing.assert_array_equal(rows[:, 0], expected[:, 0])
            np.testing.assert_allclose(rows[:, 1:], expected[:, 1:], rtol=1e-6)
            np.testing.assert_allclose(imu, [(self.T0 + i * STEP_NS, .1, .2, .3, i / 1000, -.5, 1)
                                             for i in range(0, self.PACKETS, 10)], rtol=1e-6)
            self.assertEqual(len(filed), 4)         # 0.35 s in scans of 0.1 s
            for t, stamp in filed:
                self.assertTrue(0 < stamp - t <= 100_500_000)

    def test_ros1_bag(self):
        self.check_bag(1)

    def test_ros2_bag(self):
        self.check_bag(2)

    def test_cut_file_and_clock_reset(self):
        with tempfile.TemporaryDirectory() as folder:
            path = self.record(folder, [(lx.HOST_POINT_PORT, packet(1000, 0, [[1, 1, 1]] * 96))])
            whole = list(recording.read_recording(path)[1])
            c = convert_to_ros.convert(path, pathlib.Path(folder) / "a.bag", 1)
            self.assertIn("reset", c.stopped)
            self.assertEqual(c.points, (self.PACKETS - 1) * 96)
            path.write_bytes(path.read_bytes()[:-100])
            self.assertEqual(list(recording.read_recording(path)[1]), whole[:-1])


class EndToEnd(unittest.TestCase):
    """A simulated lidar on this computer, through the driver and the web server."""

    def test_simulated_lidar(self):
        settings = {lx.KEY_SERIAL: b"SIM".ljust(16, b"\0"), lx.KEY_PCL_TYPE: b"\x02",
                    lx.KEY_POINT_HOST: bytes(8), lx.KEY_WORK_MODE: b"\x02",
                    lx.KEY_IMU_HOST: bytes(8), lx.KEY_IMU_ON: b"\x00", lx.KEY_WORK_STATE: b"\x04",
                    lx.KEY_FAULTS: bytes.fromhex("0300160203001002").ljust(32, b"\0")}   # real fault codes
        stop = threading.Event()
        cmd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        cmd.bind(("127.0.0.1", lx.CMD_PORT))
        cmd.settimeout(0.05)

        def simulate():
            out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            i = 0
            while not stop.is_set():
                try:
                    raw, sender = cmd.recvfrom(2048)
                    cmd_id, seq, _, data = lx.parse_frame(raw)
                    count = struct.unpack_from("<H", data)[0]
                    if cmd_id == lx.CMD_GET:
                        keys = struct.unpack_from(f"<{count}H", data, 4)
                        body = b"\0" + lx.pack_values({k: settings[k] for k in keys})
                        body = body[:3] + body[5:]      # the reply has no reserved field
                    else:
                        settings.update(lx.unpack_values(data[4:], count))
                        if count == 1:                  # stop or start request
                            settings[lx.KEY_WORK_STATE] = settings[lx.KEY_WORK_MODE]
                            i += 5000                   # clock and counter jump during a pause
                        body = b"\0\0\0"
                    cmd.sendto(lx.build_frame(cmd_id, body, seq, True, True), sender)
                except TimeoutError:
                    pass
                if settings[lx.KEY_WORK_MODE] == b"\x01":
                    ip, port = settings[lx.KEY_POINT_HOST][:4], settings[lx.KEY_POINT_HOST][4:6]
                    for _ in range(100):
                        out.sendto(packet(i * STEP_NS, i, [[3000, 4000, 0]] * 96, crc=False),
                                   (socket.inet_ntoa(ip), struct.unpack("<H", port)[0]))
                        if i % 10 == 0:
                            port_imu = struct.unpack("<H", settings[lx.KEY_IMU_HOST][4:6])[0]
                            out.sendto(imu_packet(i * STEP_NS, i, (0, 0, 0, 0, 0, 1)), (socket.inet_ntoa(ip), port_imu))
                        i += 1
            out.close()

        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        thread = threading.Thread(target=simulate)
        thread.start()
        lidar = lx.Lidar("127.0.0.1", "127.0.0.1")
        server = ThreadingHTTPServer(("127.0.0.1", 0), viewer.make_handler(lidar, folder.name))
        threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            _, changes = lidar.start()
            self.assertEqual(set(changes), {lx.KEY_PCL_TYPE, lx.KEY_POINT_HOST, lx.KEY_WORK_MODE,
                                            lx.KEY_IMU_HOST, lx.KEY_IMU_ON})
            web = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=15)
            seq = 0
            for _ in range(5):
                web.request("GET", f"/cloud?after={seq}")
                reply = web.getresponse()
                info, body = json.loads(reply.headers["X-Info"]), reply.read()
                if info.get("seq"):
                    break
            self.assertEqual(info["serial"], "SIM")
            self.assertEqual(info["state"], "error")
            self.assertEqual([f[:13] for f in info["faults"]], ["0x0216 error:", "0x0210 error:"])
            self.assertEqual(len(body), info["points"] * 14)
            xyz = np.frombuffer(body, "<f4", info["points"] * 3).reshape(-1, 3)
            np.testing.assert_allclose(np.linalg.norm(xyz, axis=1), 5.0, rtol=1e-6)

            def post(path, headers):
                web.request("POST", path, headers=headers)
                reply = web.getresponse()
                return reply.status, reply.read()

            key = {"X-Lidar-Viewer": "1"}
            self.assertEqual(post("/scan/stop", {})[0], 403)
            web.close()
            self.assertEqual(settings[lx.KEY_WORK_MODE], b"\x01")
            self.assertTrue(json.loads(post("/record/start", key)[1])["recording"]["active"])
            time.sleep(0.5)
            # Stopping the scan also ends the recording.
            answer = json.loads(post("/scan/stop", key)[1])
            self.assertEqual(answer["state"], "idle")
            self.assertEqual((answer["recording"]["active"], answer["recording"]["error"]), (False, ""))
            records = list(recording.read_recording(pathlib.Path(folder.name) / answer["recording"]["file"])[1])
            counts = [lx.parse_packet(raw).udp_cnt for _, port, raw in records if port == lx.HOST_POINT_PORT]
            self.assertGreater(len(counts), 100)
            self.assertTrue((np.diff(counts) % 65536 == 1).all())
            self.assertIn(lx.HOST_IMU_PORT, {port for _, port, _ in records})
            self.assertEqual(settings[lx.KEY_WORK_MODE], b"\x02")
            time.sleep(0.3)
            stopped_at = lidar.cloud.seq
            self.assertIsNone(lidar.wait_cloud(stopped_at, timeout=0.5))
            self.assertEqual(json.loads(post("/scan/start", key)[1])["state"], "sampling")
            cloud = lidar.wait_cloud(stopped_at)
            self.assertEqual((cloud.seq, cloud.lost_packets), (stopped_at + 1, 0))
            self.assertAlmostEqual(cloud.sampled, 200_000, delta=96)
            web.close()
        finally:
            stop.set()
            thread.join()
            lidar.stop()
            server.shutdown()
            server.server_close()
            cmd.close()


if __name__ == "__main__":
    unittest.main()
