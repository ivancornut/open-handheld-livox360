"""Convert a .livox recording to a ROS bag for FAST-LIO2. ROS itself is not needed.

    python convert_to_ros.py recordings/scan_xxx.livox --ros 1     makes scan_xxx.bag
    python convert_to_ros.py recordings/scan_xxx.livox --ros 2     makes scan_xxx_ros2/

Topics match FAST-LIO2's config/mid360.yaml: /livox/lidar (CustomMsg, 10 Hz) and /livox/imu.
Message content follows livox_ros_driver2, including its choices: "no echo" points stay as
(0, 0, 0), line = index in packet modulo 4, and acceleration is in g (not m/s2).
Needs: pip install rosbags
"""
import argparse
import pathlib
import struct
import sys

import numpy as np
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

import livox_mid360 as livox
from recording import read_recording

SCAN_NS = 100_000_000       # one lidar message per 0.1 s
FRAME_ID = "livox_frame"
LINES = 4
# FAST-LIO2 for ROS 1 uses the older driver package name; the fields are the same.
PACKAGE = {1: "livox_ros_driver", 2: "livox_ros_driver2"}

CUSTOM_POINT = """uint32 offset_time
float32 x
float32 y
float32 z
uint8 reflectivity
uint8 tag
uint8 line
"""
CUSTOM_MSG = """std_msgs/Header header
uint64 timebase
uint32 point_num
uint8 lidar_id
uint8[3] rsvd
CustomPoint[] points
"""
POINT_FIELDS = [("offset", "<u4"), ("xyz", "<f4", 3), ("refl", "u1"), ("tag", "u1"), ("line", "u1")]
POINT_ROS1 = np.dtype(POINT_FIELDS)                         # packed, 19 bytes
POINT_ROS2 = np.dtype(POINT_FIELDS + [("pad", "u1")])       # aligned, 20 bytes


def make_typestore(ros, package):
    store = get_typestore(Stores.ROS1_NOETIC if ros == 1 else Stores.ROS2_HUMBLE)
    types = get_types_from_msg(CUSTOM_POINT, f"{package}/msg/CustomPoint")
    types |= get_types_from_msg(CUSTOM_MSG, f"{package}/msg/CustomMsg")
    store.register(types)
    return store


def scan_points(packets, base_ns, ros):
    """Join the packets of one scan into an array laid out as CustomPoint[]."""
    out = np.zeros(sum(p.count for p in packets), POINT_ROS1 if ros == 1 else POINT_ROS2)
    pos = 0
    for p in packets:
        part = out[pos:pos + p.count]
        part["xyz"], part["refl"], part["tag"] = livox.decode_points(p.payload, p.data_type)
        index = np.arange(p.count)
        # interval_ns is the time from the first to the last point of the packet.
        part["offset"] = p.timestamp - base_ns + index * p.interval_ns // max(p.count - 1, 1)
        part["line"] = index % LINES
        pos += p.count
    return out


def pack_custom_msg(points, stamp_ns, ros, seq):
    """Serialise CustomMsg directly: 20,000 point objects per scan would be far too slow."""
    sec, nsec = divmod(stamp_ns, 10**9)
    name = FRAME_ID.encode()
    if ros == 1:
        return (struct.pack("<IIII", seq, sec, nsec, len(name)) + name
                + struct.pack("<QIB3xI", stamp_ns, len(points), 0, len(points)) + points.tobytes())
    name += b"\0"
    head = struct.pack("<iII", sec, nsec, len(name)) + name
    head += bytes(-len(head) % 8)       # uint64 is aligned to 8 bytes
    body = head + struct.pack("<QIB3xI", stamp_ns, len(points), 0, len(points)) + points.tobytes()
    return b"\0\1\0\0" + (body[:-1] if len(points) else body)   # no padding after the last point


class Converter:
    def __init__(self, writer, ros, package):
        self.writer, self.ros = writer, ros
        self.store = make_typestore(ros, package)
        self.lidar = writer.add_connection("/livox/lidar", f"{package}/msg/CustomMsg", typestore=self.store)
        self.imu = writer.add_connection("/livox/imu", "sensor_msgs/msg/Imu", typestore=self.store)
        self.packets, self.start, self.last_cnt, self.shift = [], None, None, None
        self.last = {}                  # newest lidar time per stream
        self.scans = self.points = self.echoes = self.lost = self.bad = 0
        self.imu_times, self.acc = [], []
        self.stopped = ""

    def add(self, host_ns, raw):
        """Add one datagram. Return False when the recording cannot be continued."""
        p = livox.parse_packet(raw)
        if p is None or p.count == 0:
            self.bad += 1
            return True
        if self.shift is None:
            # The lidar clock starts at power-up. One constant shift gives real dates
            # without disturbing the relative timing.
            self.shift = host_ns - p.timestamp
        stream = p.data_type == 0
        previous = self.last.get(stream, p.timestamp)
        if p.timestamp < previous:
            if previous - p.timestamp > 10**9:
                self.stopped = "the lidar clock was reset (restart?); only the part before it was converted"
                return False
            self.bad += 1               # late packet
            return True
        self.last[stream] = p.timestamp
        if stream:
            self.add_imu(p)
        else:
            self.add_points(p)
        return True

    def add_imu(self, p):
        types = self.store.types
        stamp = p.timestamp + self.shift
        gx, gy, gz, ax, ay, az = struct.unpack_from("<6f", p.payload)
        header = {"stamp": types["builtin_interfaces/msg/Time"](*divmod(stamp, 10**9)), "frame_id": FRAME_ID}
        if self.ros == 1:
            header["seq"] = len(self.imu_times)
        vector = types["geometry_msgs/msg/Vector3"]
        unknown = np.zeros(9)
        message = types["sensor_msgs/msg/Imu"](
            header=types["std_msgs/msg/Header"](**header),
            orientation=types["geometry_msgs/msg/Quaternion"](0.0, 0.0, 0.0, 1.0),
            orientation_covariance=unknown,
            angular_velocity=vector(gx, gy, gz), angular_velocity_covariance=unknown,
            linear_acceleration=vector(ax, ay, az), linear_acceleration_covariance=unknown)
        pack = self.store.serialize_ros1 if self.ros == 1 else self.store.serialize_cdr
        self.writer.write(self.imu, stamp, pack(message, "sensor_msgs/msg/Imu"))
        self.imu_times.append(p.timestamp)
        self.acc.append((ax, ay, az))

    def add_points(self, p):
        if self.last_cnt is not None and self.packets:
            missing = (p.udp_cnt - self.last_cnt - 1) & 0xFFFF
            self.lost += missing if missing < 0x8000 else 0
        self.last_cnt = p.udp_cnt
        if self.start is None:
            self.start = p.timestamp
        if p.timestamp - self.start >= SCAN_NS:
            self.finish_scan()
            regular = p.timestamp - self.start < 2 * SCAN_NS
            self.start = self.start + SCAN_NS if regular else p.timestamp
        self.packets.append(p)

    def finish_scan(self):
        if not self.packets:
            return
        first, last = self.packets[0], self.packets[-1]
        points = scan_points(self.packets, first.timestamp, self.ros)
        data = pack_custom_msg(points, first.timestamp + self.shift, self.ros, self.scans)
        # Filed at the end of the scan, when a live driver would have sent it.
        self.writer.write(self.lidar, last.timestamp + last.interval_ns + self.shift, data)
        self.scans += 1
        self.points += len(points)
        self.echoes += int(points["xyz"].any(axis=1).sum())
        self.packets = []


def open_writer(path, ros):
    if ros == 1:
        from rosbags.rosbag1 import Writer
        return Writer(path)
    from rosbags.rosbag2 import Writer
    return Writer(path, version=8)


def convert(source, target, ros, package=None):
    """Convert one recording and return the Converter, which holds the statistics."""
    info, records = read_recording(source)
    with open_writer(target, ros) as writer:
        c = Converter(writer, ros, package or PACKAGE[ros])
        for host_ns, port, raw in records:
            if port in (livox.HOST_POINT_PORT, livox.HOST_IMU_PORT) and not c.add(host_ns, raw):
                break
        c.finish_scan()
    c.info = info
    return c


def main():
    p = argparse.ArgumentParser(description="Convert a .livox recording to a ROS bag for FAST-LIO2")
    p.add_argument("recording", type=pathlib.Path)
    p.add_argument("--ros", type=int, choices=(1, 2), required=True, help="ROS version on the Linux computer")
    p.add_argument("--package", help="message package, if FAST-LIO2 was built with another one "
                                     "(default: livox_ros_driver for ROS 1, livox_ros_driver2 for ROS 2)")
    args = p.parse_args()
    target = args.recording.with_name(args.recording.stem + (".bag" if args.ros == 1 else "_ros2"))
    if target.exists():
        sys.exit(f"{target} already exists. Delete or rename it first.")
    try:
        c = convert(args.recording, target, args.ros, args.package)
    except (OSError, ValueError) as error:
        sys.exit(f"Could not convert: {error}")

    print(f"Lidar {c.info['serial']}, recorded {c.info['started']}")
    print(f"Lidar: {c.scans} scans, {c.points:,} samples, {c.echoes:,} with an echo")
    print(f"Lost packets: {c.lost}   refused packets: {c.bad}")
    if len(c.imu_times) > 1:
        gaps = np.diff(c.imu_times) / 1e6
        print(f"IMU: {len(c.imu_times)} samples, {1000 / gaps.mean():.0f} Hz, longest gap {gaps.max():.1f} ms, "
              f"mean acceleration {np.linalg.norm(np.mean(c.acc, axis=0)):.3f} g")
    print(f"Written: {target}")
    if c.stopped:
        print(f"WARNING: {c.stopped}")
    if c.scans == 0 or len(c.imu_times) < 2:
        sys.exit("ERROR: FAST-LIO2 needs both points and IMU data, and one of them is missing.")


if __name__ == "__main__":
    main()
