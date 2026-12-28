# Live viewer for the Livox Mid-360S: report

Date: 2026-12-24. Lidar: serial ARMCP6P0035296, firmware 35.1.1.8, IP 192.168.1.196.

## Use

- **Windows:** double-click `start_viewer.bat`. Stop with Ctrl+C.
- **Debian / Raspberry Pi OS (not tested yet):** needs Python 3.10+ (Debian 12 or later) and numpy.
  1. `sudo apt install python3-numpy`
  2. Find the Ethernet port's name with `ip -br link`, then (replace `eth0`):
     `sudo ip addr add 192.168.1.50/32 dev eth0`, `sudo ip link set eth0 up` and
     `sudo ip route add 192.168.1.196/32 dev eth0 src 192.168.1.50`. This lasts until the next restart; use
     NetworkManager to make it permanent. If a firewall is active, allow UDP 56101, 56301 and 56401 from the lidar.
  3. `sudo sysctl -w net.core.rmem_max=8388608` (larger network buffer, against packet loss; also until restart)
  4. `python3 viewer.py`. Add `--share --no-browser` to view from another device at `http://<address>:8360`.
     `--share` has no password: use it on a trusted network only.
  5. Converter only: `python3 -m venv .venv`, then `.venv/bin/pip install numpy rosbags`.
  Do not copy the Windows `.venv` folder.
- **Stop scan / Start scan** (button in the viewer): sets the lidar's work mode (key 0x001A) to idle (0x02) or
  sampling (0x01). Tested on the real lidar: state became "idle" and traffic fell from about 2,150 to under 1 packet/s.
  A pause is not counted as packet loss. Closing the viewer does not stop the lidar; opening it starts the scan.
- **Quality check:** stop the viewer, then
  `.venv\Scripts\python.exe check_lidar.py --lidar 192.168.1.196 --host 192.168.1.50`
- **Tests without a lidar:** `.venv\Scripts\python.exe -m unittest test_livox`

| File | Role |
|---|---|
| `livox_mid360.py` | Protocol, receiver, 1-second clouds |
| `viewer.py`, `viewer.html` | Local web server and 3D page (works offline) |
| `check_lidar.py` | Compares the real lidar with published figures |
| `recording.py` | Raw recorder and reader (`.livox` files) |
| `convert_to_ros.py` | Converts a recording to a ROS 1 or ROS 2 bag |
| `test_livox.py` | 16 tests, including a simulated lidar |
| `setup_network_windows.ps1` | Network setup, and `-Undo` |

## Changes made to the computer and the lidar

- Installed Python 3.13.17 (user account) and numpy 2.5.5 (in `.venv`).
- `Ethernet 2`: fixed address 192.168.1.50/32, a route to 192.168.1.196 only, and a firewall rule
  for UDP 56101, 56201, 56301 and 56401 from that address only. The /32 is needed because the Wi-Fi
  also uses 192.168.1.x. To undo, run as administrator:
  `powershell -ExecutionPolicy Bypass -File setup_network_windows.ps1 -Undo`
- Lidar: point destination (key 0x0006) changed from 192.168.1.5:56301 to 192.168.1.50:56301. The lidar remembers it.
- Lidar: IMU destination (key 0x0007) changed from 192.168.1.5:56401 to 192.168.1.50:56401, for recording.
- Installed the Python package rosbags 0.11.11 (in `.venv`), used only by the converter and its tests.
- Lidar: restarted once by command 0x0200 (see "Fault found").

## Algorithm

1. **Discovery.** Broadcast command 0x0000 to UDP 56000; the reply gives serial number and IP.
2. **Start.** Read the settings (0x0101), then write only those that differ (0x0100): 32-bit Cartesian
   points, destination address, sampling mode.
3. **Receive** on UDP 56301. A packet is refused if its size disagrees with its header or its checksum is wrong.
4. **Group** packets into 1 s clouds using the lidar's timestamps: t0 + k <= t < t0 + k + 1 s.
5. **Remove** samples at exactly (0, 0, 0), which mean "no echo". Nothing else is filtered. "Hide doubtful
   points" only hides, on screen, points whose confidence tag (bits 0-5) is not zero.
6. **Show** the latest cloud. State and fault codes are read every 2 s.

Points are in the lidar's own frame. There is **no motion correction or registration**, so clouds
smear when the scanner moves, especially with "Show last 3/10 seconds".

## Equations

- Cartesian 32-bit: (x, y, z) [m] = raw / 1000. Cartesian 16-bit: raw / 100.
- Spherical (supported, not used): x = r sin(theta) cos(phi), y = r sin(theta) sin(phi), z = r cos(theta).
- Lost packets between consecutive counters: (c2 - c1 - 1) mod 65536.
- Checksums: CRC-16/CCITT-FALSE (header), CRC-32 (data).
- Elevation = asin(z / r), azimuth = atan2(y, x).
- Noise (`check_lidar.py`): find the largest plane by RANSAC (5 cm tolerance), refine by least squares.
  Split it in 2 x 2 degree patches. A plane satisfies 1/r = a . u for beam direction u; fit a, then
  sigma = sqrt(sum (r - 1/(a . u))^2 / (n - 3)). The result is the median over patches.

## Results: real lidar, 10 s, indoors, still

| Quantity | Measured | Published (Mid-360S) |
|---|---|---|
| Samples per second | 200,000 | 200,000 |
| Points with an echo, per second | about 124,000 | - |
| Lost / corrupt packets | 0 / 0 | - |
| Packet spacing | 480 us (96 points) | 480 us (96 / 200,000 s) |
| Elevation (0.1-99.9 %) | -6.2 to 51.5 deg | -7 to 52 deg |
| Azimuth | full circle | 360 deg |
| Range | 0.11 to 7.08 m | 0.1 to 100 m |
| Range noise, 1 sigma | 6.1 mm (median, 0.2-4.5 m) | <= 20 mm at 10 m; <= 40 mm at 0.2 m |

**Samples without an echo (35 to 38 %).** Checked on the 15 s recording. The range around each sample was taken as the
median of the valid echoes among its 25 neighbours in time, on smooth surfaces only. Surfaces at 0.2-0.7 m lose 50-54 %
of the samples; surfaces at 2-8 m lose 0-1 %. Between 0.7 and 2 m the result is mixed and not reliable. A surface at
about 0.3-0.6 m covered nearly half of the view. The cause of the 50 % loss was not found in the Livox documents read.

## Recording and FAST-LIO2

**Steps**

1. In the viewer, press **Record**, then **Stop recording**. Files go to `recordings/`, about 3 MB per second
   (11 GB per hour). Recording stops by itself when less than 1 GB of disk is free.
2. Convert, here or on any computer with Python, `numpy` and `rosbags` (with this folder's Python files):
   `.venv\Scripts\python.exe convert_to_ros.py recordings\scan_xxx.livox --ros 1` (or `--ros 2`)
3. Copy the `.bag` file (ROS 1) or the `_ros2` folder (ROS 2) to the Linux computer.
4. Run FAST-LIO2, then play the bag in a second terminal:
   - ROS 1: `roslaunch fast_lio mapping_mid360.launch`, then `rosbag play scan_xxx.bag`.
     The map is written to `FAST_LIO/PCD/scans.pcd` when FAST-LIO2 is closed.
   - ROS 2: `ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml`, then `ros2 bag play scan_xxx_ros2`.
     The code saves the map to `map_file_path` (`./test.pcd`) through a map-saving service; the README describes
     `FAST_LIO/PCD/scans.pcd` instead. Check which applies to your version.

When scanning, hold the scanner still for the first few seconds, then move smoothly.
FAST-LIO2 (ROS 1) must be built with `livox_ros_driver`. If yours was changed to use `livox_ros_driver2`, add
`--package livox_ros_driver2` when converting.

**What the file holds.** Every point and IMU datagram unchanged, with its arrival time, so any later method can be
applied to the original data.

**Conversion**

- `/livox/lidar` (CustomMsg): one message per 0.1 s. `/livox/imu` (sensor_msgs/Imu): every sample.
- Time of point k in a packet of n points: t = t_packet + k * dt / (n - 1), with dt the packet's time_interval.
  Livox's driver divides by n instead of n - 1; the difference is at most 5 us.
- Lidar and IMU times both come from the lidar's clock. One constant shift, taken from the first packet, turns them
  into real dates; relative timing is untouched.
- As in Livox's driver: "no echo" samples stay as (0, 0, 0), line = k mod 4, acceleration is in **g**, not m/s2.
  FAST-LIO2 rescales acceleration by its mean at start-up; other programs may need a factor of 9.80665.

**Checks**

- Known synthetic data, both formats, read back with the independent `rosbags` decoder: all times identical, all
  coordinates within float precision, one deliberately missing packet detected.
- Real 15 s recording, lidar still: 151 scans, 3,001,344 samples, 0 lost or refused packets.
- IMU: 3001 samples in 15 s = 200 Hz (default rate in the protocol: 200 Hz), longest gap 6.0 ms.
- Mean acceleration 0.997 g (expected 1 g at rest). Mean rotation at most 0.24 deg/s per axis, a normal sensor bias
  that FAST-LIO2 estimates.

**Not tested:** FAST-LIO2 itself and the real ROS tools (`rosbag play`, `ros2 bag play`). The ROS 2 bag uses format
version 8; I found no document confirming that every ROS 2 release (Humble in particular) reads it.

## Limits of this validation

- Noise is **precision, not accuracy**: no distance was compared with a tape measure or a reference target.
- The 5 cm plane tolerance cuts off larger errors, so the noise figure is slightly optimistic by construction.
- Published noise figures are for 80 % reflectivity at 25 deg C; the surface here was not characterised.
- Nothing was tested beyond about 7 m, outdoors, on vegetation, while moving, or on a Raspberry Pi.

## Findings

- **Fault found.** At first the lidar was in state "error" with codes 0x02160003 and 0x02100003 and sent no
  points. Livox: "Scan module is abnormal, the system is trying to recover"; the advice is to restart. A restart
  cleared both. If it returns, check that the dome is free, and the power supply (9-27 V). The viewer shows such faults.
- **Difference from the documentation.** The protocol gives each point packet a CRC-32, but this lidar sends 0.
  The program accepts 0 and still checks any other value. UDP has its own weaker checksum.

## Sources

- Protocol: https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html
  (written for the Mid-360; behaviour on the Mid-360S confirmed by the measurements above)
- Fault codes: https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/hms_code_mid360.html
- FAST-LIO2: https://github.com/hku-mars/FAST_LIO (branches main and ROS2: config/mid360.yaml, preprocess.cpp,
  IMU_Processing.hpp, laserMapping.cpp, README)
- Livox driver and messages: https://github.com/Livox-SDK/livox_ros_driver2 (CustomMsg.msg, CustomPoint.msg,
  pub_handler.cpp, lddc.cpp)
- Mid-360S figures: https://www.livoxtech.com/mid-360s/specs
