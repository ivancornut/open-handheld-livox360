"""Live point cloud viewer for the Livox Mid-360 / Mid-360S.

    python viewer.py                      find the lidar and open the viewer
    python viewer.py --lidar 192.168.1.196 --host 192.168.1.50
    python viewer.py --share --no-browser Raspberry Pi: view from another device
"""
import argparse
import json
import pathlib
import socket
import subprocess
import sys
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import livox_mid360 as livox

PAGE = pathlib.Path(__file__).with_name("viewer.html")
RECORDINGS = pathlib.Path(__file__).with_name("recordings")


def make_handler(lidar, folder=RECORDINGS):
    actions = {"/scan/start": lambda: lidar.set_scanning(True),
               "/scan/stop": lambda: lidar.set_scanning(False),
               "/record/start": lambda: lidar.start_recording(folder),
               "/record/stop": lidar.stop_recording}

    def recording():
        return lidar.recorder.status() if lidar.recorder else None

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *_):
            pass

        def reply(self, body, kind, headers=()):
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for name, value in headers:
                self.send_header(name, value)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            url = urlparse(self.path)
            try:
                if url.path == "/":
                    self.reply(PAGE.read_bytes(), "text/html; charset=utf-8")
                elif url.path == "/cloud":
                    self.send_cloud(int(parse_qs(url.query).get("after", ["0"])[0]))
                else:
                    self.send_error(404)
            except (ConnectionError, TimeoutError):
                pass
            except ValueError:
                self.send_error(400)

        def do_POST(self):
            # Browsers do not let other web sites send this header, so they cannot control the lidar.
            if self.headers.get("X-Lidar-Viewer") != "1":
                self.send_error(403)
            elif self.path not in actions:
                self.send_error(404)
            else:
                try:
                    actions[self.path]()
                    answer = {"state": lidar.state, "recording": recording()}
                except (livox.LidarError, OSError) as error:
                    answer = {"error": str(error)}
                self.reply(json.dumps(answer).encode(), "application/json")

        def send_cloud(self, after):
            """Wait for the next cloud: xyz as float32, then reflectivity, then tag."""
            cloud = lidar.wait_cloud(after)
            info = {"serial": lidar.serial, "ip": lidar.ip, "streaming": lidar.streaming,
                    "state": lidar.state, "faults": lidar.faults, "recording": recording()}
            body = b""
            if cloud:
                info |= {"seq": cloud.seq, "points": len(cloud.xyz), "sampled": cloud.sampled,
                         "lost": cloud.lost_packets, "corrupt": cloud.corrupt}
                body = cloud.xyz.tobytes() + cloud.refl.tobytes() + cloud.tag.tobytes()
            self.reply(body, "application/octet-stream", [("X-Info", json.dumps(info))])

    return Handler


def parse_ip_json(text):
    """IPv4 addresses in the output of `ip -j -4 addr`, without loopback."""
    return sorted({a["local"] for link in json.loads(text) for a in link.get("addr_info", [])
                   if a.get("family") == "inet" and not a["local"].startswith("127.")})


def local_addresses():
    if sys.platform.startswith("linux"):
        # On Debian the host name usually gives only 127.0.1.1, so ask the system instead.
        return parse_ip_json(subprocess.run(["ip", "-j", "-4", "addr"], capture_output=True,
                                            text=True, check=True).stdout)
    return sorted({a[4][0] for a in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)})


def find_lidar(host_ip):
    """Search on every local address. Return (lidar_ip, host_ip)."""
    for address in [host_ip] if host_ip else local_addresses():
        try:
            found = livox.discover(address)
        except OSError:
            continue
        if found:
            return found[0]["ip"], address
    raise livox.LidarError("No Livox lidar found. Check its power, the cable and the network setup.")


def route_address(lidar_ip):
    """Local address the system uses to reach the lidar (sends nothing)."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.connect((lidar_ip, livox.CMD_PORT))
        return s.getsockname()[0]


def main():
    p = argparse.ArgumentParser(description="Live viewer for Livox Mid-360 / Mid-360S")
    p.add_argument("--lidar", help="lidar IP address (default: search for it)")
    p.add_argument("--host", help="IP address of this computer on the lidar network")
    p.add_argument("--port", type=int, default=8360, help="web page port")
    p.add_argument("--share", action="store_true", help="let other devices on the network open the page")
    p.add_argument("--no-browser", action="store_true")
    args = p.parse_args()

    try:
        lidar_ip, host_ip = (args.lidar, args.host) if args.lidar else find_lidar(args.host)
        host_ip = host_ip or route_address(lidar_ip)
        lidar = livox.Lidar(lidar_ip, host_ip)
        server = ThreadingHTTPServer(("0.0.0.0" if args.share else "127.0.0.1", args.port),
                                     make_handler(lidar))
        lidar.start()
    except (livox.LidarError, OSError) as error:
        sys.exit(f"Could not start: {error}")
    print(f"Lidar {lidar.serial} at {lidar_ip}, received on {host_ip}")
    if sys.platform.startswith("linux") and lidar.sock.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF) < 4 << 20:
        print("Note: the system limits the network buffer, so packets may be lost when the computer is busy.\n"
              "      To raise it until the next restart: sudo sysctl -w net.core.rmem_max=8388608")
    print(f"Viewer: http://localhost:{args.port}   (Ctrl+C to stop)", flush=True)
    if not args.no_browser:
        webbrowser.open(f"http://localhost:{args.port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        lidar.stop()


if __name__ == "__main__":
    main()
