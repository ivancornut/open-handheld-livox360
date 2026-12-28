"""Raw recordings: every datagram from the lidar, exactly as received.

File layout (.livox, little-endian):
    b"LIVOXRAW1\\n", then one line of JSON (serial number, start time), then records:
    uint64 host time [ns since 1970], uint16 host port, uint16 size, then `size` bytes.
A file cut short by a crash or power loss is still readable up to that point.
"""
import datetime
import json
import pathlib
import queue
import shutil
import struct
import threading
import time

MAGIC = b"LIVOXRAW1\n"
RECORD = struct.Struct("<QHH")
MIN_FREE_BYTES = 1_000_000_000      # stop before the disk is full


class Recorder:
    """Writes in its own thread, so that a slow disk does not cause lost packets."""

    def __init__(self, folder, serial):
        now = datetime.datetime.now().astimezone()
        folder = pathlib.Path(folder)
        folder.mkdir(parents=True, exist_ok=True)
        self.path = folder / f"scan_{now:%Y%m%d_%H%M%S}.livox"
        self.file = open(self.path, "xb")
        self.file.write(MAGIC + json.dumps({"serial": serial, "started": now.isoformat()}).encode() + b"\n")
        self.bytes, self.error, self.active = self.file.tell(), "", True
        self.counts = {}                # datagrams per port
        self.began, self.ended = time.monotonic(), None
        self.queue = queue.SimpleQueue()
        self.thread = threading.Thread(target=self._write, daemon=True)
        self.thread.start()

    def add(self, port, raw):
        if self.active:
            self.queue.put((time.time_ns(), port, raw))

    def _write(self):
        next_check = 0.0
        try:
            while (item := self.queue.get()) is not None:
                stamp, port, raw = item
                self.file.write(RECORD.pack(stamp, port, len(raw)) + raw)
                self.bytes += RECORD.size + len(raw)
                self.counts[port] = self.counts.get(port, 0) + 1
                if time.monotonic() >= next_check:
                    next_check = time.monotonic() + 1
                    self.file.flush()
                    if shutil.disk_usage(self.path.parent).free < MIN_FREE_BYTES:
                        raise OSError("less than 1 GB free on the disk")
        except OSError as error:
            self.error = f"Recording stopped: {error}"
        finally:
            self.active, self.ended = False, time.monotonic()
            try:
                self.file.close()
            except OSError as error:
                self.error = self.error or f"Recording may be incomplete: {error}"

    def stop(self):
        self.active = False
        self.queue.put(None)
        self.thread.join()

    def status(self):
        return {"active": self.active, "file": self.path.name, "folder": str(self.path.parent),
                "seconds": round((self.ended or time.monotonic()) - self.began, 1),
                "bytes": self.bytes, "error": self.error}


def read_recording(path):
    """Return (info, iterator of (host_ns, port, datagram))."""
    file = open(path, "rb")
    if file.readline() != MAGIC:
        file.close()
        raise ValueError(f"{path} is not a .livox recording")
    info = json.loads(file.readline())

    def records():
        with file:
            while len(head := file.read(RECORD.size)) == RECORD.size:
                stamp, port, size = RECORD.unpack(head)
                raw = file.read(size)
                if len(raw) < size:
                    return
                yield stamp, port, raw

    return info, records()
