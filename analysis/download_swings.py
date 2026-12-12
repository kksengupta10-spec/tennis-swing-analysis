#!/usr/bin/env python3
"""Download .arm recordings over USB, verify CRC, and export CSV. Does not delete board files."""

import argparse, re, time, json, hashlib
from pathlib import Path
from datetime import datetime
import serial
from serial.tools import list_ports
from compact_export import decode, export_file


class Board:
    def __init__(self, port=None, log_path=None):
        if port is None:
            ports = [
                p.device
                for p in list_ports.comports()
                if p.vid == 0x10C4 and p.pid == 0xEA60
            ]
            if len(ports) != 1:
                raise RuntimeError("Specify --port: expected exactly one CP2102 board")
            port = ports[0]
        self.s = serial.Serial()
        self.s.port = port
        self.s.baudrate = 115200
        self.s.timeout = 0.2
        # Set these before opening to avoid toggling reset and boot mode.
        self.s.dtr = False
        self.s.rts = False
        self.s.open()
        self.log = bytearray()
        self.log_path = log_path
        # Opening this bridge can reset the MCU. Wait for startup to settle.
        end = time.monotonic() + 4
        while time.monotonic() < end:
            self.log.extend(self.s.read(65536))

    def command(self, cmd, end_marker, timeout=60):
        self.s.reset_input_buffer()
        self.s.write((cmd + "\n").encode())
        reply = bytearray()
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            reply.extend(self.s.read(65536))
            if end_marker in reply:
                self.log.extend(reply)
                return bytes(reply)
        self.log.extend(reply)
        raise RuntimeError(
            f"Timeout for {cmd}: " + bytes(reply[-500:]).decode(errors="replace")
        )

    def get(self, name):
        if not re.fullmatch(r"[A-Za-z0-9_.-]+", name):
            raise ValueError("Invalid name")
        self.s.reset_input_buffer()
        self.s.write(("GET " + name + "\n").encode())
        deadline = time.monotonic() + 10
        header = None
        while time.monotonic() < deadline:
            line = self.s.readline()
            m = re.fullmatch(rb"FILE_BEGIN ([^\r\n ]+) (\d+)\r?\n", line)
            if m:
                header = m
                break
        if header is None:
            raise RuntimeError("Missing FILE_BEGIN for " + name)
        size = int(header[2])
        data = bytearray()
        deadline = time.monotonic() + max(30, size / 5000)
        while len(data) < size and time.monotonic() < deadline:
            data.extend(self.s.read(size - len(data)))
        if len(data) != size:
            raise RuntimeError("Truncated USB download: " + name)
        ending = self.s.readline().strip()
        if ending != b"FILE_END":
            raise RuntimeError("Missing FILE_END for " + name)
        return bytes(data)

    def listing(self):
        text = self.command("LIST", b"LIST_END")
        return {
            n.decode().lstrip("/"): int(size)
            for n, size in re.findall(rb"FILE (\S+) (\d+)", text)
        }

    def close(self):
        if self.log_path:
            Path(self.log_path).write_bytes(self.log)
        self.s.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port")
    parser.add_argument(
        "--output",
        type=Path,
        default=Path(__file__).parent
        / "downloads"
        / datetime.now().strftime("%Y%m%d_%H%M%S"),
    )
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    board = Board(args.port, args.output / "device_log.txt")
    manifest = []
    try:
        for name, size in board.listing().items():
            if not name.endswith(".arm"):
                continue
            data = board.get(name)
            assert len(data) == size
            decode(data)
            path = args.output / name
            if path.exists() and path.read_bytes() != data:
                raise RuntimeError(
                    "Refusing to overwrite a different local file: " + name
                )
            path.write_bytes(data)
            metadata = export_file(path)
            manifest.append(
                dict(
                    name=name,
                    bytes=size,
                    sha256=hashlib.sha256(data).hexdigest(),
                    source=metadata["source"],
                )
            )
            print(name, "saved and exported; CRC OK", flush=True)
        (args.output / "manifest.json").write_text(json.dumps(manifest, indent=2))
        print("Saved", len(manifest), "recordings to", args.output)
    finally:
        board.close()


if __name__ == "__main__":
    main()
