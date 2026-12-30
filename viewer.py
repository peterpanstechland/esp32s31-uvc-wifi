"""Local Wi-Fi preview. Provision over USB serial. Video never traverses the serial port."""

import argparse
import collections
import getpass
import ipaddress
import re
import secrets
import socket
import struct
import threading
import time
import sys
import cv2
import numpy as np
import serial

HEADER = struct.Struct("<4sIIIqq")
WINDOW = "S31 / UVC over Wi-Fi"
PORT = 46171


def read_frame(sock):
    def exact(n):
        data = bytearray(n)
        view = memoryview(data)
        while view:
            length = sock.recv_into(view)
            if not length:
                raise EOFError("Stream ended")
            view = view[length:]
        return data

    magic, seq, size, skipped, capture, sent = HEADER.unpack(exact(HEADER.size))
    if magic != b"UVC1" or not 4 <= size <= 524288:
        raise ValueError("Unexpected header")
    return seq, skipped, capture, sent, exact(size)


def connect(board):
    def until(pattern, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            m = re.search(pattern, board.readline())
            if m:
                return m
        raise TimeoutError("Check the USB Serial/JTAG port, firmware and network")

    until(rb"LIVE: READY", 12)
    name = input("2.4 GHz SSID: ").encode()
    password = getpass.getpass("Wi-Fi password: ").encode()
    if (
        not 1 <= len(name) <= 32
        or not 8 <= len(password) <= 63
        or b"\0" in name + password
    ):
        raise ValueError("Check Wi-Fi name and password lengths")
    token = secrets.token_hex(16).encode()
    line = (
        b"STA "
        + token
        + b" "
        + name.hex().encode()
        + b" "
        + password.hex().encode()
        + b"\n"
    )
    board.reset_input_buffer()
    for i in range(0, len(line), 48):
        board.write(line[i : i + 48])
        time.sleep(0.06)
    ip = until(rb"LIVE: STA IP ([0-9.]+)", 45)[1].decode()
    addr = ipaddress.IPv4Address(ip)
    if not addr.is_private or addr.is_loopback or addr.is_unspecified:
        raise ValueError("Use a private LAN")
    return ip, token


def preview(board, ip, token):
    pending = collections.deque(maxlen=1)
    stop = threading.Event()

    def worker():
        while not stop.is_set():
            try:
                with socket.create_connection((ip, PORT), timeout=4) as sock:
                    sock.sendall(b"VIEW" + token)
                    while not stop.is_set():
                        pending.append(read_frame(sock))
            except (OSError, EOFError, ValueError):
                stop.wait(0.35)

    threading.Thread(target=worker, daemon=True).start()
    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    history = collections.deque(maxlen=60)
    print("Waiting for UVC MJPEG. Press 1 for 360p, 2 for 720p, q to exit.")
    try:
        while True:
            if board.in_waiting:
                board.read(board.in_waiting)
            if pending:
                seq, skipped, capture, sent, jpeg = pending.pop()
                image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                if image is not None:
                    history.append((time.perf_counter(), len(jpeg)))
                    elapsed = history[-1][0] - history[0][0]
                    if elapsed > 0:
                        fps = (len(history) - 1) / elapsed
                        mbps = sum(n for _, n in list(history)[1:]) * 8e-6 / elapsed
                        text = f"{fps:.1f} fps  {mbps:.1f} Mb/s  #{seq}  skip {skipped}"
                        cv2.putText(
                            image,
                            text,
                            (8, 24),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.52,
                            (0, 230, 120),
                            1,
                            cv2.LINE_AA,
                        )
                    cv2.imshow(WINDOW, image)
            key = cv2.waitKey(5) & 255
            if (
                key in (ord("q"), 27)
                or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1
            ):
                break
            if key in (ord("1"), ord("2")):
                board.write(b"SIZE 640\n" if key == ord("1") else b"SIZE 1280\n")
                history.clear()
    finally:
        stop.set()
        cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="USB Serial/JTAG port")
    args = parser.parse_args()
    if not sys.stdin.isatty():
        parser.error("Use an interactive terminal for local credential entry")
    board = serial.Serial(timeout=0.25, write_timeout=2, baudrate=115200)
    board.port = args.port
    board.dtr = False
    board.rts = False
    board.open()
    with board:
        try:
            preview(board, *connect(board))
        finally:
            if board.is_open:
                board.write(b"\nSTOP\n")
                board.flush()


if __name__ == "__main__":
    main()
