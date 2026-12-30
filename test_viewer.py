"""Exercise framing without a board, network access or images from a camera."""
import unittest
from viewer import HEADER, read_frame


class Stream:
    def __init__(self, data):
        self.data = bytearray(data)

    def recv_into(self, view):
        n = min(7, len(view), len(self.data))
        view[:n] = self.data[:n]
        del self.data[:n]
        return n


class Frames(unittest.TestCase):
    def test_split_reads_and_back_to_back(self):
        self.assertEqual(HEADER.size, 32)
        body = bytes(range(250))
        frame = HEADER.pack(b"UVC1", 42, len(body), 4, 10, 12) + body
        sock = Stream(frame * 2)
        for _ in range(2):
            self.assertEqual(read_frame(sock), (42, 4, 10, 12, body))

    def test_reject_bad_header(self):
        for magic, size in [(b"XXXX", 4), (b"UVC1", 0), (b"UVC1", 524289)]:
            with self.assertRaises(ValueError):
                read_frame(Stream(HEADER.pack(magic, 1, size, 0, 0, 0)))

    def test_disconnect_during_payload(self):
        with self.assertRaises(EOFError):
            read_frame(Stream(HEADER.pack(b"UVC1", 1, 25, 0, 1, 2) + b"x"))


if __name__ == "__main__":
    unittest.main()
