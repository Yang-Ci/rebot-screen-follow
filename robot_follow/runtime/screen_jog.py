"""Read short-lived key commands from the local dashboard's private pipe."""
import os
import struct


class ScreenJog:
    packet = struct.Struct('!db')  # monotonic expiry, signed direction

    def __init__(self, fd):
        self.fd = fd
        os.set_blocking(fd, False)
        self.direction = 0
        self.until = 0.

    def read(self, now, enabled):
        try:
            data = os.read(self.fd, self.packet.size * 128)
        except BlockingIOError:
            data = None
        if data is not None:
            if not data or len(data) % self.packet.size or len(data) == self.packet.size * 128:
                self.direction = 0
            else:
                self.until, self.direction = self.packet.unpack(data[-self.packet.size:])
        if not enabled or self.direction not in (-1, 1) or not 0 < self.until-now <= .21:
            self.direction = 0
        return self.direction
