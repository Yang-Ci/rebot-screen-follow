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
        if not 0 < self.until-now <= .21:
            self.direction = 0
        if data is not None:
            if not data or len(data) % self.packet.size or len(data) == self.packet.size * 128:
                self.direction = 0
            else:
                for deadline, code in self.packet.iter_unpack(data):
                    # 2 starts one turn. 3 can only renew a live turn, so a
                    # late heartbeat cannot restart motion after pause or loss.
                    if not 0 < deadline-now <= .21:
                        self.direction = 0
                    elif code == 3:
                        if self.direction != 2:
                            self.direction = 0
                    else:
                        self.direction = code
                    self.until = deadline
        if not enabled or self.direction not in (-1, 1, 2):
            self.direction = 0
        return self.direction
