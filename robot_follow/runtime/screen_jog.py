"""Read short-lived keyboard commands from the local dashboard."""
import os
import struct


MIN_JOG_SPEED_CM_S = 1
DEFAULT_JOG_SPEED_CM_S = 8
MAX_JOG_SPEED_CM_S = 10
DISTANCE_TARGETS_CM = (50, 60, 70, 80, 90)


def validate_jog_speed_cm_s(value):
    """Validate the requested speed before opening a camera or starting a worker."""
    if type(value) not in (int, float) or not MIN_JOG_SPEED_CM_S <= value <= MAX_JOG_SPEED_CM_S:
        raise ValueError(f'屏幕移动速度需要在 {MIN_JOG_SPEED_CM_S}–{MAX_JOG_SPEED_CM_S} cm/s 之间')
    return value


class ScreenJog:
    packet = struct.Struct('!di')  # monotonic expiry, signed command
    SELECT_FACE = 1 << 24  # high range, never a motion command
    lease_s = .20
    # Signed presses for HOME forward/back and base-frame up/down. J6 uses
    # its own endpoint, so a translation cannot initiate a roll.
    _translation_renewals = {1: 4, -1: -4, 5: 6, -5: -6}
    _renewals = {renewal: press for press, renewal in _translation_renewals.items()}
    _renewals[3] = 2  # J6
    _renewals.update({100+cm: cm for cm in DISTANCE_TARGETS_CM})
    batch_size = 128

    @classmethod
    def translation_code(cls, direction, begin):
        if type(direction) is not int:
            raise ValueError('无效的屏幕移动方向')
        if direction == 0:
            return 0  # Releases must still work when a heartbeat flag is absent.
        if direction not in cls._translation_renewals or type(begin) is not bool:
            raise ValueError('无效的屏幕移动指令')
        return direction if begin else cls._translation_renewals[direction]

    def __init__(self, fd=None, *, receive=None, select_face=None):
        if (fd is None) == (receive is None):
            raise ValueError('需要一个键盘指令源')
        self.fd = fd
        if fd is not None:
            os.set_blocking(fd, False)
        self.receive = receive if receive is not None else self._read_pipe
        self.select_face = select_face
        self.direction = 0
        self.until = 0.

    def _read_pipe(self):
        try:
            return os.read(self.fd, self.packet.size * self.batch_size)
        except BlockingIOError:
            return None

    def read(self, now, enabled):
        data = self.receive()
        if not 0 < self.until-now <= self.lease_s + .01:
            self.direction = 0
        if data is not None:
            if not data or len(data) % self.packet.size or len(data) >= self.packet.size * self.batch_size:
                self.direction = 0
            else:
                for deadline, code in self.packet.iter_unpack(data):
                    if self.SELECT_FACE <= code < 2*self.SELECT_FACE:
                        if self.select_face is not None and 0 < deadline-now <= self.lease_s + .01:
                            self.select_face(code-self.SELECT_FACE, deadline)
                        continue  # Never renew a jog or enable following by selecting a face.
                    # A late renewal cannot restart translation or a turn after the
                    # original press expired, lost feedback, or was cancelled.
                    if not 0 < deadline-now <= self.lease_s + .01:
                        self.direction = 0
                    elif code in self._renewals:
                        if self.direction != self._renewals[code]:
                            self.direction = 0
                    else:
                        self.direction = code if (code == 2 or code in self._translation_renewals
                                                  or code in DISTANCE_TARGETS_CM) else 0
                    self.until = deadline
        if not enabled:
            self.direction = 0
        return self.direction
