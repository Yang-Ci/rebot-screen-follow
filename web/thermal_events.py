"""Read controller temperature and zero verification events without polling motors from the web server."""
import re


_EVENT = re.compile(rb'\[thermal\] (warning|clear|return|disconnect) (J[1-7]) (\d{1,5}\.\d)')


_ZERO = re.compile(rb'^\[zero\] (checking|verified|holding|manual|fault|abort) (.+)$')


class ThermalEvents:
    def __init__(self):
        self.zero = None
        self.path = None
        self.offset = 0
        self.warnings = {}
        self.stop = None

    def read(self, path, running):
        """Read complete records once per session, under RobotProcess.lock."""
        if path != self.path:
            self.zero = None
            self.path = path
            self.offset = 0
            self.warnings.clear()
            self.stop = None
        if path is None:
            return None
        try:
            with path.open('rb') as stream:
                stream.seek(self.offset)
                # Ignore a partial line until the controller finishes writing.
                block = stream.read(65536)
                end = block.rfind(b'\n') + 1
                self.offset += end or (len(block) if len(block) == 65536 else 0)
        except OSError:
            block, end = b'', 0
        for line in block[:end].splitlines():
            status = _ZERO.match(line)
            if status:
                phase, message = status[1].decode(), status[2].decode('utf-8', 'replace')
                token = None
                if phase == 'holding':
                    token, _, message = message.partition(' ')
                    if not re.fullmatch('[0-9a-f]{32}', token):
                        continue
                self.zero = {'phase': phase, 'message': message, 'token': token}
                continue
            match = _EVENT.search(line)
            if not match:
                continue
            action, joint = match[1].decode(), match[2].decode()
            event = {'action': action, 'joint': joint, 'celsius': float(match[3])}
            if action == 'clear':
                self.warnings.pop(joint, None)
            elif action == 'warning':
                self.warnings[joint] = event
            elif action == 'disconnect' or not self.stop:
                self.stop = event
        # A trip remains visible after shutdown, until the next session.
        if self.stop or not running:
            return self.stop
        return max(self.warnings.values(), key=lambda item: item['celsius'], default=None)
