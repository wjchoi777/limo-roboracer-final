import os
import select
import sys
import threading
import time

WORDS = {
    'go': ('go', True),
    'g': ('go', True),
    'start': ('go', True),
    'stop': ('estop', True),
    'e': ('estop', True),
    'estop': ('estop', True),
    'clear': ('estop', False),
    'release': ('estop', False),
    'c': ('estop', False),
    'pose': ('repose', True),
    'repose': ('repose', True),
    'p': ('repose', True),
}

HELP = ('조작: 출발 go / 비상정지 stop / 해제 clear / 위치 재설정 pose '
        '— 이 터미널에 단어를 치고 Enter (종료는 Ctrl+C)')

QUEUE_MAX = 16
TOPICS = ('go', 'estop', 'repose')
LABEL = {('go', True): '출발', ('estop', True): '비상정지',
         ('estop', False): '비상정지 해제', ('repose', True): '위치 재설정'}


def parse_word(line):
    word = str(line).strip().lower()
    if not word:
        return None
    return WORDS.get(word)


class Dispatcher(object):
    def __init__(self, log=print):
        self.log = log
        self.queue = []
        self.lock = threading.Lock()
        self.sent = []
        self.ignored = 0
        self.dropped = 0

    def feed(self, line):
        cmd = parse_word(line)
        if cmd is None:
            text = str(line).strip()
            if text:
                self.ignored += 1
                self.log('[조작] 모르는 입력: %s — 무시했다. %s' % (text[:24], HELP))
            return False
        with self.lock:
            if len(self.queue) >= QUEUE_MAX:
                self.dropped += 1
                self.log('[조작] 입력이 %d 개 밀려 있어 버렸다: %s'
                         % (len(self.queue), LABEL[cmd]))
                return False
            self.queue.append(cmd)
        return True

    def flush(self, ready, send):
        done = []
        with self.lock:
            pending = list(self.queue)
        keep = []
        for cmd in pending:
            if not ready(cmd[0]):
                keep.append(cmd)
                continue
            send(cmd[0], cmd[1])
            done.append(cmd)
            self.sent.append(cmd)
            self.log('[조작] 보냈다: %s (/race/%s)' % (LABEL[cmd], cmd[0]))
        with self.lock:
            self.queue = keep + self.queue[len(pending):]
        return done

    def waiting(self):
        with self.lock:
            return list(self.queue)


class Console(threading.Thread):
    def __init__(self, dispatcher, ready, send, stream=None, poll_s=0.1, log=print):
        super().__init__(daemon=True)
        self.dispatcher = dispatcher
        self.ready = ready
        self.send = send
        self.stream = sys.stdin if stream is None else stream
        self.poll_s = float(poll_s)
        self.log = log
        self.stopping = threading.Event()
        self.eof = False

    def stop(self):
        self.stopping.set()

    def _fileno(self):
        try:
            return self.stream.fileno()
        except (AttributeError, ValueError, OSError):
            return None

    def run(self):
        try:
            self.loop()
        except BaseException as exc:
            self.log('[조작] 입력 처리를 멈췄다 (%s: %s). 주행과 안전 정지는 그대로다. '
                     '노트북 ssh 의 ros2 topic pub 명령을 쓴다.'
                     % (type(exc).__name__, exc))

    def loop(self):
        fd = self._fileno()
        pending = b''
        while not self.stopping.is_set():
            self.dispatcher.flush(self.ready, self.send)
            if fd is None or self.eof:
                time.sleep(self.poll_s)
                continue
            try:
                readable, _, _ = select.select([fd], [], [], self.poll_s)
                if not readable:
                    continue
                chunk = os.read(fd, 4096)
            except (ValueError, OSError):
                self.eof = True
                continue
            if not chunk:
                self.eof = True
                continue
            pending += chunk
            while b'\n' in pending:
                line, pending = pending.split(b'\n', 1)
                self.dispatcher.feed(line.decode('utf-8', errors='ignore'))
            if len(pending) > 4096:
                pending = b''
            self.dispatcher.flush(self.ready, self.send)


class Publisher(object):
    def __init__(self):
        import rclpy
        from std_msgs.msg import Bool
        self.rclpy = rclpy
        self.Bool = Bool
        if not rclpy.ok():
            rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
        self.node = rclpy.create_node('race_console')
        self.pubs = {name: self.node.create_publisher(Bool, '/race/%s' % name, 10)
                     for name in TOPICS}

    def ready(self, topic):
        try:
            return self.pubs[topic].get_subscription_count() > 0
        except (KeyError, RuntimeError):
            return False

    def send(self, topic, value):
        msg = self.Bool()
        msg.data = bool(value)
        self.pubs[topic].publish(msg)


def start(log=print, stream=None):
    try:
        pub = Publisher()
    except BaseException as exc:
        log('[조작] 터미널 조작을 쓸 수 없다 (%s: %s). 노트북 ssh 의 ros2 topic pub 명령을 쓴다.'
            % (type(exc).__name__, exc))
        return None
    dispatcher = Dispatcher(log=log)
    console = Console(dispatcher, pub.ready, pub.send, stream=stream, log=log)
    console.start()
    return console
