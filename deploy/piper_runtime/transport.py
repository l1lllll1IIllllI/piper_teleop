"""JSON 한 줄 TCP 전송 (2026-11-03, exp006 D). Python 3.8 표준 라이브러리만. 비차단: poll() 로 받은 메시지 목록.
로봇 쪽 = 서버(listen), PC 쪽 = 클라이언트(connect). 한 번에 PC 하나만 연결.
"""
import socket
from . import protocol as P


class _Lines(object):
    def __init__(self):
        self.buf = b""

    def feed(self, data):
        self.buf += data
        out = []
        while b"\n" in self.buf:
            line, self.buf = self.buf.split(b"\n", 1)
            if line.strip():
                out.append(line)
        return out


class Conn(object):
    def __init__(self, sock):
        self.sock = sock
        self.sock.setblocking(False)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.lines = _Lines()
        self.bad = 0
        self.closed = False

    def send(self, msg):
        if self.closed:
            return False
        try:
            self.sock.sendall(P.encode(msg))
            return True
        except (BlockingIOError, InterruptedError):
            return False
        except OSError:
            self.closed = True
            return False

    def poll(self):
        msgs = []
        if self.closed:
            return msgs
        while True:
            try:
                data = self.sock.recv(65536)
            except (BlockingIOError, InterruptedError):
                break
            except OSError:
                self.closed = True
                break
            if not data:
                self.closed = True
                break
            for line in self.lines.feed(data):
                try:
                    msgs.append(P.decode(line))
                except P.ProtocolError:
                    self.bad += 1
        return msgs

    def close(self):
        self.closed = True
        try:
            self.sock.close()
        except OSError:
            pass


class Server(object):
    def __init__(self, host="0.0.0.0", port=47100):
        self.ls = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.ls.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.ls.bind((host, port))
        self.ls.listen(1)
        self.ls.setblocking(False)
        self.conn = None
        self.port = self.ls.getsockname()[1]

    def accept(self):
        if self.conn is not None and not self.conn.closed:
            return self.conn
        try:
            s, _ = self.ls.accept()
            self.conn = Conn(s)
        except (BlockingIOError, InterruptedError):
            pass
        return self.conn

    def close(self):
        if self.conn:
            self.conn.close()
        self.ls.close()


def connect(host, port, timeout=3.0):
    s = socket.create_connection((host, port), timeout=timeout)
    return Conn(s)
