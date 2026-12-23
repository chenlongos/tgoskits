#!/usr/bin/env python3
"""Rock 4D UART host echo peer for rk4d-selftest.

The script stays connected to one 3.3V USB-UART adapter and serves any number
of board test sessions.  It speaks the RK4D in-band frame protocol, checks the
payload patterns independently, echoes every valid frame unchanged, and follows
the 9600 -> 115200 -> 1500000 baud handshake initiated by the board.  Throughput
is checked as two unidirectional 64 KiB streams so the test does not depend on
full-duplex USB-UART adapter behavior.
"""

import argparse
import datetime
import os
import select
import sys
import termios
import time

MAGIC0 = 0xA5
MAGIC1 = 0x5A
MAGIC = bytes((MAGIC0, MAGIC1))
PROTO_VERSION = 2
MAX_PAYLOAD = 64 + 2
MAX_FRAME = 6 + MAX_PAYLOAD + 2

TYPE_HELLO = 1
TYPE_DATA = 2
TYPE_SWITCH = 3
TYPE_STREAM_START = 4
TYPE_STREAM_END = 5
TYPE_DONE = 6
TYPE_ABORT = 7
TYPE_STREAM_GO = 8

STREAM_DIR_BOARD_TX = 1
STREAM_DIR_HOST_TX = 2
STREAM_DIR_NAMES = {
    STREAM_DIR_BOARD_TX: "tx",
    STREAM_DIR_HOST_TX: "rx",
}

CASE_TEXT = 1
CASE_BINARY = 2
CASE_EXTREME = 3
CASE_REPEAT = 4
CASE_BAUD = 5

CASE_NAMES = {
    CASE_TEXT: "text",
    CASE_BINARY: "binary",
    CASE_EXTREME: "extreme",
    CASE_REPEAT: "repeat",
    CASE_BAUD: "baud",
}

TEXT_PATTERN = b"RK4D-ECHO"
BINARY_PATTERN = bytes(range(32))
EXTREME_PATTERN = bytes((0x00, 0xFF, 0x55, 0xAA)) * 16
STREAM_LEN = 65536
STREAM_PATTERN = bytes(((i * 31 + 7) & 0xFF) for i in range(STREAM_LEN))
BAUD_ARG = {9600: 0, 115200: 1, 1500000: 2}
SWITCH_GUARD_SECONDS = 0.1


class ProtocolError(Exception):
    pass


class Frame:
    __slots__ = ("raw", "type", "seq", "payload")

    def __init__(self, raw):
        self.raw = raw
        self.type = raw[2]
        self.seq = raw[3]
        payload_len = raw[4] | (raw[5] << 8)
        self.payload = raw[6:6 + payload_len]


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def baud_constant_map(bauds):
    mapping = {}
    for baud in bauds:
        name = "B%d" % baud
        constant = getattr(termios, name, None)
        if constant is None:
            raise ValueError("termios has no %s constant" % name)
        mapping[baud] = constant
    return mapping


def configure_baud(fd, baud, baud_constants, drain=False):
    attrs = termios.tcgetattr(fd)
    iflag, oflag, cflag, lflag, ispeed, ospeed, cc = attrs
    iflag = 0
    oflag = 0
    lflag = 0
    cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
    cflag |= termios.CS8 | termios.CLOCAL | termios.CREAD
    if hasattr(termios, "CRTSCTS"):
        cflag &= ~termios.CRTSCTS
    speed = baud_constants[baud]
    ispeed = speed
    ospeed = speed
    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0
    action = termios.TCSADRAIN if drain else termios.TCSANOW
    termios.tcsetattr(
        fd, action, [iflag, oflag, cflag, lflag, ispeed, ospeed, cc]
    )


def write_all(fd, data, timeout=5.0):
    view = memoryview(data)
    deadline = time.monotonic() + timeout
    while view:
        try:
            count = os.write(fd, view)
            view = view[count:]
        except BlockingIOError:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("host serial write timed out")
            _, writable, _ = select.select([], [fd], [], remaining)
            if not writable:
                raise TimeoutError("host serial write timed out")
        except InterruptedError:
            continue


class Logger:
    def __init__(self, path):
        self.stream = open(path, "a", encoding="utf-8")

    def close(self):
        self.stream.close()

    def log(self, message):
        timestamp = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        line = "%s %s" % (timestamp, message)
        print(line, flush=True)
        self.stream.write(line + "\n")
        self.stream.flush()


class FrameReader:
    def __init__(self, fd):
        self.fd = fd
        self.buffer = bytearray()

    def reset(self):
        self.buffer.clear()

    def _fill(self, deadline):
        if deadline is None:
            timeout = None
        else:
            timeout = deadline - time.monotonic()
            if timeout <= 0:
                return False
        readable, _, _ = select.select([self.fd], [], [], timeout)
        if not readable:
            return False
        try:
            chunk = os.read(self.fd, 256)
        except BlockingIOError:
            return False
        except InterruptedError:
            return False
        if not chunk:
            raise ConnectionError("serial device returned EOF")
        self.buffer.extend(chunk)
        return True

    def read_frame(self, timeout, tolerate_bad=False):
        deadline = None if timeout is None else time.monotonic() + timeout
        while True:
            index = self.buffer.find(MAGIC)
            if index < 0:
                if len(self.buffer) > 1:
                    del self.buffer[:-1]
                if self.buffer and self.buffer[0] != MAGIC0:
                    self.buffer.clear()
                self._fill(deadline)
                if deadline is not None and time.monotonic() >= deadline:
                    return None
                continue
            if index > 0:
                del self.buffer[:index]
            while len(self.buffer) < 6:
                if not self._fill(deadline) and deadline is not None \
                        and time.monotonic() >= deadline:
                    return None
            payload_len = self.buffer[4] | (self.buffer[5] << 8)
            if payload_len > MAX_PAYLOAD:
                if tolerate_bad:
                    del self.buffer[0]
                    continue
                raise ProtocolError("frame payload length %d too large" % payload_len)
            total = 8 + payload_len
            while len(self.buffer) < total:
                if not self._fill(deadline) and deadline is not None \
                        and time.monotonic() >= deadline:
                    return None
            raw = bytes(self.buffer[:total])
            del self.buffer[:total]
            expected_crc = raw[-2] | (raw[-1] << 8)
            if crc16(raw[2:-2]) != expected_crc:
                if tolerate_bad:
                    continue
                raise ProtocolError(
                    "bad frame CRC: type=%d seq=%d len=%d"
                    % (raw[2], raw[3], payload_len)
                )
            return Frame(raw)


def expected_data(case_id, arg):
    if case_id == CASE_TEXT:
        return TEXT_PATTERN
    if case_id == CASE_BINARY:
        return BINARY_PATTERN
    if case_id == CASE_EXTREME:
        return EXTREME_PATTERN
    if case_id == CASE_REPEAT:
        if arg >= 8:
            return None
        return bytes(((arg * 16 + i) & 0xFF) for i in range(16))
    if case_id == CASE_BAUD:
        return bytes(range(16))
    return None


def parse_hello(frame):
    payload = frame.payload
    if len(payload) < 6:
        raise ProtocolError("HELLO payload too short")
    version = payload[0]
    tty_len = payload[1]
    if version != PROTO_VERSION:
        raise ProtocolError("unsupported protocol version %d" % version)
    if len(payload) != 2 + tty_len + 4:
        raise ProtocolError("HELLO payload length mismatch")
    try:
        tty = payload[2:2 + tty_len].decode("ascii")
    except UnicodeDecodeError as exc:
        raise ProtocolError("invalid tty name in HELLO") from exc
    baud = int.from_bytes(payload[2 + tty_len:2 + tty_len + 4], "little")
    return tty, baud


class EchoServer:
    def __init__(self, args):
        self.args = args
        self.supported_bauds = args.baud_list
        self.baud_constants = baud_constant_map(self.supported_bauds)
        self.fd = os.open(args.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self.current_baud = 9600
        configure_baud(self.fd, self.current_baud, self.baud_constants)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.reader = FrameReader(self.fd)
        self.logger = Logger(args.log)
        self.session_number = 0
        self.error_sessions = 0
        self.current_session = None
        self.active_stream = None

    def close(self):
        try:
            os.close(self.fd)
        finally:
            self.logger.close()

    def reset_line(self):
        if self.current_baud != 9600:
            termios.tcdrain(self.fd)
            time.sleep(SWITCH_GUARD_SECONDS)
        configure_baud(self.fd, 9600, self.baud_constants, drain=True)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.current_baud = 9600
        self.reader.reset()
        self.active_stream = None

    def record_mismatch(self, detail):
        session = self.current_session
        session["mismatches"] += 1
        if session["first_mismatch"] is None:
            session["first_mismatch"] = detail
        self.logger.log("MISMATCH session=%d %s" % (session["number"], detail))

    def start_session(self, frame):
        tty, baud = parse_hello(frame)
        if baud != self.current_baud:
            raise ProtocolError(
                "HELLO baud %d does not match host baud %d"
                % (baud, self.current_baud)
            )
        self.session_number += 1
        self.current_session = {
            "number": self.session_number,
            "tty": tty,
            "frames": 0,
            "stream_rx_bytes": 0,
            "stream_tx_bytes": 0,
            "mismatches": 0,
            "first_mismatch": None,
            "bauds": [self.current_baud],
        }
        self.active_stream = None
        self.logger.log(
            "SESSION_START session=%d tty=%s baud=%d version=%d"
            % (self.session_number, tty, self.current_baud, PROTO_VERSION)
        )

    def finish_session(self, reason, ok):
        session = self.current_session
        if session is None:
            return
        bauds = ",".join(str(b) for b in session["bauds"])
        ok_summary = ok and session["mismatches"] == 0
        if ok_summary:
            self.logger.log(
                "HOST_UART_ECHO_OK session=%d tty=%s bauds=%s frames=%d "
                "stream_rx_bytes=%d stream_tx_bytes=%d mismatches=0"
                % (
                    session["number"],
                    session["tty"],
                    bauds,
                    session["frames"],
                    session["stream_rx_bytes"],
                    session["stream_tx_bytes"],
                )
            )
        else:
            self.error_sessions += 1
            detail = session["first_mismatch"] or reason
            self.logger.log(
                "HOST_UART_ECHO_FAIL session=%d tty=%s bauds=%s frames=%d "
                "stream_rx_bytes=%d stream_tx_bytes=%d mismatches=%d reason=%s"
                % (
                    session["number"],
                    session["tty"],
                    bauds,
                    session["frames"],
                    session["stream_rx_bytes"],
                    session["stream_tx_bytes"],
                    session["mismatches"],
                    detail,
                )
            )
        self.current_session = None
        self.active_stream = None
        self.reset_line()

    def handle_data(self, frame):
        session = self.current_session
        session["frames"] += 1
        if len(frame.payload) < 2:
            self.record_mismatch("DATA payload too short")
            return
        case_id = frame.payload[0]
        arg = frame.payload[1]
        data = frame.payload[2:]
        expected = expected_data(case_id, arg)
        if expected is None:
            self.record_mismatch(
                "unknown DATA case_id=%d arg=%d len=%d"
                % (case_id, arg, len(data))
            )
        elif len(data) != len(expected):
            self.record_mismatch(
                "DATA case=%s arg=%d length=%d expected=%d"
                % (CASE_NAMES.get(case_id, "?"), arg, len(data), len(expected))
            )
        elif data != expected:
            offset = next(
                (i for i, (got, want) in enumerate(zip(data, expected)) if got != want),
                0,
            )
            self.record_mismatch(
                "DATA case=%s arg=%d mismatch at offset=%d got=0x%02x want=0x%02x"
                % (
                    CASE_NAMES.get(case_id, "?"),
                    arg,
                    offset,
                    data[offset],
                    expected[offset],
                )
            )
        if case_id == CASE_BAUD:
            want_arg = BAUD_ARG.get(self.current_baud)
            if want_arg is not None and arg != want_arg:
                self.record_mismatch(
                    "DATA baud case arg=%d but host baud=%d expects arg=%d"
                    % (arg, self.current_baud, want_arg)
                )
        self.logger.log(
            "DATA session=%d seq=%d case=%s arg=%d bytes=%d baud=%d"
            % (
                session["number"],
                frame.seq,
                CASE_NAMES.get(case_id, "unknown"),
                arg,
                len(data),
                self.current_baud,
            )
        )

    def stream_receive(self, total_len):
        session = self.current_session
        received = 0
        idle_deadline = time.monotonic() + self.args.idle_timeout

        def validate(data, offset):
            expected = STREAM_PATTERN[offset:offset + len(data)]
            if data != expected:
                mismatch = next(
                    (i for i, (got, want) in enumerate(zip(data, expected))
                     if got != want),
                    0,
                )
                self.record_mismatch(
                    "STREAM tx mismatch at offset=%d got=0x%02x want=0x%02x"
                    % (
                        offset + mismatch,
                        data[mismatch],
                        expected[mismatch],
                    )
                )

        if self.reader.buffer:
            take = min(4096, total_len, len(self.reader.buffer))
            chunk = bytes(self.reader.buffer[:take])
            del self.reader.buffer[:take]
            validate(chunk, received)
            received += take

        while received < total_len:
            remaining = idle_deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(
                    "stream tx idle timeout at %d/%d bytes"
                    % (received, total_len)
                )
            readable, _, _ = select.select([self.fd], [], [], remaining)
            if not readable:
                continue
            try:
                chunk = os.read(self.fd, min(4096, total_len - received))
            except BlockingIOError:
                continue
            except InterruptedError:
                continue
            if not chunk:
                raise ConnectionError("serial device returned EOF")
            validate(chunk, received)
            received += len(chunk)
            idle_deadline = time.monotonic() + self.args.idle_timeout

        session["stream_rx_bytes"] += received
        self.logger.log(
            "STREAM session=%d direction=tx bytes=%d baud=%d"
            % (session["number"], received, self.current_baud)
        )

    def stream_send(self, total_len):
        session = self.current_session
        sent = 0
        view = memoryview(STREAM_PATTERN)[:total_len]
        idle_deadline = time.monotonic() + self.args.idle_timeout

        while sent < total_len:
            remaining = idle_deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(
                    "stream rx idle timeout at %d/%d bytes" % (sent, total_len)
                )
            _, writable, _ = select.select([], [self.fd], [], remaining)
            if not writable:
                continue
            try:
                end = min(sent + 4096, total_len)
                count = os.write(self.fd, view[sent:end])
            except BlockingIOError:
                continue
            except InterruptedError:
                continue
            if count:
                sent += count
                idle_deadline = time.monotonic() + self.args.idle_timeout

        session["stream_tx_bytes"] += sent
        self.logger.log(
            "STREAM session=%d direction=rx bytes=%d baud=%d"
            % (session["number"], sent, self.current_baud)
        )

    def handle_frame(self, frame):
        session = self.current_session
        if frame.type == TYPE_HELLO:
            tty, baud = parse_hello(frame)
            if baud != self.current_baud:
                self.record_mismatch(
                    "HELLO baud=%d but host baud=%d" % (baud, self.current_baud)
                )
            if tty != session["tty"]:
                self.record_mismatch(
                    "HELLO tty=%s expected=%s" % (tty, session["tty"])
                )
            write_all(self.fd, frame.raw)
            self.logger.log(
                "HELLO session=%d seq=%d tty=%s baud=%d"
                % (session["number"], frame.seq, tty, self.current_baud)
            )
            return

        if frame.type == TYPE_DATA:
            self.handle_data(frame)
            write_all(self.fd, frame.raw)
            return

        if frame.type == TYPE_SWITCH:
            if len(frame.payload) != 4:
                raise ProtocolError("SWITCH payload length %d" % len(frame.payload))
            next_baud = int.from_bytes(frame.payload, "little")
            if next_baud not in self.supported_bauds:
                raise ProtocolError("unsupported switch baud %d" % next_baud)
            write_all(self.fd, frame.raw)
            termios.tcdrain(self.fd)
            time.sleep(SWITCH_GUARD_SECONDS)
            configure_baud(
                self.fd, next_baud, self.baud_constants, drain=False
            )
            termios.tcflush(self.fd, termios.TCIFLUSH)
            self.current_baud = next_baud
            session["bauds"].append(next_baud)
            self.logger.log(
                "SWITCH session=%d seq=%d baud=%d"
                % (session["number"], frame.seq, next_baud)
            )
            return

        if frame.type == TYPE_STREAM_START:
            if len(frame.payload) != 6:
                raise ProtocolError(
                    "STREAM_START payload length %d" % len(frame.payload)
                )
            total_len = int.from_bytes(frame.payload[:4], "little")
            pattern_id = frame.payload[4]
            direction = frame.payload[5]
            if (
                total_len != STREAM_LEN
                or pattern_id != 1
                or direction not in STREAM_DIR_NAMES
            ):
                raise ProtocolError(
                    "unsupported stream len=%d pattern=%d direction=%d"
                    % (total_len, pattern_id, direction)
                )
            if self.active_stream is not None:
                raise ProtocolError("STREAM_START while stream is active")
            write_all(self.fd, frame.raw)
            self.logger.log(
                "STREAM_START session=%d seq=%d len=%d pattern=%d "
                "direction=%s baud=%d"
                % (
                    session["number"],
                    frame.seq,
                    total_len,
                    pattern_id,
                    STREAM_DIR_NAMES[direction],
                    self.current_baud,
                )
            )
            self.active_stream = (direction, total_len)
            if direction == STREAM_DIR_BOARD_TX:
                self.stream_receive(total_len)
                self.active_stream = None
            return

        if frame.type == TYPE_STREAM_GO:
            if frame.payload:
                raise ProtocolError(
                    "STREAM_GO payload length %d" % len(frame.payload)
                )
            if (
                self.active_stream is None
                or self.active_stream[0] != STREAM_DIR_HOST_TX
            ):
                raise ProtocolError("unexpected STREAM_GO")
            write_all(self.fd, frame.raw)
            self.logger.log(
                "STREAM_GO session=%d seq=%d baud=%d"
                % (session["number"], frame.seq, self.current_baud)
            )
            total_len = self.active_stream[1]
            self.stream_send(total_len)
            self.active_stream = None
            return

        if frame.type == TYPE_STREAM_END:
            if frame.payload:
                raise ProtocolError(
                    "STREAM_END payload length %d" % len(frame.payload)
                )
            if self.active_stream is not None:
                raise ProtocolError("STREAM_END before stream complete")
            write_all(self.fd, frame.raw)
            self.logger.log(
                "STREAM_END session=%d seq=%d baud=%d"
                % (session["number"], frame.seq, self.current_baud)
            )
            return

        if frame.type == TYPE_DONE:
            write_all(self.fd, frame.raw)
            self.logger.log(
                "DONE session=%d seq=%d status=%s"
                % (
                    session["number"],
                    frame.seq,
                    frame.payload[0] if frame.payload else "?",
                )
            )
            self.finish_session("done", True)
            return

        if frame.type == TYPE_ABORT:
            write_all(self.fd, frame.raw)
            status = frame.payload[0] if frame.payload else 0
            self.logger.log(
                "ABORT session=%d seq=%d status=%d"
                % (session["number"], frame.seq, status)
            )
            self.finish_session("board_abort status=%d" % status, False)
            return

        self.record_mismatch("unknown frame type=%d" % frame.type)
        write_all(self.fd, frame.raw)

    def serve(self):
        self.logger.log(
            "HOST_ECHO_START port=%s bauds=%s log=%s"
            % (
                self.args.port,
                ",".join(str(b) for b in self.supported_bauds),
                self.args.log,
            )
        )
        completed = 0
        try:
            while True:
                if self.current_session is None:
                    frame = self.reader.read_frame(None, tolerate_bad=True)
                    if frame.type != TYPE_HELLO:
                        self.logger.log(
                            "IDLE_IGNORE type=%d seq=%d" % (frame.type, frame.seq)
                        )
                        continue
                    if self.current_baud != 9600:
                        self.reset_line()
                    try:
                        self.start_session(frame)
                    except ProtocolError as exc:
                        self.logger.log("IDLE_REJECT %s" % exc)
                        continue
                    write_all(self.fd, frame.raw)
                    continue

                try:
                    frame = self.reader.read_frame(
                        self.args.idle_timeout, tolerate_bad=False
                    )
                    if frame is None:
                        self.finish_session(
                            "idle_timeout %.1fs" % self.args.idle_timeout, False
                        )
                        completed += 1
                    else:
                        self.handle_frame(frame)
                        if self.current_session is None:
                            completed += 1
                except (ProtocolError, TimeoutError, ConnectionError) as exc:
                    self.record_mismatch(str(exc))
                    self.finish_session("error: %s" % exc, False)
                    completed += 1

                if self.args.sessions and completed >= self.args.sessions:
                    break
        except KeyboardInterrupt:
            self.logger.log("HOST_ECHO_STOP signal=interrupt")
            if self.current_session is not None:
                self.finish_session("interrupted", False)
            return 0 if self.error_sessions == 0 else 1
        finally:
            self.close()
        return 0 if self.error_sessions == 0 else 1


def parse_bauds(text):
    try:
        bauds = [int(item.strip()) for item in text.split(",") if item.strip()]
    except ValueError as exc:
        raise argparse.ArgumentTypeError("invalid baud list: %s" % text) from exc
    if not bauds:
        raise argparse.ArgumentTypeError("baud list is empty")
    if 9600 not in bauds:
        raise argparse.ArgumentTypeError("9600 must be in the baud list")
    return bauds


def build_parser():
    parser = argparse.ArgumentParser(
        description="Rock 4D UART host echo peer for rk4d-selftest"
    )
    parser.add_argument("--port", required=True, help="echo USB-UART device node")
    parser.add_argument(
        "--bauds",
        type=parse_bauds,
        default=parse_bauds("9600,115200,1500000"),
        help="supported baud list (default: 9600,115200,1500000)",
    )
    parser.add_argument(
        "--log",
        default="uart_echo.log",
        help="session log path (default: uart_echo.log)",
    )
    parser.add_argument(
        "--sessions",
        type=int,
        default=0,
        help="exit after N completed sessions (default: 0, serve until Ctrl-C)",
    )
    parser.add_argument(
        "--idle-timeout",
        type=float,
        default=10.0,
        help="active-session idle timeout in seconds (default: 10)",
    )
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    args.baud_list = args.bauds
    if args.sessions < 0:
        parser.error("--sessions must be >= 0")
    if args.idle_timeout <= 0:
        parser.error("--idle-timeout must be > 0")
    try:
        server = EchoServer(args)
    except (OSError, ValueError) as exc:
        print("error: %s" % exc, file=sys.stderr)
        return 2
    return server.serve()


if __name__ == "__main__":
    sys.exit(main())
