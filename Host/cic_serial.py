"""CIC protocol 2. The worker thread is the sole owner of the COM port."""

from pathlib import Path
from queue import Empty, Queue
from threading import Event, Thread
from time import monotonic
from zlib import crc32

import serial

BAUD = 460800
POINTS = tuple(range(-300, 301, 50))
BLOCK = 4096
MAX_FILE_SIZE = 64 + 100 * (32 + 6144 * 2)
EVENT_FIELDS = {"RUN": 15, "PROG": 6, "TRIAL": 7, "DONE": 7}


class ProtocolError(Exception):
    pass


class DeviceError(Exception):
    pass


class TransferCancelled(Exception):
    pass


class SerialWorker(Thread):
    def __init__(self, port, events):
        super().__init__(daemon=True)
        self.port = port
        self.events = events
        self.requests = Queue()
        self.closing = Event()
        self.cancel_transfer = Event()
        self.buffer = bytearray()
        self.handshake_events = []

    def emit(self, kind, *values):
        self.events.put((kind, *values))

    def submit(self, command, *args):
        self.requests.put((command, args))

    def _send(self, line):
        self.connection.write((line + "\n").encode("ascii"))

    def _receive(self):
        count = max(1, min(self.connection.in_waiting, BLOCK))
        self.buffer.extend(self.connection.read(count))

    def _line(self, deadline):
        while not self.closing.is_set():
            end = self.buffer.find(b"\n")
            if end >= 0:
                if end > 255:
                    raise ProtocolError("串口响应过长")
                raw = bytes(self.buffer[:end])
                del self.buffer[:end + 1]
                try:
                    parts = raw.decode("ascii").split()
                except UnicodeDecodeError as exc:
                    raise ProtocolError("串口响应不是有效文本，请重新连接") from exc
                if parts:
                    return parts
            if len(self.buffer) > 255:
                raise ProtocolError("串口响应缺少行结束符")
            if monotonic() >= deadline:
                return None
            self._receive()
        return None

    def _payload(self, size):
        deadline = monotonic() + 4
        while len(self.buffer) < size:
            if monotonic() >= deadline or self.closing.is_set():
                raise ProtocolError("接收 BIN 数据超时，请重新连接后重传该文件")
            self._receive()
        data = bytes(self.buffer[:size])
        del self.buffer[:size]
        return data

    @staticmethod
    def _numbers(items, count):
        try:
            values = tuple(map(int, items))
        except ValueError as exc:
            raise ProtocolError("串口响应包含无效的数字") from exc
        if len(values) != count:
            raise ProtocolError("串口响应字段数量不符")
        return values

    def _event(self, parts):
        tag, *items = parts
        if tag in EVENT_FIELDS:
            values = self._numbers(items, EVENT_FIELDS[tag])
            if self.handshake_events is not None:
                self.handshake_events.append((tag, *values))
            else:
                self.emit(tag, *values)
            return True
        return False

    def _expect(self, tag, timeout=5):
        deadline = monotonic() + timeout
        while parts := self._line(deadline):
            if parts[0] == "ERR":
                raise DeviceError(" ".join(parts[1:]))
            self._event(parts)
            if parts[0] == tag:
                return parts[1:]
        if tag == "HELLO":
            raise ProtocolError("CIC 握手超时，请检查 COM 口并确认已刷入本版固件")
        raise ProtocolError(f"等待 {tag} 超时，请重新连接")

    def _download(self, file_id, directory):
        filename = f"CIC{file_id:04d}.BIN"
        path = Path(directory) / filename
        temporary = path.with_suffix(".BIN.part")
        total = None
        offset = 0
        try:
            with temporary.open("wb") as output:
                while total is None or offset < total:
                    if self.closing.is_set() or self.cancel_transfer.is_set():
                        raise TransferCancelled
                    for _ in range(3):
                        self._send(f"READ {file_id} {offset}")
                        reply = self._numbers(self._expect("DATA", timeout=8), 5)
                        received_id, start, size, length, expected_crc = reply
                        if (received_id != file_id or start != offset or not 64 <= size <= MAX_FILE_SIZE
                                or length != min(BLOCK, size - offset) or not 1 <= length <= BLOCK
                                or (total is not None and total != size)):
                            raise ProtocolError("BIN 回传头与请求不符")
                        data = self._payload(length)
                        if crc32(data) == expected_crc:
                            break
                    else:
                        raise DeviceError("CRC32 校验连续失败")
                    if offset == 0 and data[:4] != b"CIC1":
                        raise DeviceError("SD 文件缺少 CIC1 文件头")
                    output.write(data)
                    offset += length
                    total = size
                    self.emit("TRANSFER", file_id, offset, total)
            temporary.replace(path)
            self.emit("SAVED", file_id, path)
        except (ProtocolError, OSError) as exc:
            raise ProtocolError(f"{filename}，偏移 {offset} 字节 · {exc}") from exc
        finally:
            temporary.unlink(missing_ok=True)

    def _request(self, command, args):
        if command.startswith('CAL FIT ') or command == 'CAL DC PING':
            self._send(' '.join(map(str, (command, *args))))
            adc = command.startswith('CAL FIT ADC ')
            fields = self._numbers(self._expect('FITADC' if adc else 'FIT', timeout=3), 11 if adc else 6)
            current, mid, gain, bias, check, base = fields[:6]
            if adc:
                pol, count, total, low, high = fields[6:]
                if (pol not in (0, 1) or count != 6144 or not 0 <= low <= high <= 4095 or
                        not low * count <= total <= high * count):
                    raise ProtocolError('ADC 采样回读异常，请确认仪器回零')
            if (current not in POINTS or check not in (0, 1) or
                    not 700000 <= gain <= 1300000 or abs(bias) > 30000 or
                    not 1900 <= base <= 2200 or abs(mid - base + bias * 2000 * 4096 / (3300 * gain)) > 0.501 or
                    (command in ('CAL FIT BEGIN', 'CAL FIT SAVE') and (current or not check)) or
                    (command == 'CAL FIT SAVE' and args != (gain, bias)) or
                    ((adc or command in ('CAL FIT RAW', 'CAL FIT CHECK')) and
                     (args != (current,) or check != int(command.endswith(' CHECK'))))):
                raise ProtocolError("直流设定回读异常，已停止心跳，请确认仪器回零")
            self.emit('DC', command, *fields)
            return
        if command in ("CAL BEGIN", "CAL PING", "CAL END", "CAL SAVE"):
            self._send(" ".join(map(str, (command, *args))))
            active, dac, ref, mid = self._numbers(self._expect("CAL", timeout=3), 4)
            if (active != int(command in ("CAL BEGIN", "CAL PING")) or
                    not 15000 <= dac <= 18000 or not 15000 <= ref <= 18000 or
                    mid != (2048 * ref + dac // 2) // dac or
                    (command == "CAL SAVE" and args != (dac, ref))):
                raise ProtocolError("校准回读不一致，请重新连接并核对零点")
            self.emit("CAL", command, dac, ref, mid)
            return
        if command == "DOWNLOAD":
            ids, directory = args
            try:
                for file_id in ids:
                    try:
                        self._download(file_id, directory)
                    except DeviceError as exc:
                        if str(exc) == "BUSY":
                            raise TransferCancelled from exc
                        self.emit("FILE_ERROR", file_id, str(exc))
            except TransferCancelled:
                self.emit("TRANSFER_END", True)
            else:
                self.emit("TRANSFER_END", False)
            return

        response = {"APPLY": "PARAMS", "PARAMS": "PARAMS", "START": "RUN",
                    "FLASH": "OK", "STOP": "OK"}[command]
        if command in ("APPLY", "START", "FLASH"):
            operation = "APPLY" if command == "FLASH" else command
            self._send(operation + " " + " ".join(map(str, args)))
            if command == "FLASH":
                self._expect("PARAMS")
                self._send("SAVE")
        else:
            self._send(command)
        items = self._expect(response, timeout=10)
        if command == "START":
            return  # RUN has already been dispatched as an event.
        if response == "PARAMS":
            self.emit("PARAMS", *self._numbers(items, 15))
        else:
            self.emit("OK", command)

    def run(self):
        error = None
        try:
            with serial.Serial(self.port, BAUD, timeout=0.08, write_timeout=2) as connection:
                self.connection = connection
                connection.reset_input_buffer()
                self._send("HELLO")
                if self._expect("HELLO") != ["CIC1", "2"]:
                    raise ProtocolError("需要支持 CIC 串口协议 2 的固件")
                self._send("STATUS")
                running, sd = self._numbers(self._expect("STATUS"), 2)
                self._send("PARAMS")
                params = self._numbers(self._expect("PARAMS"), 15)
                self.emit("CONNECTED", running, sd, params)
                for event in self.handshake_events:
                    self.emit(*event)
                self.handshake_events = None
                while not self.closing.is_set():
                    try:
                        command, args = self.requests.get_nowait()
                    except Empty:
                        parts = self._line(monotonic() + 0.08)
                        if parts:
                            self._event(parts)
                    else:
                        try:
                            self._request(command, args)
                        except DeviceError as exc:
                            self.emit("REQUEST_ERROR", command, str(exc))
        except (OSError, ProtocolError, DeviceError) as exc:
            if not self.closing.is_set():
                error = str(exc)
        finally:
            self.emit("DISCONNECTED", error)
