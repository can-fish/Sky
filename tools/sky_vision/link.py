"""Sky Vision v1 transport. No UI or camera dependencies."""
import binascii
import struct
import time
import secrets
from typing import NamedTuple

W, H, BLOCK = 188, 80, 470
DEFAULT = (0, 100, 100, 128)
INFO, SET, SAVE, WRITE, CLEAR, SNAP, READ, DEFAULTS = range(1, 9)
FRAME = 12
FIELD, TRACK = 13, 14
META = struct.Struct("<10Iii5Ii6I")
KEYS = ("version camera_us board_us report_us flags gps_state rx_bytes gps_seq gps_us utc_ms "
        "lat_e7 lon_e7 satellites quality speed_mm_s course_cdeg imu_us yaw_cdeg yaw_ref "
        "heading_us heading_cdeg motor_us motor_rpm direction").split()
SIZES = (W*H, W*H//4, W*H//8)
ERRORS = ["", "参数不匹配，请重新读取", "请先回到待机的相机或视觉页，采集前退出回放",
          "分块顺序错误，请重新发送", "主控忙", "没有新鲜的摄像头图像", "主控保存失败，请检查存储空间"]


class Status(NamedTuple):
    page: int
    allowed: bool
    params: tuple
    saved: int
    replay: int
    displayed: int


class Rejected(Exception):
    def __init__(self, code):
        self.code = code
        super().__init__(ERRORS[code] if code < len(ERRORS) else f"主控错误 {code}")


def adjusted(raw, p):
    mode, light, gain, threshold = p
    if mode == 0:
        return raw
    def pixel(x):
        v = int((x-128)*gain/100) + 28 + light
        return 255*int(v >= threshold) if mode == 2 else min(255, max(0, v))
    return raw.translate(bytes(map(pixel, range(256))))


def packet(op, seq, payload):
    body = struct.pack("<2sBBH", b"SV", op, seq, len(payload)) + payload
    return body + struct.pack("<H", binascii.crc_hqx(body, 65535))


class Device:
    def __init__(self, port):
        self.port = port
        self.seq = secrets.randbelow(256)

    def call(self, op, data=b""):
        self.seq = (self.seq + 1) % 256
        request = packet(op, self.seq, data)
        mark = b"SV" + bytes([op | 128, self.seq])
        buf = bytearray()
        self.port.write(request)
        until = time.monotonic() + (2.5 if op in (FRAME, FIELD) else 1.2)
        while time.monotonic() < until:
            buf.extend(self.port.read(max(1, min(1024, self.port.in_waiting))))
            i = buf.find(mark)
            if i < 0 or len(buf)-i < 6:
                continue
            n = int.from_bytes(buf[i+4:i+6], "little")
            if not 1 <= n <= (W*H+9+META.size if op in (FRAME, FIELD) else BLOCK+1):
                del buf[:i+1]
                continue
            if len(buf)-i < n+8:
                continue
            body = buf[i:i+6+n]
            if binascii.crc_hqx(body, 65535) != int.from_bytes(buf[i+6+n:i+8+n], "little"):
                raise ValueError("响应校验失败，请重新发送或降低波特率")
            if body[6]:
                raise Rejected(body[6])
            return bytes(body[7:])
        raise TimeoutError("主控未应答，请确认已烧录配套固件且波特率一致")

    def info(self):
        b = self.call(INFO)
        if len(b) != 12 or b[0] != 1:
            raise ValueError("协议版本不匹配")
        return Status(b[1], bool(b[2]), tuple(b[3:7]), b[7], *struct.unpack("<HH", b[8:]))

    def upload(self, raw, progress):
        if len(raw) != W*H:
            raise ValueError("图像尺寸不符")
        for attempt in range(2):
            transfer = secrets.randbelow(65535)+1
            try:
                for i in range(32):
                    reply = self.call(WRITE, struct.pack("<HB", transfer, i) + raw[i*BLOCK:(i+1)*BLOCK])
                    progress(i+1)
                frame, = struct.unpack("<H", reply)
                break
            except (TimeoutError, ValueError):
                if attempt:
                    raise
                self.info()
        until = time.monotonic()+2
        while time.monotonic() < until:
            s = self.info()
            if frame and s.replay == s.displayed == frame:
                return frame
            time.sleep(.05)
        raise TimeoutError("主控已接收，未确认 LCD 刷新，请检查当前页面")

    def frame(self, mode, threshold=128):
        data = self.call(FRAME, bytes((mode, threshold)))
        if len(data) != SIZES[mode]+8:
            raise ValueError("图像长度异常")
        seq, drops = struct.unpack_from("<II", data)
        return seq, drops, data[8:]

    def field(self, images=True):
        data = self.call(FIELD if images else TRACK)
        if len(data) != META.size + (8+W*H if images else 0):
            raise ValueError("同步记录长度异常")
        row = dict(zip(KEYS, META.unpack_from(data, 8 if images else 0)))
        if row["version"] != 1:
            raise ValueError("同步记录版本不匹配")
        if images:
            row["frame"], row["drops"] = struct.unpack_from("<II", data)
        else:
            row["camera_us"] = None
        for bit, names in enumerate(("gps_seq gps_us utc_ms lat_e7 lon_e7", "speed_mm_s",
                                     "course_cdeg", "imu_us yaw_cdeg yaw_ref",
                                     "heading_us heading_cdeg", "motor_us motor_rpm direction")):
            if not row["flags"] & (1 << bit):
                for name in names.split():
                    row[name] = None
        if images and row["gps_us"] is not None:
            row["gps_delta_us"] = ((row["gps_us"]-row["camera_us"]+2**31) % 2**32)-2**31
        return row, data[8+META.size:] if images else None

    def capture(self, progress):
        token = self.call(SNAP)
        pieces = []
        for i in range(32):
            for _ in range(25):
                try:
                    part = self.call(READ, token+bytes([i]))
                    if len(part) != BLOCK:
                        raise ValueError("图像块长度错误")
                    pieces.append(part)
                    break
                except Rejected as exc:
                    if exc.code != 4:
                        raise
                    time.sleep(.03)
            else:
                raise TimeoutError("等待相机帧超时")
            progress(i+1)
        return b"".join(pieces)
