"""Run from repository root with the MinGW test DLL built per README."""
from ctypes import CDLL, c_uint16, create_string_buffer
from link import Device, adjusted, packet, Rejected, SET, SAVE, CLEAR, INFO, DEFAULT, H, W, WRITE
from sky_vision import test_card

board = CDLL(".skybuild/bridge.dll")


class SerialMock:
    data = b""

    def write(self, raw):
        reply = create_string_buffer(W*H+128)
        n = board.exchange(raw,len(raw),reply)
        self.data = reply.raw[:n]

    @property
    def in_waiting(self):
        return min(17,len(self.data))

    def read(self,n):
        result, self.data = self.data[:n], self.data[n:]
        return result


def screen(raw):
    panel = (c_uint16*(W*H))()
    board.pixels(panel)
    assert list(panel) == [(g>>3)<<11 | (g>>2)<<5 | g>>3 for g in raw]


def rejects(code, action):
    try:
        action()
    except Rejected as ex:
        assert ex.code == code
    else:
        raise AssertionError("unexpected success")


board.init_board()
mock = SerialMock()
dev = Device(mock)
assert dev.info().params == DEFAULT
bad = bytearray(packet(SET, 99, bytes([0, 2])))
bad[-1] ^= 123
mock.write(bytes(bad))
assert not mock.data and dev.info().params == DEFAULT
rejects(1,lambda:dev.call(SET,bytes([0,3])))
rejects(3,lambda:dev.call(WRITE,b"AB\x02"+bytes(470)))
rejects(5,lambda:dev.capture(int))
rejects(5,lambda:dev.frame(1))
raw = test_card()
assert dev.upload(raw,int) == 1
screen(raw)
board.press(4)
assert dev.info().page == 5
board.press(1)
assert dev.info().params[0] == 1
dev.call(SET,bytes([1,57]))
dev.call(SET,bytes([2,155]))
screen(adjusted(raw,dev.info().params))
dev.call(SET,bytes([0,2]))
screen(adjusted(raw,dev.info().params))
p = dev.info().params
dev.call(SAVE,bytes(p))
dev.call(CLEAR)
board.simulate(1,0)
assert dev.capture(int) == bytes(range(256))*58+bytes(range(192))
pixels=bytes(range(256))*58+bytes(range(192))
assert dev.frame(0)[2]==pixels
assert dev.frame(1)[2]==bytes((pixels[j]+pixels[j+1]+pixels[j+188]+pixels[j+189]+2)//4 for j in range(0,W*H,2) if j//188%2==0)
assert dev.frame(2,128)[2]==bytes(255 if i%256>=128 else 0 for i in range(0,W*H,8))
rejects(1,lambda:dev.frame(3))
class DamagedFrame(SerialMock):
    def write(self, raw):
        super().write(raw)
        self.data = self.data[:-1] + bytes([self.data[-1]^1])

try:
    Device(DamagedFrame()).frame(0)
except ValueError as exc:
    assert "校验" in str(exc)
else:
    raise AssertionError("damaged frame accepted")
board.simulate(1,1)
rejects(2,lambda:dev.field())
rejects(2,lambda:dev.field(False))
rejects(2,lambda:dev.frame(1))
assert not dev.info().allowed
rejects(2,lambda:dev.upload(raw,int))
board.init_board()
assert dev.info().params == p
board.simulate(1,0)
record, raw = dev.field()
assert raw == pixels and record["lat_e7"] is None and record["camera_us"]
board.simulate_fix(1)
record, raw = dev.field()
assert record["lat_e7"] == -301234567 and record["lon_e7"] == 1201234567
assert record["yaw_cdeg"] == -123 and record["gps_delta_us"] < 0
assert record["speed_mm_s"] is None and record["motor_rpm"] is None
board.simulate_fix(0)
record, raw = dev.field(False)
assert raw is None and record["lat_e7"] is None
board.init_board()
print("PASS: TC377 synchronized raw frame, signed telemetry, stale GPS, standby lock")
print("PASS: serial CRC, lock, menu, persistence, camera, LCD 15040 pixels x 3 modes")

from survey import COMMAND, REGION, decode, decode_regions
import struct
dev.info()
board.press(8)
board.press(1)
board.press(4)
assert dev.info().page == 8
board.survey_fix(100,0)
board.press(2)
board.press(1)
for i in range(1,11):
    board.survey_fix(100+i,0)
fields, points = decode(dev.call(15))
assert points == [(1,0,0)] and fields[7] != 0
h,r=decode_regions(dev.call(16))
assert h[0]==2 and h[6]==1 and r[0][7]==1 and r[0][8]==0
old_rev=h[1]
response=dev.call(16,COMMAND.pack(5,0,0,old_rev))
assert decode_regions(response)[0][3]==1
for i in range(11,21):
    board.survey_fix(100+i,100)
h,r=decode_regions(dev.call(16))
assert h[1]!=old_rev and r[0][8]==1
rejects(1,lambda:dev.call(16,COMMAND.pack(6,0,0,old_rev)))
archive=COMMAND.pack(11,len(r),0,h[1])+struct.pack("<2i",*h[7:9])+b"".join(REGION.pack(*q) for q in r)
h2,r2=decode_regions(dev.call(16,archive))
assert r2==r and h2[1]!=h[1]
fields,points=decode(dev.call(15))
clear_map = struct.pack("<BBI",2,0,fields[1])
board.simulate(0,1)
assert decode(dev.call(15))[0][2] == 0
rejects(2, lambda:dev.call(15,clear_map))
board.simulate(0,0)
rejects(1,lambda:dev.call(16,archive))
board.press(4)
for _ in range(5):
    board.press(2)
board.press(4)
assert decode(dev.call(15))[1] == points
board.press(4)
fields,points = decode(dev.call(15))
assert not points and fields[7:9] == (0,0)
rejects(1,lambda:dev.call(15,clear_map))
board.init_board()
board.simulate(1,0)
print("PASS: LCD map keys, RAM reset, stale revision and run lock")
