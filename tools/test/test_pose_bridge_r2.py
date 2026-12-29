"""Round-two TC377 map command tests via host-only C bridge (no GUI or COM port)."""
from ctypes import CDLL, create_string_buffer
from pathlib import Path
import binascii
import struct
import sys

ROOT = Path(__file__).resolve().parents[2]
board = CDLL(str(ROOT / ".skybuild" / "bridge-r2.dll"))
seq = 0
header = struct.Struct("<7I4i3I4i6I")
command = struct.Struct("<BBHI")

def call(op, payload=b"", status=0):
    global seq
    seq = (seq+1)%256
    body = struct.pack("<2sBBH", b"SV",op,seq,len(payload)) + payload
    packet = body + struct.pack("<H",binascii.crc_hqx(body,65535))
    reply = create_string_buffer(16000)
    n = board.exchange(packet,len(packet),reply)
    raw = reply.raw[:n]
    assert raw[:4] == b"SV"+bytes([op|128,seq]), raw
    size = struct.unpack_from("<H",raw,4)[0]
    assert n == size+8 and binascii.crc_hqx(raw[:-2],65535)==struct.unpack("<H",raw[-2:])[0]
    assert raw[6]==status, (op, raw[6], status)
    return raw[7:-2]

def map2():
    return header.unpack_from(call(16))

board.init_board()
call(1)
board.press(8)
board.press(1)
board.press(4)
board.survey_fix(100,0)
board.survey_park(0)
h=map2()
assert h[2]&1, "standby alone remains an edit permission"
call(16,command.pack(1,0,1,h[1]),1)
assert map2()[6]==0
board.survey_park(1)
h=map2()
call(16,command.pack(1,0,1,h[1]))
assert map2()[3]==1
board.survey_fix(101,0)
board.survey_park(0)
assert map2()[3]!=1 and map2()[6]==0
board.survey_park(1)
h=map2()
call(16,command.pack(1,0,1,h[1]))
for i in range(102,112):
    board.survey_fix(i,0)
h=map2()
assert h[6]==1 and h[3]==2
assert struct.unpack_from("<I",call(15))[0]==1, "legacy map read remains available"
board.survey_park(0)
h=map2()
call(16,command.pack(2,0,0,h[1]))
assert map2()[6]==0, "clear remains available in standby without GPS rest"
board.simulate(0,1)
h=map2()
call(16,command.pack(1,0,1,h[1]),2)
print("PASS: map v2 standby is not rest; loss aborts capture; confirmed rest acquires; v1 read; idle clear; run lock")
