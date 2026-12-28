import ctypes
from pathlib import Path
from threading import Lock

CASCADE = bytes([1,2,150,9,80,14,114,125])
_default = bytes([1,0,128,6,80,25,165,115])
_lock = Lock()
_native = ctypes.CDLL(str(Path(__file__).with_name("sky_cones.dll").resolve()))
_run = _native.detect_cones
_run.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_void_p]
_run.restype = ctypes.c_int


def valid(p):
    return (len(p)==8 and p[0]<=1 and p[1]<=2 and 1<=p[2]<=254 and
            4<=p[3]<=70 and p[3]<=p[4]<=80 and 10<=p[5]<=200 and
            p[5]<=p[6]<=220 and 90<=p[7]<=240)


def detect(raw, params):
    if len(raw)!=15040 or not valid(params):
        raise ValueError("图像或锥桶参数无效")
    out = ctypes.create_string_buffer(32)
    with _lock:
        n = _run(raw,bytes(params),out)
    return [tuple(out.raw[i:i+4]) for i in range(0,n*4,4)]
