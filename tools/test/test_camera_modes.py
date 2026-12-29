"""Run against the host vision_bridge DLL. No serial port required."""
import ctypes as ct
import sys
from unittest.mock import patch

import camera_diag as diag


class MockPort:
    data = b""

    def write(self, raw):
        reply = ct.create_string_buffer(15200)
        n = board.exchange(raw, len(raw), reply)
        assert n > 0
        self.data = reply.raw[:n]

    @property
    def in_waiting(self):
        return len(self.data)

    def read(self, n):
        data, self.data = self.data[:n], self.data[n:]
        return data


def rejected(payload, code, op=18):
    try:
        dev.call(op, payload)
    except diag.link.Rejected as exc:
        assert exc.code == code
    else:
        raise AssertionError("unexpected mode accepted")


if __name__ == "__main__":
    board = ct.CDLL(sys.argv[1])
    board.init_board()
    board.simulate(1, 0)
    dev = diag.link.Device(MockPort())
    assert dev.info().allowed
    preview = diag.preview_snapshot(dev)
    assert preview["version"] == 1 and not preview["lcd_errors"]
    rejected(b"\x01", 1, 21)
    with patch.object(diag.time, "sleep", lambda t: board.camera_test_advance(int(t*1e6))):
        diag.compare(dev, 2)
        diag.compare(dev, 2, memory=True)
    test = diag.test_snapshot
    for hz in (5,10,15):
        for scheduled in (False,True):
            for fifo in (False,True):
                row = diag.lcd_snapshot(dev,hz,scheduled,fifo)
                assert board.camera_requested_bank() == 0
                assert board.camera_test_advance(100000) == row["mode"]
    diag.lcd_snapshot(dev,5,False,False)
    assert board.camera_test_advance(2000000) == 0
    for payload in (b"", b"\x01", b"\x30", b"\x00\x00"):
        rejected(payload, 1, 20)
    # A command response can still describe the frame from the old ring.
    assert test(dev, 4, True)["dma_base"] == 0x60008000
    for mode in range(12):
        test(dev, mode, True)
        assert board.camera_requested_bank() == mode >> 2
        diag.check_bank(test(dev, mode, True))
    assert board.camera_test_advance(2000000) == 0
    assert board.camera_requested_bank() == 0
    for payload in (b"", b"\x0c", b"\xff", b"\x04\x00"):
        rejected(payload, 1, 19)
    for base in (0x90010000, 0xB0020000, 0xB0010001):
        try:
            diag.check_bank(dict(mode=4, dma_base=base))
        except RuntimeError:
            pass
        else:
            raise AssertionError("Invalid DMA address accepted")
    test(dev, 1)
    assert diag.read_diag(dev)["version"] == 1
    assert board.camera_test_advance(1000000) == 1
    assert board.camera_test_advance(1000000) == 0
    test(dev, 3)
    rejected(b"\x04", 1)
    assert board.camera_test_advance(0) == 0
    rejected(b"", 1)
    rejected(b"\x01\x02", 1)
    test(dev, 10, True)
    board.simulate(1, 1)
    rejected(b"\x10", 2, 20)
    rejected(b"\x04", 2, 19)
    assert board.camera_requested_bank() == 0
    rejected(b"\x01", 2)
    assert board.camera_test_advance(0) == 0
    board.simulate(1, 0)
    for fmt in range(3):
        test(dev, 1)
        assert len(dev.frame(fmt)[2]) == diag.link.SIZES[fmt]
        assert board.camera_test_advance(0) == 0
    print("Camera mode tests passed")
