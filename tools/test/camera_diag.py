"""Read TC377 camera counters and optionally run temporary standby comparisons.

Run with pyserial installed: python tools/test/camera_diag.py COM10 --seconds 30
Add --compare to alternate normal, LCD paused, both, quiet CPU1, normal.
Command 18 takes one mode byte and appends mode, LCD frames, LCD errors and
CPU1 loops to the diagnostic snapshot. Commands 18/19 renew the 2 s lease.
--memory compares DSPR1, DLMU1 and DLMU2 with unchanged LCD and polling.
Command 19 uses bits 3:2 for bank (0..2), bits 1:0 for the same load flags.
Its extra fields are the last completed DMA ring base, R0D/R0E, R72,
and R05/RCD. Register pairs have context A in the low 16 bits.
--lcd compares the legacy path, FIFO, FV scheduling and 15/10/5 Hz caps.
--lcd-hz 10 runs just the scheduled 10 Hz test, then restores 15 Hz.
--preview reads command 21, counting completed LCD camera-page refreshes
by image state. The reported age is at composition, not transmission end.
Command 20: bits 5:4 = 0/1/2 for 15/5/10 Hz, 6 disables FV scheduling,
7 selects single-pixel transfers. The low nibble must be zero.
Use the camera page in standby and close other serial clients first. SV command
17 takes an empty payload and returns 25 little-endian uint32 fields after the
status byte. Counters start at boot. Times are wrapping board microseconds.

Each failed attempt is counted once, in priority order:
  timeout_low/high  FV level at timeout after arming (not proof of a stuck pin)
  dma_lost          DMA request lost on a completed frame
  counter           DMA remaining count disagrees with destination offset
  length            unsupported sample count after all other checks passed
lost_events includes simultaneous timeouts. short_one/long_one are subsets of
length relative to the last valid raw count. bad_flags retains the last error:
1 timeout, 2 request lost, 4 counter mismatch, 8 unsupported length, 16 FV high.
32 TRL already set before the drain delay, 64 ERU0 source overrun.
bad_elapsed_us includes time waiting for FV. max_gap_us spans successful frames.
No attempts can also mean capture was never armed. Check status and good_us.
"""
import argparse
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sky_vision"))
import link

FIELDS = """version now_us status chip_id good drops good_us raw
timeout_low timeout_high dma_lost counter length lost_events
streak max_streak max_gap_us good_raw bad_us bad_raw bad_remaining
bad_flags bad_elapsed_us short_one long_one""".split()


def read_diag(dev):
    data = dev.call(17)
    row = dict(zip(FIELDS, struct.unpack("<25I", data)))
    if row["version"] != 1:
        raise ValueError("Unknown camera diagnostic version")
    return row


def test_snapshot(dev, mode, memory=False):
    fields = FIELDS + ["mode", "lcd_frames", "lcd_errors", "loops"]
    if memory:
        fields += ["dma_base", "read_mode_ab", "pixel_control", "hblank_ab"]
    data = dev.call(19 if memory else 18, bytes([mode]))
    row = dict(zip(fields, struct.unpack(f"<{len(fields)}I", data)))
    if row["version"] != 1 or row["mode"] != mode:
        raise ValueError("Camera test mode was not applied")
    return row


def check_bank(row):
    base = row["dma_base"]
    start, size = [(0x60000000, 0x3C000), (0xB0010000, 0x10000),
                   (0xB0020000, 0x10000)][row["mode"] >> 2]
    if base % 32768 or not start <= base <= start + size - 32768:
        raise RuntimeError(f"Unexpected completed DMA ring 0x{base:08X}")


def report(first, last):
    delta = {k: (last[k] - first[k]) & 0xffffffff for k in FIELDS}
    total = delta["good"] + delta["drops"]
    dt = delta["now_us"] / 1e6
    if not dt or dt > 60 or sum(delta[k] for k in FIELDS[8:13]) != delta["drops"]:
        raise ValueError("Inconsistent sample or board reset")
    loss = f'{delta["drops"]/total:.2%}' if total else "no attempts"
    counts = " ".join(f"{k}={delta[k]}" for k in FIELDS[8:14]+FIELDS[23:])
    print(f'{dt:.2f}s attempts/s={total/dt:.2f} fps={delta["good"]/dt:.2f} drops={delta["drops"]} '
          f'loss={loss} {counts}', flush=True)


def compare(dev, seconds, memory=False):
    names = ["normal", "LCD paused", "quiet CPU1", "LCD paused + quiet CPU1"]
    modes = (0, 4, 8, 0, 8, 4, 0) if memory else (0, 1, 3, 2, 0)
    try:
        for mode in modes:
            test_snapshot(dev, mode, memory)
            time.sleep(.5)  # exclude transitions and the last in-flight frame
            first = last = test_snapshot(dev, mode, memory)
            if memory:
                check_bank(first)
                print(["DSPR1", "DLMU1", "DLMU2"][mode >> 2],
                      f'base={first["dma_base"]:#010x} read_modes={first["read_mode_ab"]:#010x} '
                      f'R72={first["pixel_control"]:#06x} hblank={first["hblank_ab"]:#010x}', flush=True)
            else:
                print(names[mode], flush=True)
            for _ in range(seconds * 2):
                time.sleep(.5)
                row = test_snapshot(dev, mode, memory)
                if memory:
                    check_bank(row)
                if (row["now_us"]-last["now_us"]) % 2**32 >= 2000000:
                    raise RuntimeError("Test lease expired during sample")
                last = row
            dt = ((last["now_us"]-first["now_us"]) % 2**32) / 1e6
            lcd = (last["lcd_frames"]-first["lcd_frames"]) % 2**32
            loops = (last["loops"]-first["loops"]) % 2**32
            if last["lcd_errors"] or bool(lcd) == bool(mode & 1):
                raise RuntimeError("Unexpected LCD activity or LCD error")
            report(first, last)
            print(f'LCD={lcd/dt:.2f}/s loops={loops/dt:.0f}/s '
                  f'good={(last["good"]-first["good"]) % 2**32} '
                  f'last_bad_us={last["bad_us"]} raw={last["bad_raw"]} '
                  f'flags={last["bad_flags"]}', flush=True)
    finally:
        test_snapshot(dev, 0, memory)
        if memory:
            time.sleep(.25)
            check_bank(test_snapshot(dev, 0, True))


LCD_FIELDS = FIELDS + ["mode", "lcd_frames", "lcd_errors", "loops", "dma_base",
                       "read_mode_ab", "pixel_control", "hblank_ab", "fv_period_us",
                       "fv_high_us", "deferred_lines"]


def preview_snapshot(dev):
    """Read completed camera-page updates, without changing the test lease."""
    fields = LCD_FIELDS + ["live", "held", "expired", "missing", "preview_seq", "preview_age_us"]
    row = dict(zip(fields, struct.unpack("<42I", dev.call(21))))
    if row["version"] != 1:
        raise ValueError("Unknown camera diagnostic version")
    return row


def lcd_snapshot(dev, hz=15, scheduled=True, fifo=True):
    mode = {15: 0, 10: 32, 5: 16}[hz] | (0 if scheduled else 64) | (0 if fifo else 128)
    fields = LCD_FIELDS
    row = dict(zip(fields, struct.unpack("<36I", dev.call(20, bytes([mode])))))
    if row["mode"] != mode or row["version"] != 1 or row["lcd_errors"]:
        raise RuntimeError(f"LCD test failed: {row}")
    return row


def compare_lcd(dev, seconds, rate=None):
    phases = [(15,False,False), (15,False,True), (15,True,False),
              (15,True,True), (10,True,True), (5,True,True), (15,True,True)]
    if rate is not None:
        phases = [(rate,True,True)]
    try:
        for hz, sched, fifo in phases:
            args = (hz, sched, fifo)
            lcd_snapshot(dev, *args)
            time.sleep(.55)
            first = last = lcd_snapshot(dev, *args)
            for _ in range(seconds*2):
                time.sleep(.5)
                row = lcd_snapshot(dev, *args)
                if (row["now_us"]-last["now_us"]) % 2**32 >= 2000000:
                    raise RuntimeError("Test lease expired during sample")
                last = row
            dt = ((last["now_us"]-first["now_us"]) % 2**32) / 1e6
            lcd = (last["lcd_frames"]-first["lcd_frames"]) % 2**32
            if not lcd or lcd > hz*dt+1:
                raise RuntimeError("LCD refresh outside expected range")
            print(f'{hz}Hz scheduled={sched} FIFO={fifo} LCD={lcd/dt:.2f}/s '
                  f'FV={last["fv_high_us"]}/{last["fv_period_us"]}us '
                  f'defers={(last["deferred_lines"]-first["deferred_lines"]) % 2**32}')
            report(first, last)
    finally:
        lcd_snapshot(dev)


def main():
    import serial
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--compare", action="store_true")
    group.add_argument("--memory", action="store_true")
    group.add_argument("--lcd", action="store_true")
    group.add_argument("--lcd-hz", type=int, choices=(5,10,15))
    group.add_argument("--preview", action="store_true")
    parser.add_argument("--seconds", type=int, choices=range(1, 56), default=15)
    args = parser.parse_args()
    with serial.Serial(args.port, 921600, timeout=.015, write_timeout=.6) as port:
        dev = link.Device(port)
        info = dev.info()
        if not info.allowed:
            raise RuntimeError("Select the camera page in standby with the motor idle")
        if (args.compare or args.memory or args.lcd or args.lcd_hz or args.preview) and (info.page != 1 or info.replay):
            raise RuntimeError("Exit replay and select camera preview before a comparison")
        if args.preview:
            first = preview_snapshot(dev)
            for _ in range(args.seconds):
                time.sleep(1)
                last = preview_snapshot(dev)
            report(first, last)
            keys = ("lcd_frames", "live", "held", "expired", "missing", "lcd_errors")
            counts = {k: (last[k]-first[k]) % 2**32 for k in keys}
            print(counts, "preview_seq", last["preview_seq"], "age_us", last["preview_age_us"])
            if not counts["lcd_frames"] or sum(counts[k] for k in keys[1:5]) != counts["lcd_frames"]:
                raise RuntimeError("No continuous camera-page measurement")
            return
        if args.lcd or args.lcd_hz:
            compare_lcd(dev, args.seconds, args.lcd_hz)
            return
        if args.compare or args.memory:
            compare(dev, args.seconds, args.memory)
            return
        first = prev = read_diag(dev)
        print(first, flush=True)
        for _ in range(args.seconds):
            time.sleep(1)
            last = read_diag(dev)
            report(prev, last)
            prev = last
        print(last)
        print("Total", end=" ")
        report(first, last)


if __name__ == "__main__":
    main()
