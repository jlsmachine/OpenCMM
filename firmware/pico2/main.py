# Copyright (C) 2026 JLS Machine LLC
# SPDX-License-Identifier: GPL-3.0-or-later
#
# OpenCMM RP2350 (Raspberry Pi Pico 2) Metrology Firmware v2.0
# - 4x Gray-code PIO quadrature decoder (32-instruction exact fit -> origin=0)
# - Zero chatter drift, zero sm.exec() injection while running, atomic RX FIFO snapshots
# - Hard IRQ (hard=True) 3-axis simultaneous probe latching with zero heap allocation
# - Release-gated probe re-arming + bounded non-blocking USB CDC command parser

from array import array
import machine
import micropython
import rp2
from machine import Pin
import sys
import time
import uselect

# Disable Ctrl-C (0x03) over USB serial so stray bytes never drop firmware into REPL.
micropython.kbd_intr(-1)
micropython.alloc_emergency_exception_buf(128)

# Bias counter at +2^29 (536,870,912) so counts within +/-536M (+/-268 m at 0.5 um/count)
# stay strictly within MicroPython's 31-bit small-int range [0, 0x3FFFFFFF].
# This guarantees zero heap allocation inside the hard=True probe IRQ.
COUNT_BIAS = 0x20000000
MAX_CMD_LEN = 128
MAX_RX_BYTES_PER_TICK = 64
HIT_RING_SIZE = 16
HIT_RING_MASK = HIT_RING_SIZE - 1
PROBE_REFRACTORY_MS = 60
PROBE_RELEASE_DEBOUNCE_MS = 20


# --- True 4-State Gray-Code 4x PIO Quadrature Decoder ---
# Exact 32-instruction program so rp2.PIO(0) always loads it at instruction address 0,
# allowing position-independent 16-entry jump-table dispatch via mov(pc, isr).
# Pin convention: in_base = Pin(A) (bit 0), in_base + 1 = Pin(B) (bit 1).
# Forward (+1) Gray cycle for (B, A): 00 -> 01 -> 11 -> 10 -> 00
# Backward (-1) Gray cycle for (B, A): 00 -> 10 -> 11 -> 01 -> 00
# Matches original A-rising sign convention: B=0 -> +1, B=1 -> -1.
@rp2.asm_pio(
    in_shiftdir=rp2.PIO.SHIFT_LEFT,
    out_shiftdir=rp2.PIO.SHIFT_RIGHT,
    autopush=False,
    autopull=False,
)
def quadrature_4x():
    # 16-entry jump table at exact PIO addresses 0..15.
    # Index = (old_B << 3) | (old_A << 2) | (new_B << 1) | new_A
    jmp("delta0")     # 00: 00 -> 00 (no change)
    jmp("increment")  # 01: 00 -> 01 (A rose, B=0 -> +1)
    jmp("decrement")  # 02: 00 -> 10 (B rose, A=0 -> -1)
    jmp("delta0")     # 03: 00 -> 11 (invalid 2-bit jump)
    jmp("decrement")  # 04: 01 -> 00 (A fell, B=0 -> -1)
    jmp("delta0")     # 05: 01 -> 01 (no change)
    jmp("delta0")     # 06: 01 -> 10 (invalid 2-bit jump)
    jmp("increment")  # 07: 01 -> 11 (B rose, A=1 -> +1)
    jmp("increment")  # 08: 10 -> 00 (B fell, A=0 -> +1)
    jmp("delta0")     # 09: 10 -> 01 (invalid 2-bit jump)
    jmp("delta0")     # 10: 10 -> 10 (no change)
    jmp("decrement")  # 11: 10 -> 11 (A rose, B=1 -> -1)
    jmp("delta0")     # 12: 11 -> 00 (invalid 2-bit jump)
    jmp("decrement")  # 13: 11 -> 01 (B fell, A=1 -> -1)
    jmp("increment")  # 14: 11 -> 10 (A fell, B=1 -> +1)
    jmp("delta0")     # 15: 11 -> 11 (no change)

    # 16..17: Y = Y - 1
    label("decrement")
    jmp(y_dec, "delta0")
    jmp("delta0")

    # 18..20: Y = Y + 1 (invert -> dec -> invert; never observed because snapshot is in delta0)
    label("increment")
    mov(y, invert(y))
    jmp(y_dec, "inc_done")
    label("inc_done")
    mov(y, invert(y))

    # 21..27: Atomic snapshot + 4x state sample & dispatch
    label("delta0")
    wrap_target()
    mov(isr, y)        # 21: Atomic snapshot of clean Y counter
    push(noblock)      # 22: Non-blocking publish to 4-deep RX FIFO (never stalls encoder)
    mov(isr, null)     # 23: Clear ISR
    in_(osr, 2)        # 24: Shift previous 2-bit pin state into ISR[1:0]
    in_(pins, 2)       # 25: Shift live (B, A) into ISR[1:0] -> ISR[3:0] = 0..15
    mov(osr, isr)      # 26: Save live (B, A) in OSR[1:0] for next cycle
    mov(pc, isr)       # 27: Dispatch into jump table [0..15]
    wrap()

    # 28..31: Pad to exact 32 instructions so PIO0 loader guarantees offset == 0
    nop()
    nop()
    nop()
    nop()


# Clear PIO0 instruction memory cleanly before loading our 32-instruction program.
rp2.PIO(0).remove_program()

# Configure X (Pins 2,3), Y (Pins 6,7), Z (Pins 10,11)
for pin_a, pin_b in ((2, 3), (6, 7), (10, 11)):
    Pin(pin_a, Pin.IN, Pin.PULL_UP)
    Pin(pin_b, Pin.IN, Pin.PULL_UP)

sm_x = rp2.StateMachine(0, quadrature_4x, in_base=Pin(2))
sm_y = rp2.StateMachine(1, quadrature_4x, in_base=Pin(6))
sm_z = rp2.StateMachine(2, quadrature_4x, in_base=Pin(10))


def _init_sm(sm):
    sm.active(0)
    # Load Y = COUNT_BIAS via TX FIFO (no 5-bit set immediate limit)
    sm.put(COUNT_BIAS)
    sm.exec("pull()")
    sm.exec("mov(y, osr)")
    # Seed OSR[1:0] with current live (B, A) pins so boot causes zero spurious counts
    sm.exec("mov(isr, null)")
    sm.exec("in_(pins, 2)")
    sm.exec("mov(osr, isr)")
    sm.exec("mov(isr, null)")
    sm.active(1)


_init_sm(sm_x)
_init_sm(sm_y)
_init_sm(sm_z)

# Software zero offsets (never inject sm.exec into active state machines!)
zero_x = 0
zero_y = 0
zero_z = 0


def read_raw_triple():
    """Simultaneously latch and return signed (x, y, z) counts from all 3 PIO SMs.

    Each SM has a 4-word RX FIFO continuously topped up every ~70 ns.
    Popping slot 0 on all three SMs back-to-back opens slot 3 on all three
    nearly simultaneously (~10 us skew), causing all three SMs to latch a fresh
    atomic snapshot T1. Flushing slots 1..3 and reading slot 4 returns T1.
    Never calls sm.exec() and performs zero heap allocation when counts are
    within +/-536M of COUNT_BIAS.
    """
    _ = sm_x.get()
    _ = sm_y.get()
    _ = sm_z.get()

    _ = sm_x.get()
    _ = sm_x.get()
    _ = sm_x.get()
    rx = sm_x.get() - COUNT_BIAS - zero_x

    _ = sm_y.get()
    _ = sm_y.get()
    _ = sm_y.get()
    ry = sm_y.get() - COUNT_BIAS - zero_y

    _ = sm_z.get()
    _ = sm_z.get()
    _ = sm_z.get()
    rz = sm_z.get() - COUNT_BIAS - zero_z

    return rx, ry, rz


# Pre-allocated lock-free SPSC ring buffer for hard-IRQ latched probe hits
hit_ring_x = array("i", [0] * HIT_RING_SIZE)
hit_ring_y = array("i", [0] * HIT_RING_SIZE)
hit_ring_z = array("i", [0] * HIT_RING_SIZE)
hit_ring_id = array("i", [0] * HIT_RING_SIZE)
hit_head = 0
hit_tail = 0
hit_counter = 0
hit_dropped = 0

# Probe state: requires full release (pin == 0 for PROBE_RELEASE_DEBOUNCE_MS) before re-arming
probe = Pin(14, Pin.IN, Pin.PULL_UP)
probe_armed = (probe.value() == 0)
last_hit_ticks = time.ticks_add(time.ticks_ms(), -PROBE_REFRACTORY_MS)
probe_release_start = 0
probe_releasing = False


def probe_hit_handler(pin):
    global hit_head, hit_counter, hit_dropped, last_hit_ticks, probe_armed
    if not probe_armed:
        return
    if pin.value() != 1:
        return
    now = time.ticks_ms()
    if time.ticks_diff(now, last_hit_ticks) < PROBE_REFRACTORY_MS:
        return

    # Latch all 3 axes immediately inside hard IRQ (zero heap allocation!)
    _ = sm_x.get()
    _ = sm_y.get()
    _ = sm_z.get()

    _ = sm_x.get()
    _ = sm_x.get()
    _ = sm_x.get()
    rx = sm_x.get() - COUNT_BIAS - zero_x

    _ = sm_y.get()
    _ = sm_y.get()
    _ = sm_y.get()
    ry = sm_y.get() - COUNT_BIAS - zero_y

    _ = sm_z.get()
    _ = sm_z.get()
    _ = sm_z.get()
    rz = sm_z.get() - COUNT_BIAS - zero_z

    probe_armed = False
    last_hit_ticks = now

    next_head = (hit_head + 1) & HIT_RING_MASK
    if next_head == hit_tail:
        hit_dropped += 1
        return

    hit_counter += 1
    hit_ring_x[hit_head] = rx
    hit_ring_y[hit_head] = ry
    hit_ring_z[hit_head] = rz
    hit_ring_id[hit_head] = hit_counter
    hit_head = next_head


probe.irq(trigger=Pin.IRQ_RISING, handler=probe_hit_handler, hard=True)

poll_obj = uselect.poll()
poll_obj.register(sys.stdin, uselect.POLLIN)

stream_enabled = True
last_stream_time = time.ticks_ms()
cmd_buf = bytearray()
cmd_overflow = False

# Announce boot banner so host HAL resets hit deduplication state on firmware reboot
sys.stdout.write('{"type":"boot","fw":"OpenCMM-Pico2","ver":"2.0","quadrature":"4x"}\n')

while True:
    now = time.ticks_ms()

    # 1. Re-arm probe only after sustained release (prevents bounce/hold double hits)
    if not probe_armed:
        if probe.value() == 0:
            if not probe_releasing:
                probe_releasing = True
                probe_release_start = now
            elif time.ticks_diff(now, probe_release_start) >= PROBE_RELEASE_DEBOUNCE_MS:
                probe_releasing = False
                probe_armed = True
        else:
            probe_releasing = False

    # 2. Drain bounded USB serial commands without blocking
    rx_count = 0
    while rx_count < MAX_RX_BYTES_PER_TICK and poll_obj.poll(0):
        ch = sys.stdin.read(1)
        if not ch:
            break
        rx_count += 1
        if ch == "\n" or ch == "\r":
            if cmd_overflow:
                cmd_overflow = False
                cmd_buf = bytearray()
            elif cmd_buf:
                cmd = cmd_buf.decode("utf-8", "ignore").strip().upper()
                cmd_buf = bytearray()
                if cmd == "PING":
                    sys.stdout.write('{"type":"pong"}\n')
                elif cmd == "STREAM_ON":
                    stream_enabled = True
                    sys.stdout.write('{"type":"ack","cmd":"STREAM_ON"}\n')
                elif cmd == "STREAM_OFF":
                    stream_enabled = False
                    sys.stdout.write('{"type":"ack","cmd":"STREAM_OFF"}\n')
                elif cmd == "STATUS":
                    rx, ry, rz = read_raw_triple()
                    sys.stdout.write(
                        '{"type":"status","fw":"2.0","quadrature":"4x","stream":%d,'
                        '"armed":%d,"hits":%d,"dropped":%d,"x":%d,"y":%d,"z":%d}\n'
                        % (1 if stream_enabled else 0, 1 if probe_armed else 0, hit_counter, hit_dropped, rx, ry, rz)
                    )
                elif cmd == "ZERO" or cmd == "Z":
                    # Software zeroing only — atomically update offsets with IRQs masked,
                    # and never inject sm.exec() into live PIO SMs.
                    irq_state = machine.disable_irq()
                    try:
                        rx, ry, rz = read_raw_triple()
                        zero_x += rx
                        zero_y += ry
                        zero_z += rz
                    finally:
                        machine.enable_irq(irq_state)
                    sys.stdout.write('{"type":"ack","cmd":"ZERO"}\n')
        else:
            if not cmd_overflow:
                if len(cmd_buf) < MAX_CMD_LEN:
                    cmd_buf.append(ord(ch) & 0x7F)
                else:
                    cmd_overflow = True
                    cmd_buf = bytearray()

    # 3. Drain all hard-IRQ latched probe hits immediately
    while hit_tail != hit_head:
        hx = hit_ring_x[hit_tail]
        hy = hit_ring_y[hit_tail]
        hz = hit_ring_z[hit_tail]
        hid = hit_ring_id[hit_tail]
        hit_tail = (hit_tail + 1) & HIT_RING_MASK
        sys.stdout.write(
            '{"type":"hit","event":"hit","id":%d,"x":%d,"y":%d,"z":%d,"probe":1}\n'
            % (hid, hx, hy, hz)
        )

    # 4. Autonomous ~60Hz DRO Stream
    if stream_enabled and time.ticks_diff(now, last_stream_time) >= 16:
        rx, ry, rz = read_raw_triple()
        p_val = probe.value()
        sys.stdout.write(
            '{"type":"dro","x":%d,"y":%d,"z":%d,"probe":%d}\n'
            % (rx, ry, rz, p_val)
        )
        last_stream_time = now

    time.sleep_ms(1)
