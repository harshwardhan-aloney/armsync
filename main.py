# ArmSync v4.3 - ESP32 MicroPython 1.29 Firmware (save on ESP32 as main.py)
# Matches host controllers armsync_v4.py (v4.3) and armsync1.py (Calibration GUI).
#
# Hardware Pinout (50 Hz PWM):
#   GPIO 13 -> Base     (SG90)  default safe range:  25.0 .. 155.0 deg (Home  90.0)
#   GPIO 14 -> Shoulder (MG90S) default safe range: 100.0 .. 170.0 deg (Home 165.0)
#   GPIO 27 -> Elbow    (MG90S) default safe range:  85.0 .. 165.0 deg (Home  90.0)
#   GPIO 26 -> Gripper  (SG90)  default safe range: 137.0 .. 156.0 deg (Home 140.0)
#
# Transports:
#   - Wi-Fi SoftAP "RobotArm-ESP32" / UDP 192.168.4.1:4210 (raw binary packets)
#   - USB Serial 115200 baud ("#<hex>\n" RX, "!<hex>\n" TX)

import json
import network
import socket
import struct
import sys
import time
from machine import Pin, PWM

try:
    import uselect
except ImportError:
    import select as uselect

try:
    import ubinascii as binascii
except ImportError:
    import binascii

# ----------------------------- Configuration -----------------------------
SSID = "RobotArm-ESP32"
PASSWORD = "password123"
UDP_PORT = 4210
CFG_FILE = "armsync_cfg.json"

PINS = (13, 14, 27, 26)
ABS_MIN_TDEG = 50       # 5.0 deg absolute mechanical safety floor
ABS_MAX_TDEG = 1750     # 175.0 deg absolute mechanical safety ceiling
MIN_US = 600
MAX_US = 2400

DEFAULT_HOME_TDEG = [900, 1650, 900, 1400]
DEFAULT_LO_TDEG = [250, 1000, 850, 1370]
DEFAULT_HI_TDEG = [1550, 1700, 1650, 1560]
DEFAULT_COOL_MASK = 0b1001  # Base (bit 0) & Gripper (bit 3) use fast 1.2s auto-cool

LOOP_MS = 20                # 50 Hz deterministic control loop
MAX_STEP_TDEG = 17          # 1.7 deg per 20 ms tick = 85.0 deg/s speed ceiling
STAGGER_MS = 80             # 80 ms staggered servo wakeup to curb inrush spikes
COOL_FAST_MS = 1200         # 1.2 s auto-cool for fast-cool joints (Base/Gripper)
COOL_SLOW_MS = 6000         # 6.0 s auto-cool for load-bearing joints (Shoulder/Elbow)
HOME_COOL_MS = 1200         # 1.2 s settle before auto-cool after CMD_HOME
SESSION_GAP_MS = 1000       # Reset 8-bit seq tracking after 1 s quiet
MAX_SER_LINE = 128

# ----------------------------- Protocol (v4.3) ---------------------------
MAGIC_RX = b"\xAA\x55"
MAGIC_TX = b"\x55\xAA"

CMD_MOVE = 1
CMD_RAW = 2
CMD_RELAX = 3
CMD_HOME = 4
CMD_SET_CONFIG = 5
CMD_PING = 6

RAW_SKIP = 0xFFFF

MODE_COOL = 0
MODE_MOVE = 1
MODE_RAW = 2
MODE_HOME = 3


def clamp_int(val, lo, hi):
    return lo if val < lo else (hi if val > hi else val)


def ticks_add(base, delta):
    if hasattr(time, "ticks_add"):
        return time.ticks_add(base, delta)
    return base + delta


def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            if c & 0x80:
                c = ((c << 1) ^ 0x07) & 0xFF
            else:
                c = (c << 1) & 0xFF
    return c


def seq_newer_u8(a, b):
    return a != b and ((a - b) & 0xFF) < 128


def parse_packet(buf):
    """Parse 13-byte command or 30-byte config packet. Return (cmd, seq, payload) or None."""
    n = len(buf)
    if n == 13:
        if buf[:2] != MAGIC_RX or crc8(buf[2:12]) != buf[12]:
            return None
        cmd, seq, v0, v1, v2, v3 = struct.unpack("<BB4H", buf[2:12])
        if cmd not in (CMD_MOVE, CMD_RAW, CMD_RELAX, CMD_HOME, CMD_PING):
            return None
        return cmd, seq, (v0, v1, v2, v3)
    if n == 30:
        if buf[:2] != MAGIC_RX or crc8(buf[2:29]) != buf[29]:
            return None
        vals = struct.unpack("<BB12HB", buf[2:29])
        if vals[0] != CMD_SET_CONFIG:
            return None
        return CMD_SET_CONFIG, vals[1], (vals[2:6], vals[6:10], vals[10:14], vals[14] & 0x0F)
    return None


def pack_ack(cmd, seq, flags, angles_tdeg, drops):
    body = struct.pack(
        "<BBB4HB",
        cmd & 0xFF,
        seq & 0xFF,
        flags & 0xFF,
        clamp_int(int(angles_tdeg[0]), 0, 1800),
        clamp_int(int(angles_tdeg[1]), 0, 1800),
        clamp_int(int(angles_tdeg[2]), 0, 1800),
        clamp_int(int(angles_tdeg[3]), 0, 1800),
        drops & 0xFF,
    )
    return MAGIC_TX + body + bytes((crc8(body),))


def sanitize_config(home, lo, hi, cool_mask):
    s_home, s_lo, s_hi = [], [], []
    for i in range(4):
        a = clamp_int(int(lo[i]), ABS_MIN_TDEG, ABS_MAX_TDEG)
        b = clamp_int(int(hi[i]), ABS_MIN_TDEG, ABS_MAX_TDEG)
        if a > b:
            a, b = b, a
        h = clamp_int(int(home[i]), a, b)
        s_lo.append(a)
        s_hi.append(b)
        s_home.append(h)
    return s_home, s_lo, s_hi, int(cool_mask) & 0x0F


def load_config():
    cfg = {
        "home": list(DEFAULT_HOME_TDEG),
        "lo": list(DEFAULT_LO_TDEG),
        "hi": list(DEFAULT_HI_TDEG),
        "cool_mask": DEFAULT_COOL_MASK,
    }
    try:
        with open(CFG_FILE, "r") as f:
            saved = json.load(f)
        if isinstance(saved, dict):
            h, l, hi, m = sanitize_config(
                saved.get("home", cfg["home"]),
                saved.get("lo", cfg["lo"]),
                saved.get("hi", cfg["hi"]),
                saved.get("cool_mask", cfg["cool_mask"]),
            )
            cfg = {"home": h, "lo": l, "hi": hi, "cool_mask": m}
    except Exception:
        pass
    return cfg


def save_config(cfg):
    try:
        with open(CFG_FILE, "w") as f:
            json.dump(cfg, f)
        return True
    except Exception:
        return False


# ----------------------------- Servo Driver ------------------------------
class JointServo:
    def __init__(self, pin, lo_tdeg, hi_tdeg, home_tdeg, fast_cool):
        self.pwm = PWM(Pin(pin), freq=50, duty_u16=0)
        self.lo = lo_tdeg
        self.hi = hi_tdeg
        self.home = home_tdeg
        self.fast_cool = fast_cool
        self.cur = home_tdeg
        self.tgt = home_tdeg
        self.active = False
        self.pending_wake = False
        self.wake_at_ms = 0
        self.last_move_ms = 0
        self.last_duty = -1

    def set_bounds(self, lo_tdeg, hi_tdeg, home_tdeg, fast_cool):
        self.lo = lo_tdeg
        self.hi = hi_tdeg
        self.home = home_tdeg
        self.fast_cool = bool(fast_cool)
        self.cur = clamp_int(self.cur, ABS_MIN_TDEG, ABS_MAX_TDEG)
        self.tgt = clamp_int(self.tgt, self.lo, self.hi)

    def schedule_wake(self, now_ms, delay_ms):
        self.last_move_ms = now_ms
        if not self.active:
            target_wake = ticks_add(now_ms, delay_ms)
            if not self.pending_wake or time.ticks_diff(target_wake, self.wake_at_ms) < 0:
                self.wake_at_ms = target_wake
            self.pending_wake = True

    def relax(self):
        self.pwm.duty_u16(0)
        self.active = False
        self.pending_wake = False
        self.last_duty = -1

    def _write_pwm(self):
        us = MIN_US + (MAX_US - MIN_US) * (self.cur / 1800.0)
        duty = int(us * 65535.0 / 20000.0)
        if duty != self.last_duty:
            self.pwm.duty_u16(duty)
            self.last_duty = duty

    def tick(self, now_ms, homing_mode):
        if self.pending_wake and time.ticks_diff(now_ms, self.wake_at_ms) >= 0:
            self.pending_wake = False
            self.active = True
            self.last_duty = -1
            self.last_move_ms = now_ms

        if not self.active:
            return

        diff = self.tgt - self.cur
        if abs(diff) <= MAX_STEP_TDEG:
            self.cur = self.tgt
        elif diff > 0:
            self.cur += MAX_STEP_TDEG
        else:
            self.cur -= MAX_STEP_TDEG

        self._write_pwm()

        # Keep auto-cool timer alive while servo is actively slewing toward target
        if self.cur != self.tgt:
            self.last_move_ms = now_ms
            return

        cool_ms = HOME_COOL_MS if homing_mode else (COOL_FAST_MS if self.fast_cool else COOL_SLOW_MS)
        if time.ticks_diff(now_ms, self.last_move_ms) >= cool_ms:
            self.relax()


# ----------------------------- Controller --------------------------------
class ArmController:
    def __init__(self, cfg):
        self.cfg = cfg
        self.servos = [
            JointServo(
                PINS[i],
                cfg["lo"][i],
                cfg["hi"][i],
                cfg["home"][i],
                bool(cfg["cool_mask"] & (1 << i)),
            )
            for i in range(4)
        ]
        self.mode = MODE_COOL
        self.drops = 0
        self.last_seq = {"udp": -1, "usb": -1}
        self.last_rx_ms = {"udp": 0, "usb": 0}
        self.bad_since_good = {"udp": 0, "usb": 0}
        self.last_peer = None

    def active_mask(self):
        m = 0
        for i in range(4):
            if self.servos[i].active:
                m |= (1 << i)
        return m

    def current_angles(self):
        return (
            self.servos[0].cur,
            self.servos[1].cur,
            self.servos[2].cur,
            self.servos[3].cur,
        )

    def relax_all(self):
        for s in self.servos:
            s.relax()
        self.mode = MODE_COOL

    def _accept_seq(self, source, seq, now_ms, cmd, peer=None):
        prev = self.last_seq[source]
        quiet = time.ticks_diff(now_ms, self.last_rx_ms[source])
        peer_changed = (source == "udp") and (self.last_peer is not None) and (peer != self.last_peer)

        if prev < 0 or quiet >= SESSION_GAP_MS or peer_changed:
            self.last_seq[source] = seq
            self.last_rx_ms[source] = now_ms
            self.bad_since_good[source] = 0
            if source == "udp":
                self.last_peer = peer
            return True

        # Allow duplicate CMD_SET_CONFIG / control retries (e.g. 30 ms UDP double-send)
        if seq == prev:
            self.last_rx_ms[source] = now_ms
            return cmd in (CMD_SET_CONFIG, CMD_PING, CMD_HOME, CMD_RELAX)

        if not seq_newer_u8(seq, prev):
            # Handle host restart within SESSION_GAP_MS starting from seq 1 or 2
            if seq <= 2 and cmd in (CMD_PING, CMD_SET_CONFIG, CMD_RELAX, CMD_HOME):
                self.last_seq[source] = seq
                self.last_rx_ms[source] = now_ms
                self.bad_since_good[source] = 0
                return True
            return False

        gap = (seq - prev) & 0xFF
        if 1 < gap < 64:
            unaccounted = (gap - 1) - self.bad_since_good[source]
            if unaccounted > 0:
                self.drops = (self.drops + unaccounted) & 0xFF
        self.bad_since_good[source] = 0
        self.last_seq[source] = seq
        self.last_rx_ms[source] = now_ms
        return True

    def handle_parsed(self, source, parsed, now_ms, peer=None):
        if parsed is None:
            self.drops = (self.drops + 1) & 0xFF
            self.bad_since_good[source] += 1
            return None

        cmd, seq, payload = parsed
        if not self._accept_seq(source, seq, now_ms, cmd, peer=peer):
            return None

        if cmd == CMD_MOVE:
            woke = 0
            entering_move = self.mode != MODE_MOVE
            for i in range(4):
                s = self.servos[i]
                tgt = clamp_int(payload[i], s.lo, s.hi)
                changed = abs(tgt - s.tgt) >= 2
                needs_catchup = s.active and abs(tgt - s.cur) >= 2
                s.tgt = tgt
                # Avoid resetting auto-cool timer on unchanged 0.8s host heartbeats
                if entering_move or changed or needs_catchup:
                    delay = woke * STAGGER_MS if not s.active else 0
                    if not s.active:
                        woke += 1
                    s.schedule_wake(now_ms, delay)
            self.mode = MODE_MOVE

        elif cmd == CMD_RAW:
            woke = 0
            for i in range(4):
                val = payload[i]
                if val == RAW_SKIP:
                    continue
                s = self.servos[i]
                s.tgt = clamp_int(val, ABS_MIN_TDEG, ABS_MAX_TDEG)
                delay = woke * STAGGER_MS if not s.active else 0
                if not s.active:
                    woke += 1
                s.schedule_wake(now_ms, delay)
            self.mode = MODE_RAW

        elif cmd == CMD_HOME:
            woke = 0
            for i in range(4):
                s = self.servos[i]
                s.tgt = s.home
                delay = woke * STAGGER_MS if not s.active else 0
                if not s.active:
                    woke += 1
                s.schedule_wake(now_ms, delay)
            self.mode = MODE_HOME

        elif cmd == CMD_RELAX:
            self.relax_all()

        elif cmd == CMD_SET_CONFIG:
            home, lo, hi, mask = sanitize_config(*payload)
            self.cfg = {"home": home, "lo": lo, "hi": hi, "cool_mask": mask}
            for i in range(4):
                self.servos[i].set_bounds(lo[i], hi[i], home[i], bool(mask & (1 << i)))
            save_config(self.cfg)

        elif cmd == CMD_PING:
            pass

        flags = self.active_mask() | (0x10 if self.mode == MODE_HOME else 0x00)
        return pack_ack(cmd, seq, flags, self.current_angles(), self.drops)

    def handle_packet(self, source, raw_bytes, now_ms, peer=None):
        return self.handle_parsed(source, parse_packet(raw_bytes), now_ms, peer=peer)

    def process_udp_batch(self, udp_packets, now_ms):
        """Parse queued UDP frames; coalesce adjacent valid CMD_MOVE frames without inflating drops."""
        items = []
        for data, addr in udp_packets:
            parsed = parse_packet(data)
            if parsed is not None and parsed[0] == CMD_MOVE:
                if items and items[-1][1] is not None and items[-1][1][0] == CMD_MOVE and items[-1][0] == addr:
                    items[-1] = (addr, parsed)
                    continue
            items.append((addr, parsed))

        results = []
        for addr, parsed in items:
            if parsed is not None and parsed[0] == CMD_MOVE and self.last_seq["udp"] >= 0:
                expected_seq = self.last_seq["udp"]
                for raw_data, raw_addr in udp_packets:
                    raw_parsed = parse_packet(raw_data)
                    if raw_parsed is not None and raw_parsed[0] == CMD_MOVE and raw_addr == addr:
                        if raw_parsed[1] == parsed[1]:
                            break
                        if seq_newer_u8(raw_parsed[1], expected_seq) and ((raw_parsed[1] - expected_seq) & 0xFF) == 1:
                            expected_seq = raw_parsed[1]
                self.last_seq["udp"] = expected_seq
            ack = self.handle_parsed("udp", parsed, now_ms, peer=addr)
            if ack is not None:
                results.append((ack, addr))
        return results

    def tick(self, now_ms):
        homing = self.mode == MODE_HOME
        any_active = False
        any_pending = False
        for s in self.servos:
            s.tick(now_ms, homing)
            if s.active:
                any_active = True
            if s.pending_wake:
                any_pending = True
        if homing and not any_active and not any_pending:
            self.mode = MODE_COOL


# ----------------------------- Main Firmware Loop ------------------------
def setup_wifi():
    ap = network.WLAN(network.AP_IF)
    ap.active(True)
    try:
        ap.config(essid=SSID, password=PASSWORD, authmode=network.AUTH_WPA_WPA2_PSK)
    except Exception:
        ap.config(ssid=SSID, password=PASSWORD, authmode=network.AUTH_WPA_WPA2_PSK)
    try:
        ap.config(pm=ap.PM_NONE)
    except Exception:
        pass
    return ap


def decode_usb_hex(line_str):
    line = line_str.strip()
    if not line.startswith("#"):
        return None
    hex_part = line[1:]
    if not hex_part or (len(hex_part) & 1):
        return b""
    try:
        return binascii.unhexlify(hex_part)
    except Exception:
        return b""


def main(run_flag=None):
    if run_flag is None:
        run_flag = [True]

    setup_wifi()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", UDP_PORT))
    sock.setblocking(False)

    poller = uselect.poll()
    poller.register(sys.stdin, uselect.POLLIN)

    ctrl = ArmController(load_config())
    ser_buf = ""

    try:
        while run_flag[0]:
            t0 = time.ticks_ms()

            # 1) Drain UDP socket; coalesce adjacent CMD_MOVE packets to eliminate queue lag
            udp_packets = []
            for _ in range(32):
                try:
                    data, addr = sock.recvfrom(64)
                    udp_packets.append((data, addr))
                except OSError:
                    break

            if udp_packets:
                for ack, addr in ctrl.process_udp_batch(udp_packets, t0):
                    try:
                        sock.sendto(ack, addr)
                    except OSError:
                        pass

            # 2) Non-blocking USB Serial line parsing ("#<hex>\n" -> "!<hex>\n")
            budget = 256
            while budget > 0 and poller.poll(0):
                ch = sys.stdin.read(1)
                if not ch:
                    break
                budget -= 1
                if ch == "\n":
                    if ser_buf:
                        pkt_bytes = decode_usb_hex(ser_buf)
                        ser_buf = ""
                        if pkt_bytes is not None:
                            ack = ctrl.handle_packet("usb", pkt_bytes, t0)
                            if ack is not None:
                                sys.stdout.write("!" + binascii.hexlify(ack).decode("ascii") + "\n")
                elif ch != "\r":
                    if len(ser_buf) < MAX_SER_LINE:
                        ser_buf += ch
                    else:
                        ser_buf = ""

            # 3) 50 Hz servo micro-stepping & thermal auto-cool
            ctrl.tick(t0)

            spent = time.ticks_diff(time.ticks_ms(), t0)
            if spent < LOOP_MS:
                time.sleep_ms(LOOP_MS - spent)
    finally:
        ctrl.relax_all()
        try:
            poller.unregister(sys.stdin)
        except Exception:
            pass
        try:
            sock.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
