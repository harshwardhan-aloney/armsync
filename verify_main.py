"""
3-Pass Automated Verification Suite for ArmSync v4.3 ESP32 Firmware (main.py).

Pass 1: Static MicroPython AST/syntax check & wire-protocol interoperability vs armsync_v4.py / armsync1.py.
Pass 2: Kinematic safety, speed cap, 0xFFFF raw masking, staggered wakeup, heartbeat vs auto-cool,
        config persistence, and USB/UDP dual-transport tests.
Pass 3: Full main() 50 Hz loop simulation with mocked MicroPython hardware, burst UDP coalescing,
        real drop counting, interleaved commands, and clean Ctrl-C/finally servo relaxation.
"""

import ast
import importlib.util
import io
import json
import os
import struct
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
MAIN_PATH = os.path.join(HERE, "main.py")


# -------------------- Exact Host Protocol Reference (from armsync_v4.py / armsync1.py) --------------------
HOST_MAGIC_RX = b"\xAA\x55"
HOST_MAGIC_TX = b"\x55\xAA"
HOST_CMD_MOVE = 1
HOST_CMD_RAW = 2
HOST_CMD_RELAX = 3
HOST_CMD_HOME = 4
HOST_CMD_SET_CONFIG = 5
HOST_CMD_PING = 6


def host_crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if (c & 0x80) else (c << 1) & 0xFF
    return c


def host_pack_cmd(cmd: int, seq: int, vals=(0, 0, 0, 0)) -> bytes:
    body = struct.pack("<BB4H", cmd, seq & 0xFF, *vals)
    return HOST_MAGIC_RX + body + bytes((host_crc8(body),))


def host_pack_config(seq: int, home, lo, hi, relax_mask: int) -> bytes:
    body = struct.pack("<BB12HB", HOST_CMD_SET_CONFIG, seq & 0xFF, *home, *lo, *hi, relax_mask & 0x0F)
    return HOST_MAGIC_RX + body + bytes((host_crc8(body),))


def host_parse_ack(data: bytes):
    if len(data) != 15 or data[:2] != HOST_MAGIC_TX:
        return None
    if host_crc8(data[2:14]) != data[14]:
        return None
    cmd, seq, flags, c0, c1, c2, c3, drops = struct.unpack("<BBB4HB", data[2:14])
    return {
        "cmd": cmd,
        "seq": seq,
        "flags": flags,
        "angles": (c0 / 10.0, c1 / 10.0, c2 / 10.0, c3 / 10.0),
        "drops": drops,
    }


# -------------------- Virtual MicroPython 1.29 Environment --------------------
class VirtualClock:
    def __init__(self, start_ms=1000):
        self.now_ms = start_ms

    def ticks_ms(self):
        return self.now_ms & 0x3FFFFFFF

    def ticks_add(self, base, delta):
        return (base + delta) & 0x3FFFFFFF

    def ticks_diff(self, a, b):
        diff = (a - b) & 0x3FFFFFFF
        if diff >= 0x20000000:
            diff -= 0x40000000
        return diff

    def sleep_ms(self, ms):
        if ms > 0:
            self.now_ms += ms


class MockPin:
    created = []

    def __init__(self, pin_num):
        self.pin_num = pin_num
        MockPin.created.append(pin_num)


class MockPWM:
    instances = {}

    def __init__(self, pin, freq=50, duty_u16=0):
        self.pin = pin.pin_num
        self.freq = freq
        self.duty = duty_u16
        self.history = [duty_u16]
        MockPWM.instances[self.pin] = self

    def duty_u16(self, val=None):
        if val is None:
            return self.duty
        self.duty = val
        self.history.append(val)
        return None


class MockWLAN:
    AP_IF = 1
    AUTH_WPA_WPA2_PSK = 3
    PM_NONE = 0
    last_instance = None

    def __init__(self, iface):
        self.iface = iface
        self.is_active = False
        self.cfg = {}
        MockWLAN.last_instance = self

    def active(self, v=None):
        if v is not None:
            self.is_active = bool(v)
        return self.is_active

    def config(self, **kwargs):
        self.cfg.update(kwargs)

    def ifconfig(self):
        return ("192.168.4.1", "255.255.255.0", "192.168.4.1", "192.168.4.1")


class MockSocketModule:
    AF_INET = 2
    SOCK_DGRAM = 2
    last_sock = None

    class socket:
        def __init__(self, fam, typ):
            self.bound = None
            self.blocking = True
            self.rx_queue = []
            self.tx_packets = []
            self.closed = False
            MockSocketModule.last_sock = self

        def bind(self, addr):
            self.bound = addr

        def setblocking(self, flag):
            self.blocking = flag

        def recvfrom(self, bufsize):
            if not self.rx_queue:
                raise OSError("EAGAIN")
            return self.rx_queue.pop(0)

        def sendto(self, data, addr):
            self.tx_packets.append((data, addr))
            return len(data)

        def close(self):
            self.closed = True


class MockPoller:
    def __init__(self, stdin_stream):
        self.stdin_stream = stdin_stream
        self.registered = []

    def register(self, stream, ev):
        self.registered.append((stream, ev))

    def unregister(self, stream):
        self.registered = [(s, e) for s, e in self.registered if s is not stream]

    def poll(self, timeout):
        pos = self.stdin_stream.tell()
        nxt = self.stdin_stream.read(1)
        if nxt:
            self.stdin_stream.seek(pos)
            return [(self.stdin_stream, 1)]
        return []


def load_firmware_with_mocks(clock, cfg_path, stdin_stream=None, stdout_stream=None):
    MockPin.created.clear()
    MockPWM.instances.clear()

    machine_mod = types.ModuleType("machine")
    machine_mod.Pin = MockPin
    machine_mod.PWM = MockPWM

    network_mod = types.ModuleType("network")
    network_mod.WLAN = MockWLAN
    network_mod.AP_IF = MockWLAN.AP_IF
    network_mod.AUTH_WPA_WPA2_PSK = MockWLAN.AUTH_WPA_WPA2_PSK

    time_mod = types.ModuleType("time")
    time_mod.ticks_ms = clock.ticks_ms
    time_mod.ticks_add = clock.ticks_add
    time_mod.ticks_diff = clock.ticks_diff
    time_mod.sleep_ms = clock.sleep_ms

    uselect_mod = types.ModuleType("uselect")
    uselect_mod.POLLIN = 1
    in_stream = stdin_stream if stdin_stream is not None else io.StringIO("")
    out_stream = stdout_stream if stdout_stream is not None else io.StringIO("")
    uselect_mod.poll = lambda: MockPoller(in_stream)

    saved_mods = {}
    injected = {
        "machine": machine_mod,
        "network": network_mod,
        "socket": MockSocketModule,
        "time": time_mod,
        "uselect": uselect_mod,
    }
    for name, mod in injected.items():
        saved_mods[name] = sys.modules.get(name)
        sys.modules[name] = mod

    old_stdin, old_stdout = sys.stdin, sys.stdout
    sys.stdin, sys.stdout = in_stream, out_stream
    try:
        spec = importlib.util.spec_from_file_location("armsync_main", MAIN_PATH)
        fw = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(fw)
        fw.CFG_FILE = cfg_path
        return fw
    finally:
        sys.stdin, sys.stdout = old_stdin, old_stdout
        for name, prev in saved_mods.items():
            if prev is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = prev


# -------------------- Pass 1: Static & Protocol Verification --------------------
def pass_1_static_and_protocol():
    with open(MAIN_PATH, "r", encoding="utf-8") as f:
        src = f.read()
    tree = ast.parse(src, filename=MAIN_PATH)
    assert any(isinstance(n, ast.FunctionDef) and n.name == "main" for n in tree.body)

    # Ensure MicroPython-friendly structure: no forbidden desktop-only libraries
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                imported.add(alias.name)
        elif isinstance(node, ast.ImportFrom) and node.module:
            imported.add(node.module)
    for forbidden in ("cv2", "mediapipe", "serial", "tkinter", "threading", "argparse"):
        assert forbidden not in imported, f"Forbidden host import in ESP32 firmware: {forbidden}"

    clock = VirtualClock()
    cfg_path = os.path.join(HERE, "_test_cfg_p1.json")
    if os.path.exists(cfg_path):
        os.remove(cfg_path)
    fw = load_firmware_with_mocks(clock, cfg_path)

    # Byte-for-byte CRC-8 & packet parsing vs armsync_v4.py and armsync1.py
    for seq in (0, 1, 42, 127, 255):
        pkt = host_pack_cmd(HOST_CMD_MOVE, seq, (900, 1650, 900, 1400))
        assert len(pkt) == 13
        parsed = fw.parse_packet(pkt)
        assert parsed == (fw.CMD_MOVE, seq, (900, 1650, 900, 1400))

        # Corrupt CRC -> reject
        bad = pkt[:-1] + bytes((pkt[-1] ^ 0xFF,))
        assert fw.parse_packet(bad) is None

        # Corrupt magic -> reject
        assert fw.parse_packet(b"\x55\xAA" + pkt[2:]) is None

    # Config packet (30 bytes) matching armsync1.py pack_config
    cfg_pkt = host_pack_config(77, (900, 1350, 1250, 1400), (250, 1000, 850, 1370), (1550, 1700, 1650, 1560), 0b1001)
    assert len(cfg_pkt) == 30
    assert fw.parse_packet(cfg_pkt) == (
        fw.CMD_SET_CONFIG,
        77,
        ((900, 1350, 1250, 1400), (250, 1000, 850, 1370), (1550, 1700, 1650, 1560), 0b1001),
    )

    # ACK compatibility with host_parse_ack
    ack = fw.pack_ack(fw.CMD_MOVE, 255, 0x09, (905, 1650, 912, 1400), 3)
    assert len(ack) == 15
    parsed_ack = host_parse_ack(ack)
    assert parsed_ack == {
        "cmd": HOST_CMD_MOVE,
        "seq": 255,
        "flags": 0x09,
        "angles": (90.5, 165.0, 91.2, 140.0),
        "drops": 3,
    }

    # 8-bit sequence wrap-around checks
    assert fw.seq_newer_u8(0, 255) is True
    assert fw.seq_newer_u8(1, 254) is True
    assert fw.seq_newer_u8(255, 0) is False
    assert fw.seq_newer_u8(42, 42) is False
    print("[PASS 1] Static AST, MicroPython compatibility, CRC-8, 13B/30B/15B protocol & wrap-around verified.")


# -------------------- Pass 2: Safety, Speed Cap, Auto-Cool, Flash & USB --------------------
def pass_2_behavior_and_safety():
    clock = VirtualClock(start_ms=10000)
    cfg_path = os.path.join(HERE, "_test_cfg_p2.json")
    if os.path.exists(cfg_path):
        os.remove(cfg_path)
    fw = load_firmware_with_mocks(clock, cfg_path)

    ctrl = fw.ArmController(fw.load_config())

    # 1) Cool-start boot: all 4 PWMs must start at duty_u16 = 0
    assert [MockPWM.instances[p].duty for p in fw.PINS] == [0, 0, 0, 0]
    assert ctrl.active_mask() == 0

    # 2) Staggered 80 ms wakeup on first CMD_MOVE + speed limit <= 85 deg/s (17 tdeg/20ms)
    ack = host_parse_ack(ctrl.handle_packet("udp", host_pack_cmd(HOST_CMD_MOVE, 1, (1500, 1000, 1600, 1550)), clock.ticks_ms(), ("192.168.4.2", 50000)))
    assert ack is not None
    # Tick at t=0 -> only joint 0 wakes immediately (0 ms delay); joints 1,2,3 wait 80, 160, 240 ms
    ctrl.tick(clock.ticks_ms())
    assert ctrl.active_mask() == 0b0001
    clock.sleep_ms(80)
    ctrl.tick(clock.ticks_ms())
    assert ctrl.active_mask() == 0b0011
    clock.sleep_ms(80)
    ctrl.tick(clock.ticks_ms())
    assert ctrl.active_mask() == 0b0111
    clock.sleep_ms(80)
    ctrl.tick(clock.ticks_ms())
    assert ctrl.active_mask() == 0b1111

    # Verify per-tick step ceiling (17 tdeg per 20ms) while slewing to target
    prev_angles = list(ctrl.current_angles())
    for _ in range(60):
        clock.sleep_ms(20)
        ctrl.tick(clock.ticks_ms())
        cur = list(ctrl.current_angles())
        for i in range(4):
            assert abs(cur[i] - prev_angles[i]) <= 17, f"Joint {i} exceeded 85 deg/s: {prev_angles[i]} -> {cur[i]}"
        prev_angles = cur
    assert ctrl.current_angles() == (1500, 1000, 1600, 1550)

    # 3) Armed 0.8s heartbeat MUST NOT block 1.2s Base/Gripper or 6.0s Shoulder/Elbow auto-cool!
    # Wait 800 ms, send unchanged CMD_MOVE heartbeat, check Base/Gripper cool at >=1200 ms from settle
    seq = 2
    for step_ms in range(0, 6600, 200):
        if step_ms > 0 and step_ms % 800 == 0:
            ctrl.handle_packet("udp", host_pack_cmd(HOST_CMD_MOVE, seq, (1500, 1000, 1600, 1550)), clock.ticks_ms(), ("192.168.4.2", 50000))
            seq += 1
        ctrl.tick(clock.ticks_ms())
        clock.sleep_ms(200)
    # By 6.6s after reaching target, all 4 joints must be COOL (duty_u16 == 0) despite 0.8s heartbeats!
    assert ctrl.active_mask() == 0, f"Auto-cool blocked by 0.8s heartbeat! mask={ctrl.active_mask():04b}"
    assert [MockPWM.instances[p].duty for p in fw.PINS] == [0, 0, 0, 0]

    # Moving hand (>=0.2 deg change) immediately wakes ONLY the moved joint(s)
    ctrl.handle_packet("udp", host_pack_cmd(HOST_CMD_MOVE, seq, (1520, 1000, 1600, 1550)), clock.ticks_ms(), ("192.168.4.2", 50000))
    seq += 1
    ctrl.tick(clock.ticks_ms())
    assert ctrl.active_mask() == 0b0001  # Only Base woke up!

    # 4) CMD_MOVE hard clamping to safe limits (130 deg sweep takes ~78 ticks at 85 deg/s)
    ctrl.handle_packet("udp", host_pack_cmd(HOST_CMD_MOVE, seq, (0, 1800, 0, 1800)), clock.ticks_ms(), ("192.168.4.2", 50000))
    seq += 1
    for _ in range(90):
        clock.sleep_ms(20)
        ctrl.tick(clock.ticks_ms())
    assert ctrl.current_angles() == (250, 1700, 850, 1560), f"Clamp mismatch: {ctrl.current_angles()}"

    # 5) CMD_RELAX immediately cuts PWM
    ctrl.handle_packet("udp", host_pack_cmd(HOST_CMD_RELAX, seq), clock.ticks_ms(), ("192.168.4.2", 50000))
    seq += 1
    assert ctrl.active_mask() == 0
    assert [MockPWM.instances[p].duty for p in fw.PINS] == [0, 0, 0, 0]

    # 6) CMD_RAW with 0xFFFF sentinel wakes ONLY touched joint (e.g. Gripper to 135.0 deg for calibration)
    ctrl.handle_packet("udp", host_pack_cmd(HOST_CMD_RAW, seq, (0xFFFF, 0xFFFF, 0xFFFF, 1350)), clock.ticks_ms(), ("192.168.4.2", 50000))
    seq += 1
    ctrl.tick(clock.ticks_ms())
    assert ctrl.active_mask() == 0b1000
    for _ in range(25):
        clock.sleep_ms(20)
        ctrl.tick(clock.ticks_ms())
    assert ctrl.current_angles()[3] == 1350

    # 7) CMD_HOME glides smoothly to home then auto-cools after HOME_COOL_MS (1.2s)
    ctrl.handle_packet("udp", host_pack_cmd(HOST_CMD_HOME, seq), clock.ticks_ms(), ("192.168.4.2", 50000))
    seq += 1
    for _ in range(130):
        clock.sleep_ms(20)
        ctrl.tick(clock.ticks_ms())
    assert ctrl.current_angles() == tuple(fw.DEFAULT_HOME_TDEG)
    assert ctrl.active_mask() == 0  # Auto-cooled after reaching Home!

    # 8) CMD_SET_CONFIG double-send 30 ms apart + persistence across reboot
    cfg_pkt = host_pack_config(seq, (900, 1350, 1250, 1400), (300, 1050, 900, 1370), (1500, 1650, 1600, 1550), 0b1111)
    ack1 = host_parse_ack(ctrl.handle_packet("udp", cfg_pkt, clock.ticks_ms(), ("192.168.4.2", 50000)))
    clock.sleep_ms(30)
    ack2 = host_parse_ack(ctrl.handle_packet("udp", cfg_pkt, clock.ticks_ms(), ("192.168.4.2", 50000)))
    assert ack1 is not None and ack1["cmd"] == HOST_CMD_SET_CONFIG and ack1["seq"] == seq
    assert ack2 is not None and ack2["cmd"] == HOST_CMD_SET_CONFIG and ack2["seq"] == seq

    reloaded = fw.load_config()
    assert reloaded == {
        "home": [900, 1350, 1250, 1400],
        "lo": [300, 1050, 900, 1370],
        "hi": [1500, 1650, 1600, 1550],
        "cool_mask": 0b1111,
    }
    if os.path.exists(cfg_path):
        os.remove(cfg_path)
    print("[PASS 2] Cool-boot, 80 ms stagger, 85 deg/s cap, 0.8s heartbeat vs auto-cool, RAW/HOME/RELAX & flash config verified.")


# -------------------- Pass 3: End-to-End main() Loop, Burst Coalescing & Fault Resilience --------------------
def pass_3_e2e_loop_simulation():
    clock = VirtualClock(start_ms=0x3FFFFF00)  # Near 30-bit ticks_ms wraparound to stress ticks_diff!
    cfg_path = os.path.join(HERE, "_test_cfg_p3.json")
    if os.path.exists(cfg_path):
        os.remove(cfg_path)

    # Prepare USB serial input stream with noise + valid PING + malformed hex
    ping_usb = host_pack_cmd(HOST_CMD_PING, 1)
    usb_text = "random REPL log line\n#" + ping_usb.hex() + "\n#BADHEX!\n"
    stdin_buf = io.StringIO(usb_text)
    stdout_buf = io.StringIO()

    fw = load_firmware_with_mocks(clock, cfg_path, stdin_stream=stdin_buf, stdout_stream=stdout_buf)

    # Patch time/stdio on loaded module so main() uses our live clock & buffers
    run_flag = [True]
    ticks_seen = [0]
    peer = ("192.168.4.5", 42100)

    # Wrap socket module to inject bursts cleanly per loop iteration
    orig_socket_cls = MockSocketModule.socket

    class ScriptedSocket(orig_socket_cls):
        def recvfrom(self, bufsize):
            # Inject packets on specific loop iterations
            if ticks_seen[0] == 1 and not getattr(self, "_injected_burst", False):
                self._injected_burst = True
                # Burst of 5 consecutive UDP CMD_MOVE packets (seqs 1..5): must coalesce to seq=5 with 0 UDP drops
                # (1 prior drop came from #BADHEX! on USB in tick 0)
                for s in range(1, 6):
                    self.rx_queue.append((host_pack_cmd(HOST_CMD_MOVE, s, (900 + s * 10, 1650, 900, 1400)), peer))
            elif ticks_seen[0] == 3 and not getattr(self, "_injected_drop_test", False):
                self._injected_drop_test = True
                # Real missing packet seq=6 (jump 5 -> 7) => +1 drop, plus bad CRC seq=8 => +1 drop afterward
                self.rx_queue.append((host_pack_cmd(HOST_CMD_MOVE, 7, (970, 1650, 900, 1400)), peer))
                bad = bytearray(host_pack_cmd(HOST_CMD_MOVE, 8, (980, 1650, 900, 1400)))
                bad[-1] ^= 0x55
                self.rx_queue.append((bytes(bad), peer))
            elif ticks_seen[0] == 5 and not getattr(self, "_injected_post_bad_ping", False):
                self._injected_post_bad_ping = True
                self.rx_queue.append((host_pack_cmd(HOST_CMD_PING, 9), peer))
            elif ticks_seen[0] >= 12:
                run_flag[0] = False
            return super().recvfrom(bufsize)

    # Intercept fw.time.sleep_ms to track loop ticks (with hard iteration cap)
    orig_sleep = clock.sleep_ms

    def counted_sleep(ms):
        ticks_seen[0] += 1
        if ticks_seen[0] >= 50:
            run_flag[0] = False
        orig_sleep(ms)

    fw.time.sleep_ms = counted_sleep
    MockSocketModule.socket = ScriptedSocket

    # Re-bind stdin/stdout during main()
    old_in, old_out = sys.stdin, sys.stdout
    sys.stdin, sys.stdout = stdin_buf, stdout_buf
    try:
        fw.main(run_flag=run_flag)
    finally:
        sys.stdin, sys.stdout = old_in, old_out
        MockSocketModule.socket = orig_socket_cls

    sock = MockSocketModule.last_sock
    assert sock is not None and sock.closed is True
    assert sock.bound == ("0.0.0.0", 4210)
    assert MockWLAN.last_instance.cfg.get("essid") == "RobotArm-ESP32"
    assert MockWLAN.last_instance.cfg.get("pm") == MockWLAN.PM_NONE

    # Verify UDP ACKs: burst coalesced seq 1..5 -> ACK seq 5 with NO extra drops (still 1 from #BADHEX!)
    udp_acks = [host_parse_ack(pkt) for pkt, _ in sock.tx_packets]
    assert len(udp_acks) == 3, f"Expected 3 UDP ACKs, got {udp_acks}"
    assert udp_acks[0]["seq"] == 5 and udp_acks[0]["drops"] == 1, f"Burst coalescing failed: {udp_acks[0]}"
    assert udp_acks[1]["seq"] == 7 and udp_acks[1]["drops"] == 2, f"Missing seq drop count wrong: {udp_acks[1]}"
    assert udp_acks[2]["seq"] == 9 and udp_acks[2]["drops"] == 3, f"Bad CRC drop count wrong: {udp_acks[2]}"

    # Verify USB ACK output ("!<hex>\n") while ignoring noise & bad hex (bad hex increases drops)
    out_lines = [ln.strip() for ln in stdout_buf.getvalue().splitlines() if ln.strip()]
    assert len(out_lines) == 1 and out_lines[0].startswith("!")
    usb_ack = host_parse_ack(bytes.fromhex(out_lines[0][1:]))
    assert usb_ack is not None and usb_ack["cmd"] == HOST_CMD_PING and usb_ack["seq"] == 1

    # Verify finally cleanup relaxed all 4 servos (duty_u16 == 0)
    assert [MockPWM.instances[p].duty for p in fw.PINS] == [0, 0, 0, 0]
    print("[PASS 3] End-to-end 50 Hz loop, ticks_ms wraparound, UDP burst coalescing, USB framing & safe shutdown verified.")


if __name__ == "__main__":
    pass_1_static_and_protocol()
    pass_2_behavior_and_safety()
    pass_3_e2e_loop_simulation()
    print("\nTRIPLE VERIFICATION COMPLETE: 3/3 PASSES GREEN.")
