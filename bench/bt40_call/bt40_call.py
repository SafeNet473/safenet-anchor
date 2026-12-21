#!/usr/bin/env python3
"""A SafeNet call from a wearable to this computer, through one BT40NE anchor.

Stands in for the anchor's ESP32, the mesh, the root and the Pi: the BT40NE's
UART (EVM-BT40-V1 J17, 921600 baud) plugs straight into this computer.
Audio, LC3 and encryption are safenet-rpi's tools/sn_pc_call.py.

  python3 bt40_call.py                 wait for SOS or a fall, then call here
  python3 bt40_call.py --call 91       call wearable 91 (SN_REMOTE_CALL builds)
  python3 bt40_call.py --call 91 --mute --sweep 20 --phys 1,2 --csv spot1.csv
                                       compare 1M and 2M at this spot
  python3 bt40_call.py --call 91 --mute --sweep 3,20 --ants 0,1 --csv spot1.csv
                                       compare powers and antenna settings
Commands while it runs: p <dBm>, a <0|1> (antenna), phy <1|2> (next call), call <id>, end, q

The grace period (5 s SOS, 20 s fall) and its probes work as on the root; green
cancels. No echo cancellation: use headphones, or --tone to send a tone.
"""
import argparse
import collections
import csv
import math
import os
import struct
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.normpath(os.path.join(HERE, "../../.."))
sys.path.insert(0, os.path.join(WS, "safenet-rpi", "tools"))
import sn_pc_call as pc  # noqa: E402

PORT = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"
LC3 = os.path.join(WS, "archive/anchors_test/.voice-build/liblc3.so")

T_ALERT, T_CMD, T_SIGHT, T_STATUS, T_OPEN, T_STATE = 3, 4, 6, 7, 8, 11
T_BENCH_CMD, T_BENCH_STAT = 0x70, 0x71          # sn_bench.h
OP_VOICE_DBM, OP_ADV_DBM, OP_ANT, OP_PHY = 1, 2, 3, 4
ALERT = struct.Struct("<BBHb")
SIGHT = struct.Struct("<BbbBHBBBBB")
OPEN = struct.Struct("<BBHHBBBB")
STATE = struct.Struct("<BBBBHHHHHBB")
STAT = struct.Struct("<bbbbBBIIIIIHBB")
PROBE = struct.Struct("<IHHH")
EVT_FALL, EVT_SOS, EVT_CANCEL = 1, 2, 3
GRACE = {EVT_FALL: 20.0, EVT_SOS: 5.0}
STATES = {0: "idle", 1: "connecting", 2: "streaming", 3: "closed", 4: "reconnecting"}
REASONS = {0: "", 1: "ended here", 2: "wearable not heard", 3: "connection failed", 4: "link lost",
           5: "no audio from this computer", 6: "busy", 7: "bad config", 8: "cancelled"}
R_CANCELLED = 8


class HighPass:
    """150 Hz, 2nd order. A laptop mic input can carry rumble and DC far louder
    than speech; sent on, it comes out of the wearable as static."""

    def __init__(self, hz=150.0):
        w = 2 * math.pi * hz / pc.RATE
        al, c = math.sin(w) / math.sqrt(2), math.cos(w)
        a0 = 1 + al
        self.b0, self.a1, self.a2 = (1 + c) / 2 / a0, -2 * c / a0, (1 - al) / a0
        self.x1 = self.x2 = self.y1 = self.y2 = 0.0

    def __call__(self, pcm, gain):
        out = []
        for x in struct.unpack("<160h", pcm):
            y = self.b0 * (x - 2 * self.x1 + self.x2) - self.a1 * self.y1 - self.a2 * self.y2
            self.x2, self.x1, self.y2, self.y1 = self.x1, x, self.y1, y
            out.append(max(-32768, min(32767, int(y * gain))))
        return struct.pack("<160h", *out)


class Bench(pc.Call):
    def __init__(self, a):
        super().__init__(argparse.Namespace(
            port=a.port, baud=921600, lc3=a.lc3, key=pc.DEV_KEY, keys="~/.safenet/voice_keys.json",
            hangup_after=None, latency_ms=40, sip=False, tone=a.tone or a.mute, level=-24,
            mic_gain=a.mic_gain))
        self.a = a
        self.sights, self.stat, self.vstate = {}, None, None
        self.last_rx = 0.0
        self.open_stream, self.want_live_at = None, None
        self.next_stream = int(time.time()) % 250 + 1
        self.down_n = self.probe_n = 0
        self.probe_down = None
        self.ended = threading.Event()

    def bench(self, op, val):
        self.send(T_BENCH_CMD, 1, struct.pack("<Bb", op, val))

    # ---- the root's part

    def open_call(self, wid, kind, grace):
        with self.lock:
            if self.open_stream is not None:
                return
            self.next_stream = self.next_stream % 250 + 1
            self.stream_id, self.wearable_id = self.next_stream, wid
            self.open_stream, self.live, self.next_up = self.stream_id, False, None
            self.want_live_at = time.monotonic() + grace
            self.down_n = self.probe_n = 0
            self.probe_down = None
            self.use_key(wid)
        self.ended.clear()
        print(f"calling wearable {wid} ({pc.KIND_NAMES.get(kind, 'from here')}), "
              f"live in {grace:g} s", flush=True)
        self.send(T_OPEN, wid, OPEN.pack(self.stream_id, 1, 16000, 10000, pc.FRAME_BYTES, 3, 3, 2))

    def end_call(self, reason=pc.R_ROOT_CLOSED):
        if self.open_stream is not None:
            self.send(pc.T_VOICE_CLOSE, self.wearable_id, pc.CLOSE.pack(self.open_stream, reason))

    def on_body(self, body):
        if len(body) < pc.HDR.size:
            return
        ver, src, dest, typ, seq, ln = pc.HDR.unpack_from(body)
        p = body[pc.HDR.size:]
        if ver != pc.PROTO_VER or ln != len(p):
            return
        self.last_rx = time.monotonic()
        if typ == T_SIGHT and ln == SIGHT.size:
            s = SIGHT.unpack(p)
            if s[0] not in self.sights:
                print(f"hearing wearable {s[0]} at {s[1]} dBm", flush=True)
            self.sights[s[0]] = (time.monotonic(), s)
        elif typ == T_BENCH_STAT and ln == STAT.size:
            self.stat = STAT.unpack(p)
        elif typ == T_ALERT and ln == ALERT.size:
            wid, kind, _, rssi = ALERT.unpack(p)
            print(f"ALERT wearable {wid}: {({**pc.KIND_NAMES, 3: 'CANCEL'}).get(kind, kind)} "
                  f"at {rssi} dBm", flush=True)
            if kind in GRACE:
                self.open_call(wid, kind, GRACE[kind])
            elif kind == EVT_CANCEL and wid == self.wearable_id and not self.live:
                self.end_call(R_CANCELLED)
        elif typ == T_STATE and ln == STATE.size:
            self.on_state(STATE.unpack(p))
        elif typ == pc.T_VOICE_UP and ln >= pc.VDATA.size:
            self.on_up(p)

    def on_state(self, st):
        stream, wid, state, reason = st[:4]
        if stream != self.open_stream:
            return
        if self.vstate is None or self.vstate[2] != state:
            print(f"link: {STATES.get(state, state)} {REASONS.get(reason, reason)}", flush=True)
        self.vstate = st
        if state == 3:
            with self.lock:
                self.live, self.open_stream = False, None
            self.vstate = None
            self.ended.set()

    def on_up(self, p):
        stream, n, flen, first = pc.VDATA.unpack_from(p)
        if stream != self.open_stream or flen != pc.FRAME_BYTES or ln_bad(p, n, flen):
            return
        for i in range(n):
            f = p[pc.VDATA.size + i * flen:pc.VDATA.size + (i + 1) * flen]
            session, _, ok, miss = PROBE.unpack_from(f)
            if session == 0:
                self.probe_n += 1
                self.probe_down = (ok, miss)
            elif self.live:
                self.play((first + i) & 0xFFFF, f)

    def tone_frames(self):
        if not self.a.mute:
            yield from super().tone_frames()
        t0, k = time.monotonic(), 0
        while True:
            yield bytes(2 * pc.PCM_N)
            k += 1
            time.sleep(max(0.0, t0 + k * pc.FRAME_US / 1e6 - time.monotonic()))

    def mic_frames(self):
        hp, gain = HighPass(), 10 ** (self.a.mic_gain / 20)
        while True:
            pcm = self.mic.stdout.read(2 * pc.PCM_N)
            if len(pcm) < 2 * pc.PCM_N:
                return
            yield hp(pcm, gain)

    def mic_loop(self):
        """Mic (or tone) paces the downlink; probes until the call is live."""
        batch = []
        for pcm in (self.tone_frames() if self.tone else self.mic_frames()):
            with self.lock:
                stream, wid = self.open_stream, self.wearable_id
                if stream is not None and not self.live and self.vstate and \
                        self.vstate[2] == 2 and time.monotonic() >= self.want_live_at:
                    self.live = True
                    print("LIVE: talk", flush=True)
                live = self.live
            if stream is None:
                batch = []
                continue
            if live:
                batch.append(self.crypto.seal(self.lc3.encode(pcm)))
            else:
                batch.append(PROBE.pack(0, self.down_n & 0xFFFF, 0, 0).ljust(pc.FRAME_BYTES, b"\0"))
            if len(batch) == pc.DOWN_BATCH:
                self.send(pc.T_VOICE_DATA, wid, pc.VDATA.pack(
                    stream, len(batch), pc.FRAME_BYTES, self.down_n & 0xFFFF) + b"".join(batch))
                self.down_n += len(batch)
                batch = []

    # ---- reporting

    def snap(self):
        v, s = self.vstate, self.stat
        return None if not v or not s else dict(
            t=time.time(), up=v[7], up_miss=v[8], sent=v[4], late=v[5], under=v[6],
            reconnects=v[10], want=s[0], dbm=s[1], rssi=s[3] if s[4] else None, ant=s[5],
            unacked=s[6], flushed=s[7], retx=s[8], crc=s[9], unrecv=s[10],
            acl_phy=s[12], phy=s[13])

    def wait_up(self, timeout):
        """True once the call is live, False if it ended or never came up."""
        end = time.monotonic() + timeout
        while time.monotonic() < end and not self.ended.is_set():
            if self.live:
                return True
            time.sleep(0.05)
        if self.open_stream is not None:
            self.end_call()
            self.ended.wait(3)
        return False

    def start(self):
        for f in (self.rx_loop, self.mic_loop):
            threading.Thread(target=f, daemon=True).start()


def ln_bad(p, n, flen):
    return len(p) != pc.VDATA.size + n * flen


def d16(a, b):
    return (b - a) & 0xFFFF


def compare(a, b):
    """Loss both ways between two snapshots of one link (None after a reconnect)."""
    if a["reconnects"] != b["reconnects"] or b["flushed"] < a["flushed"]:
        return None
    up, miss, sent = d16(a["up"], b["up"]), d16(a["up_miss"], b["up_miss"]), d16(a["sent"], b["sent"])
    lost = b["flushed"] - a["flushed"] + b["unacked"] - a["unacked"]
    return dict(down_loss=100 * lost / max(sent, 1), up_loss=100 * miss / max(up + miss, 1),
                retx=100 * (b["retx"] - a["retx"]) / max(sent, 1), sent=sent, up=up + miss)


def report(b, period=5):
    prev = None
    while True:
        time.sleep(period)
        cur = b.snap()
        if cur and prev:
            d = compare(prev, cur)
            print(f"  {cur['phy']}M {cur['dbm']:+d} dBm (asked {cur['want']:+d}) ant {cur['ant']} | wearable "
                  f"{cur['rssi']} dBm | " + (f"lost down {d['down_loss']:.1f}% up {d['up_loss']:.1f}%, "
                  f"resent {d['retx']:.0f}%" if d else "reconnected"), flush=True)
        elif not cur:
            now = time.monotonic()
            if now - b.last_rx > 3:
                print("  nothing from the BT40NE: is J17 plugged in?", flush=True)
            for wid, (t, s) in sorted(b.sights.items()):
                if now - t < 3:
                    print(f"  wearable {wid}: {s[1]} dBm, {s[3]} adverts/s", flush=True)
        prev = cur


def sweep(b, call, a):
    """Same spot, one thing changed at a time. A new call per PHY (it can't change
    during one); antenna and power change inside the call."""
    powers = [int(x) for x in a.sweep.split(",")]
    phys = [int(x) for x in a.phys.split(",")] if a.phys else [a.phy]
    ants = [int(x) for x in a.ants.split(",")] if a.ants else [a.ant or 0]
    rows, tot = [], collections.defaultdict(list)
    for r in range(a.rounds):
        for phy in (phys if r % 2 == 0 else phys[::-1]):
            steps = [(ant, dbm) for ant in ants for dbm in powers]
            b.bench(OP_PHY, phy)
            b.bench(OP_VOICE_DBM, a.power)
            b.bench(OP_ANT, ants[0])
            time.sleep(0.2)
            up = False
            for _ in range(2):  # the link may need a second try far away
                if call(a.call, grace=0) and b.wait_up(8):
                    up = True
                    break
            for ant, dbm in (steps if r % 2 == 0 else steps[::-1]):
                row = dict(round=r + 1, phy=phy, ant=ant, asked=dbm, dbm=None, rssi=None,
                           down_loss=None, up_loss=None, resent=None, result="no call")
                if up and b.open_stream is not None:
                    b.bench(OP_ANT, ant)
                    b.bench(OP_VOICE_DBM, dbm)
                    time.sleep(2.5)  # the change, and a fresh report of it
                    x = b.snap()
                    ended = b.ended.wait(a.dwell)
                    z = b.snap()
                    d = compare(x, z) if x and z and not ended else None
                    if z:
                        row.update(dbm=z["dbm"], rssi=z["rssi"])
                        if z["phy"] and z["phy"] != phy:
                            print(f"  warning: asked for {phy}M, link is {z['phy']}M")
                    row["result"] = "ok" if d else "call lost" if ended else "reconnected"
                    if d:
                        row.update(down_loss=round(d["down_loss"], 2),
                                   up_loss=round(d["up_loss"], 2), resent=round(d["retx"], 1))
                rows.append(row)
                if a.csv:  # after every step, so stopping early keeps the rest
                    with open(a.csv, "w", newline="") as f:
                        w = csv.DictWriter(f, rows[0].keys())
                        w.writeheader()
                        w.writerows(rows)
                tot[(phy, ant, dbm)].append(row)
                print("SWEEP", " ".join(f"{k}={v}" for k, v in row.items()), flush=True)
            if b.open_stream is not None:
                b.end_call()
                b.ended.wait(3)
            time.sleep(6)  # the wearable refuses a new call for 5 s
    print("\nPHY  ant  power    held   down lost  up lost  resent  wearable")
    for (phy, ant, dbm), x in sorted(tot.items()):
        ok = [y for y in x if y["result"] == "ok"]
        mean = [sum(y[k] for y in ok) / len(ok) for k in ("down_loss", "up_loss", "resent")] if ok else None
        rs = [y["rssi"] for y in x if y["rssi"] is not None]
        print(f"{phy}M   {ant}    {dbm:+3d} dBm  {len(ok)}/{len(x)}   " +
              (f"{mean[0]:7.2f}%  {mean[1]:6.2f}%  {mean[2]:5.0f}%" if mean else f"{'-':>8}  {'-':>7}  {'-':>6}")
              + (f"   {sum(rs) / len(rs):.0f} dBm" if rs else ""))
    if a.csv and rows:
        print("saved", a.csv)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--port", default=PORT)
    ap.add_argument("--lc3", default=LC3)
    ap.add_argument("--call", type=int, metavar="ID")
    ap.add_argument("--tone", action="store_true", help="send a tone instead of the mic")
    ap.add_argument("--mute", action="store_true", help="send silence instead of the mic")
    ap.add_argument("--mic-gain", type=float, default=-15, help="this computer's mic, dB")
    ap.add_argument("--power", type=int, default=20, help="starting TX power, dBm at the antenna")
    ap.add_argument("--phy", type=int, choices=(1, 2), default=1, help="1M (range) or 2M")
    ap.add_argument("--phys", help="PHYs to compare in the sweep, e.g. 1,2")
    ap.add_argument("--ants", help="antenna settings to compare in the sweep, e.g. 0,1")
    ap.add_argument("--ant", type=int, choices=(0, 1), help="ANT_SEL level")
    ap.add_argument("--sweep", help="TX powers to step through, e.g. 3,8,20")
    ap.add_argument("--dwell", type=float, default=10)
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--csv")
    a = ap.parse_args()
    b = Bench(a)
    b.start()
    b.bench(OP_VOICE_DBM, a.power)
    b.bench(OP_PHY, a.phy)
    if a.ant is not None:
        b.bench(OP_ANT, a.ant)
    threading.Thread(target=report, args=(b,), daemon=True).start()

    def call(wid, grace=GRACE[EVT_SOS]):
        end = time.monotonic() + 20
        while wid not in b.sights or time.monotonic() - b.sights[wid][0] > 3:
            if time.monotonic() > end:
                print(f"wearable {wid} not heard", flush=True)
                return False
            time.sleep(0.1)
        b.open_call(wid, 0, grace)
        return True

    try:
        if a.sweep:
            if not a.call:
                ap.error("--sweep needs --call ID")
            sweep(b, call, a)
            return 0
        if a.call:
            call(a.call)
        print("waiting for a call (red button on a wearable)", flush=True)
        for line in sys.stdin:
            w = line.split()
            if not w:
                continue
            if w[0] == "q":
                break
            try:
                if w[0] == "p":
                    b.bench(OP_VOICE_DBM, int(w[1]))
                elif w[0] == "a":
                    b.bench(OP_ANT, int(w[1]))
                elif w[0] == "phy":
                    b.bench(OP_PHY, int(w[1]))
                elif w[0] == "call":
                    call(int(w[1]))
                elif w[0] == "end":
                    b.end_call()
                else:
                    print("p <dBm>, a <0|1>, phy <1|2>, call <id>, end, q")
            except (IndexError, ValueError):
                print("p <dBm>, a <0|1>, phy <1|2>, call <id>, end, q")
    except KeyboardInterrupt:
        pass
    finally:
        b.end_call()
        time.sleep(0.3)
    return 0


if __name__ == "__main__":
    sys.exit(main())
