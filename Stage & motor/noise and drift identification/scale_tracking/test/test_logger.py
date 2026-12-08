"""Protocol test of scale_logger.py against a simulated ESP32 (ring + HELLO/replay):
fresh start, lost lines, gap while connected, reboot, ring overflow, logger restart,
raw text."""
import importlib.util, sys, os, shutil, re, types, datetime as dt, random
P = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "pc", "scale_logger.py")
spec = importlib.util.spec_from_file_location("scale_logger", P)
sl = importlib.util.module_from_spec(spec); spec.loader.exec_module(sl)

class FakeESP:
    def __init__(self, boot, ring_lines=50):
        self.boot, self.tag = boot, "%08X" % random.getrandbits(32)
        self.seq, self.ring, self.cap = 0, [], ring_lines
        self.out = bytearray(); self.drain = 0; self.settimes = 0; self.hellos = []
        self.log("EV", f"BOOT,fw=x,boot_no={boot},tag={self.tag},reset=POWERON")
    def log(self, typ, payload):
        self.seq += 1
        self.ring.append((self.seq, f"{-self.seq*10},{self.boot},{self.seq},{typ},{payload}\n"))
        if len(self.ring) > self.cap:
            self.ring.pop(0)
            self.drain = max(self.drain - 1, 0)
    def pump(self, lose=False):           # send undrained lines; lose=True drops them in transit
        if self.pending_want is not None and not lose: self.apply_rewind()
        for s, line in self.ring[self.drain:]:
            if not lose: self.out += line.encode()
        self.drain = len(self.ring)
    def command(self, text):
        tok = text.split()
        if tok[0] == "SETTIME": self.settimes += 1; self.log("EV", "SETTIME,epoch_ms=1")
        if tok[0] == "HELLO":
            self.hellos.append(text)
            pb, ps = (int(tok[1]), int(tok[2])) if len(tok) >= 3 else (None, None)
            pt = tok[3].upper() if len(tok) >= 4 else None
            same = pb == self.boot and ps <= self.seq and (pt is None or pt == self.tag)
            self.pending_want = ps + 1 if same else 1      # applied at the next drain, as in the firmware
    pending_want = None
    def apply_rewind(self):
        want = self.pending_want; self.pending_want = None
        idx = next((i for i, (s, _) in enumerate(self.ring) if s >= want), len(self.ring))
        frm = self.ring[idx][0] if idx < len(self.ring) else self.seq + 1
        oldest = self.ring[0][0] if self.ring else 0
        self.out += f"#REPLAY,boot={self.boot},tag={self.tag},from={frm},requested={want},oldest={oldest},newest={self.seq}\n".encode()
        self.drain = idx

class FakeSerial:
    esp = None; fail_open = False
    def __init__(self): self.port = None; self.baudrate = 0; self.timeout = 0; self.write_timeout = 0; self.dtr = True; self.rts = True; self.is_open = False
    def open(self):
        if FakeSerial.fail_open: raise sl.serial.SerialException("no device")
        assert self.dtr is False and self.rts is False, "DTR/RTS must be low before open"
        self.is_open = True
    @property
    def in_waiting(self): return len(FakeSerial.esp.out)
    def read(self, n):
        d = bytes(FakeSerial.esp.out[:n]); del FakeSerial.esp.out[:n]; return d
    def write(self, b):
        for line in b.decode().splitlines(): FakeSerial.esp.command(line)
        return len(b)
    def close(self): self.is_open = False

sl.serial.Serial = FakeSerial
import tempfile
out = tempfile.mkdtemp(prefix="scale_logger_test_")
shutil.rmtree(out, ignore_errors=True)
args = types.SimpleNamespace(port="FAKE", baud=115200, outdir=out, prefix="scale", echo_stat=False, dtr_high=False, no_stdin=True)
import io, contextlib
def mk():
    with contextlib.redirect_stdout(io.StringIO()): return sl.Logger(args)
def step(lg, n=50):
    with contextlib.redirect_stdout(io.StringIO()):
        for _ in range(n):
            if lg.ser: FakeSerial.esp.pump()          # the firmware drains continuously
            data = lg.ser.read(lg.ser.in_waiting or 1) if lg.ser else b""
            if data:
                lg.rxbuf += data
                while (i := lg.rxbuf.find(b"\n")) >= 0:
                    line = bytes(lg.rxbuf[:i]); del lg.rxbuf[:i+1]; lg.handle(line)
            lg.periodic()
            if not data and not FakeSerial.esp.out and FakeSerial.esp.drain >= len(FakeSerial.esp.ring) and FakeSerial.esp.pending_want is None: break
def connect(lg):
    with contextlib.redirect_stdout(io.StringIO()): assert lg.connect()
def written():
    seqs = []
    for f in sorted(os.listdir(out)):
        if f.endswith(".csv"):
            for line in open(os.path.join(out, f), encoding="utf-8"):
                m = re.match(r"^[^,]+,(-?\d+),(\d+),(\d+),([A-Z_]+)", line)
                if m: seqs.append((int(m[2]), int(m[3])))
    return seqs
def check(label, expect_boots):
    seqs = written()
    ok = True
    for b in expect_boots:
        s = [q for bb, q in seqs if bb == b]
        if s != sorted(set(s)): ok = False
    dups = len(seqs) - len(set(seqs))
    print(f"{label:<44} lines={len(seqs):4d} dups={dups} in_order={ok} last={seqs[-1] if seqs else None}")
    return seqs

# 1 fresh start
esp = FakeESP(boot=7, ring_lines=500); FakeSerial.esp = esp
for i in range(20): esp.log("STAT", f"1,{i},0,11,1,0,0,0,0,IDLE_OFF,0,0,0x0")
lg = mk(); connect(lg); step(lg)
s = check("1 fresh start (HELLO 0 0 -> full replay)", [7]); assert [q for _, q in s] == list(range(1, len(s) + 1))
assert esp.settimes == 1, esp.settimes
# 2 live lines, then a disconnect with lines lost in transit, reconnect
for i in range(10): esp.log("STAT", "live"); esp.pump()
step(lg)
for i in range(15): esp.log("STOP", f"{i},1,S1,15.000,up,24000,0,1,2,3,2026-12-09,W,0,0x0"); esp.pump(lose=True)
with contextlib.redirect_stdout(io.StringIO()): lg.disconnect("test")
connect(lg); step(lg)
s = check("2 disconnect, 15 lines lost in transit", [7]); qs = [q for b, q in s if b == 7]; assert qs == list(range(1, esp.seq + 1)), (qs[-5:], esp.seq)
# 3 gap mid-stream: drop one line in transit while connected
esp.log("EV", "X"); esp.pump(lose=True); esp.log("EV", "Y"); esp.pump()
step(lg); lg.last_hello = -1e9; step(lg)
s = check("3 gap while connected -> replay request", [7]); qs = [q for b, q in s if b == 7]; assert qs == list(range(1, esp.seq + 1)), qs[-5:]
# 4 ESP reboot with the port dropping (new boot, BOOT line -> SETTIME)
st0 = esp.settimes
esp2 = FakeESP(boot=8, ring_lines=500); FakeSerial.esp = esp2
for i in range(5): esp2.log("STAT", "after boot")
with contextlib.redirect_stdout(io.StringIO()): lg.disconnect("usb gone")
connect(lg); step(lg)
s = check("4 reboot: new boot replayed from seq 1", [7, 8]); q8 = [q for b, q in s if b == 8]; assert q8[0] == 1 and q8 == sorted(q8), q8[:5]
assert esp2.settimes == 1, esp2.settimes   # connect only (BOOT replayed right after)
# 5 ring overflow while the PC is away: oldest lines gone -> GAP note, rest in order
with contextlib.redirect_stdout(io.StringIO()): lg.disconnect("pc away")
small = esp2; small.cap = 30
for i in range(100): small.log("STAT", "away"); small.pump(lose=True)
connect(lg); step(lg)
s = check("5 ring overflow while away", [7, 8]); q8 = [q for b, q in s if b == 8]
print("   lost_on_esp32 counted:", lg.counts["lost_on_esp32"], " first after gap:", q8[-30:][0] if len(q8) > 30 else q8)
# 6 logger restart: state file resumes, no duplicates
lg.state.save(force=True); lg.files.close()
lg2 = mk(); connect(lg2); step(lg2)
for i in range(3): small.log("EV", "after restart"); small.pump()
step(lg2)
s = check("6 logger restart resumes from its state file", [7, 8])
# 7 malformed garbage (boot ROM text) is kept as raw text and does not break sequencing
small.out += b"ESP-ROM:esp32s3-20210327\r\n"; small.log("EV", "Z"); small.pump(); step(lg2)
s = check("7 raw text line kept, sequence intact", [7, 8])
print("raw lines:", lg2.counts["raw"], " replay requests:", lg.counts["replay_requests"] + lg2.counts["replay_requests"])
print("files:", sorted(os.listdir(out)))
print(open(os.path.join(out, "heartbeat.txt")).read())
