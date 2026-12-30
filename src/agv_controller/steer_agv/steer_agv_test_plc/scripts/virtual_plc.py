"""가상 PLC의 DM 레지스터와 동작 모델. 화면(test_plc_ui)과 나눠 Qt 없이 시험한다."""
import re
import socketserver
import struct
import threading
from time import monotonic_ns

COBOT_MANUAL, DRIVE_MANUAL, AUTO = 0, 1, 2
MODE_NAMES = {AUTO: "자동", DRIVE_MANUAL: "주행 수동", COBOT_MANUAL: "코봇 수동"}
STATE_NAMES = {0: "STOP", 1: "RUNNING", 2: "HOLD", 4: "PAUSE", 8: "ERROR", 16: "INITIALIZE", 32: "FINISH"}


class Registers:
    LIFT_MAX_MM = 4500.0
    MANUAL_LIFT_MMPS = 50.0   # 수동 리프트 속도는 PLC가 정한다.
    JOG_MMPS = 100
    INIT_S = 2.0              # DM105 초기화에 걸리는 시간
    GUIDE_S = 1.5             # DM130 기동부터 DM035 완료까지
    MIN_LIFT_BUSY_S = 0.2     # 짧은 이동에서도 DM033 상승을 PC가 읽을 수 있게 유지한다.

    def __init__(self):
        self.lock = threading.RLock()           # 통신 스레드와 화면이 같은 레지스터를 쓴다.
        self.words = [0] * 131
        w = self.words
        w[1] = AUTO
        w[31] = 1                               # 자동 운전 준비(「스타트」를 누른 상태)
        w[52] = w[53] = 850                     # 가이드 센서 거리 mm
        w[59], w[60], w[61] = 512, 900, 250     # 배터리 51.2 V, 90 %, 25 도
        self.auto_life = True
        self.auto_guide = True
        self.life_at = monotonic_ns()
        self.motion_at = self.life_at
        self.simulate_drive = True
        self.distances = [0.0] * 4  # mm, 내부 적분은 float64로 유지한다.
        self.lift_mm = 0.0
        self.lift_goal = None
        self.lift_age = 0.0
        self.init_left = 0.0
        self.guide_left = 0.0

    def tick(self):
        with self.lock:
            self.advance()

    def advance(self):
        now = monotonic_ns()
        steps = (now - self.life_at) // 1_000_000
        if self.auto_life:
            self.words[0] = (self.words[0] + steps) & 0xffff
        self.life_at += steps * 1_000_000
        dt = (now - self.motion_at) / 1e9
        self.motion_at = now
        self.guide_step(dt)
        if self.simulate_drive:
            self.init_step(dt)
            self.drive_step(dt)
            self.lift_step(dt)

    @property
    def stopped_by_safety(self):
        w = self.words
        return bool(w[4] or w[30] or ((w[50] | w[51]) & 1))

    def guide_step(self, dt):
        if self.guide_left > 0:
            self.guide_left -= dt
            if self.guide_left <= 0:
                self.words[35] = 1

    def init_step(self, dt):
        if self.init_left > 0:
            self.init_left -= dt
            if self.init_left <= 0 and self.words[2] == 16:
                self.words[2] = self.words[3] = 0

    def drive_step(self, dt):
        """속도 지령(자동)과 조그(주행 수동)를 네 휠의 속도와 누적거리로 돌려준다."""
        w = self.words
        cmd = w[103]
        blocked = w[1] != AUTO or not w[31] or self.stopped_by_safety
        running = cmd == 1 and not blocked and not w[25] and w[2] not in (8, 16)
        if w[2] not in (8, 16):
            w[2] = 1 if running else cmd if not blocked and cmd in (2, 4, 32) else 0
        w[3] = int(running or w[2] == 16)
        if w[2] == 2:
            w[25] = 1
        elif w[2] == 32:
            w[25] = 0
        speed = w[106] if w[106] < 32768 else w[106] - 65536
        speed = speed if running else 0
        turn = 0
        if w[1] == DRIVE_MANUAL and not w[25] and w[2] == 0 and not self.stopped_by_safety:
            speed = self.JOG_MMPS * (bool(w[120]) - bool(w[121]))
            turn = self.JOG_MMPS * (bool(w[122]) - bool(w[123])) if not speed else 0
        w[32] = speed & 0xffff
        for i in range(4):
            # 제자리 회전은 앞바퀴 +90도, 뒷바퀴 -90도로 굴린다(왼쪽 회전이 양수).
            wheel_speed = turn or speed
            self.distances[i] += wheel_speed * dt
            w[5+2*i:7+2*i] = self.dint(round(self.distances[i]))
            w[13+2*i:15+2*i] = self.dint(wheel_speed)
            w[21+i] = ((9000 if i < 2 else -9000) if turn else 0) & 0xffff

    @staticmethod
    def dint(value):
        value &= 0xffffffff
        return [value & 0xffff, value >> 16]

    def lift_step(self, dt):
        """DM108 목표로 움직인다. 아웃트리거가 고정돼 있고 자동은 HOLD, 수동은 코봇 수동일 때만."""
        w = self.words
        if self.lift_goal is not None:
            allowed = w[25] and not self.stopped_by_safety and (
                w[1] == AUTO and w[2] == 2 and w[31] or w[1] == COBOT_MANUAL)
            if not allowed:
                self.stop_lift()
            else:
                speed = w[112] if w[1] == AUTO else self.MANUAL_LIFT_MMPS
                remain = self.lift_goal - self.lift_mm
                step = min(abs(remain), speed * dt)
                self.lift_mm += step if remain > 0 else -step
                self.lift_age += dt
                if abs(self.lift_goal - self.lift_mm) < 1e-6 and self.lift_age >= self.MIN_LIFT_BUSY_S:
                    self.stop_lift()
        w[26:28] = self.dint(round(self.lift_mm))
        w[33] = int(self.lift_goal is not None)

    def stop_lift(self):
        self.lift_goal = None
        self.words[124] = 0
        self.words[33] = 0

    def set_lift_goal(self, target_mm):
        if self.lift_goal is None:
            self.lift_age = 0.0
        self.lift_goal = float(min(max(target_mm, 0), self.LIFT_MAX_MM))
        self.words[33] = 1

    def set_drive_simulation(self, enabled):
        self.tick()
        if enabled:
            for i in range(4):
                value, = struct.unpack("<i", struct.pack("<HH", *self.words[5+2*i:7+2*i]))
                self.distances[i] = float(value)
            self.lift_mm = float(struct.unpack("<i", struct.pack("<HH", *self.words[26:28]))[0])
        self.lift_goal = None
        self.simulate_drive = enabled

    # 화면 버튼
    def set_mode(self, mode):
        self.tick()
        self.words[1] = mode

    def set_auto_ready(self, on):
        self.tick()
        self.words[31] = int(on)

    def set_estop(self, on):
        self.tick()
        self.words[30] = int(on)

    def set_obstacle(self, bits):
        self.tick()
        self.words[50] = bits

    def set_error(self, code):
        self.tick()
        self.words[4] = code
        if code:
            self.words[2] = 8
        elif self.words[2] == 8:
            self.words[2] = 0

    def written(self, start, count):
        """PC가 쓴 기동 워드를 실제 PLC처럼 한 번 처리하고 지운다."""
        w = self.words
        touched = range(start, start + count)
        if 130 in touched and w[130] == 1:
            w[130] = w[35] = 0
            self.guide_left = self.GUIDE_S if self.auto_guide else 0.0
        if not self.simulate_drive:
            return
        if 104 in touched:
            w[104] = 0
        if 105 in touched and w[105]:
            w[105] = 0
            self.stop_lift()
            w[2], w[3], self.init_left = 16, 1, self.INIT_S
        if 108 in touched and (self.lift_goal is not None or w[1] == AUTO and w[2] == 2):
            if w[108] != round(self.lift_mm) or self.lift_goal is not None:
                self.set_lift_goal(w[108])
        if 124 in touched and w[124]:
            if w[1] == COBOT_MANUAL and w[25]:
                self.set_lift_goal(w[108])
            else:
                w[124] = 0
        if 125 in touched and w[125]:
            self.stop_lift()
        if 126 in touched and w[126]:
            w[126] = 0
            if w[1] == COBOT_MANUAL:
                w[25] = 1
        if 127 in touched and w[127]:
            w[127] = 0
            if w[1] == COBOT_MANUAL and self.lift_mm <= 0 and self.lift_goal is None:
                w[25] = 0

    def reply(self, request):
        """RD/RDS/WR/WRS의 UINT16 요청을 검증한 뒤 한 번에 반영한다."""
        with self.lock:
            return self.handle_request(request)

    def handle_request(self, request):
        self.advance()
        fields = request.split()
        if len(fields) < 2:
            return b"E0"
        op, dm, *args = fields
        match = re.fullmatch(rb"DM([0-9]{1,3})(?:\.U)?", dm)
        if not match or op not in (b"RD", b"RDS", b"WR", b"WRS"):
            return b"E0"
        start = int(match[1])
        if any(not arg.isdigit() or len(arg) > 5 for arg in args):
            return b"E0"
        if op in (b"RDS", b"WRS"):
            if not args:
                return b"E0"
            count = int(args.pop(0))
        else:
            count = 1
        if count < 1 or start + count > len(self.words):
            return b"E1"
        if op in (b"RD", b"RDS"):
            if args:
                return b"E0"
            return b" ".join(b"%05d" % w for w in self.words[start:start+count])
        values = list(map(int, args))
        if len(values) != count or any(w > 65535 for w in values):
            return b"E1"
        if start <= 103 < start + count and values[103-start] not in (0, 1, 2, 4, 16, 32):
            return b"E1"
        self.words[start:start+count] = values
        self.written(start, count)
        return b"OK"

    def client_gone(self):
        """마지막 PC 연결이 끊기면 주행 지령을 지운다."""
        with self.lock:
            if self.simulate_drive:
                self.advance()
                self.words[103] = self.words[106] = 0
                self.drive_step(0.0)

    def summary(self):
        w = self.words
        lift = f"{self.lift_mm:,.0f} mm" + (f" → {self.lift_goal:,.0f}" if self.lift_goal is not None else "")
        speed = w[32] if w[32] < 32768 else w[32] - 65536
        return (f"시스템 모드 {MODE_NAMES.get(w[1], w[1])} · 운전 준비 {'됨' if w[31] else '안 됨(스톱)'} · "
                f"상태 {STATE_NAMES.get(w[2], w[2])} · 아웃트리거 {'고정' if w[25] else '해제'} · 리프트 {lift} · "
                f"속도 {speed} mm/s · 배터리 {w[60] / 10:.0f} %"
                + (f" · 오류 {w[4]}" if w[4] else "") + (" · 비상정지" if w[30] else ""))


class PlcServer:
    """PC 요청에 따로 답하는 통신 스레드. 화면이 늦게 그려져도 응답이 늦지 않는다(AGV 노드 한도 0.2초)."""

    def __init__(self, bank, port):
        self.bank = bank
        self.connections = set()
        self.last_request = "대기"
        outer = self

        class Handler(socketserver.BaseRequestHandler):
            def handle(self):
                outer.connections.add(self.request)
                buffer = b""
                try:
                    while chunk := self.request.recv(4096):
                        buffer += chunk
                        while b"\r" in buffer:
                            frame, buffer = buffer.split(b"\r", 1)
                            if len(frame) > 2048:
                                return
                            self.request.sendall(bank.reply(frame) + b"\r\n")
                            outer.last_request = frame.decode("ascii", "replace")[:80]
                        if len(buffer) > 2048:
                            return
                except OSError:
                    pass
                finally:
                    outer.connections.discard(self.request)
                    if not outer.connections:
                        bank.client_gone()

        class Server(socketserver.ThreadingTCPServer):
            allow_reuse_address = True
            daemon_threads = True
            block_on_close = False

        self.server = Server(("127.0.0.1", port), Handler)
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.1}, name="plc-server",
                         daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        for connection in list(self.connections):
            try:
                connection.shutdown(2)
            except OSError:
                pass
