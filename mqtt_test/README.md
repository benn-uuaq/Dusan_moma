# mqtt_test

RCS 를 장비 없이 시험하는 도구 모음이다. RCS 의 외부 통신은 **ERUT 브로커(MQTT) 하나**와
TPAC(Modbus TCP 502)뿐이라, 도구도 그 둘을 흉내 낸다. (사내 MC MQTT 와 그 시뮬레이터
`mqtt_job_sim.py` 는 2026-10-07 에 뺐다 — 지금은 MQTT Explorer, 나중에는 랜선으로 ERUT 쪽 PC 와 붙는다.)

| 도구 | 하는 일 |
|---|---|
| `erut_sim.py` | ERUT Robot Service(MQTT 브릿지) 대역 — 모재 · 구역 계획 · 스캔 값을 넣고 버튼으로 명령, 자동 진행 (if-0.21) |
| `alarm_sim.py` | RCS 를 찔러 `evt/error` 를 내게 하는 장애 조작판 |
| `tpac_encoder_sim.py` | RCS TPAC 브리지에 붙어 동기 신호를 보는 모니터 |
| `tpac_tcp_sim.py` | TPAC 쪽 Modbus TCP 서버 단독 모의기 |
| `run_sim_test.py` | 로봇 시뮬레이터 + ROS 노드 + RCS 를 띄워 전체 경로 자동 검증 |

시뮬레이터용 브로커가 없으면 이 PC 에 mosquitto 를 띄운다(`mosquitto -p 1883`). RCS 연결 설정의
「ERUT Broker 주소」를 `127.0.0.1` 로 두면 RCS 와 시뮬레이터가 같은 브로커로 붙는다.

## 실행 환경

`tkinter`(표준 라이브러리)와 `paho-mqtt`만 있으면 되고(`pip install paho-mqtt`), ROS 나 RCS 코드(`smr_operator_ui`)에는 의존하지 않는다(`run_sim_test.py` 만 예외). Windows 에서도 그대로 실행할 수 있다.

### WSL 에서 마우스 포인터가 안 보일 때 — Windows 로 띄우기

WSLg(WSL 2.7 / WSLg 1.0.73)에서는 X11 창이 커서를 지정하면 Windows 쪽 포인터가
숨겨진다. Tk 는 X11 로만 뜨므로 Tk 시뮬레이터(`erut_sim`·`alarm_sim`·`tpac_encoder_sim`)
위에서 포인터가 사라진다(RCS 는 Qt/Wayland 라 괜찮다). 이때는 Windows 파이썬으로 띄운다.

```bash
mqtt_test/win_sim.sh erut_sim
```

- Windows 파이썬에 `paho-mqtt` 필요: `py -m pip install paho-mqtt`
- 기본 포트가 **1884** 로 잡힌다. Windows 쪽 `localhost:1883` 은 Windows mosquitto 가
  쓰고 있어서, WSL mosquitto 에 localhost 전용 1884 리스너를 더했다
  (`/etc/mosquitto/conf.d/windows_sims.conf`). Windows `localhost:1884` → WSL 브로커
  (RCS 가 쓰는 브로커)로 간다.

## 장애·알람 조작판 (`alarm_sim.py`)

```bash
python3 mqtt_test/alarm_sim.py
```

실제 장애 수집이 아직 없어서 버튼으로 장애를 만든다. **이 도구가 직접 `evt/error` 를 쏘지 않고 RCS 를 찔러서 RCS 가 발행하게** 한다 — 그래야 보이는 메시지가 실제 경로 그대로다.

```
[alarm_sim] --3s/test/inject/error--> [RCS] --erut/robot1/evt/error--> [ERUT]
```

`level` 이 `stop`/`estop` 이면 진행 중 작업이 자동 일시정지되고, `req/reset` 으로 해제된다. 주입 토픽(`3s/test/inject/error`)은 시험용이라, 실제 장애 수집이 붙으면 빼도 된다.

## ERUT 시뮬레이터 (`erut_sim.py`)

협력사 ERUT 의 Robot Service(MQTT 브릿지) 역할을 대신해 RCS와 통신을 시험한다. 규격은 이 폴더의 `MQTT_인터페이스/ERUT_검사로봇_MQTT_표준인터페이스_if-0.21.xlsx`(탭6·7 은 ERUT 내부라 3S 무관). 답의 결과는 맨 바깥 `status_code`, 거절 · 실패의 까닭은 `content.error{code, name, detail}` 로 로그 · 「명령별 마지막 결과」에 보인다.

- 값: 모재(원통 · 곡판 · 원통 상단면 · 평판, 벽 두께 — `geometry`), 구역 계획(격자 또는 직접 입력 → 구역마다 `area`), 스캔(좌 · 우 끝 이동높이, 속도 두 칸, 홀더 채널 수), Job ID.
- 속도(if-0.20): 「스캔 속도 mm/s」(`speed_mm_s` — 스캔 줄)와 「이동 속도 비율 %」(`speed_pct` — 접근 · 3점 측정 · 줄 바꿈 · 구역 사이 이동)는 별개의 값이다. 하나는 비워도 된다(칸을 싣지 않는다). 장비가 알린 최고 스캔 속도 · 구역 한도를 넘으면 화면에 알린다.
- 벽 두께(`thickness`): 어느 모양이든 싣는다. 비우면 싣지 않는다(상단면은 필수).
- 구역 직접 입력: 「직접 입력」을 고르면 「구역 · 작업 경로 편집」 창이 열린다. 처음에는 지금 격자로 채워져 있고, 구역마다 이름 · x · y 범위를 고치고 더하고 지우고 차례를 바꾼다. 표의 차례가 검사 차례다.
- 구역마다 스캔 줄: 편집 창 오른쪽에 한 줄에 `시작 x, 끝 x, 높이 y` 또는 높이만 적는다. 「지금 경로 채우기」로 지금 경로를 적어 놓고 고칠 수 있다. 비우면 공통 값(이동높이 · 오르는 높이)을 쓴다. 규격에 어긋나거나 RCS 가 못 하는 줄(오른쪽 끝에서 시작 · 구역 폭보다 짧은 줄)은 경고만 하고 적은 그대로 보낸다. 경로는 구역마다 prepare · start 에 실린다 — `plan_info` 에는 경로를 싣는 칸이 없다.
- 홀더 여백 좌우 · 상하: 구역 사각형(`outline`)에서 홀더 중심 범위(`area`)까지의 거리. 0 이면 둘이 같다.
- 미리보기 「전체 작업 경로」: 모든 구역의 스캔 줄과 구역을 도는 차례(점선)를 그린다.
- 원통 상단면(if-0.20 `cylinder_top`): 벽 두께(`thickness`)와 `surface` top 을 싣는다. RCS 는 로봇 태스크가 dusan_v8 일 때만 받는다(v7 이면 501 E6501). 한 구역을 한 줄로만 훑어 이동높이는 쓰지 않고, `scan.lines` 와 상단면 마킹은 501 이다. x 는 벽 두께 한가운데 원의 둘레(π × (지름 − 두께)), y 는 바깥 가장자리 0 에서 안쪽으로 벽 두께까지다 — 구역 세로 · 이동높이 · 오르는 높이가 모두 안쪽으로 가는 거리다. 「지름 · 두께로 한 바퀴 채우기」가 한 행짜리 구역을 만든다. 미리보기는 폭 방향만 늘려 그린다.
- 모양마다 따로 두는 값: 구역 계획(직접 입력한 표 포함) · 스캔 · 작업 · 마킹 · 고른 구역. 모양을 바꾸면 그 모양의 값으로 바뀌고, 「현재 값 저장」은 모든 모양을 함께 남긴다. 모재 치수는 함께 쓴다. 예전 저장 파일은 그때 고른 모양의 값으로 읽는다.
- 마킹 점(`req/mark`): 「마킹 점 편집」 창에 한 줄에 `이름, x, y`(또는 `x, y`)로 적는다 — 정수 mm, `area` 와 같은 기준, 적은 차례대로 간다. `method` · `marker` 도 여기서 정한다. 비우면 고른 구역 안 두 점을 보낸다. 못 읽는 줄이 있으면 보내지 않는다. 규격의 `mark` 에는 검사면(`surface`) 칸이 없어, 상단면에서는 보내기 전에 묻는다.
- 스캔 줄 목록(if-0.21 `scan.lines`): 「줄마다 오르는 높이」에 `17, 16, 167` 처럼 넣으면 그 차례를 구역 세로 안에서 되풀이해 줄 목록을 만들어 보내고 `pitch_left` · `pitch_right` 는 뺀다. `area` 의 위 끝은 끝 줄 높이다. 비우면 좌 · 우 끝 이동높이로 보낸다. 규격 예시(15줄)는 시작 x 100 · y 75, 구역 500 × 840. RCS 한도는 15줄(`scan_lines_max`)이고, 로봇 태스크가 v7 이 아니거나 로봇 노드가 옛 것이면 501 로 답한다.
- 구역 배치(if-0.21 `req/plan_info`): 「구역 배치 보내기」 · 「배치 지우기」. 장비가 `plan_info` 를 알렸으면 자동 진행이 첫 calibrate 전에 보내고 끝나면 지우며, prepare · start 에 `zone_id` 를 싣는다. 화면 표시용이라 장비는 움직이지 않는다.
- 평판(if-0.21 `flat_plate`): 거치 방식(`mount_type` standing 세움 · lying 눕힘)을 고른다. 지름은 싣지 않는다. RCS 는 아직 둘 다 501 E6501 로 답하는 것이 맞다.
- 정지 시간(if-0.19): pause · abort · resume 뒤 상태가 `stop_latency_ms`(초기화 중 `initialize_stop_latency_ms`) 안에 안 바뀌면 query 로 한 번 묻고, 그래도면 E7203 감이라고 로그에 알린다.
- job_id(if-0.15): 검사마다 다르다 — 구역 job_id 뒤에 검사를 시작한 시각(UTC)을 붙인다(예: `jb00000001-t261210053005Z`). prepare 가 새 시각을 붙이고 이어지는 start 는 그 값을 쓴다. 같은 구역을 다시 검사하면 새 값이 간다. 장비 `evt/info` 의 `interface_version` 이 0.21 과 다르면 로그에 보인다.
- 버튼: query · calibrate · prepare · start · mark · home · pause · resume(리스타트) · abort(스탑) · reset · initialize(초기화), 구역 앞 · 뒤, ▶ 자동 진행(지금 구역부터 끝까지).
- 「현재 값 저장」 — 브로커 · 모재 · 구역 계획 · 스캔 · 마킹(모양마다) · 체크박스 · 고른 구역을 `~/.config/smr-erut-sim/settings.json`(본인만 읽기 0600, 저장소 밖 — `ERUT_SIM_SETTINGS` 로 바꾼다)에 남기고, 켤 때 저장값을 불러온다. 「저장값 불러오기」로 언제든 되돌린다. 브로커 계정 · 비밀번호도 이 파일에만 남는다(저장소에는 적지 않는다). 요청을 만드는 부분(`Plan` · `Requests`)은 RCS 시험(`operator-ui/tests/unit/test_erut_sim_requests.py`)이 RCS 코드로 직접 확인한다.

```bash
python3 mqtt_test/erut_sim.py
```

규격은 `content` 래퍼, 숫자 timestamp, `erut/{장치ID}/…` 응답이다. 현장에서는 이 자리에 MQTT Explorer(나중에는 ERUT 쪽 PC)가 선다.

**▶ 시나리오 자동 진행**이 규격 탭3의 ①~④를 순서대로 밟는다. 각 단계의 응답을 기다렸다가 넘어가고, 못 받으면 멈추고 무엇을 못 받았는지 알린다.

- 브릿지처럼 `erut/status` 를 **5초마다** 다시 낸다. 끄면(연결 해제) RCS 는 20초 뒤 브릿지가 없는 것으로 보고 하던 일을 일시정지한다.
- 마커는 ERUT 것이다. **마커 자동 발사**가 켜져 있으면 `evt/mark_ready` 를 받고 1초 뒤 `req/mark_next` 를 보낸다. 끄면 로봇은 마킹 자리에서 계속 기다린다.
- 상태(`evt/status`)·접촉(`evt/contact`)은 바뀔 때만 한 줄로, 진행률은 `pos`·구역 이름과 함께 보인다.
- 「초기화 initialize」는 명령 둘째 줄 오른쪽의 파란 버튼이다 — 장비를 처음 모습으로 거두고 원점을 비운다. 자동 진행 뒤에 이어 하려면 「다 끝나면 초기화」를 켠다.
- 배터리 · 충전은 RCS 상태 칸에 보인다(차량이 알려 줄 때). 캘리브레이션 총 둘레(`total_length_mm`)는 RCS 가 싣지 않는다.

## TPAC 엔코더 보드 모의기 (`tpac_encoder_sim.py`)

RCS 의 TPAC 브리지(Modbus TCP 서버)에 **클라이언트로 붙어** TPAC 엔코더 보드가 읽는
자리를 그대로 읽는다 — 브리지가 보내는 동기 신호가 제대로 가는지 보는 모니터다.
브리지는 여러 클라이언트를 받으므로 **실제 TPAC 과 동시에** 붙여도 된다.

```bash
python3 mqtt_test/tpac_encoder_sim.py --host 127.0.0.1 --port 502 --connect
mqtt_test/win_sim.sh tpac_encoder_sim --connect      # WSL 에서 포인터가 안 보일 때
```

- 읽는 자리: Coil 16~18(FC1) DO[0] 방향 / DO[1] 스캔 / DO[2] 리셋, Register 1 bit 0~2(FC3),
  Register 400~405 TCP.
- 보여 주는 것: DO 램프와 **FC1 / FC3 일치 여부**, 엔코더 보드처럼 센 라인 수·C-scan 카운터·
  누적 거리·동결 중 이동, 라인별 기록, 신호 변화 로그(직전 상태 유지 시간 — 50 ms 미만이면 빨강),
  최근 20 초 로직 분석기.
- 표준 라이브러리만 쓴다(Windows 파이썬 그대로 실행).

## TPAC Modbus TCP 이동 시뮬레이터 (`tpac_tcp_sim.py`)

TPAC이 Modbus TCP로 로봇 TCP 값을 잘 읽어가는지만 시험하기 위한 독립 도구다.
실제 로봇/Operator UI 없이 이 프로그램 혼자 Modbus TCP **서버** 역할을 하고,
내부적으로 그리는 ㄹ자(지그재그) 경로 값을 레지스터에 실시간으로 채워 넣는다.
pymodbus 등 외부 패키지 없이 표준 라이브러리(tkinter, socket)만 쓴다.

```bash
python3 mqtt_test/tpac_tcp_sim.py
```

**"서버 열기"로 먼저 서버만 연 뒤**(값은 전부 0으로 고정) TPAC이 접속해서
모니터링을 시작하게 하고, 그다음 **"동작 시작"**을 누르면 그때부터 값이 움직인다.
TPAC 쪽에는 화면에 표시되는 "이 PC의 실제 IP"를 알려주면 된다(바인드 주소 자체는
외부에서 접속할 수 있게 기본값 `0.0.0.0`으로 둔다). 레지스터 배치는
`TPAC 연결 가이드`에서 실제 접속 로그로 확인한 것과 동일하다: 주소 1(항상 0),
400~402(TCP X/Y/Z, 0.1mm), 410~412(TCP 속도 X/Y/Z, mm/s). FC3/FC4 읽기만
지원한다(TPAC은 쓰기를 하지 않는다).

이동은 실제 로봇이 그리는 ㄹ자를 그대로 흉내 낸다. 한 줄마다 **가로로 쓸기(Y)
→ 줄 끝에서 한 칸 상승(Z)** 을 반복하는데, 이는 `dus_pass_r`/`dus_pass_l`/`dus_up`
스크립트가 하는 것과 같다. 상승 구간은 `dus_up` 과 똑같이 Z 만 바꾼다.

**X 는 제로점 기준이라 0 과 +75.8 사이만 움직인다.** 로봇이 제로점 좌표계를 Rz 180 도로 뒤집어 내보내므로(반시계 스캔) 깊이가 + 다. 실기가 내보내는 280~285 는
제로점(호의 끝, 벽에 닿은 자리) 기준 변위이고, 검사면이 로봇 쪽으로 볼록해서
호 가운데로 갈수록 로봇이 뒤로 물러나기 때문이다.

```
X =    0     호 양 끝 (= 제로점). 줄이 바뀌는 상승 구간도 여기다.
X =  +75.8   호 가운데 (R844.6 · 호 721 의 새그)
```

**후퇴 동작은 좌표에 섞지 않는다.** 실기에서 벽에서 물러나는 것은 probe_c/l/r 과
goto_zero 에서만 일어나는데, 그 구간은 state 가 6 이 아니라 280~285 로 나가지
않는다. 스캔 중(state 6)의 `dus_up` 은 Z 만 바꾸고 `dus_pass_*` 는 호만 따라가므로
발행되는 X 는 **호의 새그뿐**이다.

한 판(ㄹ자 한 번)을 마치면 물러난 깊이를 유지한 채 시작 자리로 곧장 돌아오고,
**영점에서 2초 쉰 뒤**(`영점 대기(s)` 입력) 다시 그린다. 예전에는 경로를 거꾸로
되짚어 걸어서 Z 가 계단 모양으로 도로 내려왔는데, 실제 로봇에는 없는 동작이라
없앴다. 경로가 시작점으로 **닫혀** 있어 되감을 때 좌표가 튀지 않는다.

속도는 구간마다 **사다리꼴 프로파일**을 따른다 — 코너에서 섰다가 가속도
(기본 400mm/s²)로 올리고 다음 코너 앞에서 같은 비율로 감속한다. 그리고 위치는
**실제로 흐른 시간(monotonic 시계)만큼만** 전진시킨다. "한 틱은 30ms일 것"이라
가정하고 고정 거리를 더하면, 부하가 걸렸을 때 레지스터에는 100mm/s가 나가면서
실제 좌표는 그보다 느리게 움직이는 거짓말이 된다.

**갱신은 2ms 주기이고 윈도우 타이머 눈금을 1ms 로 올려 둔다.** 레지스터
410~412 로 내보내는 속도는 구조상 설정값을 넘을 수 없지만(`v = min(설정속도,
√(2a·s), √(2a·남은거리))`), 받는 쪽이 **좌표 차이로 속도를 계산**하면 갱신 주기가
드러난다. 윈도우 기본 눈금은 15.6ms 라 30ms 를 요청해도 31.2/46.9ms 에 깨어나고,
그 들쭉날쭉함이 폴링 주기와 어긋나면 설정값의 **2.3배**까지 튄다. 눈금을 1ms 로
내리고 갱신을 폴링보다 훨씬 촘촘한 2ms 로 돌리면 **1.04~1.11배**로 줄어든다
(한 틱 4.2µs, CPU 0.2 %). 완전히 없애려면 TPAC 이 410~412 를 그대로 읽으면 된다.

**Windows exe로 만들기** — 이 저장소는 리눅스(WSL)에 있어서 진짜 Windows
실행 파일은 이 환경에서 만들 수 없다. Windows PC에 Python을 설치한 뒤:

```powershell
pip install pyinstaller
mqtt_test\build_tpac_tcp_sim.ps1
```

`mqtt_test\dist\TPAC-TCP-Sim.exe`가 생긴다.

## 자동 검증 스크립트

`run_sim_test.py`는 장비 없이 **전체 경로를 한 번에 확인**한다. 로봇 시뮬레이터와 ROS 노드를 스스로 띄우고, 운영 UI를 headless로 올린 뒤 시나리오를 차례로 돌린다. 끝나면 띄운 프로세스를 정리하고 통과/실패를 종료 코드로 알린다.

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 mqtt_test/run_sim_test.py               # 네 시나리오 전부 (2열 × 3행)
python3 mqtt_test/run_sim_test.py 3 2           # 격자 크기를 바꿔서 (열, 행)
python3 mqtt_test/run_sim_test.py --only rcs io # 고른 것만
```

| 시나리오 | 확인하는 것 |
|---|---|
| `rcs` | RCS 단독 작업('검사 시작'과 같은 격자 순회)이 `1A → 1B → … → 2A …` 를 빠짐없이 도는지. ERUT 가 없으므로 셀마다 원점에서 RCS 가 접촉 2초 뒤 스스로 `scan_go` 를 쓰는지. 작업 영역 레지스터(256~259)가 셀 치수로 실리는지 |
| `erut` | ERUT 표준 if-0.10 한 바퀴 — 자기소개(`evt/info`) → `calibrate`(차량이 QR 에 정렬 → 아웃트리거 고정 — 한 바퀴는 작업자가 미리 돈다, `total_length_mm` = π·지름, 로봇은 움직이지 않고 query `home` 이 home) → `prepare`(값 확인만 — 장비는 그대로, 바로 `evt/ready`) → `start`(차량 이동 → 아웃트리거 고정 → 리프트 → 로봇 3점 측정 → 시작점에서 `evt/contact` attached → 2초 뒤 스캔 · 정수 진행률 · `pos`/`location` 이 실린 `evt/complete`) → `mark`(점에서 로봇이 서서 `evt/mark_ready` ↔ `req/mark_next`) → `home`(`evt/complete action=home`) → 비상정지 → `reset`(`cleared=true`, idle 복귀) |
| `io` | I/O 화면의 로봇 디지털 출력이 레지스터 2 의 그 비트만 바꾸는지, 화면 표시가 로봇 값을 따라오는지 |
| `tpac` | 스캔 구간 신호 DO[0..2] 가 전진·후진·동결 순서대로 나가는지, 스캔 중에 리셋이 서지 않는지 |

로봇 시뮬레이터(`src/elite_robot_controller/tools/elite_robot_simulator.py`)는 지금 로봇 태스크와 **같은 상태 흐름**을 흉내 낸다. `task -p` 로 마킹 태스크를 불러 두면 마킹 흐름(자리에서 278 대기)을 돌고, 홈 스크립트가 오면 끝에 홈 플래그(276)를 세운다 — 차량 고정 대기(309) → 3점 측정(300~305 · 330~355) → 원점 대기(267 허가) → 적심 → ㄹ자 스캔(구간 신호 277) → 완료. 홈 플래그(276)와 태스크 상태(500)도 같이 움직인다.

- `--wall-error 0.3` : 실제 벽이 입력 반지름보다 이만큼 어긋나 있다고 친다(캘리브레이션이 이 값을 잡아낸다).
- `--max-rows 6` : ㄹ자 줄 수 상한. 순회를 보는 게 목적이라 줄을 다 그리지 않는다.

실제 로봇 기구학을 재현하는 것은 아니다 — 경로와 시간은 흉내만 내고, 실장비에서는 그 부분을 로봇이 스스로 채운다.
