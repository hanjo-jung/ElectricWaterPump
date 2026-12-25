# 유압 센서 필터 교체 및 유압 상실 경고 추가

버전: 1.3 · 날짜: 2026-12-25

브랜치: `oil-pressure-median-filter` (main 미머지, 실차 미검증)

| 커밋 | 내용 |
|---|---|
| `d081cc1` | Replace oil pressure Kalman filter with median + EMA |
| `20f5f4f` | Add oil pressure loss warning |

변경 파일: `EWPController/EWPController.ino`

---

## 1. 유압 필터 교체: SimpleKalmanFilter → 오버샘플링 + median-5 + EMA

### 배경

유압 센서 입력에 튀는 값이 많아 `SimpleKalmanFilter(1, 1, 0.01)`을 적용해 두었으나, 다음 문제가 확인되었다.

- 라이브러리의 오차 갱신식이 표준 Kalman과 다르다.
  `e_est = (1-K)·e_est + |Δ|·q`
  - 신호가 안정되면 `e_est → 0`, K가 0.004까지 떨어져 시정수 약 12초의 느린 저역통과 필터가 된다.
  - 스파이크가 들어오면 `|Δ|·q` 때문에 오히려 게인이 커진다.
- Kalman은 가우시안 노이즈 전제라 임펄스형 스파이크 제거에 맞지 않는다(median이 표준 해법).
- 지연 때문에 LCD의 "최대 psi @ RPM"이 낮게 표시되고, 유압 상실도 늦게 보인다.

### 시뮬레이션 비교

20Hz, 노이즈 σ0.5psi, 3% 확률로 ±15–40psi 스파이크.

| 시나리오 | 실제 | 기존 Kalman | median5 + EMA |
|---|---|---|---|
| 0.6초 블립 25→65psi, 피크 | 65 | 47.4 | 64.0 |
| 유압 상실 25→3psi, 10psi 미만 표시까지 | – | 1.05초 | 0.25초 |
| 아이들 최대 오차 | – | 0.62 | 0.94 |
| 5분 아이들 후 시정수 | – | 약 12초 | 고정 |

### 변경 내용

- `ReadOilPressureVoltage()`: `analogRead` 4회 평균 → 최근 5샘플 median → EMA(α=0.3, 20Hz에서 약 0.15초).
- 필터를 psi가 아닌 전압 단계에 적용한다. 0 psi 미만 클램프는 필터 뒤에서 하므로 0 근처 값이 위로 치우치지 않는다.
- `SimpleKalmanFilter` 의존성 제거.

| 상수 | 값 | 의미 |
|---|---|---|
| `OPOversample` | 4 | 샘플당 `analogRead` 평균 횟수 |
| `OPMedianSize` | 5 | 연속 2샘플까지의 스파이크 제거 |
| `OPEmaAlpha` | 0.3 | 평활 계수 |
| `OPSampleMs` | 50 | 샘플 주기(20Hz) |

## 2. VoltOffset 보정 방식 변경

- **기존:** 엔진 회전 중 필터 전 단일 원시 샘플이 0.1–0.5V면 `VoltOffset = 0.5 - V`. 글리치 한 번으로 최대 약 14.5psi 오프셋이 리셋 전까지 남을 수 있었다.
- **변경:** 키 온 후 시동 전(`RPM == 0` 수신, `!HasEngineStarted`)에만, 필터된 전압으로, 20샘플(약 1초) 이상 쌓인 뒤 갱신한다(`CalibrateOilPressureOffset()`).
- 0.1–0.5V 범위 조건은 유지(0.1V 미만은 단선으로 보고 무시).
- 주의: 키 온 후 1초 이내에 크랭킹하거나 주행 중 컨트롤러가 리셋되면 그 주행에서는 보정되지 않는다(`VoltOffset = 0`).

## 3. 유압 상실 경고

### 샘플링 구조

유압은 RPM 패킷(`0x140`) 수신 시가 아니라 `loop()`의 `SampleOilPressure()`에서 50ms마다 읽는다. CAN이 끊겨도 유압 감시가 계속된다. `psi@RPM` 로그(`AddToOPLog`)도 여기서 쌓는다(RPM이 유효하고 0보다 클 때).

### 판정 기준 (`MinOilPsi()`)

| RPM | 경고 하한 | 해제 기준 (하한 + 3) |
|---|---|---|
| 500–1500 | 6 psi | 9 psi |
| 1500–3000 | 15 psi | 18 psi |
| 3000–4500 | 25 psi | 28 psi |
| 4500+ | 35 psi | 38 psi |
| RPM 정보 없음 (2초 이상 미수신) | 5 psi | 8 psi |

하한값은 보수적인 출발값이며 실측으로 조정이 필요하다.

### 상태 전이 (`CheckOilPressure()`)

- `NORMAL → DIP`: 하한 미만이 0.3초 지속. `OPDipCount` 증가(코너 오일 쏠림 등 순간 저하 기록).
- `DIP → LOSS`: 하한 미만이 2초 지속.
- `→ NORMAL`: 하한 + 3psi 이상이 1초 유지.
- `SENSOR_FAULT`: 필터된(EMA) 전압이 0.1V 미만 또는 4.8V 초과. 다른 상태보다 우선.
- median 전압이 0.1–4.8V 밖인 샘플은 DIP/LOSS 판정과 `psi@RPM` 로그에서 건너뛴다(타이머 리셋 없음).
  - 이전에는 고RPM에서 단선되면 EMA가 0V로 내려오는 동안 하한 미만이 0.3초를 넘어 DIP(비프, `!` 이력)가 FAULT보다 먼저 걸렸다(3500rpm·45psi: 500ms DIP → 550ms FAULT).
  - FAULT 진입 자체는 EMA 기준으로 두어 0V 노이즈 스파이크로 인한 거짓 FAULT를 막는다. median 기준으로 바꾸면 5샘플 중 3개만 0V여도 FAULT가 되어 LOSS 타이머가 리셋될 수 있다.
- 판정 제외: RPM 500 미만, 시동 후 3초 이내. RPM 정보가 없으면 `HasEngineStarted`로 엔진 동작을 가정.

### 출력

**LCD** (단색 백라이트, 역상은 CGRAM 커스텀 문자로 구현)

```
          0123456789012345
row 0:    ---  O--- W---°C      col 4: DIP 표시 (' ' / '!' / 역상 '!')
row 1:    ---psi@-- P    %      col 0-7: 경고 문구
```

| 상태 | 표시 |
|---|---|
| LOSS | row 1에 `OIL LOW!`를 0.5초마다 일반/역상으로 깜박임 |
| SENSOR_FAULT | row 1에 `OP SENS?`, row 0 현재 유압은 `---` |
| DIP 또는 LOSS 진행 중 | row 0 col 4에 역상 `!` |
| 이번 시동 이후 DIP 이력 있음 | row 0 col 4에 일반 `!` |
| 정상 복귀 | `---psi@--` 템플릿 복원 |

- 역상 글리프: O, I, L, W, ! (CGRAM 0–4), 역상 공백은 ROM `0xFF`.
- 경고 표시는 CAN 오류 상태와 무관하게 갱신된다(`Display()` → `DispOilWarning()`).

**부저** (선택)

- `const int BuzzerPin = -1;`을 핀 번호로 바꾸면 활성화된다. HIGH일 때 울리는 능동형 부저를 가정한다(전류가 크면 트랜지스터 사용).
- 권장 핀: D8. 사용 중인 핀: D2/D3(LCD I2C), D4, D9(모터), D12(스위치), D14–17(CAN SPI), A0.

| 상태 | 패턴 |
|---|---|
| DIP 진입 | 200ms 1회 |
| LOSS | 2Hz로 계속 |
| SENSOR_FAULT 진입 | 100ms 1회 |

#### 권장 부저 사양

12V 능동형 피에조 부저를 트랜지스터로 구동하는 구성을 권장한다.

| 항목 | 권장 사양 | 이유 |
|---|---|---|
| 형식 | 능동형(발진회로 내장), 피에조 | 자기식보다 전류가 적고 코일 역기전력이 없음 |
| 발음 방식 | 연속음(continuous) | 내장 단속(pulse) 타입은 코드의 200ms·100ms·2Hz 패턴과 충돌 |
| 정격 전압 | 12V, 동작 범위 3–24V 또는 6–16V 이상 | 엔진 동작 중 13.5–14.5V, 크랭킹 중 9V 전후를 모두 견뎌야 함 |
| 소비 전류 | 12V에서 30mA 이하 | 일반 피에조 경보기는 10–20mA |
| 음압 | 85dB 이상 @10cm, 소음이 큰 차량은 95dB 이상 | 주행 중 실내 소음(70–80dB)보다 커야 함 |
| 주파수 | 2–4kHz | 엔진·노면 소음(저역)과 겹치지 않고 귀가 민감한 대역 |
| 응답 | 수 ms 이내 기동 | 100ms 짧은 울림이 들려야 함 |
| 동작 온도 | –30~+85°C 이상 | 여름 실내, 대시보드 안쪽 |
| 장착 | 패널 장착형 또는 리드선 타입, 실내 설치 | 엔진룸 설치 시 IP65 이상 필요 |

검색어 예: "12V active piezo buzzer continuous 3-24V 95dB". 데이터시트에서 *continuous* 표기와 정격 전류를 확인한다.

#### 구동 회로

```
차량 IGN 12V ──(퓨즈 0.5–1A)──┬── 부저 (+)
                              │
                         부저 (−)
                              │
                         C (NPN: BC337 / 2N2222 / S8050)
D8 ──[1kΩ]──┬────────── B
            │           E ── GND (컨트롤러와 공통)
          [10kΩ]
            │
           GND
```

- 1kΩ 베이스 저항: 베이스 전류가 약 4mA이므로 부저 전류 100mA 이하까지 포화 구동이 충분하다.
- 10kΩ 풀다운: Leonardo가 리셋되거나 부트로더가 도는 동안(최대 약 8초) 핀이 플로팅되어 부저가 오동작하는 것을 막는다.
- MOSFET을 쓸 경우 로직 레벨 제품(2N7000, AO3400 등)에 게이트 100Ω과 풀다운 100kΩ을 쓴다.
- 자기식 부저를 쓰면 부저 양단에 1N4148 플라이백 다이오드를 역방향으로 단다.

#### 5V 직결 시 제약

- Leonardo 핀은 권장 20mA, 절대 최대 40mA다. 5V 자기식 능동 부저(보통 25–35mA)는 직결하면 안 된다.
- 직결하려면 15mA 이하인 5V 피에조 능동형만 쓴다. 이 경우 음압이 80–85dB 수준이라 주행 중에는 잘 안 들릴 수 있다.

#### 전원 분리

센서 5V를 Arduino 5V에서 공급(비율계 측정)하는 경우, 부저를 같은 5V 레일에 물리면 부저가 울릴 때마다 생기는 전류 리플이 A0 측정값에 섞인다. LOSS 상태의 2Hz 경보 중에는 유압 판독이 흔들릴 수 있다. 부저 전원은 차량 12V에서 따로 받고 GND만 공통으로 묶는다.

### 조정용 상수

`OPMonitorMinRpm`(500), `OPStartDelayMs`(3000), `OPDipMs`(300), `OPLossMs`(2000), `OPRecoverMs`(1000), `OPHysteresisPsi`(3), `OPNoRpmMinPsi`(5), `OPSensorMinVolt`(0.1), `OPSensorMaxVolt`(4.8), `RpmStaleMs`(2000).

## 4. 노이즈 근본 원인 점검 (하드웨어)

소프트웨어 필터보다 하드웨어 쪽 조치가 더 효과적인 경우가 많다. 필터 교체와 별개로 다음을 함께 점검한다.

| 항목 | 조치 | 이유 |
|---|---|---|
| 센서 전원 | 센서 5V를 Arduino 5V(=ADC 기준전압)에서 공급 | 비율계(ratiometric) 측정이 된다. 다른 5V 소스를 쓰면 전원 리플이 그대로 측정값에 실린다. |
| RC 필터 | A0 핀 바로 앞에 RC 저역통과 필터(예: 1kΩ + 1µF, fc≈160Hz) | 50ms 샘플링보다 빠른 고주파 노이즈를 ADC 앞에서 걸러낸다. |
| 접지 | 센서 접지를 엔진 블록이 아닌 컨트롤러 GND와 공통으로 | 블록 접지는 점화·스타터 전류로 접지 전위가 흔들린다. |
| 배선 | 신호선을 점화 계통과 MD10C 모터 배선에서 떨어뜨림 | 모터 PWM 스위칭 노이즈가 스파이크의 원인으로 의심된다. |

## 5. 유압 CAN 송출

측정한 유압을 차량 CAN 버스로 송출해 RaceChrono 같은 로거에서 받을 수 있게 한다. 프레임 형식은 GR86/BRZ(ZN8/ZD8)용 Ansix Auto 유압 CAN 키트와 같게 맞춰, 그 키트용 채널 설정을 그대로 쓸 수 있게 했다.

| 항목 | 값 |
|---|---|
| CAN ID | `0x171`(10진 369), 표준 11비트 |
| DLC | 8 |
| 데이터 | byte 7 = psi(×1, 0–255, 255 초과는 255), 나머지 바이트 0 |
| 주기 | 100ms(10Hz) |

- 송출 값은 필터된 유압(LCD 현재값과 같은 값)이다. `SampleOilPressure()`가 갱신하고 `loop()`의 `SendOilPressureCan()`이 주기마다 보낸다.
- 송출하지 않는 경우: CAN 오류 상태(`IsCANBusError`, MCP2515 초기화 전일 수 있음), `SENSOR_FAULT`. 로거에 거짓 0psi가 찍히는 것보다 프레임이 끊기는 편이 낫다고 판단했다.
- median 전압이 범위 밖인 샘플은 DIP/LOSS 판정과 마찬가지로 건너뛰고 직전 값을 유지한다.
- 송출 실패는 `OPCanTxFailCount`로 세고 `DEBUG2`에서 출력한다.

### GT86 전기형(ZN6)에서의 주의

- GR86과 GT86은 순정 CAN ID 체계가 다르다. 이 프로젝트가 수신하는 ID는 GT86 기준이다.
  - GT86: RPM `0x140`, 수온·유온 `0x360`.
  - GR86: RPM `0x40`, 유온 `0x345`.
- 공개 자료상 `0x171`은 GT86 전기형에서 쓰이지 않는다.

| 출처 | 확인 내용 |
|---|---|
| [timurrrr/ft86 `can_bus/gen1.md`](https://github.com/timurrrr/ft86/blob/main/can_bus/gen1.md) | 전기형 공회전 10초 동안의 ID 목록 36개에 `0x171` 없음 |
| [wiretap/brz_cangateway](https://github.com/wiretap/brz_cangateway/blob/master/cangateway.ino) | ECU ROM에서 추출한 ID 목록에 `0x171` 없음 |
| [timurrrr/ft86 `can_bus/gen2.md`](https://github.com/timurrrr/ft86/blob/main/can_bus/gen2.md) | GR86 공회전 ID 목록에도 `0x171` 없음(Ansix가 빈 ID를 고른 것으로 보임) |
| [RaceChronoDiyBleDevice `can_db/ft86.md`](https://github.com/timurrrr/RaceChronoDiyBleDevice/blob/master/can_db/ft86.md) | 수신 ID `0x140`(RPM `bitsToUIntLe(raw,16,14)`), `0x360`(유온 `C-40`, 수온 `D-40`)이 코드와 일치 |

- GT86 전기형 ID 목록(gen1.md): `0x18, 0xD0–0xD4, 0x140–0x142, 0x144, 0x152, 0x156, 0x280, 0x282, 0x284, 0x360, 0x361, 0x370, 0x372, 0x374, 0x375, 0x37A, 0x3D1, 0x440, 0x442, 0x44D, 0x46C, 0x4C1, 0x4C3, 0x4C6, 0x4C8, 0x4DC, 0x4DD, 0x63B, 0x6E1, 0x6E2`.
- 한계: 이 목록은 OBD 6/14번 핀 버스에서 공회전 중에 잡은 것이다. 주행 중, 진단기 연결 중, 옵션 장비가 있을 때만 나오는 ID는 빠졌을 수 있다. 그래서 `OPCanTxEnabled`의 기본값은 `false`이고, 실차에서 확인한 뒤 켠다.
- brz_cangateway의 `0x144` 주석("OilTemp, CoolantTemp")은 틀렸다. 수온·유온은 `0x360`이다.
- 확인 방법: `DEBUG2`로 빌드하면 `SetMaskFilt()`가 마스크/필터를 걸지 않아 버스의 모든 ID가 시리얼로 덤프된다. 공회전뿐 아니라 주행 중에도 `171`이 보이지 않는지 확인한다.
- 충돌하면 `CanIdOPTx`만 바꾸고 로거 채널의 ID도 같이 바꾼다.

| 상수 | 값 | 의미 |
|---|---|---|
| `OPCanTxEnabled` | `false` | 송출 on/off. 기본은 꺼짐이며 ID 확인 후 `true`로 바꾼다 |
| `CanIdOPTx` | `0x171` | 송출 ID |
| `OPCanTxLen` | 8 | DLC |
| `OPCanTxByte` | 7 | psi가 들어가는 바이트 |
| `OPCanTxMs` | 100 | 송출 주기 |

RaceChrono 수동 설정 예: CAN ID 369, 수식 `H`(byte 7, 8비트 부호 없음, 0부터 센 인덱스), 단위 psi.

## 검증

- Arduino IDE로 Leonardo 대상 컴파일 성공.
  - 정상 빌드: 플래시 16,706B(58%), RAM 1,589B(62%).
  - `DEBUG4` 빌드: 플래시 17,962B(62%), RAM 1,681B(65%).
- 판정 로직을 Python으로 옮겨 시나리오 확인:

| 상황 | 결과 |
|---|---|
| 아이들 20psi, 3500rpm 45psi | 경고 없음 |
| 4000rpm에서 1초간 10psi | 0.3초 뒤 DIP, 회복 1초 후 정상, `!` 유지 |
| 5000rpm에서 12psi 지속 | 0.3초 뒤 DIP, 2초 뒤 LOSS |
| 엔진 정지 후 재시동 | 오경보 없음 |
| CAN 끊김 + 3psi | 2초 뒤 LOSS |
| 센서 단선(0V) | 약 0.45–0.55초 뒤 SENSOR_FAULT, DIP 선행 없음 |

- 실차 테스트는 하지 않았다.

## 남은 작업

- [ ] 실차 테스트: `DEBUG4`로 원시 전압·median·EMA와 경고 상태 전이 로그 확인.
- [ ] 열간 시 RPM별 정상 유압을 측정해 `MinOilPsi()` 하한을 정상값의 50–60%로 조정.
- [ ] 급격한 레브업에서 오경보가 나면 `OPDipMs` 증가.
- [ ] 부저 연결 후 `BuzzerPin` 설정.
- [ ] 노이즈 근본 원인 점검([4장](#4-노이즈-근본-원인-점검-하드웨어)): 센서 전원(비율계 측정), A0 앞 RC 필터, 센서 접지, 신호선 배선 분리.
- [ ] `OPLogSize` 주석("5Hz 30sec")과 `DispOilPressure`의 "past 10 seconds" 주석이 실제(20Hz × 150개 = 약 7.5초)와 다름.
- [ ] CAN 송출: 컴파일 확인, `DEBUG2` 덤프로 GT86 버스에서 `0x171` 미사용 확인, RaceChrono에서 수신 확인.
- [ ] 검증 후 `oil-pressure-median-filter` 브랜치를 main에 머지.
