# ESP32 Vision Turret · 무인 터렛 (레이더 + 카메라 2축 팬/틸트)

**KR** — 24GHz 레이더(HLK-LD2450)로 먼저 표적을 찾고, ESP32-S3가 깨어나 2축 팬/틸트 서보로 1차 조준하고, 카메라(OpenCV)로 확인·정밀 조준한 뒤 트리거를 한 번 동작시키는 무인 터렛 스타터 프로젝트입니다. 모든 단계는 안전 타임아웃과 함께 4단계 상태 머신으로 동작합니다.

**EN** — An unattended 2-axis pan/tilt turret: an HLK-LD2450 24 GHz radar spots a target and wakes the ESP32-S3, the servos take a first aim from the radar's X/Y coordinates, a camera + OpenCV pass confirms and refines the aim, and a single trigger pulse is issued. The whole sequence is a four-stage state machine with safety timeouts.

```
LD2450 radar (always watching)
      │ target X/Y over UART @256000
      ▼
┌────────────┐  target in range   ┌──────────────┐   aim within ±5°   ┌────────────────┐
│  STANDBY   │ ─────────────────▶ │  RADAR_WAKE  │ ─────────────────▶ │ CAM_VERIFY_AIM │
│ (camera    │                    │ servos slew  │                    │ camera + OpenCV│
│  off, low  │ ◀───────────────── │ to radar aim │ ◀───────────────── │ refines aim,   │
│  power)    │   lost / timeout   └──────────────┘   no LOCK / timeout │ needs "LOCK"   │
└────────────┘                                                        └────────────────┘
      ▲                                                                        │ LOCK + ARM
      │                    cooldown (2.5 s) + single pulse (150 ms)           ▼
      └──────────────────────────────────────────────────────────── ┌────────────────┐
                                                                     │ TRIGGER_FIRE   │
                                                                     └────────────────┘
```

---

## 1. 동작 시퀀스 (4단계 상태 머신)

사용자가 원하는 흐름은 **"레이더로 감지되면 웨이크온 ESP32-S3 → CAM으로 확인하고 → 쏘기"** 입니다. `src/main.cpp`의 `Mode` 열거형과 `updateMission()`이 이 순서를 그대로 구현합니다.

| 단계 | 들어가는 조건 | 하는 일 | 나가는 조건 |
|---|---|---|---|
| **SLEEP / STANDBY** | 부팅 직후, 임무 완료 후, 표적 소실 후 | 서보는 중앙(90/90)에 주차, 카메라 전원/스트림 사용 안 함, CPU는 대기. LD2450 UART만 계속 파싱 | 레이더에 `RADAR_MIN_RANGE_MM`(0.2 m) ~ `RADAR_MAX_RANGE_MM`(6 m) 표적이 나타나면 → **RADAR_WAKE** |
| **RADAR_WAKE** | STANDBY에서 표적 감지 | 레이더 X/Y로 `atan2(X, Y)` 팬 각도 + 거리 기반 틸트 힌트를 계산해 서보를 부드럽게 선회(180 °/s). 카메라 전원 ON | 팬·틸트가 목표 ±5° 이내 → **CAM_VERIFY_AIM**. 4초 안에 못 도달하거나 표적 소실 → **STANDBY** |
| **CAM_VERIFY_AIM** | 1차 조준 완료 | 카메라 영상(온디바이스 또는 PC OpenCV)으로 표적 확인, 영상 중심 오차로 미세 조정. 확인되면 호스트가 `LOCK` 전송 | `LOCK` 수신 + `ARM` 상태 → **TRIGGER_FIRE**. 3초간 LOCK 없거나 표적 소실 → **STANDBY** |
| **TRIGGER_FIRE** | LOCK + ARM | 트리거 출력(릴레이/MOSFET/서보)을 `FIRE_DURATION_MS`(150 ms) 동안 1회 펄스 | 펄스 종료 → 2.5초 쿨다운 후 **STANDBY** |

* 표적 소실/통신 두절/시간 초과 어느 경우에도 반드시 STANDBY로 돌아옵니다.
* 카메라만 있는 구성(레이더 없음)에서는 호스트 트래커가 보내는 `LOCK`이 STANDBY를 깨우는 신호가 되어 곧바로 `CAM_VERIFY_AIM`으로 들어갑니다.
* 부팅 시 `ARM` 없이는 절대 발사되지 않습니다(트리거 출력은 부팅 시 OFF).
* `AUTO`/`MANUAL` 명령으로 상태 머신과 수동 조준을 전환합니다. 수동 각도 명령(`90,120`)을 보내면 자동으로 `MANUAL`이 됩니다.

### 저전력(딥슬립)로 더 내려가고 싶다면

기본 구현의 STANDBY는 "카메라 OFF + 서보 주차 + CPU 유휴" 상태입니다. LD2450은 표적 감지 시 별도 GPIO 인터럽트를 주지 않고 UART로만 보고하므로, 진짜 딥슬립을 쓰려면 ESP32-S3의 UART 웨이크업(`esp_sleep_enable_uart_wakeup()`, 수신 바이트가 임계치를 넘으면 기상)을 쓰거나, 레이더를 항상 켜 두는 별도 MCU가 GPIO로 S3를 깨우는 구성이 필요합니다. 어느 쪽이든 깨어난 뒤 첫 프레임에서 표적 유무를 다시 판정하므로 상태 머신은 그대로 동작합니다.

---

## 2. 센서 퓨전 확장 아키텍처 (레이더 → 카메라 → LCD)

레이더와 카메라는 서로의 약점을 정확히 메웁니다. 레이더는 **어둠·역광·연기에서도** 6~8 m 범위 120° 안의 표적을 **최대 3개**까지 좌표로 주지만 각도 분해능이 거칠고 사람 형체를 구분하지 못합니다. 카메라는 **무엇인지** 확인하고 **픽셀 단위**로 조준할 수 있지만 시야가 좁고 조도에 약하며 늘 켜 두면 전력·발열이 큽니다. 그래서 **레이더로 깨우고 카메라로 확인**하는 2단 구조가 됩니다.

```
        ┌──────────────────────── ESP32-S3 ────────────────────────┐
        │                                                          │
 HLK-LD2450  ──UART 256000 8N1──▶  ld2450_helper.h (프레임 파서)    │
 24 GHz, 3표적                     │ atan2(X,Y) → 1차 팬 각도        │
        │                          ▼                                │
        │                   4단계 상태 머신 ──PWM──▶ Pan servo (GPIO4)
        │                          │        └──PWM──▶ Tilt servo (GPIO5)
        │                          ├──GPIO─────────▶ Trigger (relay/MOSFET)
        │                          └──SPI / I2C───▶ LCD (표적 좌표·각도·상태)
        │                                       │
        └──────────────── 카메라 (ESP32-CAM / S3-CAM) ──WiFi MJPEG──▶ PC OpenCV
                                                                     │ UDP "P,T" / "LOCK"
                                                                     ▼
                                                              ESP32-S3 (UDP :4210)
```

| 계층 | 센서 | 역할 | 처리 위치 |
|---|---|---|---|
| 1차 감지 | HLK-LD2450 (24GHz, UART 256000, 최대 3표적 X/Y mm) | 감시·웨이크업·1차 조준, 조도/연기 영향 없음 | `src/ld2450_helper.h`, `aimFromRadar()` |
| 2차 확인 | ESP32-CAM / ESP32-S3-CAM | 표적 확인, 미세 조준, LOCK 판정 | `host/tracker_example.py` 또는 온디바이스 검출기 |
| 표시 | TFT(ST7789 등) / OLED(SSD1306) | 레이더 좌표, 서보 각도, 모드·ARM/LOCK 상태 | LCD 예시(§7) |
| 액추에이터 | SG90 / MG90S ×2, 릴레이/MOSFET | 조준, 트리거 1회 펄스 | `TRIGGER_PIN` |

### 레이더 좌표 → 팬 각도

```
  Y(+) 전방
   ▲
   │    ● 표적 (X=+320mm, Y=1840mm)
   │   ╱
   │  ╱  θ = atan2(X, Y) = +9.9°
   │ ╱
   └────────────▶ X(+) 우측
   레이더/터렛 원점

 pan = 90° + atan2(X, Y)     → 99.9°
 tilt ≈ 90° - atan2(센서높이 300mm, Y) → 80.7°  (거리 힌트, ±10° 정도만 사용)
```

`src/ld2450_helper.h`가 이 계산(`bearingDeg()`, `panAngleFor()`, `tiltHintDeg()`, `nearestTarget()`)과 프레임 파싱을 모두 제공합니다.

---

## 3. 하드웨어 준비물

| 부품 | 사양 / 비고 |
|---|---|
| 메인 보드 | **ESP32-S3-DevKitC-1** (권장, 전체 스택) 또는 ESP32-S3-CAM / ESP32-CAM(AI-Thinker) |
| 카메라 | ESP32-CAM OV2640 (별도 보드) 또는 S3-CAM 온보드 카메라 |
| 레이더 | **HLK-LD2450** 24GHz mmWave, UART 256000 8N1, 최대 3표적 X/Y(mm) |
| 서보 | SG90 ×2(가벼운 헤드) 또는 MG90S ×2(금속 기어, 권장) — 팬 1, 틸트 1 |
| 브래킷 | 2축 팬/틸트 서보 브래킷 (팬 서보 위에 틸트 서보가 얹히는 구조) |
| 서보 전원 | **별도 5V 2A 전원** (ESP32의 3.3V/5V 핀에서 서보 전원을 빼지 말 것) |
| 트리거 | 5V 릴레이 모듈 또는 로직레벨 MOSFET(IRLZ44N 등) — LED·부저·IR·펌프·소형 발사기 등 |
| LCD | ST7789 1.9" SPI 또는 SSD1306 0.96" I2C (상태 표시용) |
| 기타 | 점퍼선, 공통 GND, 필요 시 카메라 5V용 MOSFET 스위치 |

> 서보 두 개가 동시에 움직일 때 순간 전류가 1A를 넘습니다. ESP32 보드의 5V 핀으로 서보를 돌리면 리셋·브라운아웃이 납니다. **서보 전원은 반드시 외부 5V, GND는 ESP32와 공통**으로 묶으세요.

---

## 4. 배선

### ESP32-S3-DevKitC-1 (권장 구성)

| 기능 | ESP32-S3 핀 | 연결 상대 |
|---|---|---|
| 팬 서보 PWM | GPIO4 | 팬 서보 신호(주황) |
| 틸트 서보 PWM | GPIO5 | 틸트 서보 신호(주황) |
| 트리거 | GPIO6 | 릴레이 IN / MOSFET Gate |
| LD2450 RX | GPIO16 | 레이더 **TX** |
| LD2450 TX | GPIO17 | 레이더 **RX** |
| LCD (SPI) | SCK 12, MOSI 11, CS 10, DC 9, RST 8 | ST7789 |
| LCD (I2C) | SDA 8, SCL 9 | SSD1306 |
| 서보 전원 | 외부 5V + GND | 두 서보 VCC/GND |

### ESP32-CAM (AI-Thinker) — 서보 펌웨어만

| 기능 | GPIO | 비고 |
|---|---|---|
| 팬 서보 | 12 | SD 카드 슬롯과 공유 → SD 미사용 |
| 틸트 서보 | 13 | 위와 같음 |
| 트리거 | 14 | 위와 같음 |
| 레이더 UART | 16/17 사용 불가 | 이 모듈은 GPIO16/17이 PSRAM에 연결됨. 레이더를 쓰려면 14/15로 옮기고 SD·트리거 핀을 정리 |
| 카메라 | 내장 | 표준 `CameraWebServer` 예제로 `http://<ip>/stream` 스트림 |

> ESP32-CAM 한 장에 카메라 + 서보 2 + 레이더 + LCD를 모두 얹으면 남는 핀이 없습니다. 전체 스택은 **ESP32-S3-CAM**(카메라+여유 핀) 또는 **S3 + CAM 2보드** 조합을 권합니다.

---

## 5. 빌드 & 업로드 (PlatformIO)

```bash
# 1) PlatformIO Core 설치 (VS Code 확장을 써도 됨)
pip install platformio

# 2) 선택: Wi-Fi/UDP 제어를 쓰려면 자격증명 파일 생성 후 수정
cp include/wifi_secrets.example.h include/wifi_secrets.h

# 3) 빌드 & 업로드
pio run -e esp32-s3-devkitc-1 -t upload     # 서보 + LD2450 + 트리거
pio run -e esp32cam -t upload               # 서보 + 트리거만

# 4) 시리얼 모니터 (115200)
pio device monitor
```

`platformio.ini`의 `build_flags`가 보드별 핀과 기능을 정합니다.

| 플래그 | 의미 |
|---|---|
| `-DPAN_PIN`, `-DTILT_PIN` | 서보 신호 핀 |
| `-DTRIGGER_PIN` | 트리거 출력 핀 (`-1`이면 비활성) |
| `-DTURRET_USE_RADAR` | LD2450 모듈 포함 + 자동 임무 모드 기본 ON |
| `-DRADAR_RX_PIN`, `-DRADAR_TX_PIN` | 레이더 UART 핀 |
| `-DUDP_PORT` | UDP 명령 포트 (기본 4210) |
| `-DCAM_PWR_PIN` | (선택) 카메라 5V MOSFET 게이트 — STANDBY에서 카메라 전원 차단 |

빌드 후 부팅하면 팬 45→135°, 틸트 60→120°로 한 번 천천히 움직이며 배선을 확인합니다.

---

## 6. 명령 프로토콜 (USB 시리얼 · UDP 4210)

한 줄(또는 데이터그램)에 명령 하나. UDP로 보내면 같은 경로로 `OK ...` 응답이 돌아옵니다.

| 명령 | 동작 |
|---|---|
| `90,120` | 팬 90°, 틸트 120° (수동 모드로 전환) |
| `P90` · `T120` · `PAN,90` · `P90,T120` | 한 축씩 / 이름 붙여 지정 |
| `CENTER` (`C`) | 90/90 복귀 |
| `SWEEP` · `STOP` | 테스트 스윕 시작 / 현재 위치 고정 |
| `AUTO` · `MANUAL` | 4단계 상태 머신 ON / OFF |
| `ARM` · `DISARM` | 트리거 허용 / 차단 (부팅 시 차단) |
| `LOCK` | 카메라 확인 완료 통보 (호스트 트래커가 전송) |
| `FIRE` | 수동 1회 발사 (`ARM` 필요, 쿨다운 적용) |
| `STATUS` (`?`) | 각도·목표·모드·ARM·스윕 상태 출력 |

```
> STATUS
OK P=90 T=90 target=90,90 mode=STANDBY auto=1 arm=0 sweep=0
> ARM
OK ARMED
> LOCK
OK LOCK
[STATE] -> CAM_VERIFY_AIM
[TRIGGER] fire
[TRIGGER] pulse done, cooldown
[STATE] -> STANDBY
```

각도는 `PAN 0~180°`, `TILT 30~150°`로 자동 클램프되며, 서보는 `SLEW_RATE_DPS`(180 °/s)로 부드럽게 이동합니다.

---

## 7. 카메라 확인 단계 + 호스트 트래커 (`host/`)

```bash
cd host
pip install -r requirements.txt

# 색상 추적: USB 웹캠 + 터렛 IP
python tracker_example.py --source 0 --host 192.168.0.42 --show

# ESP32-CAM 스트림 + YOLOv8 ONNX 객체 검출 (가장 큰 검출 대상 추적)
python tracker_example.py --source http://192.168.0.50/stream \
    --mode yolo --yolo-model yolov8n.onnx --show

# 표적을 1.5초 이상 유지하면 LOCK을 보내 CAM_VERIFY_AIM → TRIGGER_FIRE 진행
python tracker_example.py --source 0 --host 192.168.0.42 --auto-lock 1.5
```

스크립트는 중심 오차(픽셀 → 시야각)를 PD 제어로 각도에 적분해 `P{pan},T{tilt}`를 20Hz로 보내고, `--auto-lock`이 켜져 있으면 표적을 일정 시간 유지했을 때 `LOCK`을 전송합니다. `--invert-pan` / `--invert-tilt`는 서보를 반대로 장착했을 때, `--hfov` / `--vfov`는 카메라 화각(기본 60°/40°)을 맞출 때 씁니다.

YOLO 모델 준비:

```bash
pip install ultralytics
yolo export model=yolov8n.pt format=onnx   # → yolov8n.onnx
```

---

## 8. LCD 상태 표시 (확장)

레이더 좌표·서보 각도·모드를 LCD에 그리는 최소 예시입니다(`loop()`에서 호출). ST7789(SPI)는 `TFT_eSPI`, SSD1306(I2C)은 `U8g2`를 쓰면 됩니다.

```cpp
// platformio.ini lib_deps 추가: bodmer/TFT_eSPI@^2.5.0
#include <TFT_eSPI.h>
TFT_eSPI tft;

void lcdInit() {
  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.setTextSize(1);
}

void lcdDraw() {
  static uint32_t last = 0;
  if (millis() - last < 100) return;      // 10 Hz
  last = millis();
  tft.fillScreen(TFT_BLACK);
  tft.setCursor(0, 0);
  tft.printf("MODE  %s\n", modeName(mode));
  tft.printf("PAN   %3.0f  TILT %3.0f\n", currentPan, currentTilt);
#ifdef TURRET_USE_RADAR
  if (radarHasTarget) {
    tft.printf("TGT   X%+5d Y%5d mm\n", radarTarget.x_mm, radarTarget.y_mm);
    tft.printf("RANGE %5.2f m  SPD %+3d\n",
               radarTarget.y_mm / 1000.0f, radarTarget.speed_cms);
  } else {
    tft.println("TGT   ---");
  }
#endif
  tft.printf("ARM %s   LOCK %s\n", armed ? "ON " : "OFF",
             (camLockMs && millis() - camLockMs < CAM_LOCK_HOLD_MS) ? "ON" : "OFF");
}
```

화면 예시:

```
┌──────────────────────────────┐
│ MODE  CAM_VERIFY_AIM         │
│ PAN   104   TILT  81         │
│ TGT   X +320  Y 1840 mm      │
│ RANGE  1.84 m  SPD  -12      │
│ ARM ON    LOCK ON            │
└──────────────────────────────┘
```

---

## 9. 안전 · 주의

* **부팅 시 트리거는 차단(DISARM)** 입니다. `ARM`을 보내야 발사됩니다.
* 트리거는 **1회 150 ms 펄스**, 발사 간 **2.5초 쿨다운**, 단계별 타임아웃으로 무한 동작을 막습니다.
* 트리거 대상은 릴레이/MOSFET으로 구동되는 저전력 장치(LED, 부저, IR 이미터, 워터펌프, 소형 발사기 등)를 전제로 합니다. **사람·동물을 향하게 두지 마세요.** 발사체를 쓰는 구성이라면 보호 안경을 착용하고, 사람이 있는 공간에서는 `AUTO`와 `ARM`을 함께 켜 두지 마세요.
* 서보 전원은 외부 5V, GND 공통. ESP32 3.3V 핀으로 서보를 돌리지 마세요.
* 레이더·카메라를 실내에서 시험할 때는 표적 범위(`RADAR_MAX_RANGE_MM`)를 줄여 오작동을 막으세요.

---

## 10. 파일 구조

```
esp32-vision-turret/
├── platformio.ini              # esp32-s3-devkitc-1 / esp32cam 환경, 핀·기능 플래그
├── include/wifi_secrets.example.h  # Wi-Fi 자격증명 템플릿 (실제 파일은 git 제외)
├── src/
│   ├── main.cpp                # 서보 제어 + 4단계 상태 머신 + 시리얼/UDP 명령
│   └── ld2450_helper.h         # HLK-LD2450 프레임 파서 + atan2 각도 변환
├── host/
│   ├── tracker_example.py      # OpenCV 트래커 → UDP "P,T" / "LOCK"
│   └── requirements.txt
├── LICENSE                     # MIT
└── README.md
```

## 11. 로드맵

* [ ] 온디바이스 추적: S3-CAM에서 ESP-DL/`esp_camera` 프레임으로 직접 검출 → `LOCK`을 시리얼 내부 처리
* [ ] 레이더 다중 표적: `ld2450::Frame`의 3표적 중 위협도(거리·접근 속도) 우선순위 선택
* [ ] 칼만 필터로 레이더 각도와 카메라 각도 융합, 팬 명령 지연 보상
* [ ] 딥슬립 + UART 웨이크업으로 STANDBY 전류 낮추기
* [ ] LCD 터치로 ARM/DISARM, 모드 전환

## 12. 라이선스

MIT © 2026 Jeonghoon Kim

---

## English

**ESP32 vision turret** — four stages, one board:

| Stage | Trigger to enter | What happens | Leaves when |
|---|---|---|---|
| `STANDBY` | boot / target lost / shot done | servos parked at 90/90, camera off, only the radar UART is read | radar target between 0.2 m and 6 m |
| `RADAR_WAKE` | target detected | pan = `90° + atan2(X, Y)`, tilt from range hint, servos slew at 180 °/s | aim within ±5° (or 4 s timeout) |
| `CAM_VERIFY_AIM` | coarse aim done | camera + OpenCV confirms/refines the aim; host sends `LOCK` | `LOCK` while `ARM`ed (or 3 s timeout) |
| `TRIGGER_FIRE` | locked and armed | one 150 ms trigger pulse | pulse ends → 2.5 s cooldown → `STANDBY` |

Hardware: ESP32-S3-DevKitC-1 (recommended) or ESP32-CAM, HLK-LD2450 24 GHz radar (UART 256000 8N1, up to 3 targets, X/Y in mm), two SG90/MG90S servos on a 2-axis bracket, an external 5 V supply for the servos, a relay/MOSFET trigger, and an optional ST7789/SSD1306 status display.

Wiring (S3): pan GPIO4, tilt GPIO5, trigger GPIO6, radar RX GPIO16 / TX GPIO17, servos on external 5 V with a common ground. Wiring (ESP32-CAM): pan 12, tilt 13, trigger 14 — GPIO12/13/14 are shared with the SD slot, and GPIO16/17 are PSRAM on that module, so the radar belongs on the S3 build.

Build: `pio run -e esp32-s3-devkitc-1 -t upload`, then `pio device monitor` at 115200. Copy `include/wifi_secrets.example.h` to `include/wifi_secrets.h` to enable the UDP command port (4210).

Commands: `90,120` · `P90` · `T120` · `CENTER` · `SWEEP` · `STOP` · `AUTO` · `MANUAL` · `ARM` · `DISARM` · `LOCK` · `FIRE` · `STATUS`.

Host tracker: `cd host && pip install -r requirements.txt`, then
`python tracker_example.py --source http://<cam-ip>/stream --mode yolo --yolo-model yolov8n.onnx --host <turret-ip> --auto-lock 1.5`.

Safety: the trigger is disarmed at boot, limited to one pulse per press/auto-shot with a cooldown, and every stage times out back to `STANDBY`. Do not point the device at people or animals.

MIT © 2026 Jeonghoon Kim
