# ROS 2 토픽 및 OBU 인터페이스 메시지 구조 분석

`v2x_intf_msg`(ROS 2 메시지 정의 패키지)와 `v2x_intf_pkg`(ROS 2 브리지 및 `v2x_core` 프로토콜 라이브러리)의 실제 소스코드를 교차 분석해 정리한 문서입니다.

- **메시지 정의 패키지**: `v2x_intf_msg` (`ament_cmake`, `v2x_intf_msg/CMakeLists.txt`, `v2x_intf_msg/msg/*.msg`)
- **브리지/코어 패키지**: `v2x_intf_pkg` (`ament_python`, [package.xml](../package.xml), [setup.py](../setup.py))
- **관련 문서**: [ITT_CUSTOM_MESSAGE.md](ITT_CUSTOM_MESSAGE.md), [README.md](../README.md), [v2x_core/README.md](../v2x_core/README.md)

---

## 1. 전체 계층 및 데이터 흐름

```mermaid
flowchart LR
    subgraph MSG["v2x_intf_msg (ROS 2 메시지 정의)"]
        M1["Recognition / Object"]
        M2["RecognitionEx"]
        M3["Situation / OtherVehicle / SituationScene / Path"]
        M4["Negotiation / Required / Path"]
    end

    subgraph ROS["ROS 2 토픽 (QoS depth=10)"]
        TX["TX 5종<br/>v2x/recognition, v2x/custom_msg<br/>/v2v/recognition_ex, /v2v/situation, /v2v/negotiation"]
        RX["RX 5종<br/>v2x/r_recognition, v2x/r_custom_msg<br/>/v2v/r_recognition_ex, /v2v/r_situation, /v2v/r_negotiation"]
    end

    subgraph BRIDGE["v2x_intf_pkg (V2XBridgeNode)"]
        ADP["ROS 어댑터<br/>recognition / situation / negotiation"]
        CODEC["v2x_core 코덱<br/>SDSM(UPER) / ITT 7B 헤더 + UPER"]
        IFM["V2XMessage<br/>TX: IFM 0.7 텍스트 봉투<br/>RX: ID 254 → SAE 스캔 식별"]
        UDP["UdpTransport (논블로킹)<br/>TX → :1516 · RX ← :5398 (10ms 폴링)"]
    end

    OBU["외부 OBU / fake_obu"]

    MSG -.타입 정의.-> ROS
    TX --> ADP --> CODEC --> IFM --> UDP -->|"IFM 0.7 ASCII + Hex"| OBU
    OBU -->|"원시 바이트 UDP"| UDP --> IFM --> CODEC --> ADP --> RX
```

---

## 2. ROS 2 토픽 전체 매핑 (`V2XBridgeNode`)

[v2x_intf_pkg/ros/bridge_node.py](../v2x_intf_pkg/ros/bridge_node.py)에서 등록하는 토픽은 총 **10개(송신 5 / 수신 5)**이며, 모두 기본 QoS queue depth `10`을 사용합니다.

| 구분 | 송신 토픽 (브리지 구독) | 수신 토픽 (브리지 발행) | ROS 2 메시지 타입 | OBU `DSRCmsgID` | OBU `PSID` | ITT `msg_type` |
|---|---|---|---|---:|---|---|
| **표준 SDSM** | `v2x/recognition` | `v2x/r_recognition` | `v2x_intf_msg/Recognition` | `41` (`0x0029`) | `8010` | 없음 (J2735 `MessageFrame`) |
| **ITT 원본** | `v2x/custom_msg` | `v2x/r_custom_msg` | `std_msgs/UInt8MultiArray` | `254` (`0x00FE`) | `016792` | 임의 / 미등록·오류 폴백 |
| **V2V 확장 인식** | `/v2v/recognition_ex` | `/v2v/r_recognition_ex` | `v2x_intf_msg/RecognitionEx` | `254` (`0x00FE`) | `016792` | `0x0001` (v1) |
| **V2V 상황 공유** | `/v2v/situation` | `/v2v/r_situation` | `v2x_intf_msg/Situation` | `254` (`0x00FE`) | `016792` | `0x0002` (v1) |
| **V2V 협상 요청** | `/v2v/negotiation` | `/v2v/r_negotiation` | `v2x_intf_msg/Negotiation` | `254` (`0x00FE`) | `016792` | `0x0003` (v1) |

- **상대 토픽명 vs 절대 토픽명**: `v2x/*` 토픽은 앞 `/`가 없는 **상대 이름**이라 노드 네임스페이스의 영향을 받지만, `/v2v/*` 토픽은 앞 `/`가 붙은 **절대 이름**으로 고정되어 있습니다.
- **테스트 노드**:
  - `v2x_msg_test` ([V2XMsgTest.py](../v2x_intf_pkg/V2XMsgTest.py)): `v2x/recognition` 주기 발행(0.1 s)
  - `v2v_msg_test` ([V2VMsgTest.py](../v2x_intf_pkg/V2VMsgTest.py)): `/v2v/{recognition_ex,situation,negotiation}` 발행 후 `/v2v/r_*` 수신 값을 양자화 허용 오차 내에서 필드 단위 검증

---

## 3. ROS 2 메시지 구조 (`v2x_intf_msg`)

`v2x_intf_msg/msg/`에는 **상위 메시지 4종**(`Recognition`, `RecognitionEx`, `Situation`, `Negotiation`)과 **하위 공용 구조체 5종**(`Object`, `OtherVehicle`, `SituationScene`, `Required`, `Path`) 총 9개 `.msg` 파일이 정의되어 있습니다.

### 3.1 메시지 포함 관계

```mermaid
classDiagram
    Recognition *-- "1..256" Object : object_data
    RecognitionEx *-- "1..256" Object : object_data
    Situation *-- "0..20" Path : vehicle_path
    Situation *-- "0..127" OtherVehicle : other_vehicles
    Situation *-- "*" SituationScene : situation_s
    OtherVehicle *-- "0..20" Path : other_vehicle_path
    SituationScene ..> Path : 어댑터 기대(현재 float32[])
    Negotiation *-- "0..127" Required : required_action
    Required *-- "0..20" Path : required_target_path
```

### 3.2 메시지별 필드 및 제약

#### `Recognition.msg` / `RecognitionEx.msg` / `Object.msg`

| 메시지 | 필드 | ROS 타입 | 제약 / 의미 |
|---|---|---|---|
| `Recognition` | `vehicle_id` | `int32` | `0 ~ 0xFFFFFFFF` → SDSM 4바이트 big-endian `sourceID` |
| `Recognition` | `vehicle_time` | `int32[]` | **길이 7 필수** `[year, month, day, hour, minute, second, microsecond]` (밀리초 단위 전송) |
| `Recognition` | `vehicle_position` | `float32[]` | **길이 2 필수** `[lat, lon]` (도, `-90~90` / `-180~180`) |
| `RecognitionEx` | `vehicle_heading` | `float32` | 진북 `0°` 기준 시계방향 `0~360°`, 음수 = 정보 없음(`28800`), 분해능 `0.0125°` (`Recognition`에는 없음) |
| `Recognition(Ex)` | `object_data` | `Object[]` | **1~256개 필수** (`0`개면 SDSM 인코딩 오류) |
| `Object` | `detection_time` | `int32[]` | **길이 7 필수** (기준 `vehicle_time` 대비 `±1500 ms` 클램핑) |
| `Object` | `object_position` | `float32[]` | **길이 2 필수** `[offsetX, offsetY]` (m, `0.1 m` 단위, `±3276.7 m` 클램핑) |
| `Object` | `object_velocity` | `float32` | 속도 (m/s, `0.02 m/s` 단위, 범위 밖은 `8191` unavailable) |
| `Object` | `object_heading` | `float32` | 헤딩 (deg, `0.0125°` 단위, `% 360.0`) |
| `Object` | `object_class` | `int32` | `0`: unknown, `1`: vehicle, `2`: vru, `3`: animal (`0..3` 클램핑) |
| `Object` | `recognition_accuracy` | `int32` | `0` (unknown) ~ `100` (%), `101` (unavailable) |

#### `Situation.msg` / `OtherVehicle.msg` / `SituationScene.msg` / `Path.msg`

| 메시지 | 필드 | ROS 타입 | 제약 / 의미 |
|---|---|---|---|
| `Situation` | `vehicle_id` | `int32` | `0..127` (범위 밖 송신 오류) |
| `Situation` | `vehicle_time` | `int32[]` | `SEQUENCE OF Int32` (의미·길이 TBD) |
| `Situation` | `vehicle_position` | `float32[]` | **길이 2 필수** `[lat, lon]` (도) |
| `Situation` | `vehicle_heading` | `float32[]` *(주의 §5)* | `.msg`는 배열이나 어댑터/테스트는 스칼라 `float32`로 처리 |
| `Situation` | `vehicle_velocity` | `float32` | m/s (음수/NaN = 정보 없음, 최대 `163.8 m/s` 클램핑) |
| `Situation` | `vehicle_acceleration` | `float32` | 종방향 m/s² (NaN = 정보 없음, 횡방향은 와이어 `2001` 고정) |
| `Situation` | `vehicle_class` | `int32` | `0..7` |
| `Situation` | `vehicle_state` | `int32` | `0..7` |
| `Situation` | `vehicle_path` | `Path[]` | 최대 20점 |
| `Situation` | `other_vehicles` | `OtherVehicle[]` | 최대 127대 |
| `Situation` | `situation_s` | `SituationScene[]` | 시나리오 목록 (최대 개수 TBD) |
| `OtherVehicle` | `other_vehicle_id` | `int32` | `0..127` |
| `OtherVehicle` | `other_vehicle_position` | `float32[]` | 길이 2 `[lat, lon]` |
| `OtherVehicle` | `other_vehicle_heading` | `float32` | deg (음수/NaN = 정보 없음) |
| `OtherVehicle` | `other_vehicle_velocity` | `float32` | m/s (음수/NaN = 정보 없음) |
| `OtherVehicle` | `other_vehicle_acceleration` | `float32[]` | **길이 2 필수** `[long, lat]` (m/s²) |
| `OtherVehicle` | `other_vehicle_state` | `int32` | `0..7` |
| `OtherVehicle` | `other_vehicle_path` | `Path[]` | 최대 20점 |
| `SituationScene` | `scenario_type` | `int32` | `0..65535` |
| `SituationScene` | `vehicle_taget_path` | `float32[]` *(주의 §5)* | 필드명 오타(`taget`) + `.msg`는 `float32[]`이나 어댑터는 `Path[]`로 처리 |
| `Path` | `path` | `float32[]` | **길이 4 필수** `[x, y, v, dt]` (`x,y`: m, `v`: m/s, `dt`: s) |

#### `Negotiation.msg` / `Required.msg`

| 메시지 | 필드 | ROS 타입 | 제약 / 의미 |
|---|---|---|---|
| `Negotiation` | `vehicle_id` | `int32` | `0..127` |
| `Negotiation` | `vehicle_time` | `int32[]` | `SEQUENCE OF Int32` |
| `Negotiation` | `required_action` | `Required[]` | 최대 127개 |
| `Required` | `current_situation` | `int32` | `0..65535` |
| `Required` | `vehicle_id` | `int32` | `0..127` |
| `Required` | `required_state` | `int32` | `0..7` |
| `Required` | `required_target_path` | `Path[]` | 최대 20점 |
| `Required` | `required_path_time` | `float64` | 초(s), `0~655.34 s`, 음수/NaN → `65535` unavailable (수신 시 `-1.0`) |

---

## 4. OBU 인터페이스 메시지 구조 (UDP 계층)

기본 엔드포인트([v2x_intf_pkg/config.py](../v2x_intf_pkg/config.py)):
- **송신 (Bridge → OBU)**: UDP `127.0.0.1:1516` (`--obu-ip`, `--obu-port`) — **IFM 0.7 텍스트 봉투**
- **수신 (OBU → Bridge)**: UDP `0.0.0.0:5398` (`--local-port`) — **원시 바이너리 데이터그램** (논블로킹 소켓, 10 ms 타이머, 틱당 최대 100개 처리)

### 4.1 송신 포맷: IFM 0.7 텍스트 봉투

[v2x_core/protocol/v2xmsg.py](../v2x_core/protocol/v2xmsg.py)의 `V2XMessage.pack_ifm_message()`가 모든 송신 바이너리 페이로드를 아래 ASCII 텍스트 봉투로 감쌉니다.

```text
Version=0.7
Type=SensorDataSharingMessage   # 또는 ITTCustomMessage
PSID=8010                       # 또는 016792
Priority=6
TxMode=ALT                      # 기본값 ALT (v2x_intf_lib은 CONT 사용)
TxChannel=183
TxInterval=0
DeliveryStart=
DeliveryStop=
Signature=False
Encryption=False
Payload=<hex string of binary payload>
```

- **메타데이터 조회 순서**: `message_type` 이름 우선 조회 → 실패 시 `data[0:2]` 2바이트 빅엔디안 `DSRCmsgID`로 `WAVE_MSG_IDS`(14종) 및 `ITT_CUSTOM_MSG_IDS`(254) 조회 → 미등록 시 `PSID=<10진 ID>`, `TxChannel=CCH`, `Priority=1`.

### 4.2 수신 포맷 및 식별 흐름

OBU에서 수신되는 UDP 데이터그램은 IFM 텍스트가 아닌 **원시 바이너리**이며, `V2XMessage.on_message()` → `V2XBridgeNode._proc_v2x_msg()` 순서로 처리됩니다.

```mermaid
flowchart TD
    RX["UDP 원시 데이터그램 수신 (:5398)"] --> L{"len(data) >= 3?"}
    L -->|아니오| DROP0["조용히 폐기"]
    L -->|예| C{"data[0:2] == 254?"}
    C -->|예| ITT{"7B 헤더 정상 &<br/>등록된 msg_type?"}
    ITT -->|예 & 디코드 성공| V2V["/v2v/r_recognition_ex<br/>/v2v/r_situation<br/>/v2v/r_negotiation 발행"]
    ITT -->|헤더 오류 / 미등록 / 디코드 실패| RAW["v2x/r_custom_msg<br/>(원본 바이트 폴백 발행)"]
    C -->|아니오| SCAN["WAVE_MSG_IDS 오프셋 스캔<br/>+ UPER 길이 결정자 일치 검증"]
    SCAN -->|ID == 41 SDSM| SDSM["RecognitionCodec.decode<br/>→ v2x/r_recognition 발행"]
    SCAN -->|기타 SAE ID| IGN["현재 브리지 분기 없음 (무시)"]
    SCAN -->|미발견 / 길이 불일치| DROP1["에러 로그 후 폐기"]
```

### 4.3 바이너리 페이로드 상세 레이아웃

#### A. 표준 J3224 SDSM (`DSRCmsgID = 41`, PSID `8010`)
- 공식 SAE J2735 `MessageFrame` UPER 바이너리 ([v2x_core/protocol/saej2735.py](../v2x_core/protocol/saej2735.py), [recognition.py](../v2x_core/protocol/recognition.py)):
  - `byte[0..1]`: 확장비트(0) + 15비트 `messageId` = `0x0029` (41)
  - `byte[2..]`: X.691 11.9 오픈 타입 길이 결정자(1B `<0x80` 또는 2B `10xxxxxx xxxxxxxx`, 최대 16,383 B) + `SensorDataSharingMessage` UPER 바디
  - `msgCnt`는 송신마다 `0..127` 순환 증가, `equipmentType` 기본 `"obu"(2)`, `timezone_offset` 기본 `+540`(KST)

#### B. ITT 타입 구분 V2V 메시지 (`DSRCmsgID = 254`, PSID `016792`)
7바이트 빅엔디안 공통 헤더(`struct.Struct(">HHBH")`, [v2x_core/protocol/itt_custom.py](../v2x_core/protocol/itt_custom.py)):

| Offset | 크기 | 필드 | 설명 |
|---:|---:|---|---|
| 0 | 2 B | `msg_id` | `0x00FE` (`254`, 고정) |
| 2 | 2 B | `msg_type` | `0x0001` RecognitionEx / `0x0002` Situation / `0x0003` Negotiation (`0x0000` 예약·무효) |
| 4 | 1 B | `version` | 타입별 버전 (현재 `1`, `0` 무효) |
| 5 | 2 B | `body_len` | 바디 길이 `N` (`0..65535`, 남은 바이트 수와 정확히 일치 필수) |
| 7 | `N` B | `body` | 아래 타입별 페이로드 |

- **`0x0001` RecognitionEx (v1)**: `body[0:2]` = `uint16` big-endian `vehicle_heading` (`0.0125°`, `28800` = unavailable) + `body[2:]` = `RecognitionCodec.encode()`의 J2735 SDSM UPER `MessageFrame`
- **`0x0002` Situation (v1)**: `body` 전체가 [v2x_core/asn1_itt/ITT-V2V.asn](../v2x_core/asn1_itt/ITT-V2V.asn)의 `Situation` UPER 인코딩
- **`0x0003` Negotiation (v1)**: `body` 전체가 [v2x_core/asn1_itt/ITT-V2V.asn](../v2x_core/asn1_itt/ITT-V2V.asn)의 `Negotiation` UPER 인코딩

#### C. 물리량 양자화 및 미제공(Unavailable) 값 규칙

| 물리량 | 와이어 단위 (SAE / ITT-V2V) | 와이어 미제공 값 | ROS 송신 → 와이어 | 와이어 → ROS 수신 |
|---|---|---|---|---|
| 위도 / 경도 | `1e-7°` | 범위 밖 송신 오류 | `round(v / 1e-7)` | `val * 1e-7` |
| 헤딩 (`heading`) | `0.0125°` (`0..28799`) | `28800` | `None` / `NaN` / `< 0` → `28800` | `-1.0` |
| 속도 (`velocity`, `v`) | `0.02 m/s` (`0..8190`) | `8191` | `None` / `NaN` / `< 0` → `8191` (초과 시 `8190` 클램핑) | `-1.0` |
| 가속도 (`accel`) | `0.01 m/s²` (`-2000..2000`) | `2001` | `None` / `NaN` → `2001` (초과 시 `±20 m/s²` 클램핑) | `NaN` |
| 경로 좌표 (`x, y`) | `0.01 m` (`±83.88 km`) | 범위 밖 송신 오류 | `round(v / 0.01)` | `val * 0.01` |
| 경로 시간 (`dt`, `path_time`) | `0.01 s` (`0..65534`) | `65535` | `None` / `NaN` / `< 0` → `65535` | `-1.0` |

#### D. (참고) 오프라인 현장 캡처 UDP/9001 프레임
실시간 브리지 경로가 아닌 오프라인 도구(`v2x_core.tools.pcap_extract`, [wsmp.py](../v2x_core/protocol/wsmp.py))는 classic pcap 파일의 UDP 페이로드를 다음 계층으로 해제합니다:

```text
[29B 캡처 헤더] → [IEEE 1609.3 WSMP] → [IEEE 1609.2 Unsecured/Signed (서명 미검증)] → [J2735 UPER MessageFrame] → [4B FCS]
```

---

## 5. 두 레포 교차 검증에서 확인된 불일치 및 주의사항

`v2x_intf`의 기존 `pytest`는 `rclpy`/메시지 스텁 기반으로만 검증되었으며, 실제 `v2x_intf_msg` 레포지토리와 대조한 결과 아래 **빌드·런타임 불일치 3건**과 **메타데이터/정밀도 주의사항 2건**이 확인되었습니다.

| # | 구분 | 위치 | 불일치 / 주의 내용 | 영향 |
|---:|---|---|---|---|
| 1 | **빌드 오류** | `v2x_intf_msg/CMakeLists.txt` (15~24행) | `msg/Path.msg` 파일은 존재하나 `rosidl_generate_interfaces()` 목록에서 **누락**됨 | `Situation`, `OtherVehicle`, `Required`가 `v2x_intf_msg/Path[]`를 참조해 `colcon build` 실패 |
| 2 | **런타임 오류** | `v2x_intf_msg/msg/Situation.msg` (4행) vs [situation_adapter.py](../v2x_intf_pkg/ros/situation_adapter.py) (27, 100행) | `.msg`는 `float32[] vehicle_heading`(배열)이나, 어댑터와 [V2VMsgTest.py](../v2x_intf_pkg/V2VMsgTest.py) (222행)는 **스칼라 `float32`**로 처리 | `math.isnan(list)` `TypeError` 및 ROS 메시지 생성 시 타입 검증 실패 |
| 3 | **런타임 오류** | `v2x_intf_msg/msg/SituationScene.msg` (2행) vs [situation_adapter.py](../v2x_intf_pkg/ros/situation_adapter.py) (40, 123행) | `.msg`는 `float32[] vehicle_taget_path`이나, 어댑터와 [V2VMsgTest.py](../v2x_intf_pkg/V2VMsgTest.py) (244행)는 `v2x_intf_msg/Path[]`로 처리 (`item.path` 접근) | 송신 시 `AttributeError`, 수신 시 타입 불일치 |
| 4 | **패키지 설정** | `v2x_intf_msg/package.xml` (16행) | `rosidl_default_runtime`이 `<build_depend>`로 선언됨 (ROS 2 표준은 `<exec_depend>`) | 배포/의존성 해결 시 런타임 의존성 누락 가능 |
| 5 | **정밀도 · 설정** | `Recognition.msg`, `Required.msg`, [v2xmsg.py](../v2x_core/protocol/v2xmsg.py) | ① 위경도가 `float32`라 SAE `1e-7°` 대비 약 `1e-5°`(약 1 m) 오차 발생 ② IFM `TxMode` 기본값 `ALT` vs `v2x_intf_lib`의 `CONT` (OBU 실단말 확인 필요) ③ `Required.required_path_time`은 `float64` (`ITT_CUSTOM_MESSAGE.md`에는 `float32`로 기재) | 측위 정밀도 및 실 OBU 연동 시 확인 필요 |
