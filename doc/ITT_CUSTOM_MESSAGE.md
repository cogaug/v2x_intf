# ITT 커스텀 메시지 처리와 V2X 브리지 블록도

작성: 2026-12-02 · 출처: `cogaug/v2x_intf_lib` `src/v2xintf.py` (커밋 `fd8ea2c`)의 `ITT_CUSTOM_MSG_IDS` 처리를 `v2x_core/protocol/v2xmsg.py`로 이식

## 1. 개요

SAE J2735 메시지(SDSM 등) 외에, IT Telecom이 정의한 **비표준 커스텀 메시지(`ITTCustomMessage`)** 를 OBU와 주고받을 수 있게 했습니다.

| 항목 | 값 |
|---|---|
| 이름 | `ITTCustomMessage` |
| DSRCmsgID | `254` (패킷 맨 앞 2바이트, big-endian) |
| PSID | `016792` |
| 채널 / 우선순위 | `183` / `6` |
| 본문 형식 | 애플리케이션 정의 (msg_id 2바이트만 필수) |
| ROS 송신 토픽 | `v2x/custom_msg` (`std_msgs/UInt8MultiArray`, 구독) |
| ROS 수신 토픽 | `v2x/r_custom_msg` (`std_msgs/UInt8MultiArray`, 발행) |

본문 형식이 정해져 있지 않으므로 ROS 쪽에는 **원본 바이트 그대로** 전달합니다. 해석은 토픽을 쓰는 쪽의 몫입니다.
단, §6의 **공통 헤더(msg_type)** 를 갖고 등록된 타입이면 브리지가 디코드해서 타입별 토픽으로 발행합니다.

## 2. 전체 블록도

```mermaid
flowchart TB
    subgraph ROS["ROS 2"]
        T1["v2x/recognition<br/>(Recognition, 구독)"]
        T2["v2x/r_recognition<br/>(Recognition, 발행)"]
        T3["v2x/custom_msg<br/>(UInt8MultiArray, 구독)"]
        T4["v2x/r_custom_msg<br/>(UInt8MultiArray, 발행)"]
    end

    subgraph NODE["V2XBridgeNode (v2x_bridge)"]
        direction TB
        A1["recognition_from_ros"]
        C1["RecognitionCodec.encode<br/>SaeJ2735Codec UPER 인코딩"]
        K1["_send_custom<br/>앞 2바이트 == 254 검사"]
        P["V2XMessage.pack_ifm_message<br/>IFM 0.7 봉투 (Type/PSID/채널은 이름→ID 순 조회)"]

        R["V2XMessage.on_message<br/>수신 프레임 식별"]
        D{"_proc_v2x_msg<br/>msg_id?"}
        C2["RecognitionCodec.decode<br/>SaeJ2735Codec UPER 디코드"]
        A2["recognition_to_ros"]
        K2["UInt8MultiArray(data)"]
        X["에러 로그 후 폐기"]
    end

    U["UdpTransport (논블로킹)<br/>send → OBU:1516 · recv ← :5398<br/>10 ms 타이머, 1회 최대 100개"]
    OBU["OBU (외부 V2X 단말)"]

    T1 --> A1 --> C1 --> P
    T3 --> K1 --> P
    P --> U -->|"IFM 텍스트"| OBU

    OBU -->|"UDP datagram"| U --> R --> D
    D -->|"41 (SDSM)"| C2 --> A2 --> T2
    D -->|"254 (ITTCustom)"| K2 --> T4
    D -->|"None / 기타 SAE"| X

    classDef tx fill:#EEEDFE,stroke:#534AB7,color:#3C3489
    classDef rx fill:#E1F5EE,stroke:#0F6E56,color:#085041
    classDef custom fill:#FAEEDA,stroke:#854F0B,color:#633806
    class A1,C1,P tx
    class R,D,C2,A2 rx
    class K1,K2,T3,T4 custom
```

색: 보라 = SDSM 송신, 초록 = 수신 공통/SDSM, 주황 = ITT 커스텀 메시지 (이번에 추가).

## 3. 수신 식별 순서 (`V2XMessage.on_message`)

```mermaid
flowchart TD
    S["datagram 수신"] --> L{"길이 ≥ 3?"}
    L -->|아니오| Z["조용히 폐기<br/>(콜백 없음)"]
    L -->|예| C{"data[0:2] == 254?"}
    C -->|예| CB1["callback(254, 'ITTCustomMessage', 전체 datagram)"]
    C -->|아니오| V{"check_validity?"}
    V -->|아니오| CB3["callback(None, None, 전체 datagram)"]
    V -->|예| SCAN["각 오프셋 i에서 2바이트를<br/>WAVE_MSG_IDS와 대조"]
    SCAN --> SZ{"길이 필드 검증<br/>첫 바이트 0xxxxxxx: 1바이트 / 10xxxxxx: 2바이트(0x3FFF)"}
    SZ -->|일치| CB2["callback(id, name, data[i:])"]
    SZ -->|불일치·미발견| CB3
```

- 커스텀 메시지는 **패킷 맨 앞 2바이트만** 보고, 길이 검증이나 `check_validity`와 무관하게 먼저 처리합니다 (lib과 동일).
- SAE 메시지는 앞에 붙은 헤더가 있어도 msg id 위치부터 잘라서 넘깁니다.
- lib과의 차이: 식별 실패 시 lib은 콜백을 부르지 않지만, 여기서는 `bridge_node`가 로그를 남길 수 있도록 `(None, None, data)`로 알립니다.

## 4. 송신 봉투 (`V2XMessage.pack_ifm_message`)

```
Version=0.7
Type=ITTCustomMessage
PSID=016792
Priority=6
TxMode=ALT
TxChannel=183
TxInterval=0
DeliveryStart=
DeliveryStop=
Signature=False
Encryption=False
Payload=00fef0e1d2c301020003
```
(`Payload`는 §5 예시 페이로드의 hex)

- 메시지 항목은 `message_type` 이름 → 앞 2바이트 msg id 순으로 `WAVE_MSG_IDS`와 `ITT_CUSTOM_MSG_IDS`에서 찾습니다. 둘 다 없으면 `PSID=<msg id 10진>`, `TxChannel=CCH`, `Priority=1`.
- UPER `MessageFrame`도 첫 16비트가 (확장비트 0 + 15비트 messageId)이므로 같은 방식으로 msg id를 읽습니다. 그래서 **`V2XMessage`는 더 이상 ASN.1에 의존하지 않습니다** (이전 `self._asn1` 버그 제거).
- `TxMode`는 기존 로컬 값 `ALT`를 기본으로 두고 `V2XMessage(tx_mode="CONT")`로 바꿀 수 있게 했습니다. lib은 `CONT`를 씁니다. **OBU 요구사항 확인 필요.**

## 5. 커스텀 메시지 예시 형식 (lib 예제 기준, 참고용)

lib의 `src/v2xintf_ex_msg_gps.py`가 쓰는 예시 구조입니다. 실제 형식은 애플리케이션이 정합니다.

```c
struct {                       // network byte order, struct.pack(">HIBBH")
    uint16_t msg_id;           // 254 (필수)
    uint32_t device_id;
    uint8_t  counter1;
    uint8_t  counter2;
    uint16_t counter3;
};
```

ROS에서 보내기 (예):

```bash
ros2 topic pub --once /v2x/custom_msg std_msgs/msg/UInt8MultiArray "{data: [0, 254, 240, 225, 210, 195, 1, 2, 0, 3]}"
```

받은 메시지 보기:

```bash
ros2 topic echo /v2x/r_custom_msg
```

## 6. 타입 구분 커스텀 메시지 (공통 헤더 + msg_type)

`ITTCustomMessage`(254, PSID `016792`)를 그대로 쓰면서 여러 종류의 메시지를 실어 나르기 위해, msg_id 바로 뒤에 2바이트 `msg_type`을 둡니다. 구현: `v2x_core/protocol/itt_custom.py`.

| offset | 크기 | 필드 |
|---|---|---|
| 0 | 2 | msg_id = `254` (기존 수신 식별용, 변경 없음) |
<<<<<<< Updated upstream
| 2 | 2 | `msg_type` — `0x0000` 예약(무효), `0x0001` RecognitionEx, 이후 순서대로 |
=======
| 2 | 2 | `msg_type` — `0x0000` 예약(무효), `0x0001` RecognitionEx, `0x0002` Situation, `0x0003` Negotiation, 이후 순서대로 |
>>>>>>> Stashed changes
| 4 | 1 | version (타입별, 1부터) |
| 5 | 2 | body 길이 N — 데이터그램 나머지 길이와 **정확히 일치**해야 함 |
| 7 | N | body (타입/버전별 형식) |

모두 big-endian입니다.

수신 처리 (`bridge_node._proc_itt_custom`):

```
msg_id 254
 ├ 헤더 정상 + 등록된 msg_type → 해당 코덱 decode → 타입별 토픽 발행
 ├ 헤더 불일치 / 미등록 msg_type → v2x/r_custom_msg (원본 바이트, 기존과 동일)
 └ 등록 타입인데 body decode 실패 → 오류 로그 + v2x/r_custom_msg (원본 바이트)
```

§5의 lib 예시(`device_id`가 2~3바이트)는 version·길이 검사에서 걸러져 원본 경로로 갑니다.

### 6.1 `0x0001` RecognitionEx (version 1)

Recognition에 송신 차량의 진행 방향을 더한 메시지입니다.

| body offset | 크기 | 필드 |
|---|---|---|
| 0 | 2 | `vehicle_heading` uint16, 0.0125° 단위, 0~28799, `28800` = 정보 없음 |
| 2 | 나머지 | SDSM UPER `MessageFrame` (`RecognitionCodec.encode` 결과 그대로) |

| 항목 | 값 |
|---|---|
| ROS 메시지 | `v2x_intf_msg/msg/RecognitionEx` (Recognition 필드 + `float32 vehicle_heading`, `vehicle_position` 다음) |
| `vehicle_heading` 의미 | 도(°), 진북 0 기준 시계방향. 음수 = 정보 없음. 360 이상은 360으로 나눈 나머지 |
| 송신 토픽 (구독) | `/v2v/recognition_ex` |
| 수신 토픽 (발행) | `/v2v/r_recognition_ex` |

받은 메시지 보기:

```bash
ros2 topic echo /v2v/r_recognition_ex
```

<<<<<<< Updated upstream
### 6.2 타입 추가 방법
=======
### 6.2 `0x0002` Situation (version 1)

body 전체가 `v2x_core/asn1_itt/ITT-V2V.asn`의 `Situation` 타입 UPER 인코딩입니다. 이 모듈은 SAE J2735 `Common` 모듈에서 `Latitude`, `Longitude`, `Heading`, `Speed`, `Acceleration`을 IMPORTS 하므로 SAE 모듈(`v2x_core/asn1/*.asn`)과 함께 컴파일됩니다 (`saej2735._compile_official_modules`가 `asn1_itt/*.asn`을 같이 읽음). 구현: `v2x_core/protocol/situation.py`.

| ROS 필드 | ASN.1 | 단위 / 정보 없음 |
|---|---|---|
| `vehicle_id`, `other_vehicle_id` | `VehicleID` 0~127 | 그대로, 범위 밖은 송신 오류 |
| `vehicle_time` (int32[]) | `SEQUENCE OF Int32` | 그대로 (의미·길이 미정) |
| `vehicle_position`, `other_vehicle_position` [위도, 경도] | `Latitude`, `Longitude` | 1e-7° |
| `vehicle_heading`, `other_vehicle_heading` | `Heading` | 0.0125°, 음수 → 28800 |
| `vehicle_velocity`, `other_vehicle_velocity` | `Speed` | 0.02 m/s, 음수 → 8191, 최대 163.8 m/s로 자름 |
| `vehicle_acceleration` (스칼라) | `accel.long` (`accel.lat` = 2001) | 0.01 m/s², NaN → 2001, ±20 m/s²로 자름 |
| `other_vehicle_acceleration` [종, 횡] | `accel.long`, `accel.lat` | 같음 |
| `vehicle_class` | `VehicleClass` 0~7 | 그대로, 범위 밖은 송신 오류 |
| `vehicle_state`, `other_vehicle_state` | `VehicleState` 0~7 | 같음 |
| `scenario_type` | `ScenarioType` 0~65535 | 같음 |
| `Path.path` [x, y, v, dt] | `PathPoint {x, y, v, dt}` | x, y: 0.01 m (±83.88 km, 넘으면 송신 오류) / v: `Speed` / dt: 0.01 s, 0~655.34 s, 음수 → 65535 |
| `vehicle_path`, `other_vehicle_path`, `vehicle_taget_path` | `SEQUENCE (SIZE(0..20)) OF PathPoint` | 21개 이상이면 송신 오류 |
| `other_vehicles` | `SEQUENCE (SIZE(0..127)) OF OtherVehicle` | 128대 이상이면 송신 오류 |
| `situation_s` | `SEQUENCE OF` | 개수 제한 없음 (미정) |

수신 시 정보 없음 값은 heading·velocity·v·dt = `-1.0`, acceleration = `NaN`으로 발행합니다.

| 항목 | 값 |
|---|---|
| ROS 메시지 | `v2x_intf_msg/msg/Situation` (+ `OtherVehicle`, `SituationScene`, `Path`) |
| 송신 토픽 (구독) | `/v2v/situation` |
| 수신 토픽 (발행) | `/v2v/r_situation` |

크기 (모든 경로 20점, ITT 헤더 포함): 경로 점 하나 77비트, 다른 차량 1대 약 209 B, situation_s 1개 약 195 B.

| other_vehicles | 0 | 1 | 2 | 3 | 4 | 5 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|
| situation_s 없음 | 248 B | 456 B | 665 B | 874 B | 1083 B | 1292 B | 1710 B | 1919 B |
| situation_s 1개 | 443 B | 652 B | 861 B | 1069 B | 1278 B | 1487 B | 1905 B | 2114 B |

→ 1000 B 기준 3대, 1400 B 기준 5대, 2000 B 기준 8대 (situation_s 1개면 2대 / 4대 / 7대). 경로를 짧게 보내면 그만큼 줄어듭니다 (점 하나 약 9.6 B). 크기 제한 검사는 하지 않으므로 큰 메시지는 OBU에서 거부될 수 있습니다.

### 6.3 `0x0003` Negotiation (version 1)

body 전체가 `ITT-V2V.asn`의 `Negotiation` 타입 UPER 인코딩입니다. ID·상태 범위와 경로 형식은 §6.2 Situation과 같습니다. 구현: `v2x_core/protocol/negotiation.py`.

| ROS 필드 | ASN.1 | 단위 / 정보 없음 |
|---|---|---|
| `vehicle_id`, `Required.vehicle_id` | `VehicleID` 0~127 | 그대로, 범위 밖은 송신 오류 |
| `vehicle_time` (int32[]) | `SEQUENCE OF Int32` | 그대로 (의미·길이 미정) |
| `required_action` | `SEQUENCE (SIZE(0..127)) OF Required` | 128개 이상이면 송신 오류 |
| `current_situation` | `CurrentSituation` 0~65535 | 그대로, 범위 밖은 송신 오류 |
| `required_state` | `VehicleState` 0~7 | 같음 |
| `required_target_path` | `PathPoints` (최대 20점, §6.2와 같음) | 21개 이상이면 송신 오류 |
| `required_path_time` (float32) | `PathTime` | 0.01 s, 0~655.34 s, 음수 → 65535 (수신 시 `-1.0`) (단위: 초) |

| 항목 | 값 |
|---|---|
| ROS 메시지 | `v2x_intf_msg/msg/Negotiation` (+ `Required`, `Path`) |
| 송신 토픽 (구독) | `/v2v/negotiation` |
| 수신 토픽 (발행) | `/v2v/r_negotiation` |

크기 (ITT 헤더 포함, vehicle_time 7개): 기본 38 B, required_action 1개당 약 199 B (경로 20점).

| target_path 점 수 | 20 | 10 | 5 | 0 |
|---|---|---|---|---|
| 2000 B 기준 최대 required_action | 9개 (1825 B) | 19개 | 36개 | 127개 (800 B) |

### 6.4 타입 추가 방법
>>>>>>> Stashed changes

1. `v2x_intf_msg/msg/`에 ROS 메시지 추가 + `CMakeLists.txt` 등록
2. `itt_custom.py`에 코덱 클래스 작성: `MSG_TYPE`, `VERSION`, `NAME`, `encode(data) -> body`, `decode(body, version) -> data`
3. `recognition_adapter.py` 같은 ROS 변환 함수 작성
4. `bridge_node.py` `__init__`에서 `self._add_itt_type(codec, RosType, 송신토픽, 수신토픽, from_ros, to_ros)` 한 줄 추가

등록하지 않은 타입은 계속 `v2x/r_custom_msg`로 원본 전달되므로, 구버전 수신기도 데이터를 잃지 않습니다.

## 7. 변경 파일

| 파일 | 내용 |
|---|---|
| `v2x_core/protocol/v2xmsg.py` | `ITT_CUSTOM_MSG_IDS`/`ITT_CUSTOM_MSG_ID` 추가, 커스텀 우선 식별, 조회 함수가 두 표를 모두 검색. 기존 버그 3건(`self._asn1`, 클래스 속성 참조, `self.callback`) 수정, ASN.1 의존 제거, `tx_mode` 인자 |
| `v2x_intf_pkg/ros/bridge_node.py` | `v2x/custom_msg` 구독 → 검증 후 송신, 수신 254 → `v2x/r_custom_msg` 발행. SDSM 송신 시 타입명 명시 |
| `package.xml` | `std_msgs` exec_depend 추가 |
| `test/test_v2xmsg_dispatch.py` | ASN.1 없이 도는 수신 식별/봉투 테스트 14개 (커스텀, 짧은/긴 프레임 경계, 길이 오류, 미지 ID 등) |
| `README.md`, `v2x_core/README.md` | 토픽 안내, `V2XMessage()` 사용법 갱신 |
| `v2x_core/protocol/itt_custom.py` (신규) | §6 공통 헤더 `pack_itt`/`parse_itt`, `encode_typed`/`decode_typed`, heading 변환, `RecognitionExCodec` |
| `v2x_core/protocol/recognition.py` | `RecognitionData.heading: Optional[float] = None` (SDSM에는 실리지 않음) |
| `v2x_intf_pkg/ros/recognition_adapter.py` | `recognition_ex_from_ros` / `recognition_ex_to_ros` |
| `v2x_intf_pkg/ros/bridge_node.py` | `_add_itt_type` 등록 표, `/v2v/recognition_ex` 송신, `/v2v/r_recognition_ex` 발행 |
| `v2x_intf_msg`: `msg/RecognitionEx.msg`, `CMakeLists.txt` | 신규 메시지 등록 |
| `test/test_itt_custom.py` | 헤더/거부 사례, heading 경계, RecognitionEx 왕복, lib 예시가 원본 경로로 가는지 |
<<<<<<< Updated upstream
=======
| `v2x_core/asn1_itt/ITT-V2V.asn` (신규) | §6.2 Situation ASN.1 모듈 (SAE Common IMPORTS) |
| `v2x_core/protocol/saej2735.py` | `asn1_itt/*.asn`을 SAE 모듈과 함께 컴파일, `encode_type`/`decode_type` |
| `v2x_core/protocol/situation.py` (신규) | Situation 데이터 클래스, 단위 변환, `SituationCodec` (`MSG_TYPE_SITUATION` = 0x0002) |
| `v2x_intf_pkg/ros/situation_adapter.py` (신규) | `situation_from_ros` / `situation_to_ros` |
| `v2x_intf_pkg/ros/bridge_node.py` | `/v2v/situation` 송신, `/v2v/r_situation` 발행 |
| `v2x_core/asn1_itt/ITT-V2V.asn` | §6.3 `Negotiation`, `Required`, `CurrentSituation` 추가 |
| `v2x_core/protocol/negotiation.py` (신규) | Negotiation 데이터 클래스, `NegotiationCodec` (`MSG_TYPE_NEGOTIATION` = 0x0003) |
| `v2x_intf_pkg/ros/negotiation_adapter.py` (신규) | `negotiation_from_ros` / `negotiation_to_ros` |
| `v2x_intf_pkg/ros/bridge_node.py` | `/v2v/negotiation` 송신, `/v2v/r_negotiation` 발행 |
| `test/test_negotiation.py` (신규) | 왕복, 정보 없음, 127개, 범위 거부, 크기 |
| `test/test_situation.py` (신규) | 왕복, 정보 없음, 양자화, 단위 경계, 크기, 거부 사례 |
>>>>>>> Stashed changes

## 8. 검증 상태

- `pytest` (ROS 린트 3종 제외): **18 passed**. 신규 14개 + 기존 SDSM/Recognition/IFM 테스트 4개.
- ASN.1: `v2x_core/asn1/`에 SAE J2735 2024 (J3224 SDSM 포함) 43개 파일. `.gitignore` 대상이라 커밋되지 않음. pycrate 컴파일 정상.
- flake8 (max-line-length 99): 변경한 3개 파일 경고 0건.
- **ROS 환경에서 실행은 미검증** (이 Mac에 rclpy 없음). WSL/ROS에서 `colcon build` 후 위 §5 명령으로 확인 필요.
- §6 RecognitionEx: `pytest` (ROS 린트 3종 제외) **66 passed** (`test_itt_custom.py` 31개 포함). rclpy·메시지 클래스를 스텁으로 바꾼 브리지 점검에서 `/v2v/recognition_ex` 송신 → IFM(`ITTCustomMessage`, PSID `016792`) → 수신 → `/v2v/r_recognition_ex` 발행(heading 123.4625 유지, 정보 없음은 -1.0), lib 예시·미등록 타입·body 오류의 원본 전달 확인. 실제 ROS/`colcon build` 미검증.
<<<<<<< Updated upstream
=======
- §6.2 Situation: `pytest` (ROS 린트 3종 제외) **100 passed** (`test_situation.py` 34개 포함). 스텁 브리지 점검에서 `/v2v/situation` 송신 → IFM → 수신 → `/v2v/r_situation` 발행(값·정보 없음 -1.0/NaN 유지), Path 원소 3개는 송신 오류 로그 확인. 실제 ROS/`colcon build` 미검증.
- §6.3 Negotiation: `pytest` (ROS 린트 3종 제외) **113 passed** (`test_negotiation.py` 13개 포함). 스텁 브리지 점검에서 `/v2v/negotiation` 송신 → IFM(msg_type `0x0003`) → 수신 → `/v2v/r_negotiation` 발행(값·`required_path_time` 정보 없음 -1.0 유지), `required_state` 8은 송신 오류 로그 확인. 같은 점검에서 Situation도 최신 범위(id 127, state/class 7, scenario 65535, 경로 20점)로 다시 확인. 실제 ROS/`colcon build`·OBU 송수신 미검증.
>>>>>>> Stashed changes
