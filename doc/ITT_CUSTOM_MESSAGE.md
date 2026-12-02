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

## 6. 변경 파일

| 파일 | 내용 |
|---|---|
| `v2x_core/protocol/v2xmsg.py` | `ITT_CUSTOM_MSG_IDS`/`ITT_CUSTOM_MSG_ID` 추가, 커스텀 우선 식별, 조회 함수가 두 표를 모두 검색. 기존 버그 3건(`self._asn1`, 클래스 속성 참조, `self.callback`) 수정, ASN.1 의존 제거, `tx_mode` 인자 |
| `v2x_intf_pkg/ros/bridge_node.py` | `v2x/custom_msg` 구독 → 검증 후 송신, 수신 254 → `v2x/r_custom_msg` 발행. SDSM 송신 시 타입명 명시 |
| `package.xml` | `std_msgs` exec_depend 추가 |
| `test/test_v2xmsg_dispatch.py` | ASN.1 없이 도는 수신 식별/봉투 테스트 14개 (커스텀, 짧은/긴 프레임 경계, 길이 오류, 미지 ID 등) |
| `README.md`, `v2x_core/README.md` | 토픽 안내, `V2XMessage()` 사용법 갱신 |

## 7. 검증 상태

- `pytest` (ROS 린트 3종 제외): **18 passed**. 신규 14개 + 기존 SDSM/Recognition/IFM 테스트 4개.
- ASN.1: `v2x_core/asn1/`에 SAE J2735 2024 (J3224 SDSM 포함) 43개 파일. `.gitignore` 대상이라 커밋되지 않음. pycrate 컴파일 정상.
- flake8 (max-line-length 99): 변경한 3개 파일 경고 0건.
- **ROS 환경에서 실행은 미검증** (이 Mac에 rclpy 없음). WSL/ROS에서 `colcon build` 후 위 §5 명령으로 확인 필요.
