# `v2x_intf` 레퍼지토리 코드 리뷰

대상 레퍼지토리: `v2x_intf` (커밋 `912872eb`), 연관 패키지 `v2x_intf_msg` (커밋 `e41b9ce`) 교차 검증 포함.

> **검증 범위**: 전체 소스·테스트·설정 파일 정독 및 정적 의존성/복잡도 분석(`archify code-analysis check --language py`, 29개 소스 파일 분석, 파싱 오류 0건)을 수행했습니다. 현재 로컬 Python 3.10 환경에 `pytest`·`pycrate`·`rclpy`가 설치되어 있지 않아 단위 테스트 런타임 실행은 미수행 상태입니다.
>
> **재검토 (2026-12-21)**: 각 항목을 코드와 다시 대조하고, ASN.1 컴파일러를 스텁으로 바꿔 코덱의 예외·경계 동작을 직접 실행해 확인했습니다. 전체 `pytest`, `colcon build`, 실제 ROS 토픽 왕복은 여전히 미수행입니다. 항목 번호는 최초 리뷰의 것을 유지하며, `[H-4]`·`[M-6]`은 재검토에서 추가했습니다. `[H-4]`와 `[H-2]`는 이후 수정되어 5장으로 옮겼습니다.

---

## 1. 총평 및 잘 된 점 (Strengths)

전반적으로 **아키텍처 분리와 프로토콜 코덱 완성도가 높은 코드베이스**입니다.

1. **명확한 코어/어댑터 분리**: `v2x_core`가 `rclpy`와 `v2x_intf_msg`에 전혀 의존하지 않아 독립 Python 라이브러리 및 오프라인 도구(`pcap_extract`, `fake_obu`)로 재사용하기 좋습니다.
2. **공식 ASN.1 런타임 컴파일 + 캐싱**: 수기 인코더 대신 공식 SAE J2735/J3224 `.asn`과 [v2x_core/asn1_itt/ITT-V2V.asn](../v2x_core/asn1_itt/ITT-V2V.asn)을 `pycrate`로 함께 컴파일하고 `@lru_cache`로 프로세스 내 1회만 컴파일해 공유합니다([v2x_core/protocol/saej2735.py](../v2x_core/protocol/saej2735.py#L124-L152)).
3. **확장성 있는 ITT 타입 등록 구조**: [v2x_intf_pkg/ros/bridge_node.py](../v2x_intf_pkg/ros/bridge_node.py#L92-L100)의 `_add_itt_type()`으로 신규 V2V 메시지 타입을 한 줄로 추가할 수 있고, 미등록 타입은 `v2x/r_custom_msg`로 하위 호환 폴백됩니다.
4. **버스트 방어**: `_receive_packets()`([v2x_intf_pkg/ros/bridge_node.py](../v2x_intf_pkg/ros/bridge_node.py#L197-L209))가 10 ms 타이머당 최대 100개 패킷으로 수신 작업을 제한해 ROS 콜백 기아를 방지합니다.
5. **견고한 코어 프로토콜 테스트**: `test_itt_custom.py`, `test_situation.py`, `test_negotiation.py`, `test_v2xmsg_dispatch.py`, `test_wsmp_capture.py`가 양자화·경계값·오류 거부·패킷 크기까지 꼼꼼하게 검증합니다.

---

## 2. High 이슈 (버그 · 런타임 실패)

남은 항목이 없습니다. `[H-1]`, `[H-2]`, `[H-4]`는 [5장](#5-해결된-항목)에, `[H-3]`은 Low로 낮춰 4장에 있습니다.

---

## 3. Medium 이슈 (설계 · 안정성 · 테스트 공백)

### [M-1] `v2x_intf_pkg` (ROS 브리지·어댑터) 자동화 테스트 부재
- **위치**: [test/](../test/)
- **문제**: 최초 리뷰 시점에는 ROS 계층 테스트가 하나도 없었습니다. `[H-4]` 수정과 함께 [test/test_bridge_node.py](../test/test_bridge_node.py)가 추가되어 브리지의 예외 처리와 `sourceID`·정보 없음 값 변환은 검증하지만, `situation_adapter.py`, `negotiation_adapter.py`, `main.py`와 `Recognition` 어댑터의 나머지 필드는 여전히 테스트가 없습니다. 스텁 메시지를 쓰므로 [H-1] 같은 실제 `.msg` 정의와의 불일치도 탐지하지 못합니다.
- **권장 조치**: 나머지 어댑터의 왕복·경계값 테스트를 추가하고, 실제 `v2x_intf_msg`를 쓰는 `colcon test`를 ROS 환경에서 실행하세요.

### [M-3] `bridge_node.py` 수신 분기 정책 및 가시성 개선
- **위치**: [v2x_intf_pkg/ros/bridge_node.py](../v2x_intf_pkg/ros/bridge_node.py#L116-L134), [L170-L195](../v2x_intf_pkg/ros/bridge_node.py#L170-L195)
- **문제**:
  1. **(정책 제안)** 등록된 ITT `msg_type`(예: `0x0002` Situation)의 바디 디코드가 실패하면 오류 로그를 남기고 `v2x/r_custom_msg`로 원본 바이트를 발행합니다. 이는 [ITT_CUSTOM_MESSAGE.md](ITT_CUSTOM_MESSAGE.md)에 명시된 의도된 동작이며 버그가 아닙니다. 다만 다운스트림 소비자가 손상 패킷과 미등록 타입을 구분할 수 없으므로, 손상 패킷은 폐기하는 정책을 검토할 만합니다.
  2. SDSM(41) 외 다른 유효 SAE 메시지(BSM 20, MAP 18, SPAT 19 등)가 수신되면 아무 로그 없이 조용히 무시됩니다(`debug` 로그 추가 권장).
  3. [v2x_intf_pkg/ros/bridge_node.py](../v2x_intf_pkg/ros/bridge_node.py#L99)의 `lambda message: self._send_itt(codec, from_ros, message)`는 현재 루프 밖 함수 인자라 안전하지만, `functools.partial`을 쓰면 의도와 디버깅 스택이 더 명확해집니다.

### [M-4] `pcap_extract.py`의 손상 IPv4 IHL 방어 누락 및 잘린 레코드 처리
- **위치**: [v2x_core/tools/pcap_extract.py](../v2x_core/tools/pcap_extract.py#L62-L82)
- **문제**:
  1. `_udp_payload()`([L74](../v2x_core/tools/pcap_extract.py#L74)): `ihl = (packet[ip] & 0x0F) * 4`가 `20` 미만인 손상 패킷(`ihl < 20`)을 걸러내지 않아 IP 헤더를 UDP 헤더로 잘못 파싱할 수 있습니다.
  2. `stream.read(incl_len)`([L62](../v2x_core/tools/pcap_extract.py#L62))에서 파일 끝이 잘려 `len(packet) < incl_len`인 경우를 검사하지 않습니다.
  3. 802.1Q VLAN 태그(`0x8100`) 프레임은 미지원이라 조용히 스킵됩니다.

### [M-5] `fake_obu.py` 송신 예외 처리
- **위치**: [v2x_core/tools/fake_obu.py](../v2x_core/tools/fake_obu.py#L51-L68)
- **문제**: `sock.sendto()`의 `OSError`를 잡지 않아 일시적 소켓 오류(Windows에서 대상 포트가 닫혀 있을 때 ICMP Port Unreachable로 `recvfrom`에 발생하는 `ConnectionResetError` 포함) 시 프로세스가 즉시 종료됩니다.

### [M-6] 위·경도 `float32` 정밀도 손실
- **위치**: `v2x_intf_msg/msg/Recognition.msg`, `RecognitionEx.msg`, `Situation.msg`, `OtherVehicle.msg`의 위치 필드
- **문제**: 위·경도가 `float32[]`라 국내 좌표(위도 약 37.5°, 경도 약 127°)에서 표현 간격이 위도 약 0.42 m, 경도 약 0.67 m입니다. SAE의 `1e-7°`(약 1 cm) 분해능을 살리지 못합니다.
- **권장 조치**: 위치 필드를 `float64[]`로 바꾸는 것을 검토하세요. 메시지 정의가 바뀌므로 토픽을 쓰는 쪽과 함께 변경해야 합니다.

---

## 4. Low 이슈 (코드 품질 · 정리 · 문서)

### [H-3 → Low] `V2XMessage.on_message()`의 경계 조건 버그 및 `MAX_MSG_SIZE` 조기 `break`
- **위치**: [v2x_core/protocol/v2xmsg.py](../v2x_core/protocol/v2xmsg.py#L244-L268)
- **문제**:
  1. **조기 `break` 버그 ([L263-L264](../v2x_core/protocol/v2xmsg.py#L263-L264))**: 16,383바이트 초과 데이터그램에서 앞쪽 오프셋에 우연히 `WAVE_MSG_IDS`와 일치하는 2바이트가 등장하면 `len(msg_vec) > MAX_MSG_SIZE`에 걸려 `continue`가 아닌 `break`로 전체 스캔을 종료합니다.
  2. **경계 조건 불일치 ([L244](../v2x_core/protocol/v2xmsg.py#L244) vs [L255](../v2x_core/protocol/v2xmsg.py#L255), [L260](../v2x_core/protocol/v2xmsg.py#L260))**: `len(data) < 3`을 통과한 3바이트 프레임(바디 0바이트)이 `range(len(data) - 3)` 및 `i + SHORT_FRAME_HEADER >= len(data)`에 의해 절대 매칭되지 않습니다 (`range(len(data) - 2)` 및 `>`가 일관됨).
- **영향**: 두 동작 모두 재현되지만, 16,383바이트를 초과하는 데이터그램이나 본문이 0바이트인 프레임에서만 발생해 실제 영향은 거의 없습니다.
- **권장 조치**: `MAX_MSG_SIZE` 체크를 `continue`로 바꾸고, 오프셋 상한을 `len(data) - SHORT_FRAME_HEADER + 1`로 통일하세요.

### [M-2 → Low] 패키지 레벨 순환 의존성 (`v2x_core` ↔ `v2x_core/protocol`)
- **위치**: [v2x_core/__init__.py](../v2x_core/__init__.py#L3) ↔ [v2x_core/protocol/saej2735.py](../v2x_core/protocol/saej2735.py#L21)
- **문제**: 정적 분석에서 `coupling/cycle` 에러 1건이 감지됩니다 (`v2x_core/__init__.py`가 `v2x_core.protocol.recognition`을 임포트하고, `saej2735.py`가 `v2x_core.config`를 임포트). 또한 외부 모듈들이 `v2x_core/protocol/__init__.py`를 우회해 내부 파일 7개를 직접 임포트합니다 (`coupling/internal-leak`).
- **영향**: 현재 임포트 오류는 발생하지 않는 구조 개선 사항입니다.
- **권장 조치**: `v2x_core/protocol/__init__.py`에 공개 심볼(`SituationCodec`, `NegotiationCodec`, `RecognitionExCodec`, `V2XMessage` 등)을 정리해 노출하고, `v2x_core/__init__.py`의 상위 re-export 또는 `config.py` 의존 방향을 단방향으로 정리하세요.

### 기타

1. **`V2XMsgTest.py` 스타일/품질 불일치** ([v2x_intf_pkg/V2XMsgTest.py](../v2x_intf_pkg/V2XMsgTest.py)):
   - `object_class = (self.cnt_run) % 9`([L24](../v2x_intf_pkg/V2XMsgTest.py#L24))로 유효 범위(`0..3`) 밖 값을 발행, `KeyboardInterrupt` 미처리, `import rclpy as rp` 및 다수 PEP8 위반으로 `test_flake8.py` / `test_pep257.py` 실패 원인.
2. **Dead code 제거** ([v2x_core/protocol/v2xmsg.py](../v2x_core/protocol/v2xmsg.py#L196-L200), [L218-L229](../v2x_core/protocol/v2xmsg.py#L218-L229)):
   - `is_possible_psid()`와 `is_valid_msg_assuming_bsm_psid()`가 코드·테스트 어디에서도 호출되지 않습니다.
3. **개인 로컬 경로 커밋** ([.vscode/settings.json](../.vscode/settings.json#L3-L12)):
   - `/home/woojin/...` 개인 경로가 git에 커밋되어 있습니다(`.gitignore` 추가 또는 제거 권장).
4. **오타 및 토픽 네이밍 일관성**:
   - `vehicle_taget_path` 오타가 `.msg`, 어댑터, 테스트 노드에 퍼져 있고, `v2x/*`(상대) vs `/v2v/*`(절대) 토픽 규칙이 혼재합니다.
5. **문서 동기화**:
   - [README.md](../README.md#L3) 도입부와 Architecture 설명이 아직 `Recognition`과 원본 커스텀 메시지만 다룹니다. V2V 수신 토픽 3개는 테스트 절에만 나오고, 송신 토픽은 빠져 있습니다.
   - `v2x_core/protocol/v2xmsg.py`의 `tx_mode="ALT"` vs `v2x_intf_lib`의 `"CONT"` 차이는 실 OBU 사양 확인 후 고정 또는 CLI 옵션(`--tx-mode`)으로 노출하는 것을 권장합니다.
6. **저장소 정리**:
   - `__pycache__/*.pyc` 13개가 git에 커밋되어 있고 `.gitignore`에도 빠져 있습니다.
   - `LICENSE`는 MIT인데 `package.xml`과 `setup.py`는 `Apache-2.0`으로 선언합니다.

---

## 5. 해결된 항목

### [H-1] `v2x_intf_msg`와의 빌드 및 타입 불일치 3건 — 해결됨
최초 리뷰에서 지적한 `CMakeLists.txt`의 `Path.msg` 누락, `Situation.msg`의 `vehicle_heading` 배열 타입, `SituationScene.msg`의 `vehicle_taget_path` 타입은 모두 `v2x_intf_msg` 커밋 `e07b455`에서 수정되었습니다. 현재 정의는 어댑터와 일치합니다. 실제 ROS 2 환경의 `colcon build`와 `fake_obu` + `v2v_msg_test` 왕복 검증은 아직 필요합니다.

### [H-2] `RecognitionCodec`의 타임스탬프, 정보 없음 값, `NaN`·`inf` 처리 — 해결됨
수신 시각이 누락되거나 unavailable이면 메시지 전체가 버려졌고, `speed=8191`과 `heading=28800`은 163.82 m/s와 360°로 발행되었으며, 객체 속도·방향이 `NaN`·`inf`이면 송신 메시지 전체가 버려졌습니다. 다음과 같이 수정했습니다.
- **수신 시각**([v2x_core/protocol/recognition.py](../v2x_core/protocol/recognition.py#L190-L209)): `DDateTime` 필드가 누락·unavailable이거나 없는 날짜면 시각을 `None`으로 두고 나머지는 그대로 발행합니다. ROS에서는 `vehicle_time`과 `detection_time`이 0 일곱 개입니다. 윤초(`60000..60999`)는 다음 분의 첫 1초로 옮깁니다.
- **수신 속도·헤딩**: `8191`과 `28800`은 코어에서 `None`, ROS에서 `-1.0`입니다. Situation·Negotiation과 같은 규칙입니다.
- **송신 속도·헤딩**: `None`·`NaN`·`inf`·음수는 `8191`과 `28800`으로 보냅니다. 이전에는 음수 `object_heading`을 360으로 나눈 나머지로 바꿨으므로, `-180~180°`로 발행하는 노드는 `0~360°`로 바꿔야 합니다.
- **송신 위치·시각**: SDSM에 위치의 정보 없음 값이 없으므로 `NaN`·`inf` 위치는 필드를 밝힌 `ValueError`로 해당 메시지를 버립니다. 시각은 송신 시 필수라서 `None`(ROS의 0 일곱 개)은 거부합니다.
- **검증**: ASN.1 단계를 가짜로 바꾼 [test/test_recognition_values.py](../test/test_recognition_values.py)와 [test/test_bridge_node.py](../test/test_bridge_node.py)의 55개 테스트가 통과합니다(수정 전 코덱에서는 34개 실패). 실제 ASN.1 모듈과 ROS 2 환경에서는 아직 확인하지 않았습니다.

### [H-4] 잡히지 않는 예외로 브리지 노드가 종료될 수 있음 — 해결됨
브리지가 정해진 예외 4종만 잡아, `inf` 송신이나 비정상 수신 시각의 `OverflowError`, `0x80000000` 이상 `sourceID` 수신 시의 `AssertionError`가 `rclpy.spin()` 밖으로 전파될 수 있었습니다. 다음과 같이 수정했습니다.
- **콜백 경계**([v2x_intf_pkg/ros/bridge_node.py](../v2x_intf_pkg/ros/bridge_node.py)): 송신 콜백과 수신 루프가 `Exception`을 잡아 오류 로그를 남기고 해당 메시지만 버립니다. ITT 타입 메시지는 ROS 변환·발행이 실패해도 디코드 실패와 같이 `v2x/r_custom_msg`로 원본을 발행합니다.
- **`sourceID`**([v2x_intf_pkg/ros/recognition_adapter.py](../v2x_intf_pkg/ros/recognition_adapter.py)): 4바이트를 그대로 `int32`로 해석합니다. `0x80000000` 이상은 음수 `vehicle_id`로 수신되고, 음수 `vehicle_id`를 송신하면 같은 4바이트가 됩니다. `.msg` 정의는 바꾸지 않았습니다.
- **검증**: 스텁 ROS 모듈과 가짜 ASN.1 코덱을 쓰는 [test/test_bridge_node.py](../test/test_bridge_node.py)로 확인했습니다(추가 당시 17개 통과, 수정 전 코드에서는 13개 실패). 실제 ROS 2 환경에서는 아직 확인하지 않았습니다.

---

## 6. 우선순위 권장 조치

1. **단기**: ROS 2 환경에서 전체 `pytest`, `colcon build`, 토픽 왕복 검증 (`[H-1]`, `[H-2]`, `[H-4]` 수정 확인 포함)
2. **중기**: `[M-1]` 나머지 어댑터 단위 테스트 추가 + `[M-6]` 위·경도 타입 검토 + `[M-3]`~`[M-5]`
3. **여유 시**: `[H-3 → Low]`, `[M-2 → Low]` 및 기타 정리 항목
