# `v2x_intf` 레퍼지토리 코드 리뷰

대상 레퍼지토리: `v2x_intf` (커밋 `912872eb`), 연관 패키지 `v2x_intf_msg` 교차 검증 포함.

> **검증 범위**: 전체 소스·테스트·설정 파일 정독 및 정적 의존성/복잡도 분석(`archify code-analysis check --language py`, 29개 소스 파일 분석, 파싱 오류 0건)을 수행했습니다. 현재 로컬 Python 3.10 환경에 `pytest`·`pycrate`·`rclpy`가 설치되어 있지 않아 단위 테스트 런타임 실행은 미수행 상태입니다.

---

## 1. 총평 및 잘 된 점 (Strengths)

전반적으로 **아키텍처 분리와 프로토콜 코덱 완성도가 높은 코드베이스**입니다.

1. **명확한 코어/어댑터 분리**: `v2x_core`가 `rclpy`와 `v2x_intf_msg`에 전혀 의존하지 않아 독립 Python 라이브러리 및 오프라인 도구(`pcap_extract`, `fake_obu`)로 재사용하기 좋습니다.
2. **공식 ASN.1 런타임 컴파일 + 캐싱**: 수기 인코더 대신 공식 SAE J2735/J3224 `.asn`과 [v2x_core/asn1_itt/ITT-V2V.asn](../v2x_core/asn1_itt/ITT-V2V.asn)을 `pycrate`로 함께 컴파일하고 `@lru_cache`로 프로세스 내 1회만 컴파일해 공유합니다([v2x_core/protocol/saej2735.py](../v2x_core/protocol/saej2735.py#L124-L152)).
3. **확장성 있는 ITT 타입 등록 구조**: [v2x_intf_pkg/ros/bridge_node.py](../v2x_intf_pkg/ros/bridge_node.py#L86-L94)의 `_add_itt_type()`으로 신규 V2V 메시지 타입을 한 줄로 추가할 수 있고, 미등록 타입은 `v2x/r_custom_msg`로 하위 호환 폴백됩니다.
4. **버스트 방어**: `_receive_packets()`([v2x_intf_pkg/ros/bridge_node.py](../v2x_intf_pkg/ros/bridge_node.py#L191-L201))가 10 ms 타이머당 최대 100개 패킷으로 수신 작업을 제한해 ROS 콜백 기아를 방지합니다.
5. **견고한 코어 프로토콜 테스트**: `test_itt_custom.py`, `test_situation.py`, `test_negotiation.py`, `test_v2xmsg_dispatch.py`, `test_wsmp_capture.py`가 양자화·경계값·오류 거부·패킷 크기까지 꼼꼼하게 검증합니다.

---

## 2. Critical / High 이슈 (버그 · 빌드/런타임 실패)

### [H-1] `v2x_intf_msg`와의 빌드 및 타입 불일치 3건
- **위치**:
  - `v2x_intf_msg/CMakeLists.txt` (15~24행)
  - `v2x_intf_msg/msg/Situation.msg` (4행) vs [v2x_intf_pkg/ros/situation_adapter.py](../v2x_intf_pkg/ros/situation_adapter.py#L27)
  - `v2x_intf_msg/msg/SituationScene.msg` (2행) vs [v2x_intf_pkg/ros/situation_adapter.py](../v2x_intf_pkg/ros/situation_adapter.py#L40)
- **문제**:
  1. `v2x_intf_msg/CMakeLists.txt`에 `"msg/Path.msg"`가 누락되어 `colcon build`가 실패합니다.
  2. `Situation.msg`는 `float32[] vehicle_heading`(배열)인데 `situation_adapter.py`와 [v2x_intf_pkg/V2VMsgTest.py](../v2x_intf_pkg/V2VMsgTest.py#L222)는 스칼라 `float32`로 처리합니다.
  3. `SituationScene.msg`는 `float32[] vehicle_taget_path`인데 `situation_adapter.py`와 [v2x_intf_pkg/V2VMsgTest.py](../v2x_intf_pkg/V2VMsgTest.py#L244)는 `v2x_intf_msg/Path[]`로 처리합니다.
- **권장 조치**: 두 레포 간 스펙을 하나로 확정(`v2x_intf_msg`의 `CMakeLists.txt`·`.msg` 수정 또는 어댑터 수정)하고 실제 ROS 2 환경에서 `colcon build` + `fake_obu` + `v2v_msg_test` 왕복 검증을 수행해야 합니다.

### [H-2] `RecognitionCodec.decode()`의 J2735 타임스탬프 크래시 및 `unavailable` 값 오해석
- **위치**: [v2x_core/protocol/recognition.py](../v2x_core/protocol/recognition.py#L146-L171)
- **문제**:
  1. **타임스탬프 크래시**: J2735 `DDateTime`의 `year`/`month`/`day`/`second`는 모두 OPTIONAL이고, `DSecond`는 `65535`(unavailable)나 윤초(`60000..60999`)를 가질 수 있습니다. 현재 코드의 `stamp.get("month", 0)` / `stamp.get("second", 0) // 1000`은 누락 필드(`0`)나 `second >= 60000` 수신 시 `datetime.datetime(...)`에서 즉시 `ValueError`를 발생시킵니다. (실제로 [test/test_v2xmsg.py](../test/test_v2xmsg.py#L12)의 테스트용 `_sdsm()`조차 `month`/`day`가 없어 `decode()`에 넣으면 실패합니다.)
  2. **`speed=8191` / `heading=28800` 오해석**: 인코딩 시 범위 밖 속도를 `8191`(SAE unavailable)로 기록하지만([L108-L109](../v2x_core/protocol/recognition.py#L108-L109)), 디코딩 시([L167-L168](../v2x_core/protocol/recognition.py#L167-L168)) `8191 * 0.02 = 163.82 m/s`(약 590 km/h), `28800 * 0.0125 = 360.0°`라는 실제 물리값으로 반환합니다.
  3. **`NaN` 입력 방어 불일치**: `situation.py`는 `_unavailable()`로 `NaN`을 방어하지만, `recognition.py`([L107-L110](../v2x_core/protocol/recognition.py#L107-L110))와 [v2x_core/protocol/itt_custom.py](../v2x_core/protocol/itt_custom.py#L97-L101)의 `encode_heading()`은 `float("nan")` 입력 시 `round(nan)`으로 `ValueError`가 발생합니다.
- **권장 조치**: `DDateTime` 누락/unavailable(`second == 65535`) 및 윤초 처리 가드 추가, `speed == 8191` / `heading == 28800` 처리 정책 명시(예: `-1.0` 또는 `None`), `encode_heading()`에 `math.isnan()` 검사 추가.

### [H-3] `V2XMessage.on_message()`의 경계 조건 버그 및 `MAX_MSG_SIZE` 조기 `break`
- **위치**: [v2x_core/protocol/v2xmsg.py](../v2x_core/protocol/v2xmsg.py#L244-L268)
- **문제**:
  1. **조기 `break` 버그 ([L263-L264](../v2x_core/protocol/v2xmsg.py#L263-L264))**: 16,383바이트 초과 데이터그램에서 앞쪽 오프셋에 우연히 `WAVE_MSG_IDS`와 일치하는 2바이트가 등장하면 `len(msg_vec) > MAX_MSG_SIZE`에 걸려 `continue`가 아닌 `break`로 전체 스캔을 종료합니다.
  2. **경계 조건 불일치 ([L244](../v2x_core/protocol/v2xmsg.py#L244) vs [L255](../v2x_core/protocol/v2xmsg.py#L255), [L260](../v2x_core/protocol/v2xmsg.py#L260))**: `len(data) < 3`을 통과한 3바이트 프레임(바디 0바이트)이 `range(len(data) - 3)` 및 `i + SHORT_FRAME_HEADER >= len(data)`에 의해 절대 매칭되지 않습니다 (`range(len(data) - 2)` 및 `>`가 일관됨).
- **권장 조치**: `MAX_MSG_SIZE` 체크를 `continue`로 바꾸고, 오프셋 상한을 `len(data) - SHORT_FRAME_HEADER + 1`로 통일하세요.

---

## 3. Medium 이슈 (설계 · 안정성 · 테스트 공백)

### [M-1] `v2x_intf_pkg` (ROS 브리지·어댑터) 자동화 테스트 부재
- **위치**: [test/](../test/)
- **문제**: `v2x_core` 테스트는 충실하지만 `bridge_node.py`, `recognition_adapter.py`, `situation_adapter.py`, `negotiation_adapter.py`, `main.py`에 대한 테스트 파일이 하나도 없습니다. [H-1] 같은 어댑터 불일치나 수신 분기 회귀가 `pytest`에서 전혀 탐지되지 않습니다.
- **권장 조치**: `rclpy` 스텁(또는 ROS 환경 `colcon test`)으로 어댑터 왕복·경계값·`V2XBridgeNode` 토픽 분기 테스트를 `test/`에 추가하세요.

### [M-2] 패키지 레벨 순환 의존성 (`v2x_core` ↔ `v2x_core/protocol`)
- **위치**: [v2x_core/__init__.py](../v2x_core/__init__.py#L3) ↔ [v2x_core/protocol/saej2735.py](../v2x_core/protocol/saej2735.py#L21)
- **문제**: 정적 분석에서 `coupling/cycle` 에러 1건이 감지됩니다 (`v2x_core/__init__.py`가 `v2x_core.protocol.recognition`을 임포트하고, `saej2735.py`가 `v2x_core.config`를 임포트). 또한 외부 모듈들이 `v2x_core/protocol/__init__.py`를 우회해 내부 파일 7개를 직접 임포트합니다 (`coupling/internal-leak`).
- **권장 조치**: `v2x_core/protocol/__init__.py`에 공개 심볼(`SituationCodec`, `NegotiationCodec`, `RecognitionExCodec`, `V2XMessage` 등)을 정리해 노출하고, `v2x_core/__init__.py`의 상위 re-export 또는 `config.py` 의존 방향을 단방향으로 정리하세요.

### [M-3] `bridge_node.py` 수신 분기 정책 및 가시성 개선
- **위치**: [v2x_intf_pkg/ros/bridge_node.py](../v2x_intf_pkg/ros/bridge_node.py#L110-L128), [L164-L190](../v2x_intf_pkg/ros/bridge_node.py#L164-L190)
- **문제**:
  1. 등록된 ITT `msg_type`(예: `0x0002` Situation)인데 바디가 손상되어 디코드 실패한 경우에도 `v2x/r_custom_msg`로 원본 바이트를 폴백 발행합니다. 미등록 타입 폴백과 손상 패킷 폐기를 분리하는 편이 다운스트림 소비자에게 안전합니다.
  2. SDSM(41) 외 다른 유효 SAE 메시지(BSM 20, MAP 18, SPAT 19 등)가 수신되면 아무 로그 없이 조용히 무시됩니다(`debug` 로그 추가 권장).
  3. [v2x_intf_pkg/ros/bridge_node.py](../v2x_intf_pkg/ros/bridge_node.py#L93)의 `lambda message: self._send_itt(codec, from_ros, message)`는 현재 루프 밖 함수 인자라 안전하지만, `functools.partial`을 쓰면 의도와 디버깅 스택이 더 명확해집니다.

### [M-4] `pcap_extract.py`의 손상 IPv4 IHL 방어 누락 및 잘린 레코드 처리
- **위치**: [v2x_core/tools/pcap_extract.py](../v2x_core/tools/pcap_extract.py#L62-L82)
- **문제**:
  1. `_udp_payload()`([L74](../v2x_core/tools/pcap_extract.py#L74)): `ihl = (packet[ip] & 0x0F) * 4`가 `20` 미만인 손상 패킷(`ihl < 20`)을 걸러내지 않아 IP 헤더를 UDP 헤더로 잘못 파싱할 수 있습니다.
  2. `stream.read(incl_len)`([L62](../v2x_core/tools/pcap_extract.py#L62))에서 파일 끝이 잘려 `len(packet) < incl_len`인 경우를 검사하지 않습니다.
  3. 802.1Q VLAN 태그(`0x8100`) 프레임은 미지원이라 조용히 스킵됩니다.

### [M-5] `fake_obu.py` 소켓 재사용 및 송신 예외 처리
- **위치**: [v2x_core/tools/fake_obu.py](../v2x_core/tools/fake_obu.py#L51-L68)
- **문제**: `SO_REUSEADDR` 미설정으로 빠른 재실행 시 바인드 오류가 날 수 있고, `sock.sendto()`의 `OSError`를 잡지 않아 일시적 소켓 오류(Windows에서 대상 포트가 닫혀 있을 때 ICMP Port Unreachable로 `recvfrom`에 발생하는 `ConnectionResetError` 포함) 시 프로세스가 즉시 종료됩니다.

---

## 4. Low 이슈 (코드 품질 · 정리 · 문서)

1. **`V2XMsgTest.py` 스타일/품질 불일치** ([v2x_intf_pkg/V2XMsgTest.py](../v2x_intf_pkg/V2XMsgTest.py)):
   - `object_class = (self.cnt_run) % 9`([L24](../v2x_intf_pkg/V2XMsgTest.py#L24))로 유효 범위(`0..3`) 밖 값을 발행, `KeyboardInterrupt` 미처리, `import rclpy as rp` 및 다수 PEP8 위반으로 `test_flake8.py` / `test_pep257.py` 실패 원인.
2. **Dead code 제거** ([v2x_core/protocol/v2xmsg.py](../v2x_core/protocol/v2xmsg.py#L196-L200), [L218-L229](../v2x_core/protocol/v2xmsg.py#L218-L229)):
   - `is_possible_psid()`와 `is_valid_msg_assuming_bsm_psid()`가 코드·테스트 어디에서도 호출되지 않습니다.
3. **개인 로컬 경로 커밋** ([.vscode/settings.json](../.vscode/settings.json#L3-L12)):
   - `/home/woojin/...` 개인 경로가 git에 커밋되어 있습니다(`.gitignore` 추가 또는 제거 권장).
4. **오타 및 토픽 네이밍 일관성**:
   - `vehicle_taget_path` 오타가 `.msg`, 어댑터, 테스트 노드에 퍼져 있고, `v2x/*`(상대) vs `/v2v/*`(절대) 토픽 규칙이 혼재합니다.
5. **문서 동기화**:
   - [README.md](../README.md#L3) 도입부가 아직 `Recognition`만 언급하며 `RecognitionEx`/`Situation`/`Negotiation` 토픽 목록이 빠져 있습니다.
   - `v2x_core/protocol/v2xmsg.py`의 `tx_mode="ALT"` vs `v2x_intf_lib`의 `"CONT"` 차이는 실 OBU 사양 확인 후 고정 또는 CLI 옵션(`--tx-mode`)으로 노출하는 것을 권장합니다.

---

## 5. 우선순위 권장 조치

1. **즉시**: `[H-1]` `v2x_intf_msg`의 `CMakeLists.txt` (`Path.msg` 추가) 및 `Situation.msg`/`SituationScene.msg` 타입 정합성 해소
2. **단기**: `[H-2]` `RecognitionCodec.decode()` 타임스탬프/unavailable 방어 및 `encode_heading()` NaN 가드 + `[H-3]` `V2XMessage.on_message()` 경계/`break` 수정
3. **중기**: `[M-1]` `v2x_intf_pkg` 어댑터·브리지 단위 테스트 추가 + `[M-2]` `v2x_core` 패키지 순환 의존 해소 + `[M-5]` `fake_obu.py` Windows `ConnectionResetError` 방어
