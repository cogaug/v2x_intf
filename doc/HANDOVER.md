# v2x_intf 인수인계 문서

작성 시점: 2026-12-02 · 기준 커밋: `48516fc` (main = `ks_r_1600`, 코드 내용은 `c4f0fb7`과 동일)

> 이 문서는 이전 Claude 세션의 대화 이력·메모리가 새 계정으로 넘어가지 않는다는 전제로 쓴 **유일한 컨텍스트**입니다.
> 아래 "확인된 사실"은 코드·테스트 실행으로 검증했고, "추정/미확인"은 따로 표시했습니다.

---

## 1. 프로젝트 한 줄 요약

OBU(V2X 단말)와 ROS 2 사이의 UDP 브리지.

- `v2x/recognition` (ROS) → J3224 **SDSM**(J2735 message ID 41, UPER) → IFM 0.7 텍스트 봉투 → UDP → OBU
- OBU → UDP → MessageFrame 식별/검증 → SDSM 디코드 → `v2x/r_recognition` (ROS)

저장소: `ujeani/v2x_intf` (origin), 업스트림 `cogaug/v2x_intf` (upstream).
관련 외부 저장소: `cogaug/v2x_intf_lib` (OBU 인터페이스 참조 라이브러리, §6 참조).

## 2. 저장소 상태

| 항목 | 내용 |
|---|---|
| 현재 브랜치 | `ks_r_1600` (main과 같은 커밋) |
| main | PR #33 (`msg_forwarder` → main) 머지됨. 내용은 `c4f0fb7`과 동일 |
| 미커밋 변경 | 없음 (이 문서 추가 제외) |
| 로컬 브랜치 | `add_cli_arg`, `bsm_msg`, `dev_obu_server`, `modif_data_format`, `modif_sdsm_intf`, `msg_forwarder`, `retry_tcp`, `v2xmsg_to_recognition` |
| 주의 | `__pycache__/*.pyc`가 일부 **git에 커밋돼 있음**. `.gitignore`는 `v2x_core/asn1/*` 한 줄뿐 |

최근 커밋 흐름: `97860cf` J2735 지원 → `194c56b` IFM 메서드 → `2bda905` v2x_core / v2x_intf_pkg 분리 → `5bab1a1` SDSM 디코더(+ `v2xmsg.py` 추가) → `c4f0fb7` sdsm.py → saej2735.py 이름 변경.

## 3. 코드 맵

```
v2x_core/                      ROS 비의존 라이브러리 (pycrate만 필요)
  config.py                    V2X_ASN1_DIR = ./asn1/J2735ASN_202409 (패키지 기준 상대경로)
  asn1/J2735ASN_202409/*.asn   SAE 공식 ASN.1 (라이선스 파일; .gitignore 대상이지만 이 작업 트리엔 존재)
  protocol/
    saej2735.py                SaeJ2735Codec: pycrate로 ASN.1 런타임 컴파일, MessageFrame/SDSM encode·decode
    recognition.py             RecognitionData/DetectedObjectData + RecognitionCodec (단위 변환·클램핑)
    v2xmsg.py                  V2XMessage: WAVE_MSG_IDS 표, 수신 프레임 식별, IFM 봉투   ← 고장난 상태 (§5)
  transport/udp.py             UdpTransport: 논블로킹 UDP 소켓
v2x_intf_pkg/                  ROS 2 패키지 (ament_python)
  main.py                      진입점. --obu-ip/--obu-port/--local-port (기본 127.0.0.1 / 1516 / 5398)
  ros/bridge_node.py           V2XBridgeNode (구독/발행/타이머 0.01s로 수신 폴링, 한 번에 최대 100패킷)
  ros/recognition_adapter.py   ROS Recognition ↔ RecognitionData
  V2XMsgTest.py                테스트용 퍼블리셔 (entry point `v2x_msg_test`, 0.1s마다 객체 60개)
test/                          test_sdsm, test_core_recognition, test_udp_transport, test_v2xmsg + ament 린트 3종
doc/                           레거시 포맷 문서/테스트 서버 (v2x_intf_format.c, itsk00130_format.py, server-9201.py, v2x_server.py)
```

ROS 메시지 `v2x_intf_msg/Recognition` (별도 패키지, 이 저장소에 없음):
`vehicle_id`, `vehicle_time[7]`(y,mo,d,h,mi,s,µs), `vehicle_position[2]`(lat,lon), `object_data[]`
`Object`: `detection_time[7]`, `object_position[2]`, `object_velocity`, `object_heading`, `object_class`, `recognition_accuracy`

## 4. 변환 규칙 (recognition.py)

- lat/lon × 1e7 (정수). 범위 초과 시 ValueError
- `sourceID` = `source_id`를 4바이트 big-endian. 객체 수는 **1~256**개 (0개면 ValueError)
- `msgCnt`는 송신마다 +1, mod 128
- 타임스탬프 `second` = 초×1000 + ms, `offset` 기본 540(KST), equipment_type 기본 2(obu)
- 객체: 위치 ×10(0.1 m) ±32767 클램프 · speed = m/s ÷ 0.02 (0~8190, 초과 시 8191) · heading = deg ÷ 0.0125 (최대 28799) · `measurementTime` = 객체시각 − 기준시각(ms), ±1500 클램프 · `objectID` = 인덱스
- `object_class`는 0~3으로 클램프 → `unknown/vehicle/vru/animal` (V2XMsgTest는 0~8을 보내므로 4 이상은 전부 3(animal)로 눌림)
- `objTypeCfd` 0~101 클램프. 위치/시간/속도 confidence는 전부 `unavailable`

IFM 봉투(v2xmsg.py 의도): `Version=0.7`, `Type`, `PSID`, `Priority`, `TxMode=ALT`, `TxChannel`, `TxInterval=0`, `DeliveryStart=`, `DeliveryStop=`, `Signature=False`, `Encryption=False`, `Payload=<hex>`.
SDSM은 `Type=SensorDataSharingMessage`, `PSID=8010`, channel 183, priority 6.

## 5. 지금 가장 먼저 고쳐야 할 것: `v2xmsg.py` 고장

**확인된 사실** (테스트·재현 코드로 검증):

- `pytest` 결과: **4개 중 `test/test_v2xmsg.py::test_pack_sdsm_ifm_envelope` 1개 실패**, 나머지 3개(sdsm, core_recognition, udp_transport) 통과
- 증상 3건 (모두 `AttributeError`):
  1. `V2XMessage.__init__`이 `self._asn1`을 만들지 않는데 `pack_ifm_message`(v2xmsg.py:243)가 `self._asn1.decode_frame()`을 호출 → **송신 경로 즉사**. 구 `wave.py`에는 `self._asn1 = SaeJ2735Codec(asn1_directory)`가 있었음. 현재 `SaeJ2735Codec` import는 쓰이지 않음
  2. `short_frame_` / `long_frame_`가 **인스턴스 속성**인데 `@staticmethod is_valid_msg_size`가 `V2XMessage.short_frame_`(클래스 속성)을 참조 → `on_message`가 알려진 msg id를 만나는 순간 예외 (재현: `V2XMessage().on_message(b'\x00\x29\x05abcde', cb)`)
  3. `on_message`가 `self.callback`을 4곳에서 참조하지만 인자명은 `callback`이고 `self.callback`은 어디서도 대입되지 않음
- 부가: `raise` 뒤 도달 불가능한 `return`; `is_valid_msg_id`/`is_valid_msg_size` 반환 타입이 섞여 있음
- `bridge_node.py`의 except 절은 `(OSError, RuntimeError, TypeError, ValueError)`라 `AttributeError`를 못 잡음 → **노드가 첫 송신/수신에서 죽을 가능성이 큼** (추정: ROS 환경에서 직접 실행해 본 기록 없음)

`V2XMessage` 사용처는 `bridge_node.py`, `test/test_v2xmsg.py`, `v2x_core/README.md` 뿐입니다.

수정 시 참고할 점: `bridge_node.py`는 `V2XMessage()`를 인자 없이 만들고 `on_message(data, cb)` 콜백 시그니처를 `(msg_id, msg_name, data)`로 가정합니다. `README.md`/`v2x_core/README.md`는 `V2XMessage(asn1_directory)` 형태를 문서화하고 있어 시그니처 결정 후 맞춰야 합니다.

## 6. v2x_intf_lib 통합 시도 (취소·리버트됨)

**요청 배경**: `v2xmsg.py`의 역할을 `https://github.com/cogaug/v2x_intf_lib` (`src/v2xintf.py`의 `V2XInterface`)로 대체해 최신 인터페이스를 쓰려 했음. 사용자가 "너무 복잡해진다"며 **전부 취소, `c4f0fb7`로 하드 리버트**. 지금 저장소에는 흔적이 없습니다.

나중에 다시 검토할 때 쓸 수 있도록 조사 결과만 남깁니다 (분석 당시 upstream 커밋 `fd8ea2c`).

- **패키지가 아님**: `setup.py`/`pyproject.toml`/`__init__.py` 없음. `src/` 아래 평면 모듈(`v2xintf`, `gps_intf`, `j2735_asn`)이라 `pip install git+…`가 바로는 안 됨
- `V2XInterface(callback, remote_address="127.0.0.1", remote_port=1516, local_port=5398, check_validity=True)`
  - `start()/stop()`: 자체 소켓 + 데몬 수신 스레드
  - `sendV2XMessage(data, message_type="Unknown")`, `pack_message(data, message_type)`
  - 콜백 `callback(data: bytes, msg_id: int)`: **원본 datagram 전체**를 넘기며 offset은 안 줌. 식별 실패 패킷은 콜백을 **아예 안 부름**(`None` 전달 없음)
  - `ITTCustomMessage`(id 254, psid `016792`)를 맨 앞 2바이트로 먼저 검사해 전달
- 로컬 `v2xmsg.py`와의 차이: IFM `TxMode`가 lib은 **`CONT`**, 로컬은 **`ALT`** (어느 쪽이 OBU 요구사항인지 확인 안 됨)
- lib은 ASN.1 의존이 없음(디코드는 호출자 몫, 예제는 `asn1tools` + `J2735SET_202409`). SDSM 인코딩은 로컬 `SaeJ2735Codec`(pycrate)를 그대로 써야 함
- 구상했던 구조(참고): `V2XInterface` 콜백 → `queue.Queue` → ROS 타이머가 drain 후 publish(rclpy 호출을 executor 스레드에 유지). 반입 방식은 `git subtree --prefix v2x_intf_pkg/vendor/v2x_intf_lib … --squash` + `sys.path` shim + `setup.py data_files` + 린트 제외 설정이었고, 이 부분이 복잡도의 원인
- 대안(미결정): lib 코드를 가져오지 않고, 로컬 `v2xmsg.py`만 §5대로 고치면서 lib의 동작(ITT custom 처리, TxMode 등)을 필요한 만큼만 따라가는 방법

## 7. 개발/실행 환경

**Windows (코드 편집·ROS 비의존 테스트)**
- 저장소: `C:\Users\jeong\git\v2x_intf`
- 사용한 인터프리터: Microsoft Store Python 3.13 (`pycrate`, `asn1tools` 설치됨). 이 세션에서 `pytest`, `flake8`, `flake8-docstrings`를 **전역 pip**로 추가 설치함. `Python310`에는 의존성 없음
- `rclpy`/`ament_*` 없음 → `test_flake8`, `test_pep257`, `test_copyright`는 ROS 환경에서만 실행 가능
- 실행: `python -m pytest test/ -q --ignore=test/test_copyright.py --ignore=test/test_flake8.py --ignore=test/test_pep257.py`

**WSL2 (ROS 2 빌드/실행 대상)** — 사용자가 직접 설치 진행 중
- Ubuntu 22.04(jammy)로 확인됨(apt 로그). ROS 2 배포판은 **Humble로 가정**(미확인)
- 워크스페이스 구성 안내: `~/ros2_ws/src/`에 이 저장소와 `v2x_intf_msg`를 두고 `colcon build --symlink-install`, 이후 `source install/setup.bash`
- `v2x_intf_msg` 저장소 위치는 **이 세션에서 확인하지 못함** (사용자에게 확인 필요)
- ASN.1 파일: `v2x_core/asn1/J2735ASN_202409/*.asn` 필요 (SAE 라이선스 파일, 커밋 금지)
- 이 저장소의 `package.xml`/`setup.py`는 `pycrate`를 pip 의존성으로만 선언하며 colcon은 설치해 주지 않음

## 8. 환경 이슈 기록

| 증상 | 원인 | 조치 | 상태 |
|---|---|---|---|
| `No module named 'pycrate_asn1c'` (`[ros2run]` 종료 코드 1) | 노드를 돌리는 python에 pycrate 없음 | `python3 -m pip install 'pycrate>=0.8'` (ROS가 쓰는 인터프리터와 동일해야 함) | 안내함, 해소 확인 못 함 |
| `/usr/bin/python3: No module named pip` | WSL Ubuntu 기본에 pip 없음 | `sudo apt install python3-pip` | 안내함 |
| `colcon: command not found` | colcon 별도 설치 필요 | `sudo apt install python3-colcon-common-extensions` (또는 `ros-dev-tools`) | 안내함 |
| `Package 'v2x_intf_pkg' not found` | 미진단 (오버레이 미source / 빌드 실패 / src 배치 오류 중 하나로 추정) | `colcon list` → 빌드 요약 확인 → `source install/setup.bash` → `ros2 pkg list \| grep v2x` 순으로 점검 안내 | **미해결 (결과 회신 없음)** |
| GitHub CLI apt 설치 실패 (404 + NO_PUBKEY) | 폐기된 설치법(`apt-key` + `apt-add-repository`)이 `jammy` 스위트(존재 안 함)를 추가하고 옛 키를 받음 | 소스 파일 제거 후 keyring + `signed-by` + `stable main` 방식 재설정 | 안내함. **이 프로젝트와 무관**(gh는 필수 아님) |

## 9. 다음 작업 후보 (우선순위 제안)

1. **`v2xmsg.py` 수리** (§5): `_asn1` 생성, 프레임 상수를 클래스 속성으로, `self.callback` → `callback`, 죽은 코드 정리. 통과해야 할 기준: `test_v2xmsg.py`
2. `V2XMessage` 수신 경로 테스트 추가 (현재 `on_message` 테스트가 전혀 없음 — 짧은 프레임/긴 프레임(>127) 경계 포함)
3. 수신 데이터가 **bare MessageFrame**인지 WSMP/IFM으로 감싸져 오는지 OBU 실장비로 확인 (현재 두 README와 코드는 bare frame 가정)
4. ROS 환경에서 노드 end-to-end 검증: `v2x_msg_test` → `v2x_intf_node` → UDP → 되돌려 받기 (루프백/에코 서버)
5. IFM `TxMode` (`ALT` vs `CONT`) 및 PSID/채널 값의 OBU 요구사항 확인
6. `bridge_node` except 절에 `AttributeError` 등 예상 밖 예외 처리 여부 결정
7. (선택) 저장소 위생: `.gitignore`에 `__pycache__/`, `*.pyc` 추가 및 이미 커밋된 `.pyc` 제거
8. (선택) §6의 v2x_intf_lib 연동 재검토

## 10. 새 계정에서 시작하는 법

```bash
git clone https://github.com/ujeani/v2x_intf.git
cd v2x_intf
git checkout main            # 또는 작업용 브랜치를 새로 생성
python -m pip install 'pycrate>=0.8' pytest
python -m pytest test/ -q --ignore=test/test_copyright.py --ignore=test/test_flake8.py --ignore=test/test_pep257.py
```

- 위 pytest에서 **1 failed, 3 passed**가 현재 정상 기준선입니다.
- 새 계정의 Claude Code 세션에서는 시작 시 이 문서(`doc/HANDOVER.md`)를 읽게 하면 됩니다.
- SAE ASN.1 파일은 저장소에 없으므로 별도로 `v2x_core/asn1/J2735ASN_202409/`에 복사해야 합니다.
- 참고: 이 저장소 기준 Claude 메모리(프로젝트별 메모리 디렉터리)는 현재 비어 있어 따로 옮길 내용이 없습니다.
