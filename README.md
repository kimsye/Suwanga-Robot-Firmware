# 수완(手腕) 펌웨어·제어부

> **`rtos` 브랜치:** 대회 제출 이후 FreeRTOS를 다시 통합한 버전입니다. 제출본은 [`main`](https://github.com/kimsye/Suwanga-Robot-Firmware)에 있습니다.
> 빌드, 플래시, 왼팔 유선 테스트까지 확인했습니다. 오른팔, 키캡, 장시간 동작, FreeRTOS에서의 워치독은 아직 검증하지 않았습니다.
> 아래 실측값은 베어메탈 버전에서 잰 것입니다.

고령 근로자 대신 위험 작업을 하는 이동형 양팔 원격조작 로봇 「수완」의 STM32 펌웨어와 Python 제어 코드입니다.
조종자가 마스터암을 움직이면 슬레이브암 2개가 1:1로 따라 움직입니다.

2026 한이음 드림업 과제로 5인 팀(후반 4인)이 만들었고, 이 레포에는 제가 맡은 펌웨어와 제어부만 모았습니다.
전체 시스템은 [팀 레포](https://github.com/Suwanga-Robot-Project/Suwan)에 있습니다.

- 제13회 전국 ICT융합공모전 장려상 (240팀 중 5위)
- 2026 한이음 ICT멘토링 장려상
- 2026 창의적 종합설계 경진대회 차세대반도체 컨소시엄 예선 은상

## 구조

```mermaid
flowchart LR
    A["마스터암<br/>가변저항 · 조이스틱 · 키캡 7개"] --> B["CD74HC4067 MUX 16ch<br/>+ 직접 ADC 5ch"]
    subgraph MCU["STM32F411RE · firmware/"]
        B --> C["MUX 폴링 + ADC DMA 스캔"]
        C --> D["52바이트 패킷<br/>시퀀스 번호 · CRC-16"]
    end
    D -->|UART 115200| E
    subgraph PC["노트북 · control/"]
        E["CRC · 시퀀스 검증"] --> F["필터 · 이상탐지<br/>좌우 독립 FSM"]
    end
    F -->|UDP 팔 · 팬틸트 · 바퀴| G["Raspberry Pi 5"]
    F -->|TCP 리프트| G
    G --> H["서보 · 바퀴 · 리프트"]
```

## 담당 범위

| 직접 맡은 것 | 팀원이 맡은 것 |
| --- | --- |
| STM32 펌웨어 (ADC·DMA·UART·IWDG) | 기구 설계, 전원·배선 회로, 마스터암 하드웨어 |
| 바이너리 패킷 프로토콜과 수신 검증 | 카메라·열화상·AI·모니터링 UI |
| 필터, 이상탐지, FSM 안전제어 | 로봇에서 실행하는 Raspberry Pi 통합 프로그램 |
| 그리퍼 4종 자동 교체, 바퀴·팬틸트·리프트 제어 모듈 | |

초기 STM32·Python 코드는 2026년 6월 말 팀장에게 인수받아 다시 설계했습니다.
진단 스크립트 작성과 코드 정리에는 Claude Code를 활용했습니다.

## 실측값

| 항목 | 값 | 측정 조건 |
| --- | --- | --- |
| 제어 루프 주기 | 20.95 ms (σ 0.68 ms) | Windows Python 루프, 1589프레임 |
| CRC 오류 | 0건 | 연속 686패킷 |
| 워치독 복구 | 약 1.25초 | 복구 중 로봇팔 자세 유지 |
| 정지 상태 목표 tick 변화 | 0회 | 왼팔 6관절, 1589프레임 |
| 서보 7개 1회 읽기 | 4.0 ms, 성공률 100% | 100회 |

표본이 작아 통계적인 신뢰성을 주장할 수준은 아닙니다. 사람의 움직임부터 로봇 반응까지의 전체 지연은 측정하지 않았습니다.

## 펌웨어

한 루프에서 MUX 16채널을 폴링으로, 나머지 5채널을 DMA 스캔으로 읽어 패킷 하나로 보냅니다.

| 필드 | 크기 | 내용 |
| --- | --- | --- |
| header | 2 | `0xAA 0x55` |
| msg_type | 1 | `0x01` = ADC 데이터 |
| seq_num | 2 | 유실·중복·순서 역전 판별 |
| mux_adc | 32 | 16채널 |
| adc_ind | 10 | 5채널 |
| sw0, sw1 | 2 | 토글 스위치 |
| key_states | 1 | 키캡 7개 비트맵 |
| crc | 2 | CRC-16/CCITT-FALSE |

**설계에서 고른 것**

- **송신 전 CRC 재검증:** 패킷을 조립한 직후 CRC를 다시 계산하고, 다르면 보내지 않습니다.
- **DMA 명시적 종료:** `HAL_ADC_Stop_DMA`를 빼면 DMA 잔여 상태가 다음 루프의 MUX 값을 오염시켰습니다.
- **워치독 갱신은 루프 끝에서 한 번:** 루프를 끝까지 돌았을 때만 갱신해야 중간에서 멈춘 경우를 잡습니다.
- **ERROR는 자동 복구하지 않음:** 해제되는 순간 로봇팔이 마스터암 위치로 튈 수 있어, 사람이 다시 시작합니다.

### FreeRTOS 버전

대회에 제출한 펌웨어는 `main`의 베어메탈 버전입니다.
처음 넣은 FreeRTOS는 태스크 선점이 MUX 안정화 대기를 침범해 ADC 노이즈가 생겨 뺐습니다.
제출 이후 태스크 1개와 ADC 완료 세마포어 구조로 다시 통합했고, [`rtos` 브랜치](https://github.com/kimsye/Suwanga-Robot-Firmware/tree/rtos)에 있습니다.

## 폴더

| 경로 | 내용 |
| --- | --- |
| `firmware/` | STM32CubeIDE 프로젝트 |
| `control/raspi2.py` | 노트북 제어부 실행 파일 |
| `control/tool_changer_fsm.py` | 그리퍼 자동 교체 상태머신 |
| `control/wheels_safe.py`, `control/lift_control.py` | Raspberry Pi에서 쓰는 바퀴·리프트 모듈 |
| `tools/diagnostics/` | 서보 부하·온도·위치 오차·가동범위 진단 |

## 실행

펌웨어는 STM32CubeIDE에서 `firmware/`를 열어 빌드합니다. 보드는 Nucleo-F411RE입니다.

```bash
cd control
pip install -r requirements.txt
python test_tool_changer.py   # 로봇 없이 그리퍼 교체 순서 확인. 하강·상승은 Enter로 진행
python raspi2.py              # 실제 조종. 포트와 IP는 파일 안의 PORT_ADC, RPI_IP를 수정
```

> `station_positions.py`의 tick 값은 이 로봇에서 잰 값입니다. 다른 로봇팔에 그대로 쓰면 충돌할 수 있습니다.
> 서보가 연결된 PC에서는 `test_tool_changer.py`도 실제 팔을 움직이므로, 연결을 뺀 상태에서 실행하세요.

## 한계

- 가변저항 배선이 완전히 빠지면 ADC가 중간값에 떠서, 극단값 기준 이상탐지로는 잡지 못합니다.
- 워치독 리셋으로 시퀀스 번호가 0이 되면 수신 쪽이 잠시 패킷을 버릴 수 있습니다.
- 서보가 무작위로 멈추던 문제는 요청과 응답 처리를 분리해 억제했습니다. 파형으로 원인을 확정하지는 못했습니다.
- 대회 본선에서는 공유기 문제로 바퀴만 시연했습니다.

## 출처와 라이선스

- 로봇팔 기구는 오픈소스 설계를 바탕으로 했습니다.
- `firmware/Drivers/`는 STMicroelectronics HAL과 Arm CMSIS이며, 각 폴더의 라이선스를 따릅니다.
- 서보 통신은 `feetech-servo-sdk` 패키지를 사용합니다.
- 초기 커밋에는 [Hugging Face LeRobot](https://github.com/huggingface/lerobot)(Apache-2.0) 복사본이 들어 있습니다. 현재 코드에는 없습니다.
