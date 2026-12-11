# STM32 기반 센서 입력 전압 모니터링 및 PWM 제어 시스템

> 임베디드 시스템 최종 설계 과제 — STM32F103RB (Nucleo-F103RB) · HAL · PlatformIO
> 수업 예제 `sckim/Stm32NucleoF103RB` → `Examples/03_ADC/04_ADC_DMA_TimTrigger`를 기반으로 확장

아날로그 센서 전압(0 ~ 3.3 V)을 **TIM3 하드웨어 트리거로 1 kHz 샘플링**하고, **DMA**로 받은 값에 따라 **TIM1 20 kHz PWM 듀티(10 ~ 90%)** 를 실시간으로 바꾸며, 임계값(약 2.50 V)을 넘으면 **LED 알람**을 켜고 상태를 **USART2(115200 8N1)** 로 200 ms마다 출력한다.

- 시연 영상 (시뮬레이션 + 실보드 + 설계 해설): https://youtu.be/D2jQO6eImpo — **공개 방식: 전체 공개**
- 최종 버전: 태그 `v1.0-final`

---

## 1. 요구사양과 구현

| 항목 | 요구 사양 | 구현 |
|---|---|---|
| ADC | 채널당 1 kHz, 1채널 이상 | ADC1 CH0 (`PA0`), TIM3 TRGO 1 kHz 트리거 |
| PWM | 20 kHz | TIM1 CH1 (`PA8`), 20 kHz, 듀티 10 ~ 90% |
| UART | USART2 115200 bps 8N1 | `PA2`/`PA3` (ST-Link 가상 COM), 200 ms 주기 출력 |
| 후보 장치 | 2종 이상 | **DMA** (ADC1 Circular), **GPIO** (`PA5` 알람 LED, `PB0` 샘플링 토글) |
| 기능 연계 | 전 장치 통합 동작 | TIM3 → ADC1 → DMA → CCR1 갱신 · 임계값 판정 → LED · UART |

## 2. 데이터 흐름

```
PA0 (0~3.3 V) ─▶ ADC1 ◀─ TIM3 TRGO (1 kHz)
                  │
                  ▼
           DMA1 Ch1 (Circular, adc_buf[2])
                  │  HT/TC 콜백: latest_adc 저장, COUNT++, PB0 토글
                  ▼
           main 루프 (~1 ms)
             ├─ TIM1 CCR1 = 320 + ADC × 2560 / 4095  ─▶ PA8 20 kHz PWM
             ├─ ADC ≥ 3103 (≈2.50 V) ?               ─▶ PA5 LED (ALARM)
             └─ 200 ms마다 상태 문자열               ─▶ USART2
```

UART 출력 예:

```
ADC=2078 V=1675mV PWM=50.6% STATUS=NORMAL COUNT=1809224
ADC=3504 V=2824mV PWM=78.5% STATUS=ALARM COUNT=1816862
```

## 3. 핀 배분

| 기능 | MCU 핀 | Nucleo-F103RB | Proteus (STM32F103C8) |
|---|---|---|---|
| ADC 입력 | `PA0` | A0 (CN7-28) | RV1 가변저항 |
| PWM 출력 | `PA8` (TIM1_CH1) | D7 (CN10-23) | 가상 스코프 Ch A |
| UART | `PA2` / `PA3` | ST-Link 가상 COM | Virtual Terminal |
| 알람 LED | `PA5` | LD2 (내장 LED) | IO13 LED |
| 샘플링 토글 | `PB0` | A3 (CN7-34) | 가상 스코프 |

Proteus에 F103RB(64핀) 모델이 없어 F103C8(48핀)로 시뮬레이션했으며, 같은 펌웨어로 동작하도록 모든 입출력을 PA/PB 포트에 배치했다.

## 4. 주요 설정값

| 항목 | 설정 | 결과 |
|---|---|---|
| 시스템 클럭 | HSI 8 MHz ÷ 2 × 16 | SYSCLK 64 MHz, APB1 32 MHz, APB2 64 MHz |
| TIM1 (PWM) | PSC 0, ARR 3199 | 64 MHz ÷ 3200 = **20 kHz** |
| TIM3 (트리거) | PSC 63, ARR 999, TRGO = Update | 64 MHz ÷ 64,000 = **1 kHz** |
| ADC1 | ADCCLK 64 MHz ÷ 6 = 10.67 MHz, 55.5 cycles | 변환 약 6.4 µs, 시작 시 자체 교정 |
| 듀티 환산 | CCR1 = 320 + ADC × 2560 ÷ 4095 | 0 V → 10%, 1.65 V → 50%, 3.3 V → 90% |
| 알람 임계값 | ADC ≥ 3103 | ≈ 2.50 V |
| USART2 | BRR = 0x116 | 115,108 bps (오차 −0.08%) |

HSE가 없는 Proteus C8 회로와 같은 펌웨어로 검증하기 위해 72 MHz(HSE) 대신 HSI 64 MHz를 사용했다.

## 5. 저장소 구성

```
Core/Src/main.c                    # 애플리케이션 코드 (사용자 코드는 USER CODE BEGIN ~ END 블록 안)
Core/Src/stm32f1xx_hal_msp.c       # 주변장치 MSP 초기화 (ADC·DMA·USART 핀/클럭)
Core/Src/stm32f1xx_it.c            # 인터럽트 핸들러 (DMA1_Channel1 등)
Core/Inc/                          # 헤더
ADC_DMA_TimTrigger.ioc             # STM32CubeMX 설정 파일
platformio.ini                     # PlatformIO 빌드 설정 (nucleo_f103rb, stm32cube)
STM32F103R_ArduinoPinmap.pdsprj    # Proteus 시뮬레이션 프로젝트
docs/schematic_proteus.png         # Proteus 회로도
docs/wiring_nucleo_ad2.png         # 실보드 + Analog Discovery 2 배선도
```

## 6. 빌드 및 실행

1. VS Code + PlatformIO에서 이 폴더를 연다 (최상위에 `platformio.ini`가 있어야 함).
2. **Build** → **Upload** (ST-Link).
3. **Monitor** (115200 bps)로 상태 출력을 확인한다. `platformio.ini`의 `monitor_port`는 자기 PC의 COM 포트로 바꾼다.

## 7. 검증

### 시뮬레이션 (Proteus)
`STM32F103R_ArduinoPinmap.pdsprj`를 열고 빌드한 `firmware.hex`를 STM32F103C8에 지정한다. RV1을 돌리면 Virtual Terminal의 ADC·전압·PWM 값이 바뀌고, 2.5 V를 넘으면 `STATUS=ALARM`과 IO13 LED가 켜진다.

### 실보드 (Nucleo-F103RB + Analog Discovery 2)
| AD2 | 연결 | 용도 |
|---|---|---|
| W1 (Wavegen) | A0 (`PA0`) | DC 0 ~ 3.3 V 입력 (1.65 V / 2.80 V) |
| 1+ / 1− | D7 (`PA8`) / GND | 20 kHz PWM 측정 |
| 2+ / 2− | A3 (`PB0`) / GND | 1 kHz 샘플링 토글 측정 |
| GND | GND | 공통 기준 |

※ Wavegen 출력은 반드시 0 ~ 3.3 V 범위 안에서 사용한다.

### 결과

| 항목 | 계산값 | 실측값 (AD2) | 오차 |
|---|---|---|---|
| PWM 주파수 | 20.000 kHz | 19.965 kHz | −0.18% |
| 샘플링 토글 (PB0) | 500.00 Hz | 499.21 Hz | −0.16% |
| 1.65 V 입력 | 1650 mV, 50.0% | 1658 ~ 1675 mV, 50.2 ~ 50.6% | +0.5 ~ +1.5% |
| 2.80 V 입력 | 2800 mV, 77.9% | 2821 ~ 2825 mV, 78.4 ~ 78.5% | +0.8% |
| 알람 | ADC ≥ 3103 → LED ON | 2.80 V에서 ALARM + LD2 점등 | 정상 |

주파수 편차는 내부 RC 발진기(HSI) 공차, 전압 편차는 실제 V<sub>DDA</sub>가 3.3 V보다 약간 낮은 데서 오는 것으로 분석했다.

## 8. 참고 자료

- [STM32F103RB 제품 페이지 (데이터시트, RM0008)](https://www.st.com/en/microcontrollers-microprocessors/stm32f103rb.html)
- [UM1724 STM32 Nucleo-64 boards User Manual](https://www.st.com/resource/en/user_manual/DM00105823-.pdf)
- [Analog Discovery 2 Reference Manual](https://digilent.com/reference/test-and-measurement/analog-discovery-2/reference-manual)
- [수업 예제 저장소 sckim/Stm32NucleoF103RB](https://github.com/sckim/Stm32NucleoF103RB)
