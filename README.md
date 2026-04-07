# STM32 Firmware Projects

STM32 펌웨어 프로젝트 모음. 라이브러리(Drivers/) 제외, 사용자 작성/수정 파일만 포함.

---

## 프로젝트 구성

### 1. `128highspeed/` — SRM 센서리스 고속 제어
- **MCU**: STM32H755ZIT6 (Cortex-M7 @ 480MHz + Cortex-M4)
- **목적**: SRM(Switched Reluctance Motor) 센서리스 제어
- **핵심 기능**:
  - 인덕턴스 측정(L_a, L_b, L_c) 기반 각도 추정
  - LUT(Look-Up Table) 방식 위상각 계산
  - CM7: 메인 제어 루프 (PWM, ADC, 타이밍)
  - CM4: HSEM(HW Semaphore) 동기화 후 DMA 보조
- **주요 주변장치**: TIM1/3/8(PWM), TIM2/4(제어/엔코더), ADC3, DAC1(DMA)
- **파일 구조**:
  ```
  CM7/Core/Src/main.c                ← 메인 제어 로직 (LUT, 각도, 모드 전환)
  CM7/Core/Src/stm32h7xx_hal_msp.c  ← 주변장치 초기화
  CM7/Core/Src/stm32h7xx_it.c       ← 인터럽트 핸들러
  CM7/STM32H755ZITX_FLASH.ld        ← CM7 링커 스크립트
  CM4/Core/Src/main.c               ← CM4 슬레이브 (HSEM 대기 후 기동)
  CM4/STM32H755ZITX_FLASH.ld        ← CM4 링커 스크립트
  Common/Src/system_stm32h7xx_dualcore_boot_cm4_cm7.c  ← 듀얼코어 부팅
  128highspeed.ioc                  ← STM32CubeMX 프로젝트
  ```
- **상태**: 펌웨어 설계 완료, 기존 코드 동작 확인됨

---

### 2. `final_stage/` — SICID 기반 SRM 3상 정류 (최종 버전)
- **MCU**: STM32H755ZIT6 (동일)
- **목적**: SICID(Sensorless Inductance-based Commutation ID)를 이용한 완전 센서리스 3상 정류
- **핵심 기능**:
  - 128highspeed 발전형 — 전류 관측기 + 속도 추정 추가
  - 3상 완전 정류 + SICID 기반 위치 추정
  - 전류 제한, 속도 루프 포함
- **파일 구조**: 128highspeed와 동일 구조
  ```
  CM7/Core/Src/main.c  ← SICID 포함 메인 제어
  final_stage.ioc      ← STM32CubeMX 프로젝트
  update현황.txt       ← 업데이트 이력
  ```
- **상태**: SICID 완성, 펌웨어 설계 완료

---

### 3. `RC_Driver/` — PMSM FOC 인버터 드라이버
- **MCU**: STM32G474RET6 (Cortex-M4 @ 170MHz)
- **목적**: 14V/10A PMSM(영구자석 동기전동기) FOC(Field Oriented Control) 인버터
- **핵심 기능**:
  - Clarke/Park 변환, PI 전류/속도 제어기
  - Hall 센서 기반 위치 + 속도 PLL 관측기
  - 센서리스 EEMF 관측기
  - SVPWM 변조 (3상 6채널 게이트 드라이브)
  - 전류 제한, 열 폴트 감지
- **파일 구조**:
  ```
  Core/Src/main.c             ← 시스템 초기화, 파라미터, ADC/TIM 기동
  Core/Src/control.c          ← 메인 제어 루프 (TIM2 인터럽트 10kHz)
  Core/Src/inv.c              ← FOC 코어: Clarke/Park, PI, SVPWM, Hall PLL, EEMF
  Core/Src/speed_observer.c   ← 전상태 관측기 + 센서리스 위치 추정
  Core/Src/fault.c            ← HW/SW 폴트 감지
  Core/Src/flag.c             ← 모드 플래그 (READY, FAULT, INV_RUN 등)
  Core/Src/variable.c         ← 전역 상태 변수
  Core/Src/gpio.c             ← PWM_EN, Hall 센서 GPIO
  Core/Src/tim.c              ← TIM1(20kHz PWM), TIM2(10kHz 제어), TIM15
  Core/Src/adc.c              ← ADC1 3상 전류 + DC링크 전압
  RC_Driver.ioc               ← STM32CubeMX 프로젝트
  STM32G474RETX_FLASH.ld      ← 링커 스크립트
  ```
- **상태**: FOC 드라이버 구현 완료

---

## 버전 히스토리

| 태그 | 날짜 | 내용 |
|------|------|------|
| `v1.0.0` | 2026-04-08 | 초기 업로드 — 3개 프로젝트 (128highspeed, final_stage, RC_Driver) |

### 특정 버전으로 돌아가기
```bash
git checkout v1.0.0
```

---

## 제외된 파일
- `Drivers/` — CMSIS + STM32 HAL 라이브러리 (표준 라이브러리)
- `Debug/` — 빌드 아티팩트 (.o, .elf, .map)
- `.settings/`, `.mxproject` — IDE 임시 파일
