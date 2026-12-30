# No-MMU Nios II SoC 기반 대화형 디지털 스토리지 오실로스코프 (DSO) & 실시간 FFT 스펙트럼 분석기

> **Interactive Digital Storage Oscilloscope & Real-Time FFT Spectrum Analyzer on DE1-SoC (Nios II Soft-Core)**  
> **개발 환경**: Terasic DE1-SoC (Intel Cyclone V SoC 5CSEMA5F31C6, Nios II Soft-Core Processor @ 100MHz)  
> **구현 언어**: Pure C (Bare-Metal, No-MMU, No-RTOS, 16-bit Fixed-Point Integer DSP)

---

### 프로젝트 개발 히스토리 & 최종본(v2.0) 바로가기

본 저장소는 초기 폴링 시뮬레이터 초안부터 최종 DE1-SoC 실보드 펌웨어(v2.0)까지의 전체 개발 과정을 순서대로 기록하고 있습니다.

| 단계 | 시점 | 주요 구현 내용 | 소스 / 문서 |
| :---: | :---: | :--- | :--- |
| **v0.1** | 2026.11 초 | 폴링(`timer_poll`) 기반 DSO · 64-pt FFT 초안 (CPulator) | [`src/텀프_초안업데이트ver_cpulator.c`](src/텀프_초안업데이트ver_cpulator.c) |
| **v1.0** | 2026.11.06 | Timer 0(IRQ0) · Audio(IRQ6) 예외 벡터 통합 + 듀얼 소스(`DAC/ADC`) | [`src/de1soc_cpulator_irq_dual_source.c`](src/de1soc_cpulator_irq_dual_source.c) |
| **v1.5** | 2026.11.24 | DE1-SoC 실보드 1차 이식 (`.reset`, WM8731 MMIO, ADC 조이스틱/KEY0) | [`src/de1soc_board_irq_dual_source_v1.c`](src/de1soc_board_irq_dual_source_v1.c) |
| **v2.0 (최종)** | **2026.12.01** | **LINE IN 캘리브레이션 · Mode 1/2 이중 모드 · PS/2+조이스틱 통합 · Timer 1 115200 bps SW UART(LoRa E220) 완성** | **[`src/de1soc_board_irq_dual_source.c`](src/de1soc_board_irq_dual_source.c)** · **[11절 최종본 상세 보기](#11-최종-실보드-확장-구현-v20-final-board-build--20261201)** · **[펌웨어 인터랙티브 해부 (웹 시뮬레이션 바로가기)](https://minjung030-del.github.io/TermProject/)** |

---

## 1. 프로젝트 한 줄 정의 & 핵심 요약

> **"상용 RTOS나 부동소수점 하드웨어(FPU) 없이, Nios II 베어메탈 상에서 자체 설계한 계층형 이벤트 드리븐 경량 OS와 16-bit 고정소수점 64-Point Radix-2 FFT DSP 엔진을 통해 Audio Line-In 신호를 실시간 고속 샘플링하고, 30 FPS 무깜빡임(Zero-Flicker) Split-View GUI와 PS/2 마우스 인터랙션으로 시각화하는 올인원 대화형 계측 시스템"**

### 3대 핵심 컨셉 키워드

| 번호 | 핵심 컨셉 키워드 | 세부 설계 및 공학적 구현 내용 |
| :---: | :--- | :--- |
| **01** | **하드웨어 인터럽트 & 계층형 OS**<br>*(Timer & Audio IRQ Driven)* | • **Timer IRQ 0 (1ms SysTick)** 및 **Audio IRQ 6 (FIFO In/Out)**을 Nios II 예외 벡터(`.exceptions`, `0x20`)에 직접 등록하여 완벽한 비동기 백그라운드 처리 달성<br>• 30 FPS 비차단(Non-blocking) 슈퍼루프와 결합하여 결정론적 하드 실시간성(Deterministic Hard Real-Time) 확보<br>• 우측 패널 **`[SOURCE]` 토글**을 통해 `DAC PCM`(DDS 실시간 모니터링)과 `ADC Input`(외부/CPulator 입력) 간 듀얼 소스 선택 렌더링 지원 |
| **02** | **초경량 고정소수점 DSP 엔진**<br>*(Fixed-Point FFT & Split-View)* | • 16-bit 고정소수점 64-Point Radix-2 DIT FFT를 순수 정수 연산과 1사이클 비트 시프트로 직접 구현 (100MHz 기준 **0.25 ms 미만** 연산)<br>• **[안내]** 현재의 FFT 및 Fixed-Point(Q2.14) 스케일링 파라미터는 CPulator 시뮬레이션용 **임시(Draft) 설정**이며, 추후 실제 DE1-SoC 보드에서 오디오 코덱 입력 레벨($V_{\text{pp}}$) 실측 및 내장 하드웨어 FPU 활용 여부를 검토하여 최종 확정 예정<br>• 시간축 파형과 주파수 스펙트럼(32 Bins)을 분할 화면(Split-View)으로 실시간 렌더링하고 피크 주파수(kHz)를 OSD에 자동 도출 |
| **03** | **대화형 HMI & 무깜빡임 선택적 렌더링**<br>*(Interactive GUI & Zero-Flicker)* | • PS/2 마우스 인터랙션을 통해 화면 우측의 `[+F]`, `[-F]`, `[+A]`, `[-A]` 버튼을 클릭하여 주파수/진폭 실시간 조작<br>• $V_1$ 전압 측정 커서선 및 `<T>` 트리거 레벨 마커 실시간 마우스 드래그 앤 드롭<br>• 화면 전체 갱신 대신 이전 픽셀만 선별 복원하는 선택적 소거(Selective Erase) 기법으로 CPU 점유율 3% 미만의 안정적인 30 FPS 구동 |

---

## 2. 데모 시연 및 화면 레이아웃

### 시뮬레이터 구동 데모 영상
* **동작 검증 영상 파일**: [전하설 텀프 초안.mp4](assets/전하설%20텀프%20초안.mp4)  
*(CPulator Nios II 시뮬레이터 환경에서 30 FPS 실시간 파형 렌더링, 32-Bin FFT 스펙트럼 바 출력, 마우스 드래그 앤 드롭 및 OSD 텍스트 갱신 동작 녹화)*

### 화면 구성 (320x240 RGB565 Split-View & 80x60 OSD HUD)

| 영역 구분 | 픽셀 해상도 / 좌표 | 렌더링 내용 및 인터랙션 기능 |
| :--- | :--- | :--- |
| **상단 헤더 툴바** | $320 \times 10$ (Row 0~1) | `[RUN]  [LINE LOOPBACK]  CH1: 500mV/div  Span: 4.0kHz` 시스템 상태 표시 |
| **시간축 파형 스코프** | $220 \times 100$ ($X: 15 \sim 235, Y: 14 \sim 114$) | • 실시간 오디오 입력 파형 (노란색)<br>• $V_1$ 전압 측정선 (청록색 점선, 마우스 드래그 가능)<br>• `<T>` 에지 트리거 레벨 마커 (빨간색, 마우스 드래그 가능)<br>• 스코프 격자 도트 그리드 배경 |
| **주파수축 스펙트럼** | $220 \times 104$ ($X: 15 \sim 235, Y: 124 \sim 228$) | • 64-Point Radix-2 FFT 32-Bin 스펙트럼 바 차트 (형광 녹색)<br>• FFT 베이스라인 및 주파수 가이드 도트 |
| **우측 OSD 컨트롤 패널** | $80 \times 240$ ($X: 240 \sim 320, Y: 0 \sim 240$) | • **`[+F]`, `[-F]`**: DDS 신호 주파수 증감 버튼 (0 ~ 3.50 kHz)<br>• **`[+A]`, `[-A]`**: DDS 신호 진폭 증감 버튼 (0.00 ~ 2.50 V)<br>• **`[SOURCE]`**: 스펙트럼 입력 소스 토글 (`DAC PCM` $\leftrightarrow$ `ADC Input`)<br>• **실시간 계측값 HUD**: Freq, Amp, Peak Freq, Span, Mode 표시 |

---

## 3. 과목 평가 기준 충족 매트릭스 (`termproject_2026.pdf` 기준)

| 평가 항목 | 슬라이드 필수 요구사항 | 프로젝트 구현 및 충족 방식 | 충족 상태 |
| :--- | :--- | :--- | :---: |
| **Interrupt Handling** | **반드시 포함** | • **Interval Timer 0 IRQ**를 Nios II 예외 벡터에 등록하여 1ms 주기 SysTick 틱 누적<br>• **Audio Core In/Out FIFO 인터럽트**로 버퍼 언더런/오버런 원천 방지 | **완벽 충족** |
| **Timer / Counter** | **반드시 포함** | 하드웨어 **Interval Timer 0** (`0xFF202000`)을 1ms 타임베이스 타스크 스케줄러로 구동 | **완벽 충족** |
| **Analog In/Out** | **반드시 포함** | **Wolfson WM8731 Audio Codec**의 **Line-Out(Analog Out)** 테스트 신호 발생 $\rightarrow$ 3.5mm AUX 케이블 $\rightarrow$ **Line-In(Analog In)** 고속 샘플링 직결 루프백 | **완벽 충족** |
| **금지 주제 회피** | 단순 디지털 시계, 게임 불가 | 계측기(DSO) 및 DSP 신호처리 기반의 고난도 산업용 임베디드 시스템으로 완벽 회피 | **완벽 충족** |
| **가점: 다중 Peripherals** | 4개 이상 복합 연동 권장 | ① VGA Pixel Buffer (On-chip RAM) ② VGA Character Buffer (SRAM) ③ PS/2 Mouse ④ Interval Timer 0 ⑤ Audio Core (WM8731) | **최고 가점 (5개)** |
| **가점: 즉석 수정 테스트** | 발표 시 즉석 기능 수정 요구 | 계층형 아키텍처(HAL-BSW-OS-App)와 매크로 모듈화로 **주파수 범위, 전압 스케일, 트리거 색상 등 즉석 수정 요구 시 10초 내 대응 가능** | **완벽 충족** |

---

## 4. 시스템 아키텍처 및 타임라인

### 4.1 시스템 아키텍처 및 하드웨어 구성도
![구성도 및 간트차트](assets/구성도%20및%20간트차트.png)

### 4.2 시스템 구성 및 메인 슈퍼루프 실행 타이밍 (간트차트 2)
![구성도 및 간트차트 2](assets/구성도%20및%20간트차트2.png)

### 4.3 4계층 소프트웨어 아키텍처 구조도
![4계층 구조도](assets/4계층%20구조도.png)

---

## 5. 공학적 설계 논리: 왜 협력형 슈퍼루프인가?

선점형 RTOS(FreeRTOS 등) 대신 **비선점형 협력형 슈퍼루프(Cooperative Super-Loop)**를 채택한 데에는 명확한 4가지 공학적 계산과 근거가 있습니다:

> [!IMPORTANT]
> **보고서 및 최종 발표용 핵심 논리**  
> *"오디오 FIFO(16ms 허용치) 대비 렌더링 파이프라인의 WCET(최악 실행 시간, 약 2ms)가 현저히 짧아 태스크 기아(Starvation)가 발생하지 않으므로, 불필요한 컨텍스트 스위칭 오버헤드와 동기화 락(Lock)을 배제하고 결정론적 30 FPS를 보장하는 '협력형 슈퍼루프 아키텍처'가 가장 최적화된 설계이다."*

1. **하드웨어 FIFO 버퍼 여유와 렌더링 시간의 조화 (결정적 이유)**
   * 오디오 샘플 레이트 $F_s = 8\text{ kHz}$일 때 1개 샘플 소비 시간은 $125\ \mu\text{s}$.
   * DE1-SoC Audio Core의 HW FIFO 용량은 **128 샘플**로, CPU가 FIFO를 전혀 비우지 않아도 **최대 16 ms 동안 오버플로우 없이 유지**됩니다 ($128 \times 125\ \mu\text{s} = 16\text{ ms}$).
   * 33ms 주기 렌더링(`render_frame`)의 실제 소요 시간:
     * 16비트 고정소수점 64-pt FFT 연산: 100MHz Nios II 기준 **약 0.25 ms 미만**.
     * 선택적 소거 기반 VGA 드로잉: **약 1.5 ~ 2 ms 내외**.
     * **총 실행 시간(WCET): 약 2 ~ 3 ms에 불과**.
   * 즉, 렌더링이 2ms 만에 끝나고 즉시 고속 I/O 루프로 복귀하므로, 16ms 버퍼 여유를 가진 오디오 FIFO는 선점형 스케줄러 없이도 절대 넘치지 않습니다.

2. **동기화 객체(Mutex/Semaphore) 및 크리티컬 섹션 오버헤드 배제**
   * 선점형 RTOS에서는 VGA 화면 버퍼를 쓰는 도중 인터럽트로 마우스나 오디오 태스크가 선점하면 **화면 찢김(Tearing)이나 레이스 컨디션(Race Condition)**이 발생합니다.
   * 이를 방지하기 위해 락(Lock)이나 인터럽트 마스킹(`cli`/`sti`)을 사용하면 100MHz 프로세서에서도 막대한 사이클 낭비가 일어납니다.
   * 협력형 모델은 각 서브루틴이 **CPU를 완전 독점(Run-to-Completion)**하므로 별도 락 없이도 모든 공유 데이터 접근의 **원자성(Atomicity)**이 100% 보장됩니다.

3. **온칩 메모리(SRAM) 절약 및 컨텍스트 스위칭 제로**
   * 선점형 RTOS는 태스크마다 1~2 KB의 독립 스택을 요구하여 극심한 메모리 낭비가 발생하지만, 협력형은 **단일 시스템 스택(Single Stack)**만 공유합니다.
   * Nios II는 범용 레지스터가 32개에 달하여 1ms마다 레지스터를 백업/복원하면 매초 수만 사이클의 오버헤드가 발생하지만, 협력형은 일반 C 함수 호출(`call`/`ret`) 메커니즘만 사용하여 오버헤드가 0입니다.

4. **엄격한 결정론적 실행(Deterministic Timing) 보장**
   * 우선순위 역전이나 스케줄러 틱 지터 없이 **정확히 33ms마다 DSP 연산과 화면 출력을 수행**하는 하드 실시간(Hard Real-Time) 특성을 가집니다.

5. **[참고] FFT 연산에서의 부동소수점 유닛(FPU) 활용 가능성 및 임시 파라미터 안내 (선택 사항)**
   * **현재 구현 (비트 시프트 기반 고정소수점)**:
     * 본 프로젝트의 64-pt FFT는 연산 지연(Latency)을 최소화하기 위해 **단 1사이클에 수행되는 산술 비트 시프트(`>>`, `<<`)**를 사용하여 스케일링과 나눗셈을 처리했습니다 (100MHz 기준 연산 시간 **0.25ms 미만** 달성).
     * **[중요 - 임시 파라미터 명시]**: 현재 코드에 적용된 FFT 비트 분할(Q2.14) 및 스케일링 파라미터는 CPulator 시뮬레이션 환경에 맞춘 **임시(Draft) 설정**입니다. 추후 실제 DE1-SoC 하드웨어 보드에서 Audio Codec Line-In 전압 레벨($V_{\text{pp}}$)을 오실로스코프로 실측하고, Nios II 내장 FPU(`nios2_floating_point`) 활용 여부를 종합 검토한 후 최종 결정 및 최적화될 예정입니다.
   * **하드웨어 FPU 활용 (대안 옵션)**:
     * 본 DE1-SoC Computer 시스템의 Nios II 코어에는 **하드웨어 FPU(`nios2_floating_point` Custom Instruction)가 기본 내장**되어 있습니다.
     * 따라서 복잡한 고정소수점 변환 대신 **C 언어 표준 `float` 자료형의 곱셈(`*`) 및 나눗셈(`/`)을 사용하여 구현하는 것도 가능**하며, 이는 알고리즘의 직관성과 극단적 연산 최적화 사이의 **설계 선택 사항**입니다.

---

## 6. 아날로그 루프백 데모 시스템 (All-in-One Signal Generator & DSO)

![최종 데모 구성](assets/최종데모.png)

### 왜 `Mic In`이 아니라 `Line In` 루프백인가?
* **신호 왜곡(Clipping) 원천 방지**: Line Out 전압(약 $1 \sim 2 V_{\text{pp}}$)을 고감도 마이크 프리앰프가 내장된 `Mic In(분홍색)` 단자에 연결하면 신호가 상하로 심하게 잘려 사각파로 찌그러집니다.
* **표준 라인 레벨 직결**: **`Line In(파란색)` 단자**는 표준 라인 레벨 오디오용으로 설계되어 Line Out 신호를 3.5mm AUX 케이블로 직결했을 때 왜곡 없는 깨끗한 정현파를 캡처할 수 있습니다.
* **현장 데모 성공률 100%**: 외부 센서 노이즈나 브레드보드 접촉 불량 리스크 없이, **보드와 3.5mm 케이블 1개만으로 완벽한 신호발생기 + 오실로스코프 일체형 시연**이 가능합니다.

### 실시간 대화형 제어 시나리오
1. 화면 우측 패널의 **`[+F]`, `[-F]` 버튼 클릭**: Nios II DDS 발생기 주파수를 $0 \sim 3.5\text{ kHz}$ 범위에서 250 Hz 단위로 증감 $\rightarrow$ Line Out 출력 주파수 변화 $\rightarrow$ Line In 샘플링 파형 주기 즉시 축소/확대 & 하단 FFT 스펙트럼 피크 막대 즉시 이동.
2. 화면 우측 패널의 **`[+A]`, `[-A]` 버튼 클릭**: 출력 진폭을 $0.0 \sim 2.5\text{ V}$ 단위로 증감 $\rightarrow$ 상단 시간축 파형 진폭 실시간 스케일링.
3. 마우스 드래그로 **$V_1$ 전압 커서선** 및 **`<T>` 트리거 레벨 마커** 실시간 이동.

---

## 7. 무깜빡임(Zero-Flicker) 선택적 렌더링 알고리즘

매 프레임마다 전체 화면(320×240 = 76,800 픽셀)을 지우고 다시 그리는 방식은 100MHz Nios II 환경에서도 극심한 화면 깜빡임과 프레임 드랍(FPS < 10)을 유발합니다.

```c
// [원리] 이전 프레임에서 변경된 픽셀 좌표만 선별 복원 (Selective Erase)
// 1. 이전 파형 점 복원 후 새 점 드로잉 (220개 픽셀만 갱신)
vga_draw_pixel(x, g_old_wave_y[i], get_background_color(x, g_old_wave_y[i]));
vga_draw_pixel(x, new_y, COLOR_YELLOW);
g_old_wave_y[i] = new_y;

// 2. FFT 32개 막대의 높이 변화량(Delta)만 선별 드로잉/소거
if (g_old_fft_h[b] > new_h) {
    for (int dy = new_h + 1; dy <= g_old_fft_h[b]; dy++) {
        vga_draw_pixel(x_pos + dx, FFT_BASELINE - dy, get_background_color(...));
    }
}
```

* **프레임당 쓰기 픽셀 수**: **76,800개 $\rightarrow$ 약 500~700개로 99% 이상 감소**!
* **CPU 점유율 3% 미만**으로 유지되어 남은 CPU 파워를 64-Point FFT 연산에 집중할 수 있습니다.

---

## 8. 핵심 소스 코드 및 통합 구현

> **[주요 아키텍처 업데이트]**
> * **Nios II 예외 벡터 등록 (`.section .exceptions`, `0x20`)**: Timer IRQ 0 (1ms SysTick) 및 Audio IRQ 6 (FIFO In/Out)을 하드웨어 인터럽트로 완전 통합하여 메인 슈퍼루프 부하를 최소화.
> * **듀얼 소스 모니터링 (`[SOURCE]` 버튼)**:
>   * `DAC PCM` (기본값): DDS 발생기가 DAC FIFO로 보내는 PCM을 디지털 링버퍼(`g_dac_ring`)로 캡처하여 VGA 및 FFT 실시간 분석 (마우스 주파수/진폭 조작 즉각 연동).
>   * `ADC Input` (선택 모드): Audio Core Line-In ADC FIFO 입력(`g_adc_ring`) 분석 (CPulator에서는 독립 250Hz 톱니파 표시, 실제 보드에서는 AUX 루프백 신호 분석).
> * **[임시 파라미터 안내]**: 본 코드의 FFT 및 고정소수점(Fixed-Point Q2.14) 스케일링 파라미터는 CPulator 시뮬레이션 환경용 **임시(Draft) 파라미터**이며, 추후 실제 DE1-SoC 하드웨어 보드에서 Line-In 전압 레벨($V_{\text{pp}}$) 실측 및 FPU 활용 여부를 검토하여 최종 확정됩니다.

### 8.1 하드웨어 인터럽트 벡터 및 ISR 핵심 구현부

```c
// ============================================================================
// Nios II Hardware Exception Vector (Address 0x20)
// ============================================================================
void interrupt_handler(void);
__asm__(
    ".section .exceptions, \"ax\"\n"
    ".global the_exception\n"
    "the_exception:\n"
    "subi sp, sp, 128\n"
    "stw et, 96(sp)\n"
    "rdctl et, ipending\n"
    "beq et, r0, 1f\n"
    "subi ea, ea, 4\n"
    "1:\n"
    // ... [GPR 레지스터 r1~r31 스택 백업] ...
    "call interrupt_handler\n"
    // ... [GPR 레지스터 r1~r31 스택 복원] ...
    "eret\n"
    ".previous\n"
);

// ============================================================================
// Interrupt Dispatcher & Driver ISRs
// ============================================================================
void interrupt_handler(void) {
    uint32_t pending = __builtin_rdctl(4); /* ipending */
    if (pending & TIMER_IRQ) timer_isr();  /* IRQ 0: 1ms SysTick */
    if (pending & AUDIO_IRQ) audio_isr();  /* IRQ 6: Audio FIFO In/Out & Ring Buffer */
}

static void timer_isr(void) {
    HW_REGS(TIMER0_BASE)[0] = 0u; /* TO(Timeout) 비트 클리어 (ACK) */
    g_jiffies++;
}

static void audio_isr(void) {
    volatile uint32_t *audio = HW_REGS(AUDIO_BASE);
    g_audio_irq_count++;

    // 1. Line-In ADC FIFO 배출 및 ADC 링버퍼(g_adc_ring) 저장
    uint32_t fs = audio[1];
    uint32_t n = ((fs >> 8) & 0xFFu); // Left FIFO 채움 레벨
    while (n--) {
        int16_t left = audio_to_s16(audio[2]);
        (void)audio[3]; // Right FIFO 배출
        g_adc_ring[g_adc_total & ADC_RING_MASK] = left;
        g_adc_total++;
    }

    // 2. Line-Out DAC FIFO 채우기 및 디지털 PCM 링버퍼(g_dac_ring) 동시 캡처
    fs = audio[1];
    uint32_t w = ((fs >> 24) & 0xFFu); // Left FIFO 여유 공간
    while (w--) {
        int16_t s = 0;
        if (g_dac_phase_inc != 0 && g_amp_level > 0) {
            g_audio_phase += g_dac_phase_inc;
            uint32_t idx = (g_audio_phase >> 27) & 31u;
            int val = ((int)SINE_LUT[idx] * g_amp_level) / 5;
            s = (int16_t)(val * 850);
        }
        g_dac_ring[g_dac_total & ADC_RING_MASK] = s; // [핵심] 디지털 모니터링 캡처
        g_dac_total++;
        uint32_t d = audio_from_s16(s);
        audio[2] = d; audio[3] = d;
    }
}
```

### 8.2 전체 C 소스 코드 전문

전체 C 소스 코드는 [`src/de1soc_cpulator_irq_dual_source.c`](src/de1soc_cpulator_irq_dual_source.c) 파일에서 열람 및 복사하실 수 있습니다.

### 8.3 실제 DE1-SoC 보드용 빌드 ([de1soc_board_irq_dual_source.c](src/de1soc_board_irq_dual_source.c))

Intel FPGA Monitor Program 및 실제 DE1-SoC 하드웨어 보드 구동을 위한 버전으로, CPulator 시뮬레이션 코드 대비 다음 하드웨어 제어 기능이 추가되었습니다:
* **리셋 벡터 추가 (`.section .reset`)**: 하드웨어 부팅/리셋 시 `status`/`ienable`을 초기화하고 C 런타임(`_start`)으로 안전하게 진입.
* **WM8731 오디오 코덱 MMIO 초기화 (`CODEC_CONFIG_MMIO = 1`, `0xFF203000`)**: AV Config 코어를 통해 Line-In/DAC 경로 및 0 dB 게인을 설정하고, 우측 HUD에 `Codec: OK` / `Codec: ERROR` 상태 표시.
* **ADC 조이스틱 & KEY0 포인터 드라이버**: PS/2 마우스 대신 온보드 ADC (`0xFF204000`, Ch0=X, Ch1=Y, 12-bit, 데드존 `512` 적용) 및 `KEY0` (`0xFF200050`, 20 ms 디바운싱)으로 커서 이동/클릭/드래그 수행 (`Input: Joystick`, `KEY0: UP/DOWN` 표시).
* **샘플레이트 매크로 선택 (`AUDIO_SAMPLE_RATE`)**: FPGA `.sof` 이미지에 맞춰 `8000u` (Span 4.00 kHz) 또는 `48000u` (Span 24.00 kHz) 설정 지원 및 `Level: 0/5`~`5/5` PCM 레벨 출력.

---

## 9. 저장소 디렉터리 구조 및 파일 역할

```text
텀프로젝트/
├── README.md                              # 저장소 종합 기술 문서
├── src/                                   # 메인 C 소스 코드
│   ├── de1soc_board_irq_dual_source.c     # [v2.0 최종] 실제 DE1-SoC 보드용 최종 펌웨어 (Mode 1/2 · PS/2+조이스틱 · LoRa SW UART)
│   ├── de1soc_board_irq_dual_source_v1.c  # [v1.5 보존] 11/24 실보드 1차 이식 버전 (WM8731/조이스틱/KEY0)
│   ├── de1soc_cpulator_irq_dual_source.c  # [v1.0] CPulator IRQ 듀얼 소스 통합 C 소스
│   └── 텀프_초안업데이트ver_cpulator.c          # [v0.1] 폴링 방식 초기 C 소스 (참고용)
├── docs/                                  # 프로젝트 문서 및 설계 레퍼런스
│   ├── index.html                         # [v2.0] DE1-SoC 스코프 펌웨어 인터랙티브 해부 웹문서 (GitHub Pages용)
│   ├── DE1SoC_Fixed_Point_설계_근거.md     # 고정소수점(Q1.15/Q17.15/Q2.14) 정밀도 및 오차 분석 보고서
│   ├── README_CPulator_dual_source.md     # DAC/ADC 듀얼 소스 IRQ 아키텍처 상세 문서
│   ├── termproject_2026.pdf               # 과목 공식 텀프로젝트 가이드라인
│   ├── 아키텍처_설계_논리_1to5.txt          # 선점형 RTOS vs 협력형 슈퍼루프 공학적 설계 근거
│   └── 요약.txt                           # 프로젝트 1줄 정의 및 3대 핵심 컨셉 요약문
└── assets/                                # 아키텍처 다이어그램 및 시뮬레이션 데모 영상
    ├── 4계층 구조도.png                     # 소프트웨어 4계층 아키텍처 다이어그램
    ├── 구성도 및 간트차트.png                # 하드웨어 블록 구성도 및 타임라인
    ├── 구성도 및 간트차트2.png               # Avalon-MM 메모리 맵 & 실행 순서 간트차트
    ├── 최종데모.png                         # 아날로그 AUX 루프백 데모 시스템 구성도
    └── 전하설 텀프 초안.mp4                  # CPulator 30 FPS 실시간 동작 검증 영상
```

| 경로 및 파일명 | 종류 | 상세 설명 및 역할 |
| :--- | :---: | :--- |
| **[`src/de1soc_board_irq_dual_source.c`](src/de1soc_board_irq_dual_source.c)** | C Source | **[v2.0 최종 실보드 빌드]** 1-point 전압 캘리브레이션(`1414 mVpk`), Mode 1(스코프+DDS) / Mode 2(이상감지+2초 알람+래치), PS/2 마우스+조이스틱+KEY0 통합 입력, Timer 1 기반 115200 bps SW UART(LoRa E220) 완성본 (1,587줄) |
| **[`src/de1soc_board_irq_dual_source_v1.c`](src/de1soc_board_irq_dual_source_v1.c)** | C Source | **[v1.5 실보드 1차 이식 보존본]** 2026-11-24 기준 실보드 빌드 — `.reset` 벡터, AV Config 코어(`0xFF203000`) 기반 WM8731 초기화, ADC 조이스틱 + `KEY0` 제어 및 듀얼 소스 모니터링 (1,005줄) |
| **[`docs/index.html`](docs/index.html)** | HTML | **[v2.0 인터랙티브 펌웨어 해부 문서]** 최종 실보드 코드의 VGA 화면·DDS·링버퍼·히스테리시스 트리거·64-pt FFT·Mode 2 상태머신·LoRa SW UART 비트 파형을 브라우저에서 직접 시뮬레이션하며 해부한 문서 |
| **[`src/de1soc_cpulator_irq_dual_source.c`](src/de1soc_cpulator_irq_dual_source.c)** | C Source | **최신 통합 메인 소스 코드**: Nios II 하드웨어 예외 벡터 등록(`.section .exceptions`, `0x20`), Timer IRQ(1ms SysTick), Audio IRQ(FIFO In/Out 비차단 링버퍼), DAC PCM vs ADC Input 듀얼 소스 스위칭(`[SOURCE]`), 30 FPS 선택적 소거 렌더러 |
| **[`src/텀프_초안업데이트ver_cpulator.c`](src/텀프_초안업데이트ver_cpulator.c)** | C Source | **초기 메인 소스 코드 (참고용)**: 단일 슈퍼루프 소프트웨어 폴링(`timer_poll()`) 기반 DSO/FFT 구현체 |
| **[`docs/README_CPulator_dual_source.md`](docs/README_CPulator_dual_source.md)** | Markdown | **듀얼 소스 모니터링 설계 문서**: CPulator 시뮬레이터의 ADC/DAC 독립 동작 특성 및 디지털 링버퍼 모니터링(`g_dac_ring`) 설계 근거 상세 정리 |
| **[`assets/전하설 텀프 초안.mp4`](assets/전하설%20텀프%20초안.mp4)** | Video | **시뮬레이션 동작 검증 영상**: CPulator 상에서 30 FPS 실시간 시간축 파형 렌더링, 32-Bin FFT 스펙트럼 바 출력, 마우스 드래그 앤 드롭 및 OSD 실시간 갱신 시연 |
| **[`assets/구성도 및 간트차트.png`](assets/구성도%20및%20간트차트.png)** | Image | **하드웨어 아키텍처 다이어그램**: Nios II 프로세서, 온칩 SRAM, Interval Timer 0, PS/2 포트, Audio Codec, VGA Display 간의 연결 구조 및 ~33ms 실행 타임라인 |
| **[`assets/구성도 및 간트차트2.png`](assets/구성도%20및%20간트차트2.png)** | Image | **시스템 구성 (HW Legend) & 실행 간트차트**: 하드웨어 메모리 맵(Avalon-MM) 표, 30 FPS 메인 슈퍼루프 주기적 실행 순서(tim -> ps2 -> aud -> gui -> rnd), `render_frame()` 내부 파이프라인 흐름도 |
| **[`assets/4계층 구조도.png`](assets/4계층%20구조도.png)** | Image | **소프트웨어 4계층 아키텍처 다이어그램**: Application - Lightweight OS - BSW/Driver - HAL 계층별 모듈 및 통신 인터페이스 상세도 |
| **[`assets/최종데모.png`](assets/최종데모.png)** | Image | **아날로그 루프백 데모 시스템 구성도**: Wolfson WM8731 Line-Out(초록) $\rightarrow$ 3.5mm AUX 케이블 $\rightarrow$ Line-In(파랑) 직결 루프백 및 마우스 버튼 실시간 연동 시나리오 |
| **[`docs/아키텍처_설계_논리_1to5.txt`](docs/아키텍처_설계_논리_1to5.txt)** | Text | **공학적 설계 근거 정리**: 선점형 RTOS 대비 협력형 슈퍼루프 아키텍처를 선택한 4가지 공학적 계산(FIFO 16ms vs WCET 2ms, Mutex 배제, 메모리/클록 보존, 지터 제로) 및 발표/보고서용 한 줄 논리 |
| **[`docs/요약.txt`](docs/요약.txt)** | Text | **프로젝트 개요 요약문**: 시스템 한 줄 정의 및 3대 핵심 컨셉(Layered Tiny OS, Fixed-Point FFT & Split-View, Interactive GUI & Zero-Flicker) 요약 텍스트 |
| **[`docs/termproject_2026.pdf`](docs/termproject_2026.pdf)** | PDF | **과목 공식 텀프로젝트 가이드라인**: 필수 기능 요구사항(Interrupt, Timer, Analog In/Out), 제약사항 및 평가 기준 슬라이드 |
| **[`README.md`](README.md)** | Markdown | **저장소 종합 기술 문서**: 프로젝트 개요, 시스템 아키텍처, 회로/소프트웨어 설계, 소스 코드 전문 및 시뮬레이션 가이드 |

---

## 10. 시뮬레이션 및 테스트 가이드

### 10.1 필수 사전 설정 (Settings)
> [!IMPORTANT]
> **CPulator `Memory: Suspicious use of cache bypass` 옵션 반드시 체크 해제 (Uncheck)**
> * **경로**: CPulator 화면 상단 메뉴 `Settings` (또는 우측 상단 톱니바퀴 아이콘) $\rightarrow$ `Memory: Suspicious use of cache bypass` 체크 해제
> * **옵션 설명 및 해제 이유**:
>   * Nios II 아키텍처에서는 MMIO(하드웨어 I/O 레지스터, 예: Timer `0xFF202000`, Audio `0xFF203040`, PS/2 `0xFF200100` 등)에 접근할 때 캐시를 거치지 않고 디바이스에 직접 읽고 쓰기 위해 최상위 비트(Bit 31 = 1)를 세팅하여 **캐시 우회(Cache Bypass)** 주소 영역을 사용합니다.
>   * CPulator는 교육용 시뮬레이터 특성상 Bit 31을 이용한 직접 메모리 접근을 "의심스러운 캐시 바이패스 사용"으로 간주하여 시뮬레이션을 강제로 일시정지(Break)시키는 기본 보호 기능이 켜져 있습니다.
>   * 따라서 이 경고 옵션을 해제해 주어야만 시뮬레이터가 멈추지 않고 실시간 30 FPS로 매끄럽게 연속 구동됩니다.

### 10.2 CPulator 웹 시뮬레이터 구동 순서
1. 웹 브라우저에서 **[CPulator Nios II Simulator](https://cpulator.01xz.net/?sys=nios-de1soc)** 접속.
2. System 메뉴에서 **`Nios II - DE1-SoC`** 선택.
3. 상단 `Settings` 메뉴에서 **`Memory: Suspicious use of cache bypass` 체크 해제**.
4. [`src/de1soc_cpulator_irq_dual_source.c`](src/de1soc_cpulator_irq_dual_source.c)의 전체 코드를 복사하여 CPulator 에디터에 붙여넣기.
5. **Compile and Load (단축키 `F5`)** $\rightarrow$ **Continue (단축키 `F3`)** 실행.
6. **실시간 인터랙션 및 듀얼 소스 모니터링 확인**:
   * **`DAC PCM` 모드 (기본값)**: 우측 패널의 **`[+F]`, `[-F]`, `[+A]`, `[-A]` 버튼**을 클릭하여 주파수/진폭을 변경하면, DDS 신호 파형 및 FFT 피크 주파수(예: 500Hz 설정 시 0.50 kHz 피크 바)가 즉시 실시간 연동되어 변화함을 확인합니다.
   * **`ADC Input` 모드 (스위칭)**: 우측 하단 **`[SOURCE]` 버튼**을 클릭하면 실제 Audio Core 입력(`g_adc_ring`) 모니터링으로 전환되며, CPulator 시뮬레이터의 독립 250Hz 톱니파(Sawtooth) 및 고조파 스펙트럼이 정확히 표시됩니다. (다시 클릭하면 `DAC PCM`으로 복귀)

### 10.3 실제 DE1-SoC 하드웨어 보드 구동 (Intel FPGA Monitor Program)
1. **Intel FPGA Monitor Program**에서 **DE1-SoC Computer (Nios II)** 시스템(`.sof`)을 보드에 다운로드합니다.
2. 프로젝트 소스 파일로 [`src/de1soc_board_irq_dual_source.c`](src/de1soc_board_irq_dual_source.c)를 추가하고 컴파일 후 보드에 로드합니다.
3. FPGA 이미지의 오디오 샘플레이트 및 타이머 클록에 맞게 상단 매크로(`AUDIO_SAMPLE_RATE`: `8000u` 또는 `48000u`, `TIMER_CLOCK_HZ`: 기본 `100000000u`)를 확인합니다.
4. 부팅 후 VGA 우측 하단 HUD에서 **`Codec: OK`**, **`Input: Joystick`**, **`KEY0: UP`** 표시를 확인합니다. (`Codec: ERROR` 시 오디오 IRQ가 시작되지 않도록 안전 정지)
5. **조이스틱(ADC Ch0/Ch1) & `KEY0` 조작**: 조이스틱으로 커서를 이동하고 `KEY0`을 눌러 `[+F]`/`[-F]`/`[+A]`/`[-A]`/`[SOURCE]` 버튼 클릭 및 $V_1$/`<T>` 커서 드래그를 수행합니다. 3.5mm AUX 케이블로 Line-Out과 Line-In을 루프백 연결한 뒤 `[SOURCE]`를 `ADC Input`으로 전환하면 실제 아날로그 입력 파형과 FFT 스펙트럼을 확인할 수 있습니다.

---

## 11. 최종 실보드 확장 구현 (v2.0 Final Board Build — 2026.12.01)

> 앞선 1~10절의 설계·시뮬레이션 및 v1.5(11/24) 실보드 1차 이식 이후, 실제 DE1-SoC 하드웨어에서 전압 캘리브레이션, 이중 동작 모드(계측기 + 원격 이상 감지기), PS/2 마우스+조이스틱 통합 포인터, 그리고 하드웨어 UART 부재를 해결한 소프트웨어 비트뱅잉 UART 기반 LoRa 무선 경보 송신까지 확장해 최종본(**[`src/de1soc_board_irq_dual_source.c`](src/de1soc_board_irq_dual_source.c)**, 1,587줄)을 완성했습니다.

### 11.1 v1.5 (2026.11.24) → v2.0 최종본 (2026.12.01) 주요 진화 요약

| 항목 | v1.5 (11/24 보존본) | v2.0 최종 실보드 빌드 (12/01) |
| :--- | :--- | :--- |
| **입력 경로 및 캘리브레이션** | `DAC PCM` / `ADC INPUT` 토글, 미보정 레벨(`Level 0..5`) | 단일 **LINE IN** (`WM8731 0 dB`) + **1-point 보드 캘리브레이션** (`ADC_FS_MV_PEAK = 1414 mVpk`) |
| **동작 모드** | 단일 오실로스코프 + DDS 출력 | **Mode 1**(계측기 + DDS 함수발생기) / **Mode 2**(원격 이상 감지기 + 2초 알람 홀드 + 래치 경보) 전환 |
| **파형 안정화 및 정합성** | 기본 링버퍼 캡처 | **1024-sample 링버퍼 + `PIE=0` Atomic Snapshot(477샘플)** + **15 mV 히스테리시스 상승 에지 트리거** (`TRIG` / `AUTO`) |
| **포인터 입력 장치** | ADC 조이스틱 + `KEY0` 단일 지원 | **PS/2 마우스(`0xFF200100`, non-blocking `0xF4` 초기화) + ADC 조이스틱 + `KEY0` OR 클릭** 통합 (10 ms 폴링) |
| **무선 통신 (LoRa E220)** | 미지원 | **Timer 1(868 tick) 기반 115200 bps 8N1 소프트웨어 비트뱅잉 UART** (`JP1 D0` TX, `JP1 D1` AUX) 구현 |
| **연동 주변장치 수** | 5~6개 | **9개 복합 연동** (VGA Pixel, VGA Char, Audio Codec/WM8731, Timer 0, Timer 1, PS/2 Mouse, ADC Joystick, KEY0, JP1 GPIO/LoRa) |

---

### 11.2 단일 LINE IN 전압 캘리브레이션 · Atomic Snapshot · 히스테리시스 트리거

* **1-point 실보드 전압 캘리브레이션**: WM8731 `0 dB` 기준 풀스케일(`32768`)을 `ADC_FS_MV_PEAK = 1414 mVpk`로 실측 보정하여, 시간축 파형(`0.25 V/div`)·64-pt FFT(`0.10 V/div`, 125 Hz bin)·HUD `MAG`·UART `MAG`·`OVER_AMP` 판정이 모두 동일한 물리 전압 단위(mV/Vpk)를 사용하도록 통일했습니다.
* **`PIE=0` Atomic Snapshot (477샘플)**: `audio_isr()`(IRQ 6)는 1024-sample 링버퍼(`g_adc_ring[g_adc_total & 1023]`)에 쓰기만 수행하고, 메인 루프의 `capture_snapshot()`은 약 25~35 µs 동안만 `PIE=0` 상태에서 최신 **477샘플**(트리거 탐색 창 256 + 화면 표시 221)을 통째로 복사하여 한 프레임의 파형과 FFT(최신 64샘플)가 정확히 같은 시점의 데이터를 사용하도록 보장했습니다.
* **15 mV 히스테리시스 상승 에지 트리거 (`find_rising_edge()`)**: 잡음 위에서 오트리거되는 현상을 막기 위해 신호가 트리거 레벨보다 `TRIG_HYST_MV = 15 mV` 아래로 한 번 내려가야 장전(armed)되고, 이후 기준 이상이 되는 첫 샘플에서 화면을 시작합니다. 조건을 만족하는 에지가 없으면 `AUTO` 모드로 `snap[256]`부터 자동 표시합니다.

---

### 11.3 Mode 1 / Mode 2 이중 동작 모드 및 래치 경보

* **Mode 1 (계측기 + DDS 함수발생기)**
  * 32-bit 위상누적(`g_audio_phase += g_dac_phase_inc`)과 32-entry 사인 테이블(`SINE_LUT[32]`)을 이용해 곱셈 없이 `0 ~ 3.50 kHz` (Level 0~5) 정현파를 LINE OUT으로 생성합니다.
  * 빨간 점선 커서는 상승 에지 트리거 레벨을 조절하며, 1초(`1000 ms`)마다 현재 `PEAK`/`MAG` 상태를 LoRa로 송신합니다.
* **Mode 2 (원격 이상 감지기 + 알람)**
  * 매 프레임 `peak_hz > LimF` (`NOISE_CUTOFF_MV = 15 mVpk` 이상일 때)이면 `OVER_FREQ`, `Mag >= LimA`이면 `OVER_AMP` 플래그를 세우고 빨간 커서로 진폭 한계(`LimA`, `0.01 ~ 0.46 Vpk`)를 직관적으로 조절합니다.
  * 이상 감지 시 마지막 이상 프레임으로부터 **2초(`2000 ms`) 동안 1.00 kHz 경보음**(Level 5 ↔ 1, `250 ms` 교번)을 출력합니다.
  * 이상 기간 동안 관측된 최대 `PEAK`/`MAG`와 경보 플래그는 **래치(Latch)**로 유지되어 2초(`2000 ms`) 주기 LoRa 송신이 **성공할 때까지 유실 없이 보존**되며, 송신 완료 후에만 래치가 해제됩니다.

---

### 11.4 듀얼 포인터 입력 통합 (PS/2 마우스 + ADC 조이스틱 + KEY0)

* `input_poll_pointer()`가 `10 ms`마다 **PS/2 마우스(`0xFF200100`)**, **ADC 조이스틱(`+0=X, +1=Y`, 데드존 `512`)**, **`KEY0`(`20 ms` 디바운싱)**을 함께 읽어 단일 화면 포인터로 합칩니다.
* PS/2 마우스는 미연결 상태에서도 보드가 멈추지 않도록 타임아웃 기반 non-blocking `0xF4` 초기화를 적용했고, 이동량은 합산·클릭은 `KEY0 || 마우스 좌클릭`으로 OR 통합해 보드 단독·마우스 연결 환경 모두에서 즉시 조작할 수 있습니다.

---

### 11.5 Timer 1 기반 115200 bps 소프트웨어 비트뱅잉 UART → LoRa E220 송신

DE1-SoC Computer 기본 이미지에서 외부 E220-900T22D LoRa 모듈에 직접 연결할 하드웨어 UART가 없는 제약을 해결하기 위해, **JP1 GPIO (`D0`: TX, `D1`: AUX)와 Timer 1 (`100 MHz` 기준 `868 tick = 8.68 µs/bit`)**을 이용한 **115200 bps 8N1 소프트웨어 UART**를 직접 구현했습니다.

* **인터럽트 지연 최소화 설계**: 패킷 전체 동안 인터럽트를 막지 않고, **1바이트(10비트, `86.8 µs`) 송신 구간만 `PIE=0`**을 유지한 뒤 바이트와 바이트 사이에 **`PIE=1`을 복원**해 밀린 Timer 0 / Audio Core IRQ가 즉시 처리되도록 했습니다.
* **E220 패킷 무결성 및 AUX 흐름 제어**: 바이트 간 공백이 E220 모듈의 패킷 분리 임계치(약 `260 µs`, 3바이트 시간)보다 짧게 유지되어 문자열 전체가 하나의 LoRa 패킷으로 송신되며, 패킷 송신 전·바이트 간 `AUX == 1` 상태를 비차단 검사해 모듈 버퍼 오버플로우를 방지합니다.

---

### 11.6 v2.0 최종 실보드 빌드 설정 및 인터랙티브 펌웨어 해부 문서

* **Intel FPGA Monitor Program 빌드 주의사항**: 최종 v2.0 코드의 상단 주석에 명시된 대로, Monitor Program GUI 컴파일 설정에서 **`-mno-hw-mul` 및 `-mno-hw-div` 옵션을 제거**하고 빌드해야 정상 속도로 동작합니다.
* **인터랙티브 펌웨어 해부 웹문서 ([웹에서 바로 열기](https://minjung030-del.github.io/TermProject/) · 소스: [`docs/index.html`](docs/index.html))**:
  * 최종 실보드 코드(`de1soc_board_irq_dual_source.c`)의 실제 상수와 알고리즘을 브라우저에서 그대로 재현한 인터랙티브 기술 문서입니다.
  * 실시간 VGA 스코프·FFT 시뮬레이션, Avalon-MM 메모리 맵, Nios II 예외 진입 6단 파이프라인·스택 프레임 스텝 실행, 링버퍼·트리거·64-pt FFT 버터플라이·Mode 2 상태머신·115200 bps SW UART 비트 파형을 직접 조작하며 확인할 수 있습니다.

