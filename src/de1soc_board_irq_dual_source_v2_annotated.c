/* ============================================================================
 *  DE1-SoC 오실로스코프 & LoRa 원격 이상 감지 시스템 펌웨어 (v2.0 Final 실보드용)
 *  타깃 CPU : Nios II (Intel FPGA Monitor Program, 베어메탈, 8 kS/s 오디오 코어)
 * ============================================================================
 * [시스템 핵심 동작 요약]
 * 1. 단일 LINE IN 입력 (WM8731 0 dB, 풀스케일 보정 상수 ADC_FS_MV_PEAK = 1414 mVpk)
 *    - 시간축 파형 : 0.25 V/div (1 px = 10 mVpk, 가시 범위 +/-0.49 Vpk, 25 px 격자)
 *    - 64점 FFT   : 0.10 V/div (1 px =  5 mVpk, 최대 높이 85 px = 0.425 Vpk, 20 px 격자)
 *    - 통합 MAG   : 화면 표시 구간 221샘플의 최대 절대 진폭 (HUD / UART / OVER_AMP 통일)
 * 2. MODE 1 (계측기 + 함수발생기)
 *    - Armed 상태 머신 기반 상승 에지 소프트웨어 트리거 (TRIG / AUTO)
 *    - LINE OUT DDS 사인파 발생기 (0.00 ~ 3.50 kHz, Level 0 ~ 5)
 *    - LoRa SW UART TX 매 1000 ms 송신
 * 3. MODE 2 (원격 이상 감지 + 경보)
 *    - 이상 조건: OVER_FREQ (Peak > LimF, >= 15 mVpk) | OVER_AMP (Mag >= LimA)
 *    - 적색 커서: 0.01 ~ 0.46 Vpk 범위, [+A]/[-A] 버튼(+/-0.05 Vpk) 양방향 동기화
 *    - 2초 경보 홀드 + 1.00 kHz 고저볼륨 교번 경보음 (Level 5 <-> 1, 250 ms)
 *    - 이상 플래그 및 최대 PEAK/MAG 래치 보존 후 2000 ms 주기 LoRa 송신 완료 시 해제
 * 4. 듀얼 포인터 입력 (10 ms 통합 폴링)
 *    - ADC 조이스틱 (ch0 = X, ch1 = Y) + KEY0 (20 ms 디바운스)
 *    - PS/2 마우스 (0xFF200100, 타임아웃 기반 0xFF/0xEA/0xF4 초기화, 좌클릭 OR 병합)
 * 5. LoRa E220-900T22D SW UART TX (115200 bps 8N1, JP1 D0=TX, D1=AUX, Timer 1)
 *    - 바이트당 86.8 us 구간만 PIE=0 마스킹, 바이트 종료 즉시 PIE=1 복원 및 AUX 확인
 *
 * [빌드 참고]
 *  - Intel FPGA Monitor Program 설정에서 -mno-hw-mul, -mno-hw-div 옵션을 제거하고 빌드
 * ============================================================================ */
#include <stdint.h>

/* ============================================================================
 * [SECTION 01] 하드웨어 / 보정 / 타이밍 / 동작 파라미터 상수 (#define)
 * - 오디오 샘플레이트, 타이머 클럭, 링버퍼 크기, 트리거/노이즈 게이트,
 *   Mode 2 알람 홀드, LoRa 115200 bps 비트 타이밍 상수 정의
 * ============================================================================ */

/* 코덱 I2C MMIO 초기화 활성화 여부 (실보드: 1, 시뮬레이터: 0) */
#ifndef CODEC_CONFIG_MMIO
#define CODEC_CONFIG_MMIO        1
#endif

/* 오디오 코어 샘플링 레이트 (DE1-SoC Computer 기본 이미지 = 8000 Hz 고정) */
#ifndef AUDIO_SAMPLE_RATE
#define AUDIO_SAMPLE_RATE        8000u
#endif

/* Timer 0 입력 클럭 주파수 (DE1-SoC Computer = 100 MHz) */
#ifndef TIMER_CLOCK_HZ
#define TIMER_CLOCK_HZ           100000000u
#endif

/* Timer 1 입력 클럭 주파수 (SW UART 비트 타이밍용, 50 MHz 환경이면 50000000u로 변경) */
#ifndef UART_TIMER_CLOCK_HZ
#define UART_TIMER_CLOCK_HZ      TIMER_CLOCK_HZ
#endif

/* E220 LoRa AUX 핀 무시 옵션 (0: 실제 AUX 확인, 1: 모듈 미연결 단독 테스트용) */
#ifndef UART_IGNORE_AUX
#define UART_IGNORE_AUX          0
#endif

/* 조이스틱 축 반전 옵션 (0: 정방향, 1: 반전) */
#ifndef JOYSTICK_INVERT_X
#define JOYSTICK_INVERT_X        0
#endif
#ifndef JOYSTICK_INVERT_Y
#define JOYSTICK_INVERT_Y        0
#endif

/* KEY0 버튼 눌림 논리 레벨 (DE1-SoC Computer IP는 내부 반전된 ~KEY를 출력하므로 눌림 == 1) */
#ifndef KEY0_PRESSED_LEVEL
#define KEY0_PRESSED_LEVEL       1u
#endif

/* PS/2 마우스 이동량 나눗셈 계수 (1: 1배속 기본, 2: 절반 속도, 3: 1/3 속도) */
#ifndef PS2_MOVE_DIV
#define PS2_MOVE_DIV             1
#endif

/* 1포인트 보드 전압 보정 상수: WM8731 0 dB 기준 PCM 풀스케일(32768) = 1414 mVpk (약 1.0 Vrms) */
#ifndef ADC_FS_MV_PEAK
#define ADC_FS_MV_PEAK           1414u
#endif

/* 시간축 파형 세로 스케일: 기본 4배율 = 10 mVpk/px -> 25 px 격자 1칸 = 0.25 V/div */
#ifndef TIME_MV_PER_PX
#define TIME_MV_PER_PX           10
#endif

/* FFT 막대 세로 스케일: 기본 4배율 = 5 mVpk/px -> 20 px 격자 1칸 = 0.10 V/div */
#ifndef FFT_MV_PER_PX
#define FFT_MV_PER_PX            5u
#endif

/* 8000 Hz 전용 펌웨어 안전 검사 (FFT bin 해상도 125 Hz, DDS 계산 전제 조건) */
#if AUDIO_SAMPLE_RATE != 8000u
#error This v2.0 firmware targets the 8000 Hz DE1-SoC Computer Audio Core.
#endif

/* 오디오 코어 FIFO 워드 폭(32비트 좌정렬) 및 ADC 링버퍼 크기 (반드시 2의 거듭제곱!) */
#define AUDIO_CORE_WIDTH         32
#define ADC_RING_SIZE            1024u /* 1024 샘플 = 8 kS/s 기준 128 ms 분량 보관 */
#define ADC_RING_MASK            (ADC_RING_SIZE - 1u) /* 모듈로(%) 대신 비트 AND(&)로 고속 순환 */

/* Nios II 인터럽트 비트 마스크 (ienable / ipending 레지스터 비트 위치) */
#define AUDIO_IRQ                (1u << 6) /* IRQ 6: Audio Core FIFO 인터럽트 */
#define TIMER_IRQ                (1u << 0) /* IRQ 0: Interval Timer 0 (1 ms SysTick) */

/* 입력 장치 폴링 주기 및 디바운스/데드존 상수 */
#define INPUT_POLL_MS            10u     /* PS/2 + ADC + KEY0 통합 폴링 주기 (10 ms = 100 Hz) */
#define JOYSTICK_MOVE_MS         20u     /* 조이스틱 커서 이동 반영 주기 (20 ms = 50 Hz) */
#define KEY0_DEBOUNCE_MS         20u     /* KEY0 채터링 제거 디바운스 유지 시간 (20 ms) */
#define JOYSTICK_CENTER          2048    /* 12비트 ADC(0~4095) 중립값 */
#define JOYSTICK_DEADZONE        512     /* 중립 기준 ±512 이내 흔들림 무시 (데드존) */
#define PS2_DRAIN_MAX            128     /* 폴링 1회당 PS/2 FIFO 최대 드레인 바이트 수 (무한루프 방지) */
#define PS2_INIT_TIMEOUT         500000u /* 부팅 시 PS/2 ACK(0xFA) 대기 유한 루프 상한 */

/* SW UART / E220 LoRa 타이밍 상수 */
#define UART_BAUD_RATE           115200u /* 전송 속도 (bps) */
/* 1비트당 Timer 1 클럭 틱 수 (반올림 적용: 100 MHz / 115200 bps = 약 868 틱 = 8.68 us) */
#define UART_BIT_TICKS           ((UART_TIMER_CLOCK_HZ + (UART_BAUD_RATE / 2u)) / UART_BAUD_RATE)
#define UART_AUX_BYTE_TIMEOUT_MS 50u     /* 패킷 전송 중 바이트 사이 AUX==1 대기 최대 타임아웃 (50 ms) */
#define UART_PERIOD_MODE1_MS     1000u   /* Mode 1 LoRa 패킷 송신 주기 (1000 ms = 1초) */
#define UART_PERIOD_MODE2_MS     2000u   /* Mode 2 LoRa 패킷 송신 주기 (2000 ms = 2초) */

/* 동작 모드 식별자 및 Mode 2 이상 감지 플래그 비트 */
#define OP_MODE_1                0       /* Mode 1: 계측기 + 함수발생기 */
#define OP_MODE_2                1       /* Mode 2: 원격 이상 감지 + 경보 */
#define FLAG_OVER_FREQ           (1u << 0) /* bit 0: 주파수 상한 초과 (Peak > LimF) */
#define FLAG_OVER_AMP            (1u << 1) /* bit 1: 진폭 상한 이상 (Mag >= LimA) */

/* DSP, 소프트웨어 트리거, 주파수 범위 및 경보음 상수 */
#define NOISE_CUTOFF_MV          15u     /* FFT 피크 잡음 컷오프 (15 mVpk 미만이면 무신호 처리) */
#define TRIG_HYST_MV             15      /* Mode 1 상승 에지 트리거 히스테리시스 (15 mV) */
#define GEN_FREQ_MAX_HZ          3500u   /* Mode 1 함수발생기 최대 주파수 (3.50 kHz, 나이퀴스트 4 kHz 미만) */
#define LIM_FREQ_MIN_HZ          250u    /* Mode 2 이상 주파수 임계(LimF) 최소값 (0.25 kHz) */
#define LIM_FREQ_MAX_HZ          3500u   /* Mode 2 이상 주파수 임계(LimF) 최대값 (3.50 kHz) */
#define LIM_FREQ_INIT_HZ         1500u   /* Mode 2 이상 주파수 임계(LimF) 부팅 초기값 (1.50 kHz) */
#define FREQ_STEP_HZ             250u    /* [+F]/[-F] 클릭 1회당 주파수 증감 폭 (250 Hz) */

#define ALARM_FREQ_HZ            1000u   /* Mode 2 경보음 주파수 (1.00 kHz) */
/* 경보음용 32비트 DDS 위상 증가량 = (ALARM_FREQ_HZ * 2^32) / 8000 */
#define ALARM_PHASE_INC          ((uint32_t)(((uint64_t)ALARM_FREQ_HZ << 32) / AUDIO_SAMPLE_RATE))
#define ALARM_HOLD_MS            2000u   /* 이상 신호가 사라져도 경보를 유지하는 홀드 시간 (2000 ms = 2초) */
#define ALARM_MOD_MS             250u    /* 경보음 고저 볼륨(Level 5 <-> 1) 교대 간격 (250 ms) */

/* ============================================================================
 * [SECTION 02] Nios II 리셋 및 예외(인터럽트) 벡터 (인라인 어셈블리)
 * - .reset (0x00): 인터럽트 비활성화 후 _start 분기
 * - .exceptions (0x20): 외부 IRQ 시 ea -= 4 복귀 주소 보정, r1~r31 스택 백업/복원
 * ============================================================================ */
void interrupt_handler(void);

/* .reset 섹션 (주소 0x0): 인터럽트 전부 끄고 C 런타임 시작점(_start)으로 점프 */
__asm__(
    ".section .reset, \"ax\"\n"
    ".global the_reset\n"
    "the_reset:\n"
    "wrctl status, r0\n"
    "wrctl ienable, r0\n"
    "movia r2, _start\n"
    "jmp r2\n"
    ".previous\n"
);

/* .exceptions 섹션 (주소 0x20): 컨텍스트 저장 -> interrupt_handler() 호출 -> 복원 -> eret */
__asm__(
    ".set noat\n"
    ".set nobreak\n"
    ".section .exceptions, \"ax\"\n"
    ".global the_exception\n"
    "the_exception:\n"
    "subi sp, sp, 128\n"
    "stw et, 96(sp)\n"
    "rdctl et, ipending\n"
    "beq et, r0, 1f\n"
    "subi ea, ea, 4\n"
    "1:\n"
    "stw r1, 4(sp)\n"
    "stw r2, 8(sp)\n"
    "stw r3, 12(sp)\n"
    "stw r4, 16(sp)\n"
    "stw r5, 20(sp)\n"
    "stw r6, 24(sp)\n"
    "stw r7, 28(sp)\n"
    "stw r8, 32(sp)\n"
    "stw r9, 36(sp)\n"
    "stw r10, 40(sp)\n"
    "stw r11, 44(sp)\n"
    "stw r12, 48(sp)\n"
    "stw r13, 52(sp)\n"
    "stw r14, 56(sp)\n"
    "stw r15, 60(sp)\n"
    "stw r16, 64(sp)\n"
    "stw r17, 68(sp)\n"
    "stw r18, 72(sp)\n"
    "stw r19, 76(sp)\n"
    "stw r20, 80(sp)\n"
    "stw r21, 84(sp)\n"
    "stw r22, 88(sp)\n"
    "stw r23, 92(sp)\n"
    "stw r25, 100(sp)\n"
    "stw r26, 104(sp)\n"
    "stw r28, 112(sp)\n"
    "stw r29, 116(sp)\n"
    "stw r30, 120(sp)\n"
    "stw r31, 124(sp)\n"
    "addi fp, sp, 128\n"
    "call interrupt_handler\n"
    "ldw r1, 4(sp)\n"
    "ldw r2, 8(sp)\n"
    "ldw r3, 12(sp)\n"
    "ldw r4, 16(sp)\n"
    "ldw r5, 20(sp)\n"
    "ldw r6, 24(sp)\n"
    "ldw r7, 28(sp)\n"
    "ldw r8, 32(sp)\n"
    "ldw r9, 36(sp)\n"
    "ldw r10, 40(sp)\n"
    "ldw r11, 44(sp)\n"
    "ldw r12, 48(sp)\n"
    "ldw r13, 52(sp)\n"
    "ldw r14, 56(sp)\n"
    "ldw r15, 60(sp)\n"
    "ldw r16, 64(sp)\n"
    "ldw r17, 68(sp)\n"
    "ldw r18, 72(sp)\n"
    "ldw r19, 76(sp)\n"
    "ldw r20, 80(sp)\n"
    "ldw r21, 84(sp)\n"
    "ldw r22, 88(sp)\n"
    "ldw r23, 92(sp)\n"
    "ldw et, 96(sp)\n"
    "ldw r25, 100(sp)\n"
    "ldw r26, 104(sp)\n"
    "ldw r28, 112(sp)\n"
    "ldw r29, 116(sp)\n"
    "ldw r30, 120(sp)\n"
    "ldw r31, 124(sp)\n"
    "addi sp, sp, 128\n"
    "eret\n"
    ".previous\n"
    ".set at\n"
    ".set break\n"
);

/* ============================================================================
 * [SECTION 03] DE1-SoC 메모리 맵(MMIO 주소), RGB565 색상 및 화면 레이아웃 상수
 * - Audio/AV Config, Timer 0/1, ADC, PS/2, KEY0, JP1, VGA 버퍼 주소 및 HUD 배너
 * ============================================================================ */

/* 주변장치 MMIO 베이스 주소 (address_map_nios2.h 기준) */
#define KEY_BASE                 0xFF200050u /* 푸시버튼 KEY0~KEY3 (+0: DATA, +2: INTMASK, +3: EDGECAP) */
#define JP1_BASE                 0xFF200060u /* 확장 헤더 JP1 (+0: DATA, +1: DIR / D0=LoRa TX, D1=LoRa AUX) */
#define PS2_BASE                 0xFF200100u /* PS/2 마우스 컨트롤러 (+0: DATA/RVALID, +1: CTRL) */
#define TIMER0_BASE              0xFF202000u /* Interval Timer 0 (1 ms SysTick, IRQ0) */
#define TIMER1_BASE              0xFF202020u /* Interval Timer 1 (SW UART 1-bit 타이머, 폴링 전용) */
#define AV_CONFIG_BASE           0xFF203000u /* Audio/Video I2C 설정 코어 (WM8731 레지스터 제어) */
#define AUDIO_BASE               0xFF203040u /* Audio Core (Line-In/Out 32-bit Stereo FIFO, IRQ6) */
#define JOYSTICK_ADC_BASE        0xFF204000u /* 12-bit ADC (+0: ch0=조이스틱 X, +1: ch1=조이스틱 Y) */
#define VGA_PIXEL_BUF_BASE       0x08000000u /* VGA 픽셀 버퍼 (320x240, 픽셀당 16-bit RGB565) */
#define VGA_CHAR_BASE            0x09000000u /* VGA 문자 버퍼 (80x60 문자, 행당 stride=128바이트) */

/* MMIO 32비트 레지스터 포인터 캐스팅 매크로 (volatile 필수: 컴파일러 최적화 방지) */
#define HW_REGS(base)            ((volatile uint32_t *)(base))

/* VGA 픽셀 해상도 (320 x 240) */
#define VGA_WIDTH                320
#define VGA_HEIGHT               240

/* 16-bit RGB565 색상 상수 */
#define COLOR_BLACK              0x0000 /* 검정 (스코프 배경) */
#define COLOR_WHITE              0xFFFF /* 흰색 (테두리, 중앙 구분선, FFT 기준선) */
#define COLOR_YELLOW             0xFFE0 /* 노랑 (시간축 파형) */
#define COLOR_CYAN               0x07FF /* 청록 (V1 전압 측정 커서, 버튼 테두리) */
#define COLOR_GREEN              0x07E0 /* 초록 (FFT 스펙트럼 막대) */
#define COLOR_RED                0xF800 /* 빨강 (Mode 1 트리거 커서 / Mode 2 LimA 커서) */
#define COLOR_DARK_GRAY          0x39E7 /* 진한 회색 (우측 제어 패널 x>=240 배경) */
#define COLOR_GRID_GRAY          0x2104 /* 어두운 회색 (스코프 내부 점선 격자) */

/* 오실로스코프 가로 영역 및 스냅샷 샘플 수 */
#define WAVE_LEFT                15                           /* 파형 창 왼쪽 끝 X */
#define WAVE_RIGHT               235                          /* 파형 창 오른쪽 끝 X */
#define DISPLAY_LEN              (WAVE_RIGHT - WAVE_LEFT + 1) /* 화면 표시 샘플 수 = 221개 (약 27.6 ms) */
#define TRIG_SEARCH_WIN          256                          /* Mode 1 상승 에지 탐색 창 크기 = 256샘플 */
#define SNAP_LEN                 (TRIG_SEARCH_WIN + DISPLAY_LEN) /* 총 스냅샷 길이 = 477샘플 (< 링버퍼 1024) */

/* 상단 시간축(Time Domain) 화면 경계 (Y가 작을수록 화면 위쪽 = +전압) */
#define TIME_TOP                 14  /* 시간축 영역 상단 테두리 Y */
#define TIME_BOTTOM              114 /* 시간축 영역 하단 경계 Y (높이 100 px) */
#define TIME_CENTER_Y            64  /* 0.00 V 중앙 기준선 Y */

/* Mode 1 빨간색 트리거 커서 이동 한계 및 초기 위치 (-0.46 ~ +0.46 Vpk) */
#define MODE1_TRIG_MIN_Y         (TIME_TOP + 4)      /* y=18 -> +0.46 Vpk */
#define MODE1_TRIG_MAX_Y         (TIME_BOTTOM - 4)   /* y=110 -> -0.46 Vpk */
#define MODE1_TRIG_INIT_Y        TIME_CENTER_Y       /* y=64 ->  0.00 Vpk */

/* Mode 2 빨간색 진폭 임계(LimA) 커서 이동 한계 및 초기 위치 (D1, D2: 0.01 ~ 0.46 Vpk 상반부 제한) */
#define MODE2_LIM_MIN_Y          (TIME_TOP + 4)      /* y=18 -> 0.46 Vpk (상한) */
#define MODE2_LIM_MAX_Y          (TIME_CENTER_Y - 1) /* y=63 -> 0.01 Vpk (하한, 0 V 미만 금지) */
#define MODE2_LIM_INIT_Y         (TIME_CENTER_Y - 25)/* y=39 -> 0.25 Vpk (부팅 초기 임계값) */
#define MODE2_LIM_STEP_PX        5                   /* [+A]/[-A] 1클릭당 5 px = 0.05 Vpk */

/* 청록색 V1 전압 측정 커서 이동 한계 및 초기 위치 (D11) */
#define V1_MIN_Y                 (TIME_TOP + 4)      /* y=18 -> +0.46 Vpk */
#define V1_MAX_Y                 (TIME_BOTTOM - 4)   /* y=110 -> -0.46 Vpk */
#define V1_INIT_Y                40                  /* y=40 -> +0.24 Vpk */

/* 상단(시간축)과 하단(FFT) 사이 흰색 가로 구분선 */
#define DIVIDER_Y                119

/* 하단 주파수축(64-Point FFT) 화면 경계 및 막대 배치 */
#define FFT_TOP                  124 /* FFT 영역 상단 Y */
#define FFT_BOTTOM               228 /* FFT 영역 하단 테두리 Y */
#define FFT_BASELINE             224 /* FFT 막대 바닥선 Y (0 Vpk 기준) */
#define FFT_BINS                 32  /* 표시할 주파수 bin 개수 (0..31 -> 0 Hz ~ 3.875 kHz, 간격 125 Hz) */
#define FFT_BAR_WIDTH            4   /* 막대 1개 가로 두께 (4 px) */
#define FFT_BAR_PITCH            6   /* 막대 간격 (6 px = 두께 4 px + 여백 2 px) */
#define FFT_START_X              25  /* 첫 번째 막대(bin 0 = DC) 시작 X 좌표 */
#define FFT_BAR_MAX_H            85  /* 막대 최대 높이 클리핑 (85 px * 5 mV/px = 0.425 Vpk) */

/* 상단 고정 40자 배너 문자열 (길이 동일하게 유지하여 모드 전환 시 잔상 제거) */
#define BANNER_MODE1             "[MODE1] LINE IN  8kS/s  0.25V/div  FFT64"
#define BANNER_MODE2             "[MODE2] ALERT    8kS/s  0.25V/div  FFT64"

/* ============================================================================
 * [SECTION 04] 구조체, 전역 상태 변수 및 룩업 테이블 (LUT)
 * - ISR과 main() 공유 변수는 volatile 선언, 32-step SINE LUT 및 Q2.14 FFT Twiddle LUT
 * ============================================================================ */

/* 통합 포인터(마우스 + 조이스틱 + KEY0) 현재/이전 상태 구조체 */
typedef struct {
    int x;                 /* 현재 커서 X 좌표 (0 ~ 312) */
    int y;                 /* 현재 커서 Y 좌표 (0 ~ 232) */
    int prev_x;            /* 이전 프레임 커서 X (배경 복원용) */
    int prev_y;            /* 이전 프레임 커서 Y (배경 복원용) */
    uint8_t left_btn;      /* 현재 좌클릭 상태 (KEY0 || PS2_L) */
    uint8_t prev_left_btn; /* 직전 폴링 좌클릭 상태 (클릭 상승 에지 검출용) */
} mouse_state_t;

/* 스코프 커서(청록 V1 / 빨강 트리거·LimA) 상태 구조체 */
typedef struct {
    int v1_cursor_y;       /* 청록색 V1 전압 측정 커서 현재 Y */
    int prev_v1_cursor_y;  /* V1 커서 이전 Y (잔상 지우기용) */
    int trigger_level_y;   /* 현재 활성화된 빨간색 커서 Y (Mode 1=트리거, Mode 2=LimA) */
    int prev_trigger_y;    /* 빨간색 커서 이전 Y (잔상 지우기용) */
    int is_dragging_v1;    /* V1 커서 드래그 중 플래그 (1=드래그) */
    int is_dragging_trig;  /* 빨간색 커서 드래그 중 플래그 (1=드래그) */
} scope_state_t;

/* ---- ISR <-> 메인 루프 실시간 공유 상태 변수 (volatile 필수) ---- */
static volatile uint32_t g_jiffies = 0;                 /* 1 ms마다 timer_isr에서 증가하는 시스템 틱 */
static volatile uint32_t g_adc_total = 0;               /* 누적 수신된 LINE IN 샘플 총 개수 (링버퍼 쓰기 인덱스) */
static volatile int16_t  g_adc_ring[ADC_RING_SIZE];     /* LINE IN 좌채널 PCM 1024-샘플 링버퍼 */
static volatile uint32_t g_adc_irq_count = 0;           /* 디버깅용: ADC 샘플 읽기 횟수 */
static volatile uint32_t g_audio_irq_count = 0;         /* 디버깅용: Audio IRQ6 진입 횟수 */
static volatile uint32_t g_dac_sent = 0;                /* 디버깅용: DAC 샘플 출력 횟수 */

/* 메인 루프 -> audio_isr 제어 전달 변수 */
static volatile int      g_op_mode = OP_MODE_1;         /* 현재 동작 모드 (OP_MODE_1=0, OP_MODE_2=1) */
static volatile uint32_t g_dac_phase_inc = 0;           /* Mode 1 DDS 위상 증가량 (주파수 튜닝 워드) */
static volatile int      g_amp_level = 0;               /* Mode 1 DDS 출력 볼륨 단계 (0..5) */
static volatile int      g_alarm_active = 0;            /* Mode 2 경보 활성 상태 (1이면 1 kHz 경보음 출력) */

/* Monitor Program 디버거/Watch 창에서 바로 확인 가능한 진단 변수들 */
static volatile int      g_codec_ok = 0;                /* WM8731 코덱 초기화 성공 여부 (1=OK, 0=FAIL) */
static volatile int      g_ps2_ok = 0;                  /* PS/2 마우스 감지 성공 여부 (1=JOY+PS2, 0=JOY ONLY) */
static volatile uint32_t g_joystick_x = JOYSTICK_CENTER;/* 최신 조이스틱 X축 ADC 원시값 (0..4095) */
static volatile uint32_t g_joystick_y = JOYSTICK_CENTER;/* 최신 조이스틱 Y축 ADC 원시값 (0..4095) */
static volatile uint32_t g_uart_tx_count = 0;           /* 성공적으로 송신 완료한 LoRa 패킷 총 횟수 */
static volatile uint32_t g_uart_abort_count = 0;        /* 바이트 간 AUX 타임아웃으로 중단된 LoRa 패킷 횟수 */

/* Mode 1 / Mode 2 설정값 및 모드별 빨간 커서 위치 독립 보존 변수 (D1) */
static uint32_t          g_gen_freq_hz = 0;             /* Mode 1 DDS 출력 주파수 (0..3500 Hz) */
static uint32_t          g_lim_freq_hz = LIM_FREQ_INIT_HZ; /* Mode 2 이상 주파수 임계값 LimF (250..3500 Hz) */
static int               g_mode1_trig_y = MODE1_TRIG_INIT_Y; /* Mode 1 트리거 커서 Y 보존 */
static int               g_mode2_lim_y  = MODE2_LIM_INIT_Y;  /* Mode 2 LimA 커서 Y 보존 */

/* Mode 2 2초 경보 홀드, 이상 래치(Latch) 및 최신 계측치 (LoRa 송신용, D7) */
static uint32_t          g_alarm_hold_until = 0;        /* 경보 유지 종료 시각 (g_jiffies 기준) */
static uint8_t           g_latched_flags = 0;           /* 래치된 이상 플래그 (OVER_FREQ | OVER_AMP) */
static uint32_t          g_latched_peak_hz = 0;         /* 래치 구간 내 관측된 최대 Peak 주파수 (Hz) */
static uint32_t          g_latched_mag_mv = 0;          /* 래치 구간 내 관측된 최대 Mag 진폭 (mVpk) */
static uint32_t          g_live_peak_hz = 0;            /* 현재 프레임 실시간 Peak 주파수 (Hz) */
static uint32_t          g_live_mag_mv = 0;             /* 현재 프레임 실시간 Mag 진폭 (mVpk) */

/* LoRa 주기 송신 스케줄러 상태 */
static uint32_t          g_uart_last_tick = 0;          /* 마지막 LoRa 송신 완료 시각 (ms) */
static int               g_uart_tx_pending = 0;         /* 송신 주기 도래 보류 플래그 (AUX==0일 때 대기) */

/* 듀얼 입력 폴링 내부 상태 (ADC 조이스틱 + KEY0 디바운스 + PS/2 3바이트 패킷 조립) */
static uint32_t          g_input_last_tick = 0;         /* 마지막 10 ms 통합 폴링 시각 */
static uint32_t          g_pointer_last_tick = 0;       /* 마지막 20 ms 조이스틱 이동 반영 시각 */
static uint32_t          g_key0_changed_tick = 0;       /* KEY0 입력 변화 감지 시각 (디바운스 기준) */
static uint8_t           g_key0_candidate = 0;          /* KEY0 현재 읽힌 후보 상태 */
static uint8_t           g_key0_pressed = 0;            /* 디바운스 확정된 KEY0 눌림 상태 */
static uint8_t           g_ps2_left_btn = 0;            /* PS/2 마우스 좌클릭 상태 */
static uint8_t           g_ps2_packet[3];               /* PS/2 표준 3바이트 패킷 버퍼 [상태, dX, dY] */
static int               g_ps2_idx = 0;                 /* 현재 수신 중인 PS/2 패킷 인덱스 (0..2) */

static mouse_state_t     g_mouse;                       /* 포인터 상태 인스턴스 */
static scope_state_t     g_scope;                       /* 스코프 커서 상태 인스턴스 */

static uint32_t          g_audio_phase = 0;             /* 32비트 DDS 위상 누적기 (상위 5비트가 LUT 인덱스) */
static uint16_t          g_mouse_bg[8][8];              /* 마우스 커서 아래 원래 픽셀 8x8 백업 버퍼 */
static int               g_old_wave_y[DISPLAY_LEN];     /* 이전 프레임 파형 Y좌표 (부분 지우기 고속화용) */
static int               g_old_fft_h[FFT_BINS];         /* 이전 프레임 FFT 막대 높이 (차분 갱신 고속화용) */

/* 32단계 정수 사인파 룩업 테이블 (진폭: -35 ~ +35, 한 주기 32샘플) */
static const int8_t SINE_LUT[32] = {
      0,   7,  13,  19,  25,  29,  32,  35,
     35,  35,  32,  29,  25,  19,  13,   7,
      0,  -7, -13, -19, -25, -29, -32, -35,
    -35, -35, -32, -29, -25, -19, -13,  -7
};

/* 8x8 마우스 화살표 스프라이트 (0: 투명, 1: 검정 테두리, 2: 흰색 내부) */
static const uint8_t MOUSE_ARROW[8][8] = {
    {1, 0, 0, 0, 0, 0, 0, 0},
    {1, 1, 0, 0, 0, 0, 0, 0},
    {1, 2, 1, 0, 0, 0, 0, 0},
    {1, 2, 2, 1, 0, 0, 0, 0},
    {1, 2, 2, 2, 1, 0, 0, 0},
    {1, 2, 1, 1, 0, 0, 0, 0},
    {1, 1, 0, 1, 1, 0, 0, 0},
    {1, 0, 0, 0, 1, 1, 0, 0}
};

/* 64점 FFT용 부호 있는 Q2.14 고정소수점 회전인자 (Twiddle Factor: 1.0 = 16384 = 2^14)
 * W_COS_Q14[k] = round(16384 * cos(2*pi*k/64)), W_SIN_Q14[k] = round(16384 * sin(2*pi*k/64)) */
static const int16_t W_COS_Q14[32] = {
    16384, 16305, 16069, 15679, 15137, 14449, 13623, 12665,
    11585, 10394, 9102, 7723, 6270, 4756, 3196, 1606,
    0, -1606, -3196, -4756, -6270, -7723, -9102, -10394,
    -11585, -12665, -13623, -14449, -15137, -15679, -16069, -16305
};
static const int16_t W_SIN_Q14[32] = {
    0, 1606, 3196, 4756, 6270, 7723, 9102, 10394,
    11585, 12665, 13623, 14449, 15137, 15679, 16069, 16305,
    16384, 16305, 16069, 15679, 15137, 14449, 13623, 12665,
    11585, 10394, 9102, 7723, 6270, 4756, 3196, 1606
};

/* ============================================================================
 * [SECTION 05] VGA 저수준 그래픽 드라이버 (픽셀, 배경/격자, 텍스트, 마우스, 박스)
 * - 320x240 RGB565 픽셀 버퍼 및 80x60 ASCII 캐릭터 버퍼 직접 제어
 * ============================================================================ */

/* 지정 좌표 (x, y)에 16비트 RGB565 픽셀 1개 그리기 */
static inline void vga_draw_pixel(int x, int y, uint16_t color) {
    if (x >= 0 && x < VGA_WIDTH && y >= 0 && y < VGA_HEIGHT) {
        volatile uint16_t *pixel_addr = (volatile uint16_t *)(VGA_PIXEL_BUF_BASE + ((y << 10) + (x << 1)));
        *pixel_addr = color;
    }
}

/* 지정 좌표 (x, y)의 현재 픽셀 색상 읽기 (마우스 배경 백업용) */
static inline uint16_t vga_get_pixel(int x, int y) {
    if (x >= 0 && x < VGA_WIDTH && y >= 0 && y < VGA_HEIGHT) {
        volatile uint16_t *pixel_addr = (volatile uint16_t *)(VGA_PIXEL_BUF_BASE + ((y << 10) + (x << 1)));
        return *pixel_addr;
    }
    return COLOR_BLACK;
}

/* 좌표 (x, y)의 원래 배경색(테두리/구분선/격자/검정/우측패널)을 계산해 반환 */
static inline uint16_t get_background_color(int x, int y) {
    if (x < WAVE_LEFT || x > WAVE_RIGHT || y < TIME_TOP || y > FFT_BOTTOM) {
        return (x >= 240) ? COLOR_DARK_GRAY : COLOR_BLACK;
    }
    if (y == DIVIDER_Y) return COLOR_WHITE;
    if (y == FFT_BASELINE && x >= WAVE_LEFT && x <= WAVE_RIGHT) return COLOR_WHITE;

    /* 상단 시간축 격자점: 세로 25 px(0.25 V/div), 가로 27 px 간격 */
    if (y >= TIME_TOP && y <= TIME_BOTTOM) {
        if (((y - TIME_TOP) % 25 == 0) && ((x - WAVE_LEFT) % 27 == 0)) {
            return COLOR_GRID_GRAY;
        }
    }
    /* 하단 FFT 격자점: 세로 20 px(0.10 V/div), 가로 36 px 간격 */
    if (y >= FFT_TOP && y <= FFT_BOTTOM) {
        if ((y % 20 == 0) && ((x - FFT_START_X) % 36 == 0)) {
            return COLOR_GRID_GRAY;
        }
    }
    return COLOR_BLACK;
}

/* VGA 문자 버퍼 (col: 0..79, row: 0..59)에 ASCII 문자열 출력 (픽셀 1글자 = 4x4 블록 매핑) */
static void vga_draw_text(int col, int row, const char *str) {
    volatile char *char_buf = (volatile char *)VGA_CHAR_BASE;
    while (*str) {
        if (col >= 0 && col < 80 && row >= 0 && row < 60) {
            *(char_buf + ((row << 7) + col)) = *str;
        }
        col++;
        str++;
    }
}

/* 마우스를 그리기 직전, (x, y) 위치의 8x8 영역 배경 픽셀을 g_mouse_bg에 저장 */
static void vga_save_mouse_bg(int x, int y) {
    for (int r = 0; r < 8; r++) {
        for (int c = 0; c < 8; c++) {
            g_mouse_bg[r][c] = vga_get_pixel(x + c, y + r);
        }
    }
}

/* 이전 마우스 위치 (x, y)의 배경 픽셀을 복원하여 마우스 잔상 제거 */
static void vga_restore_mouse_bg(int x, int y) {
    for (int r = 0; r < 8; r++) {
        for (int c = 0; c < 8; c++) {
            if (MOUSE_ARROW[r][c] != 0) {
                vga_draw_pixel(x + c, y + r, g_mouse_bg[r][c]);
            }
        }
    }
}

/* 현재 마우스 위치 (x, y)에 8x8 화살표 포인터 그리기 */
static void vga_draw_mouse_pointer(int x, int y) {
    for (int r = 0; r < 8; r++) {
        for (int c = 0; c < 8; c++) {
            uint8_t pixel_type = MOUSE_ARROW[r][c];
            if (pixel_type == 1) {
                vga_draw_pixel(x + c, y + r, COLOR_BLACK);
            } else if (pixel_type == 2) {
                vga_draw_pixel(x + c, y + r, COLOR_WHITE);
            }
        }
    }
}

/* 직사각형 외곽 테두리 그리기 (우측 패널 제어 버튼 박스용) */
static void draw_box(int x1, int y1, int x2, int y2, uint16_t color) {
    for (int x = x1; x <= x2; x++) {
        vga_draw_pixel(x, y1, color);
        vga_draw_pixel(x, y2, color);
    }
    for (int y = y1; y <= y2; y++) {
        vga_draw_pixel(x1, y, color);
        vga_draw_pixel(x2, y, color);
    }
}

/* ============================================================================
 * [SECTION 06] 고정소수점 64-Point FFT 엔진 및 전압(Vpk) 환산 함수
 * - Q2.14 Radix-2 DIT FFT (int64_t 중간 곱셈), Alpha-Max + Beta-Min 크기 근사
 * - 시간축 (pcm * 1414) >> 15 및 주파수축 (mag * 1414) >> 20 환산
 * ============================================================================ */

/* 64-Point FFT 입력 재배열용 비트 역순(Bit-Reversal) 스왑 */
static void fft_bit_reverse(int32_t *real, int32_t *imag) {
    int j = 0;
    for (int i = 0; i < 63; i++) {
        if (i < j) {
            int32_t tr = real[i]; real[i] = real[j]; real[j] = tr;
            int32_t ti = imag[i]; imag[i] = imag[j]; imag[j] = ti;
        }
        int k = 32;
        while (k <= j) {
            j -= k;
            k >>= 1;
        }
        j += k;
    }
}

/* Radix-2 In-place 64-Point 고정소수점 FFT (Q2.14 회전인자 사용, 오버플로 방지를 위해 int64_t 중간곱) */
static void fixed_fft_64(int32_t *real, int32_t *imag) {
    fft_bit_reverse(real, imag);
    for (int len = 2; len <= 64; len <<= 1) {
        int half = len >> 1, step = 64 / len;
        for (int i = 0; i < 64; i += len) {
            for (int j = 0; j < half; ++j) {
                int k = j * step;
                int32_t wr = W_COS_Q14[k];
                int32_t wi = W_SIN_Q14[k];
                int32_t xr = real[i + j + half], xi = imag[i + j + half];
                int32_t ur = real[i + j], ui = imag[i + j];
                /* 복소수 곱셈 (xr + j*xi) * (wr - j*wi) 후 Q14 우시프트 */
                int32_t tr = (int32_t)(((int64_t)xr * wr + (int64_t)xi * wi) >> 14);
                int32_t ti = (int32_t)(((int64_t)xi * wr - (int64_t)xr * wi) >> 14);
                real[i + j]        = ur + tr;
                imag[i + j]        = ui + ti;
                real[i + j + half] = ur - tr;
                imag[i + j + half] = ui - ti;
            }
        }
    }
}

/* 개선된 Alpha-Max + Beta-Min 복소수 크기 근사 (sqrt 없이 오차 -2.8% ~ +6.8% 달성) */
static inline uint32_t get_magnitude(int32_t r, int32_t i) {
    uint32_t a = (uint32_t)(r < 0 ? -r : r);
    uint32_t b = (uint32_t)(i < 0 ? -i : i);
    uint32_t hi = (a > b) ? a : b;
    uint32_t lo = (a > b) ? b : a;
    return hi + (lo >> 2) + (lo >> 3);
}

/* 16비트 부호 있는 PCM 샘플 -> 보정된 전압(mVpk, ±1414 mVpk 범위) 변환 */
static inline int32_t pcm_to_mv(int16_t pcm) {
    return ((int32_t)pcm * (int32_t)ADC_FS_MV_PEAK) >> 15;
}

/* 64점 FFT bin 크기 -> 보정된 스펙트럼 피크 전압(mVpk) 변환 */
static inline uint32_t fft_mag_to_mv(uint32_t mag) {
    return (uint32_t)(((uint64_t)mag * ADC_FS_MV_PEAK) >> 20);
}

/* ============================================================================
 * [SECTION 07] 오디오 코어 & WM8731 코덱 드라이버 (IRQ6 실시간 ADC/DAC ISR)
 * - AV Config(0xFF203000) I2C 초기화(R0/R1/R4/R5/R6) 및 8 kS/s FIFO 스트리밍
 * - Mode 1 DDS 정현파 출력 / Mode 2 1 kHz Hi/Lo 경보음 출력
 * ============================================================================ */

/* 오디오 코어 32비트 FIFO 워드 -> 부호 있는 16비트 PCM 변환 (상위 16비트 추출) */
static inline int16_t audio_to_s16(uint32_t word) {
#if AUDIO_CORE_WIDTH == 32
    return (int16_t)(((int32_t)word) >> 16);
#else
    return (int16_t)(word & 0xFFFFu);
#endif
}

/* 부호 있는 16비트 PCM -> 오디오 코어 32비트 FIFO 워드 변환 (상위 16비트로 좌정렬) */
static inline uint32_t audio_from_s16(int16_t s) {
#if AUDIO_CORE_WIDTH == 32
    return (uint32_t)((int32_t)s * 65536);
#else
    return (uint32_t)(uint16_t)s;
#endif
}

/* 오디오 코어 인터럽트 서비스 루틴 (IRQ6: 8 kS/s 실시간 ADC 수집 + DAC 파형 합성) */
static void audio_isr(void) {
    volatile uint32_t *audio = HW_REGS(AUDIO_BASE);
    g_audio_irq_count++;

    /* [1단계] 스테레오 Line-In 입력 FIFO 비우기 (좌채널만 스코프/FFT 링버퍼에 저장)
     * audio[1] (FIFOSPACE): [15:8]=RARC(좌 입력 가능 수), [7:0]=RALC(우 입력 가능 수) */
    uint32_t fs = audio[1];
    uint32_t n_l = (fs >> 8) & 0xFFu;
    uint32_t n_r = fs & 0xFFu;
    uint32_t n = (n_l < n_r) ? n_l : n_r;
    while (n--) {
        int16_t left = audio_to_s16(audio[2]); /* Left Data FIFO 읽기 */
        (void)audio[3];                        /* Right Data FIFO도 반드시 읽어야 IRQ 레벨 해제됨 */
        g_adc_ring[g_adc_total & ADC_RING_MASK] = left;
        g_adc_total++;
        g_adc_irq_count++;
    }

    /* [2단계] 출력 FIFO 채우기 직전에 현재 모드에 맞는 주파수(out_inc)와 볼륨(out_lvl)을 1회만 결정 */
    uint32_t out_inc = 0u;
    int out_lvl = 0;
    if (g_op_mode == OP_MODE_1) {
        /* Mode 1: 사용자가 [+F]/[-F], [+A]/[-A]로 설정한 DDS 함수발생기 파라미터 */
        out_inc = g_dac_phase_inc;
        out_lvl = g_amp_level;
    } else if (g_alarm_active) {
        /* Mode 2 경보 중: 1.00 kHz 고정, 250 ms마다 볼륨 Level 5 <-> Level 1 교대 */
        out_inc = ALARM_PHASE_INC;
        out_lvl = (((g_jiffies / ALARM_MOD_MS) & 1u) == 0u) ? 5 : 1;
    }
    /* (Mode 2 정상 시 out_inc=0, out_lvl=0 -> 완전 무음 출력) */

    /* [3단계] 스테레오 Line-Out 출력 FIFO 채우기 (쓰기 인터럽트 조건 해제)
     * audio[1] (FIFOSPACE): [31:24]=WSLC(좌 빈 공간), [23:16]=WSRC(우 빈 공간) */
    fs = audio[1];
    uint32_t w_l = (fs >> 24) & 0xFFu;
    uint32_t w_r = (fs >> 16) & 0xFFu;
    uint32_t w = (w_l < w_r) ? w_l : w_r;
    while (w--) {
        int16_t s = 0;
        if (out_inc != 0u && out_lvl > 0) {
            g_audio_phase += out_inc;
            uint32_t idx = (g_audio_phase >> 27) & 31u; /* 32비트 위상의 상위 5비트로 32칸 LUT 조회 */
            int val = ((int)SINE_LUT[idx] * out_lvl) / 5;
            s = (int16_t)(val * 850); /* 최대 절댓값 = 35 * 850 = 29,750 (< 32,768 클리핑 없음) */
        }
        uint32_t d = audio_from_s16(s);
        audio[2] = d; /* Left Out */
        audio[3] = d; /* Right Out */
        g_dac_sent++;
    }
}

/* AV Config I2C 코어를 통해 WM8731 코덱 내부 레지스터(7비트 주소, 9비트 값) 1개 쓰기 */
static int codec_write_reg(unsigned reg, unsigned val) {
#if CODEC_CONFIG_MMIO
    volatile uint32_t *cfg = HW_REGS(AV_CONFIG_BASE);
    uint32_t timeout = 1000000u;
    /* STATUS(+1) bit 1 (TRDY: 송신 준비) 대기 */
    while (((cfg[1] & 2u) == 0u) && --timeout) {}
    if (!timeout) return -1;
    cfg[0] = 0u;            /* DEV = 0: 보드 내장 WM8731 오디오 코덱 선택 */
    cfg[2] = reg & 0x7Fu;   /* 7비트 레지스터 주소 */
    cfg[3] = val & 0x1FFu;  /* 9비트 설정 데이터 (쓰기 시 I2C 전송 자동 시작) */
    timeout = 1000000u;
    while (((cfg[1] & 2u) == 0u) && --timeout) {}
    if (!timeout || (cfg[1] & 1u)) return -1; /* bit 0 (ACK): 0이면 정상 응답, 1이면 NACK 에러 */
    return 0;
#else
    (void)reg; (void)val;
    return 0;
#endif
}

/* WM8731 오디오 코덱 초기화 (Line-In 0 dB, DAC 활성, Mic 끄기, FPGA 기본 R7/R8 샘플링 설정 유지) */
static int codec_init(void) {
#if CODEC_CONFIG_MMIO
    /* FPGA AV Config 자동 초기화 완료(bit 8=AIS, bit 1=Ready -> 0x102) 대기 */
    volatile uint32_t *cfg = HW_REGS(AV_CONFIG_BASE);
    uint32_t timeout = 10000000u;
    while (((cfg[1] & 0x102u) != 0x102u) && --timeout) {}
    if (!timeout) return -1;
#endif
    if (codec_write_reg(0, 0x017)) return -1; /* R0: 좌 Line-In 0 dB, 음소거 해제 */
    if (codec_write_reg(1, 0x017)) return -1; /* R1: 우 Line-In 0 dB, 음소거 해제 */
    if (codec_write_reg(4, 0x012)) return -1; /* R4: DAC 선택, Line-In 입력, 바이패스/사이드톤 끔 */
    if (codec_write_reg(5, 0x000)) return -1; /* R5: ADC HPF 켜기(DC 오프셋 제거), DAC 음소거 해제 */
    if (codec_write_reg(6, 0x002)) return -1; /* R6: Mic 전원 끄고 Line-In/ADC/DAC/Out 전원 켬 */
    return 0;
}

/* 오디오 코어 FIFO 초기화 및 송수신 인터럽트 활성화 */
static void audio_init(void) {
    volatile uint32_t *a = HW_REGS(AUDIO_BASE);
    a[0] = 0x0Cu; /* CR=1, CW=1: 입력/출력 FIFO 잔여 데이터 강제 비우기 */
    a[0] = 0x00u; /* 클리어 비트 해제 */
    audio_isr();  /* IRQ 활성화 전에 출력 FIFO를 먼저 채워 초기 언더런 방지 */
    a[0] = 0x03u; /* RE=1, WE=1: 읽기/쓰기 FIFO 인터럽트(IRQ6) 모두 활성화 */
}

/* ============================================================================
 * [SECTION 08] 듀얼 포인터 입력 드라이버 (PS/2 마우스 + ADC 조이스틱 + KEY0 디바운스)
 * - PS/2 타임아웃 초기화(미연결 시 JOY ONLY 폴백), ADC ±512 데드존 4단계 가속, 좌클릭 OR 병합
 * ============================================================================ */

/* PS/2 마우스 Non-blocking 초기화 (FIFO 플러시 -> 0xF4 데이터 보고 활성화 -> 0xFA ACK 확인, D10) */
static void ps2_init(void) {
    volatile uint32_t *ps2 = HW_REGS(PS2_BASE);
    ps2[1] = 0u; /* 폴링 전용: PS/2 인터럽트 비활성화 */

    /* 이전 실행에서 FIFO에 남아있는 잔여 바이트 최대 256개 비우기 (bit 15 = RVALID) */
    for (int n = 0; n < 256; n++) {
        if ((ps2[0] & 0x8000u) == 0u) break;
    }

    g_ps2_idx = 0;
    g_ps2_left_btn = 0;
    g_ps2_ok = 0;

    /* 0xFF 리셋을 생략하고 0xF4(Enable Data Reporting)를 바로 전송해 부팅 지연 제거.
     * 아직 Timer 0 IRQ가 켜지기 전이므로 g_jiffies 대신 유한 루프 카운터로 타임아웃 처리. */
    ps2[0] = 0xF4u;
    uint32_t timeout = PS2_INIT_TIMEOUT;
    while (timeout--) {
        uint32_t reg = ps2[0];
        if (reg & 0x8000u) {
            if ((uint8_t)(reg & 0xFFu) == 0xFAu) { /* 0xFA = 마우스 ACK 응답 */
                g_ps2_ok = 1;
                break;
            }
        }
    }
}

/* ADC 조이스틱(자동 변환 모드) 및 KEY0 폴링 초기화 */
static void joystick_init(void) {
    volatile uint32_t *adc = HW_REGS(JOYSTICK_ADC_BASE);
    volatile uint32_t *keys = HW_REGS(KEY_BASE);
    keys[2] = 0u;   /* KEY 인터럽트 비활성화 (폴링 전용) */
    keys[3] = 0xFu; /* 잔여 에지 캡처 플래그 클리어 */
    adc[1] = 1u;    /* ADC 자동 연속 변환(Auto-update) 켜기 */
    adc[0] = 1u;    /* 첫 변환 시작 트리거 */

    g_mouse.left_btn = 0;
    g_mouse.prev_left_btn = 0;
    g_key0_pressed = 0;
    g_key0_candidate = 0;
    g_input_last_tick = g_jiffies;
    g_pointer_last_tick = g_jiffies;
    g_key0_changed_tick = g_jiffies;
}

/* 조이스틱 12비트 ADC 값(0..4095)을 데드존 적용 4단계 가속 이동량(-4..+4 px)으로 변환 */
static int joystick_axis_step(uint32_t sample) {
    int delta = (int)sample - JOYSTICK_CENTER;
    int magnitude = delta < 0 ? -delta : delta;
    if (magnitude <= JOYSTICK_DEADZONE) return 0; /* 중앙 데드존 이내면 정지 */
    int speed = 1 + (magnitude - JOYSTICK_DEADZONE - 1) / 384;
    if (speed > 4) speed = 4;
    return delta < 0 ? -speed : speed;
}

/* 10 ms 통합 입력 폴링: PS/2 마우스 + ADC 조이스틱 + KEY0 디바운스 -> g_mouse 갱신 */
static int input_poll_pointer(void) {
    uint32_t now = g_jiffies;
    if ((uint32_t)(now - g_input_last_tick) < INPUT_POLL_MS) return 0; /* 10 ms 미만이면 스킵 */
    g_input_last_tick = now;

    int acc_dx = 0;
    int acc_dy = 0;

    /* [1] PS/2 마우스 패킷 드레인 (부팅 시 마우스가 감지된 경우에만 수행) */
    if (g_ps2_ok) {
        volatile uint32_t *ps2 = HW_REGS(PS2_BASE);
        int reads = 0;
        while (reads < PS2_DRAIN_MAX) {
            uint32_t reg_val = ps2[0];
            if ((reg_val & 0x8000u) == 0u) break; /* RVALID==0: FIFO 비었음 */
            reads++;

            uint8_t byte = (uint8_t)(reg_val & 0xFFu);
            /* PS/2 표준 패킷 바이트 0은 항상 bit 3(0x08) == 1이어야 함 -> 틀어지면 자동 재동기화 */
            if (g_ps2_idx == 0 && (byte & 0x08u) == 0u) continue;

            g_ps2_packet[g_ps2_idx++] = byte;
            if (g_ps2_idx >= 3) {
                g_ps2_idx = 0;
                uint8_t status = g_ps2_packet[0];
                g_ps2_left_btn = (uint8_t)(status & 0x01u); /* bit 0=좌클릭, 우클릭(bit 1) 무시(D10) */

                /* 9비트 2의 보수 부호 확장: bit 4=X부호, bit 5=Y부호 */
                int ps2_dx = (status & 0x10u) ? ((int)g_ps2_packet[1] - 256) : (int)g_ps2_packet[1];
                int ps2_dy = (status & 0x20u) ? ((int)g_ps2_packet[2] - 256) : (int)g_ps2_packet[2];

                /* 물리 PS/2 +Y는 위쪽, VGA +Y는 아래쪽이므로 Y 부호 반전 */
                acc_dx += ps2_dx / PS2_MOVE_DIV;
                acc_dy -= ps2_dy / PS2_MOVE_DIV;
            }
        }
    }

    /* [2] ADC 조이스틱 읽기 (10 ms마다 ADC 갱신, 20 ms마다 커서 스텝 합산) */
    volatile uint32_t *adc = HW_REGS(JOYSTICK_ADC_BASE);
    int x_val = (int)(adc[0] & 0xFFFu);
    int y_val = (int)(adc[1] & 0xFFFu);
    g_joystick_x = (uint32_t)x_val;
    g_joystick_y = (uint32_t)y_val;

    if ((uint32_t)(now - g_pointer_last_tick) >= JOYSTICK_MOVE_MS) {
        g_pointer_last_tick = now;
        int joy_dx = joystick_axis_step((uint32_t)x_val);
        int joy_dy = joystick_axis_step((uint32_t)y_val);
        if (JOYSTICK_INVERT_X) joy_dx = -joy_dx;
        if (JOYSTICK_INVERT_Y) joy_dy = -joy_dy;
        acc_dx += joy_dx;
        acc_dy += joy_dy;
    }

    /* [3] 병합된 포인터 좌표를 VGA 화면 내부(0..312, 0..232)로 클램핑 */
    int new_x = g_mouse.x + acc_dx;
    int new_y = g_mouse.y + acc_dy;
    if (new_x < 0) new_x = 0;
    if (new_x > VGA_WIDTH - 8) new_x = VGA_WIDTH - 8;
    if (new_y < 0) new_y = 0;
    if (new_y > VGA_HEIGHT - 8) new_y = VGA_HEIGHT - 8;
    g_mouse.x = new_x;
    g_mouse.y = new_y;

    /* [4] KEY0 독립 20 ms 디바운스 후 PS/2 좌클릭과 논리합(OR) 병합 */
    uint8_t pressed = (uint8_t)(((HW_REGS(KEY_BASE)[0] & 1u) == KEY0_PRESSED_LEVEL) ? 1u : 0u);
    if (pressed != g_key0_candidate) {
        g_key0_candidate = pressed;
        g_key0_changed_tick = now;
    }
    if ((uint32_t)(now - g_key0_changed_tick) >= KEY0_DEBOUNCE_MS &&
        g_key0_pressed != g_key0_candidate) {
        g_key0_pressed = g_key0_candidate;
        vga_draw_text(61, 36, g_key0_pressed ? "KEY0 : DOWN   " : "KEY0 : UP     ");
    }

    g_mouse.left_btn = (uint8_t)(g_key0_pressed || g_ps2_left_btn);
    return 1;
}

/* ============================================================================
 * [SECTION 09] LoRa SW UART TX 저수준 드라이버 (JP1 D0=TX, D1=AUX, Timer 1)
 * - Idle HIGH 선행 출력으로 부팅 글리치 차단, Timer 1 Continuous(868 ticks/bit)
 * - 바이트당 86.8 us만 PIE=0 마스킹 후 바이트 간 PIE=1 복원 및 AUX 확인
 * ============================================================================ */

/* SW UART 하드웨어 초기화: Timer 1 1비트 주기 로드 + JP1 D0=TX(출력, Idle HIGH), D1=AUX(입력) */
static void uart_init(void) {
    volatile uint32_t *timer1 = HW_REGS(TIMER1_BASE);
    volatile uint32_t *jp1    = HW_REGS(JP1_BASE);
    uint32_t period = UART_BIT_TICKS - 1u;

    /* Timer 1 정지 후 1-bit 주기(868 - 1 틱 @ 100 MHz) 미리 적재 (폴링 모드, ITO=0) */
    timer1[1] = 0x8u; /* STOP */
    timer1[0] = 0u;   /* TO(Timeout) 플래그 클리어 */
    timer1[2] = period & 0xFFFFu;
    timer1[3] = period >> 16;

    /* 글리치 방지 GPIO 설정: 출력 방향 설정 전에 먼저 D0=1(UART Idle HIGH) 구동 */
    jp1[0] |= 0x1u;
    jp1[1] = (jp1[1] & ~0x3u) | 0x1u; /* bit 0(D0)=출력(TX), bit 1(D1)=입력(AUX) */

    g_uart_last_tick = g_jiffies;
    g_uart_tx_pending = 0;
}

/* E220 LoRa 모듈 준비 상태 확인 (JP1 D1 = AUX 핀, 1이면 버퍼 여유/송신 가능, 0이면 바쁨) */
static inline int uart_aux_ready(void) {
#if UART_IGNORE_AUX
    return 1;
#else
    return (int)((HW_REGS(JP1_BASE)[0] >> 1) & 1u);
#endif
}

/* 1바이트 SW UART 송신 (10비트 = 86.8 us @ 115200 bps)
 * 이 1바이트 동안만 인터럽트(PIE=0)를 차단하고, Stop 비트 직후 즉시 PIE=1 복원 */
static void uart_tx_byte(uint8_t byte) {
    volatile uint32_t *timer1 = HW_REGS(TIMER1_BASE);
    volatile uint32_t *jp1    = HW_REGS(JP1_BASE);
    uint32_t period = UART_BIT_TICKS - 1u;
    /* 10비트 UART 프레임 조립: bit0=0(Start), bit1..8=Data(LSB 우선), bit9=1(Stop) */
    uint32_t frame  = ((uint32_t)byte << 1) | 0x200u;

    /* 임계구간 진입: status 레지스터 백업 후 PIE=0 */
    uint32_t saved_status = __builtin_rdctl(0);
    __builtin_wrctl(0, saved_status & ~1u);

    uint32_t base_out = jp1[0] & ~0x1u; /* 다른 JP1 핀 출력값 보존 */

    timer1[1] = 0x8u; /* STOP */
    timer1[0] = 0u;   /* TO 클리어 */
    timer1[2] = period & 0xFFFFu;
    timer1[3] = period >> 16;

    /* Start 비트(0) 출력 + Continuous 타이머 시작 (누적 지터 없이 정확히 10비트 간격 유지) */
    jp1[0] = base_out;
    timer1[1] = 0x6u; /* START | CONT (ITO=0) */
    while ((timer1[0] & 1u) == 0u) {}
    timer1[0] = 0u;

    /* Data 8비트(bit 1..8) + Stop 비트(bit 9=1) 순차 송출 */
    for (int bit = 1; bit < 10; bit++) {
        jp1[0] = base_out | ((frame >> bit) & 1u);
        while ((timer1[0] & 1u) == 0u) {}
        timer1[0] = 0u;
    }

    timer1[1] = 0x8u;        /* Timer 1 정지 */
    jp1[0] = base_out | 0x1u; /* 송신 완료 후 라인을 Idle HIGH로 유지 */

    /* 임계구간 탈출: PIE=1 즉시 복원 (대기 중이던 Timer 0 / Audio IRQ 바로 실행) */
    __builtin_wrctl(0, saved_status);
}

/* 바이트 단위 Non-Stop LoRa 패킷 송신 (사전 AUX 확인 + 바이트 간 AUX==1 대기)
 * 반환값:  1 = 전체 패킷 송신 성공
 *          0 = 시작 전 AUX==0 (바쁨 -> 호출자가 pending/래치 유지 후 재시도)
 *         -1 = 패킷 도중 바이트 간 AUX 대기 50 ms 타임아웃 중단 */
static int uart_tx_packet(const char *buf, uint32_t len) {
    if (!uart_aux_ready()) return 0;

    for (uint32_t i = 0; i < len; i++) {
        uart_tx_byte((uint8_t)buf[i]);

        /* 마지막 바이트가 아니라면 PIE=1 상태에서 다음 바이트 전 AUX==1 확인 */
        if (i + 1u < len) {
            if (!uart_aux_ready()) {
                uint32_t wait_start = g_jiffies;
                while (!uart_aux_ready()) {
                    if ((uint32_t)(g_jiffies - wait_start) >= UART_AUX_BYTE_TIMEOUT_MS) {
                        g_uart_abort_count++;
                        return -1;
                    }
                }
            }
        }
    }
    return 1;
}

/* ============================================================================
 * [SECTION 10] 시스템 타이머 드라이버 (Timer 0: 1 ms SysTick, IRQ0) & 통합 ISR
 * - 100 MHz 기준 1 ms 주기 g_jiffies 누적 및 IRQ0/IRQ6 디스패처
 * ============================================================================ */

/* Timer 0를 1 ms 주기 연속 인터럽트(IRQ0) 모드로 초기화 */
static void timer_init(void) {
    volatile uint32_t *timer = HW_REGS(TIMER0_BASE);
    const uint32_t ticks_per_ms = TIMER_CLOCK_HZ / 1000u; /* 100 MHz 기준 100,000 틱 = 1 ms */
    timer[1] = 0x8u; /* STOP */
    timer[0] = 0u;   /* 기존 Timeout 플래그 클리어 */
    timer[2] = (ticks_per_ms - 1u) & 0xFFFFu; /* PERIODL */
    timer[3] = (ticks_per_ms - 1u) >> 16;     /* PERIODH */
    timer[1] = 0x7u; /* START(0x4) | CONT(0x2) | ITO(0x1) */
}

/* Timer 0 인터럽트 서비스 루틴 (1 ms마다 실행) */
static void timer_isr(void) {
    HW_REGS(TIMER0_BASE)[0] = 0u; /* TO 비트를 먼저 0으로 써서 인터럽트 원인 해제 */
    g_jiffies++;
}

/* Nios II 통합 인터럽트 분배기 (SECTION 02 어셈블리에서 호출됨) */
void interrupt_handler(void) {
    uint32_t pending = __builtin_rdctl(4); /* ctl4 = ipending 레지스터 읽기 */
    if (pending & TIMER_IRQ) timer_isr();  /* IRQ0: 1 ms SysTick */
    if (pending & AUDIO_IRQ) audio_isr();  /* IRQ6: 8 kS/s Audio ADC/DAC */
}

/* ============================================================================
 * [SECTION 11] 경량 정수-ASCII 변환 & LoRa 텔레메트리 패킷 조립 / 송신 스케줄러
 * - stdio(sprintf) 미사용 경량 포맷터 및 Mode 1(1s) / Mode 2(2s) 래치 송신 처리
 * ============================================================================ */

/* 문자열 s를 버퍼 p 뒤에 이어 붙이고 새 끝 포인터 반환 */
static char *append_str(char *p, const char *s) {
    while (*s) *p++ = *s++;
    return p;
}

/* 100배 스케일 정수 val100(0..999)을 "X.XX" 형식(0.00..9.99)으로 버퍼 p 뒤에 추가 */
static char *append_fixed_x_xx(char *p, uint32_t val100) {
    if (val100 > 999u) val100 = 999u;
    *p++ = (char)('0' + (val100 / 100u));
    *p++ = '.';
    *p++ = (char)('0' + ((val100 / 10u) % 10u));
    *p++ = (char)('0' + (val100 % 10u));
    return p;
}

/* HUD용 주파수 문자열 생성: "<4글자라벨>: X.XX kHz" (14자 + NUL, 반올림 적용) */
static void fmt_khz_line(char *buf, const char *label4, uint32_t hz) {
    uint32_t khz100 = (hz + 5u) / 10u; /* Hz -> 0.01 kHz 단위 반올림 */
    if (khz100 > 999u) khz100 = 999u;
    buf[0]  = label4[0];
    buf[1]  = label4[1];
    buf[2]  = label4[2];
    buf[3]  = label4[3];
    buf[4]  = ':';
    buf[5]  = ' ';
    buf[6]  = (char)('0' + (khz100 / 100u));
    buf[7]  = '.';
    buf[8]  = (char)('0' + ((khz100 / 10u) % 10u));
    buf[9]  = (char)('0' + (khz100 % 10u));
    buf[10] = ' ';
    buf[11] = 'k';
    buf[12] = 'H';
    buf[13] = 'z';
    buf[14] = '\0';
}

/* HUD용 양수 전압 문자열 생성: "<4글자라벨>: X.XX Vpk" (14자 + NUL, 반올림 적용) */
static void fmt_vpk_line(char *buf, const char *label4, uint32_t mv) {
    uint32_t v100 = (mv + 5u) / 10u; /* mV -> 0.01 V 단위 반올림 */
    if (v100 > 999u) v100 = 999u;
    buf[0]  = label4[0];
    buf[1]  = label4[1];
    buf[2]  = label4[2];
    buf[3]  = label4[3];
    buf[4]  = ':';
    buf[5]  = ' ';
    buf[6]  = (char)('0' + (v100 / 100u));
    buf[7]  = '.';
    buf[8]  = (char)('0' + ((v100 / 10u) % 10u));
    buf[9]  = (char)('0' + (v100 % 10u));
    buf[10] = ' ';
    buf[11] = 'V';
    buf[12] = 'p';
    buf[13] = 'k';
    buf[14] = '\0';
}

/* HUD용 부호 있는 V1 커서 전압 문자열 생성: "V1  : +X.XX Vpk" / "V1  : -X.XX Vpk" (15자 + NUL) */
static void fmt_v1_line(char *buf, int32_t mv) {
    char sign = '+';
    uint32_t abs_mv;
    if (mv < 0) {
        sign = '-';
        abs_mv = (uint32_t)(-mv);
    } else {
        abs_mv = (uint32_t)mv;
    }
    uint32_t v100 = (abs_mv + 5u) / 10u;
    if (v100 > 999u) v100 = 999u;
    buf[0]  = 'V';
    buf[1]  = '1';
    buf[2]  = ' ';
    buf[3]  = ' ';
    buf[4]  = ':';
    buf[5]  = ' ';
    buf[6]  = sign;
    buf[7]  = (char)('0' + (v100 / 100u));
    buf[8]  = '.';
    buf[9]  = (char)('0' + ((v100 / 10u) % 10u));
    buf[10] = (char)('0' + (v100 % 10u));
    buf[11] = ' ';
    buf[12] = 'V';
    buf[13] = 'p';
    buf[14] = 'k';
    buf[15] = '\0';
}

/* 메인 루프 주기 호출: LoRa 송신 주기 확인 -> 패킷 조립 -> AUX 준비 시 송신 및 래치 클리어 */
static void uart_poll_tx(void) {
    uint32_t now = g_jiffies;
    uint32_t period_ms = (g_op_mode == OP_MODE_1) ? UART_PERIOD_MODE1_MS : UART_PERIOD_MODE2_MS;

    /* 전송 주기가 도래하면 송신 대기(pending) 표시 */
    if (!g_uart_tx_pending && (uint32_t)(now - g_uart_last_tick) >= period_ms) {
        g_uart_tx_pending = 1;
    }
    if (!g_uart_tx_pending) return;
    /* Non-blocking AUX 확인: 모듈이 바쁘면 블로킹 없이 즉시 리턴 (pending 및 Mode 2 래치 보존) */
    if (!uart_aux_ready()) return;

    char pkt[96];
    char *p = pkt;
    uint32_t tx_peak_hz;
    uint32_t tx_mag_mv;
    uint8_t  tx_flags = 0u;

    if (g_op_mode == OP_MODE_1) {
        /* Mode 1 패킷: "[MODE1] SRC=LINE IN PEAK=X.XXkHz MAG=X.XXV\r\n" */
        tx_peak_hz = g_live_peak_hz;
        tx_mag_mv  = g_live_mag_mv;
        p = append_str(p, "[MODE1] SRC=LINE IN PEAK=");
        p = append_fixed_x_xx(p, (tx_peak_hz + 5u) / 10u);
        p = append_str(p, "kHz MAG=");
        p = append_fixed_x_xx(p, (tx_mag_mv + 5u) / 10u);
        p = append_str(p, "V\r\n");
    } else {
        tx_flags = g_latched_flags;
        if (tx_flags == 0u) {
            /* Mode 2 정상 패킷: "[MODE2] [OK] SRC=LINE IN PEAK=X.XXkHz MAG=X.XXV\r\n" */
            tx_peak_hz = g_live_peak_hz;
            tx_mag_mv  = g_live_mag_mv;
            p = append_str(p, "[MODE2] [OK] SRC=LINE IN PEAK=");
            p = append_fixed_x_xx(p, (tx_peak_hz + 5u) / 10u);
            p = append_str(p, "kHz MAG=");
            p = append_fixed_x_xx(p, (tx_mag_mv + 5u) / 10u);
            p = append_str(p, "V\r\n");
        } else {
            /* Mode 2 이상 패킷(D7): 래치 구간 내 관측된 최대 PEAK/MAG와 이상 원인 태그 송신 */
            tx_peak_hz = g_latched_peak_hz;
            tx_mag_mv  = g_latched_mag_mv;
            p = append_str(p, "[MODE2] [ALERT!] SRC=LINE IN PEAK=");
            p = append_fixed_x_xx(p, (tx_peak_hz + 5u) / 10u);
            p = append_str(p, "kHz MAG=");
            p = append_fixed_x_xx(p, (tx_mag_mv + 5u) / 10u);
            p = append_str(p, "V ");
            if ((tx_flags & (FLAG_OVER_FREQ | FLAG_OVER_AMP)) ==
                (FLAG_OVER_FREQ | FLAG_OVER_AMP)) {
                p = append_str(p, "OVER_FREQ|OVER_AMP");
            } else if (tx_flags & FLAG_OVER_FREQ) {
                p = append_str(p, "OVER_FREQ");
            } else {
                p = append_str(p, "OVER_AMP");
            }
            p = append_str(p, "\r\n");
        }
    }

    uint32_t len = (uint32_t)(p - pkt);
    int res = uart_tx_packet(pkt, len);
    if (res == 1) {
        /* 전체 패킷 송신이 완전히 성공했을 때만 pending 해제, 기준 시각 갱신, Mode 2 래치 클리어 */
        g_uart_tx_pending = 0;
        g_uart_last_tick  = g_jiffies;
        g_uart_tx_count++;
        if (g_op_mode == OP_MODE_2 && tx_flags != 0u) {
            g_latched_flags   = 0u;
            g_latched_peak_hz = 0u;
            g_latched_mag_mv  = 0u;
        }
    }
}

/* ============================================================================
 * [SECTION 12] 오실로스코프 GUI 초기화, HUD 텍스트 갱신, 모드 전환 및 상호작용
 * - 고정 폭 HUD 문자열 갱신(잔상 방지), 5개 버튼 히트박스 및 커서 드래그 처리
 * ============================================================================ */

/* 모드 전환 시 상단 배너, 우측 패널 헤더, Mode 텍스트를 한 번에 갱신 */
static void update_mode_text(void) {
    if (g_op_mode == OP_MODE_1) {
        vga_draw_text(1,  1,  BANNER_MODE1);
        vga_draw_text(61, 2,  "=== AUDIO GEN ===");
        vga_draw_text(61, 28, "Mode: MODE 1  ");
    } else {
        vga_draw_text(1,  1,  BANNER_MODE2);
        vga_draw_text(61, 2,  "=== ALERT CFG ===");
        vga_draw_text(61, 28, "Mode: MODE 2  ");
    }
}

/* 부팅 시 1회 실행: 화면 전체 배경, 문자 버퍼 클리어, 스코프 테두리, 버튼 박스, 초기 HUD 그리기 */
static void gui_init(void) {
    /* 픽셀 버퍼 배경 채우기 (왼쪽 스코프 x<240: 검정, 우측 패널 x>=240: 진한 회색) */
    for (int y = 0; y < VGA_HEIGHT; y++) {
        for (int x = 0; x < VGA_WIDTH; x++) {
            vga_draw_pixel(x, y, (x >= 240) ? COLOR_DARK_GRAY : COLOR_BLACK);
        }
    }

    /* 이전 디버그 세션의 잔여 문자를 제거하기 위해 80x60 문자 버퍼 전체를 공백으로 초기화 */
    for (int r = 0; r < 60; r++) {
        for (int c = 0; c < 80; c++) {
            *((volatile char *)VGA_CHAR_BASE + ((r << 7) + c)) = ' ';
        }
    }

    /* 스코프 외곽 흰색 테두리 및 시간축/FFT 구분선 */
    for (int x = WAVE_LEFT; x <= WAVE_RIGHT; x++) {
        vga_draw_pixel(x, TIME_TOP, COLOR_WHITE);
        vga_draw_pixel(x, DIVIDER_Y, COLOR_WHITE);
        vga_draw_pixel(x, FFT_BOTTOM, COLOR_WHITE);
    }
    for (int y = TIME_TOP; y <= FFT_BOTTOM; y++) {
        vga_draw_pixel(WAVE_LEFT, y, COLOR_WHITE);
        vga_draw_pixel(WAVE_RIGHT, y, COLOR_WHITE);
    }

    /* 하단 FFT 막대 바닥 기준선 */
    for (int x = WAVE_LEFT + 1; x < WAVE_RIGHT; x++) {
        vga_draw_pixel(x, FFT_BASELINE, COLOR_WHITE);
    }

    /* 우측 상단 제어 버튼 4개 박스 (청록색) */
    draw_box(246, 14, 276, 23, COLOR_CYAN); /* [+F] 버튼 */
    draw_box(284, 14, 314, 23, COLOR_CYAN); /* [-F] 버튼 */
    draw_box(246, 26, 276, 35, COLOR_CYAN); /* [+A] 버튼 */
    draw_box(284, 26, 314, 35, COLOR_CYAN); /* [-A] 버튼 */

    /* 우측 하단 [MODE 1/2] 모드 전환 버튼 박스 */
    draw_box(246, 208, 314, 221, COLOR_CYAN);

    /* 우측 제어 패널 고정 라벨 및 초기값 출력 */
    vga_draw_text(63, 4,  "[+F]");
    vga_draw_text(72, 4,  "[-F]");
    vga_draw_text(63, 7,  "[+A]");
    vga_draw_text(72, 7,  "[-A]");
    vga_draw_text(61, 10, "Freq: 0.00 kHz");
    vga_draw_text(61, 12, "Level: 0/5    ");
    vga_draw_text(61, 15, "=== SPECTRUM ===");
    vga_draw_text(61, 17, "Peak: 0.00 kHz");
    vga_draw_text(61, 19, "Mag : 0.00 Vpk");
    vga_draw_text(61, 21, "Span: 4.00 kHz");
    vga_draw_text(61, 23, "V1  : +0.24 Vpk");
    vga_draw_text(61, 26, "=== STATUS ===");
    vga_draw_text(61, 28, "Mode: MODE 1  ");
    vga_draw_text(61, 30, "State: AUTO   ");
    vga_draw_text(61, 32, g_ps2_ok ? "Input: JOY+PS2 " : "Input: JOY ONLY");
    vga_draw_text(61, 34, g_codec_ok ? "Codec: OK     " : "Codec: ERROR  ");
    vga_draw_text(61, 36, "KEY0 : UP     ");
    vga_draw_text(61, 38, uart_aux_ready() ? "LoRa : READY  " : "LoRa : BUSY   ");
    vga_draw_text(64, 53, "[MODE 1/2]");

    update_mode_text();

    /* 이전 프레임 파형/FFT 기록 버퍼 초기화 */
    for (int i = 0; i < DISPLAY_LEN; i++) {
        g_old_wave_y[i] = TIME_CENTER_Y;
    }
    for (int b = 0; b < FFT_BINS; b++) {
        g_old_fft_h[b] = 0;
    }

    /* 초기 마우스 커서 배경 백업 후 그리기 */
    vga_save_mouse_bg(g_mouse.x, g_mouse.y);
    vga_draw_mouse_pointer(g_mouse.x, g_mouse.y);
}

/* 매 프레임 우측 HUD 수치 갱신 (Mode 1/2 파라미터, Peak, Mag, V1 전압, State, LoRa AUX 상태) */
static void update_hud_text(uint32_t peak_hz, uint32_t time_peak_mv, int triggered) {
    char buf[16];

    if (g_op_mode == OP_MODE_1) {
        /* Mode 1: 함수발생기 주파수/레벨 및 트리거 상태(TRIG/AUTO) 표시 */
        fmt_khz_line(buf, "Freq", g_gen_freq_hz);
        vga_draw_text(61, 10, buf);

        char level_text[] = "Level: 0/5    ";
        level_text[7] = (char)('0' + g_amp_level);
        vga_draw_text(61, 12, level_text);

        vga_draw_text(61, 30, triggered ? "State: TRIG   " : "State: AUTO   ");
    } else {
        /* Mode 2: 이상 감지 임계치(LimF, LimA) 및 경보 상태(OK/ALERT!) 표시 */
        uint32_t limit_mv = (uint32_t)(TIME_CENTER_Y - g_mode2_lim_y) * (uint32_t)TIME_MV_PER_PX;

        fmt_khz_line(buf, "LimF", g_lim_freq_hz);
        vga_draw_text(61, 10, buf);

        fmt_vpk_line(buf, "LimA", limit_mv);
        vga_draw_text(61, 12, buf);

        vga_draw_text(61, 30, g_alarm_active ? "State: ALERT! " : "State: OK     ");
    }

    /* 스펙트럼 피크 주파수(D5 잡음 컷오프 적용) & 시간축 221샘플 최대 진폭 Mag(D4 통일) */
    fmt_khz_line(buf, "Peak", peak_hz);
    vga_draw_text(61, 17, buf);

    fmt_vpk_line(buf, "Mag ", time_peak_mv);
    vga_draw_text(61, 19, buf);

    /* 청록색 V1 커서 실시간 전압 읽기 (D11) */
    int32_t v1_mv = (int32_t)(TIME_CENTER_Y - g_scope.v1_cursor_y) * TIME_MV_PER_PX;
    fmt_v1_line(buf, v1_mv);
    vga_draw_text(61, 23, buf);

    /* E220 LoRa AUX 핀 실시간 상태 표시 */
    vga_draw_text(61, 38, uart_aux_ready() ? "LoRa : READY  " : "LoRa : BUSY   ");
}

/* Mode 1 <-> Mode 2 전환 처리 (D9: 경보/홀드/래치/UART 타이머 리셋, 모드별 빨간 커서 복원) */
static void switch_operating_mode(void) {
    uint32_t now = g_jiffies;
    g_alarm_active     = 0;
    g_alarm_hold_until = now;
    g_latched_flags    = 0u;
    g_latched_peak_hz  = 0u;
    g_latched_mag_mv   = 0u;
    g_uart_last_tick   = now;
    g_uart_tx_pending  = 0;
    g_scope.is_dragging_trig = 0;

    if (g_op_mode == OP_MODE_1) {
        g_op_mode = OP_MODE_2;
        g_scope.trigger_level_y = g_mode2_lim_y; /* 저장해둔 Mode 2 LimA 커서 복원 */
    } else {
        g_op_mode = OP_MODE_1;
        g_scope.trigger_level_y = g_mode1_trig_y; /* 저장해둔 Mode 1 트리거 커서 복원 */
    }
    update_mode_text();
}

/* 버튼 클릭([+F], [-F], [+A], [-A], [MODE 1/2]) 및 커서 드래그(빨강/청록) 상호작용 처리 */
static void handle_gui_interaction(void) {
    /* 좌클릭 상승 에지(안 눌림 -> 눌림) 검출: 버튼 1회 클릭 판정용 */
    int click = (!g_mouse.prev_left_btn && g_mouse.left_btn);

    if (click) {
        /* [+F] 버튼 (x: 246..276, y: 14..23) -> Mode 1: DDS 주파수 증가, Mode 2: LimF 증가 */
        if (g_mouse.x >= 246 && g_mouse.x <= 276 && g_mouse.y >= 14 && g_mouse.y <= 23) {
            if (g_op_mode == OP_MODE_1) {
                if (g_gen_freq_hz + FREQ_STEP_HZ <= GEN_FREQ_MAX_HZ) {
                    g_gen_freq_hz += FREQ_STEP_HZ;
                }
            } else {
                if (g_lim_freq_hz + FREQ_STEP_HZ <= LIM_FREQ_MAX_HZ) {
                    g_lim_freq_hz += FREQ_STEP_HZ;
                }
            }
        }
        /* [-F] 버튼 (x: 284..314, y: 14..23) -> Mode 1: DDS 주파수 감소, Mode 2: LimF 감소 */
        else if (g_mouse.x >= 284 && g_mouse.x <= 314 && g_mouse.y >= 14 && g_mouse.y <= 23) {
            if (g_op_mode == OP_MODE_1) {
                if (g_gen_freq_hz >= FREQ_STEP_HZ) g_gen_freq_hz -= FREQ_STEP_HZ;
                else g_gen_freq_hz = 0u;
            } else {
                if (g_lim_freq_hz >= LIM_FREQ_MIN_HZ + FREQ_STEP_HZ) {
                    g_lim_freq_hz -= FREQ_STEP_HZ;
                } else {
                    g_lim_freq_hz = LIM_FREQ_MIN_HZ;
                }
            }
        }
        /* [+A] 버튼 (x: 246..276, y: 26..35) -> Mode 1: 볼륨 +1, Mode 2: LimA +0.05 Vpk (위로 5 px) */
        else if (g_mouse.x >= 246 && g_mouse.x <= 276 && g_mouse.y >= 26 && g_mouse.y <= 35) {
            if (g_op_mode == OP_MODE_1) {
                if (g_amp_level < 5) g_amp_level++;
            } else {
                /* D2: LimA 임계전압 상승 -> 화면 Y좌표는 위로 감소, 빨간 커서와 동기화 */
                g_mode2_lim_y -= MODE2_LIM_STEP_PX;
                if (g_mode2_lim_y < MODE2_LIM_MIN_Y) g_mode2_lim_y = MODE2_LIM_MIN_Y;
                g_scope.trigger_level_y = g_mode2_lim_y;
            }
        }
        /* [-A] 버튼 (x: 284..314, y: 26..35) -> Mode 1: 볼륨 -1, Mode 2: LimA -0.05 Vpk (아래로 5 px) */
        else if (g_mouse.x >= 284 && g_mouse.x <= 314 && g_mouse.y >= 26 && g_mouse.y <= 35) {
            if (g_op_mode == OP_MODE_1) {
                if (g_amp_level > 0) g_amp_level--;
            } else {
                /* D2: LimA 임계전압 하강 -> 화면 Y좌표는 아래로 증가, 빨간 커서와 동기화 */
                g_mode2_lim_y += MODE2_LIM_STEP_PX;
                if (g_mode2_lim_y > MODE2_LIM_MAX_Y) g_mode2_lim_y = MODE2_LIM_MAX_Y;
                g_scope.trigger_level_y = g_mode2_lim_y;
            }
        }
        /* 우측 하단 [MODE 1/2] 버튼 (x: 246..314, y: 208..221) -> 동작 모드 토글 */
        else if (g_mouse.x >= 246 && g_mouse.x <= 314 &&
                 g_mouse.y >= 208 && g_mouse.y <= 221) {
            switch_operating_mode();
        }
    }

    /* 커서 드래그 처리 (좌클릭 유지 중: 우측 화살표 근처 잡으면 빨간 커서, 파형창 내부 잡으면 청록 V1 커서) */
    if (g_mouse.left_btn) {
        if (!g_scope.is_dragging_v1 && !g_scope.is_dragging_trig) {
            if (g_mouse.x >= WAVE_RIGHT - 12 && g_mouse.x <= WAVE_RIGHT + 12 &&
                g_mouse.y >= g_scope.trigger_level_y - 8 && g_mouse.y <= g_scope.trigger_level_y + 8) {
                g_scope.is_dragging_trig = 1;
            } else if (g_mouse.x >= WAVE_LEFT && g_mouse.x <= WAVE_RIGHT &&
                       g_mouse.y >= g_scope.v1_cursor_y - 6 && g_mouse.y <= g_scope.v1_cursor_y + 6) {
                g_scope.is_dragging_v1 = 1;
            }
        }

        if (g_scope.is_dragging_trig) {
            int ny = g_mouse.y;
            if (g_op_mode == OP_MODE_1) {
                if (ny < MODE1_TRIG_MIN_Y) ny = MODE1_TRIG_MIN_Y;
                if (ny > MODE1_TRIG_MAX_Y) ny = MODE1_TRIG_MAX_Y;
                g_mode1_trig_y = ny;
                g_scope.trigger_level_y = ny;
            } else {
                /* D1: Mode 2 LimA 커서는 상반부(y=18..63, 0.01..0.46 Vpk)로만 제한 */
                if (ny < MODE2_LIM_MIN_Y) ny = MODE2_LIM_MIN_Y;
                if (ny > MODE2_LIM_MAX_Y) ny = MODE2_LIM_MAX_Y;
                g_mode2_lim_y = ny;
                g_scope.trigger_level_y = ny;
            }
        } else if (g_scope.is_dragging_v1) {
            int ny = g_mouse.y;
            if (ny < V1_MIN_Y) ny = V1_MIN_Y;
            if (ny > V1_MAX_Y) ny = V1_MAX_Y;
            g_scope.v1_cursor_y = ny;
        }
    } else {
        /* 버튼에서 손을 떼면 드래그 종료 */
        g_scope.is_dragging_trig = 0;
        g_scope.is_dragging_v1   = 0;
    }

    g_mouse.prev_left_btn = g_mouse.left_btn;
}

/* ============================================================================
 * [SECTION 13] 프레임 렌더링 파이프라인 (30 FPS: 스냅샷 -> 트리거 -> 파형 -> FFT -> 이상감지)
 * - 477샘플 PIE=0 Atomic Snapshot, 15 mV 히스테리시스 트리거, 차분 렌더링 및 Mode 2 경보 판정
 * ============================================================================ */

static void render_frame(uint32_t frame_count) {
    (void)frame_count;
    uint32_t now = g_jiffies;

    /* [1단계] 짧은 임계구간(PIE=0, ~25~35 us) 동안 링버퍼에서 일관된 최신 477샘플 스냅샷 복사 */
    int16_t snap[SNAP_LEN];
    uint32_t saved_status = __builtin_rdctl(0);
    __builtin_wrctl(0, saved_status & ~1u);
    uint32_t total = g_adc_total;
    for (uint32_t j = 0; j < (uint32_t)SNAP_LEN; ++j) {
        uint32_t age = (uint32_t)SNAP_LEN - 1u - j;
        snap[j] = (total > age) ? g_adc_ring[(total - 1u - age) & ADC_RING_MASK] : 0;
    }
    __builtin_wrctl(0, saved_status); /* PIE=1 즉시 복원 */

    /* [2단계] Mode 1 Armed 상승 에지 소프트웨어 트리거 탐색 (D6)
     *         (트리거 실패 시 또는 Mode 2일 때는 기본값 start_idx=256으로 최신 221샘플 출력) */
    int start_idx = TRIG_SEARCH_WIN;
    int triggered = 0;
    if (g_op_mode == OP_MODE_1 && total >= (uint32_t)SNAP_LEN) {
        int32_t trig_mv = (int32_t)(TIME_CENTER_Y - g_mode1_trig_y) * TIME_MV_PER_PX;
        int32_t arm_th  = trig_mv - TRIG_HYST_MV; /* 히스테리시스 하한: 여기 아래로 내려갔다 올라와야 무장 */
        int armed = 0;
        for (int i = 0; i <= TRIG_SEARCH_WIN; ++i) {
            int32_t mv = pcm_to_mv(snap[i]);
            if (!armed) {
                if (mv < arm_th) armed = 1; /* 트리거 무장 완료 */
            } else {
                if (mv >= trig_mv) {        /* 상승 에지 교차 검출! */
                    start_idx = i;
                    triggered = 1;
                    break;
                }
            }
        }
    }

    /* 이전 프레임 마우스 커서 지우기 (파형/커서 덮어쓰기 충돌 방지) */
    vga_restore_mouse_bg(g_mouse.prev_x, g_mouse.prev_y);

    /* [3단계] 위치가 바뀐 청록 V1 커서 및 빨간 트리거/LimA 커서의 이전 점선·화살표 잔상 지우기 */
    if (g_scope.prev_v1_cursor_y != g_scope.v1_cursor_y) {
        for (int x = WAVE_LEFT + 1; x < WAVE_RIGHT; x += 4) {
            vga_draw_pixel(x, g_scope.prev_v1_cursor_y,
                           get_background_color(x, g_scope.prev_v1_cursor_y));
        }
    }
    if (g_scope.prev_trigger_y != g_scope.trigger_level_y) {
        for (int x = WAVE_LEFT + 1; x < WAVE_RIGHT; x += 8) {
            vga_draw_pixel(x, g_scope.prev_trigger_y,
                           get_background_color(x, g_scope.prev_trigger_y));
        }
        for (int dx = 1; dx <= 5; dx++) {
            for (int dy = -3; dy <= 3; dy++) {
                vga_draw_pixel(WAVE_RIGHT + dx, g_scope.prev_trigger_y + dy, COLOR_DARK_GRAY);
            }
        }
    }

    /* [4단계] 시간축 파형 221픽셀 렌더링 (1 px = 10 mVpk, 0.25 V/div) + 통합 진폭 time_peak_mv 산출(D4) */
    uint32_t time_peak_mv = 0u;
    for (int i = 0; i < DISPLAY_LEN; ++i) {
        int x = WAVE_LEFT + i;
        /* 직전 프레임의 이 X열 파형 픽셀 1개만 배경색으로 복원 */
        vga_draw_pixel(x, g_old_wave_y[i], get_background_color(x, g_old_wave_y[i]));

        int32_t sample_mv = pcm_to_mv(snap[start_idx + i]);
        uint32_t abs_mv = (uint32_t)(sample_mv < 0 ? -sample_mv : sample_mv);
        if (abs_mv > time_peak_mv) time_peak_mv = abs_mv;

        /* 전압 -> 화면 Y좌표 변환 및 시간축 창 내부(15..113) 클램핑 */
        int y = TIME_CENTER_Y - (int)(sample_mv / TIME_MV_PER_PX);
        if (y < TIME_TOP + 1) y = TIME_TOP + 1;
        if (y > TIME_BOTTOM - 1) y = TIME_BOTTOM - 1;
        vga_draw_pixel(x, y, COLOR_YELLOW);
        g_old_wave_y[i] = y;
    }

    /* [5단계] 64-Point 고정소수점 FFT 계산 (트리거 오프셋과 무관하게 항상 최신 64샘플 사용) */
    int32_t fft_real[64];
    int32_t fft_imag[64];
    for (int i = 0; i < 64; ++i) {
        fft_real[i] = snap[SNAP_LEN - 64 + i];
        fft_imag[i] = 0;
    }
    fixed_fft_64(fft_real, fft_imag);

    int max_bin = 1;
    uint32_t fft_peak_mv = 0u;

    /* 32개 주파수 bin(0..31) 크기 환산, 최대 피크 탐색(DC bin 0 제외), 초록 막대 차분 렌더링 */
    for (int b = 0; b < FFT_BINS; b++) {
        uint32_t bin_mv = 0u;
        if (total >= 64u) {
            uint32_t mag = get_magnitude(fft_real[b], fft_imag[b]);
            bin_mv = fft_mag_to_mv(mag);
            if (b > 0 && bin_mv > fft_peak_mv) { /* b=0(DC)은 Peak 주파수 탐색에서 제외 */
                fft_peak_mv = bin_mv;
                max_bin = b;
            }
        }

        /* 1 px = 5 mVpk (20 px 격자 = 0.10 V/div), 최대 높이 85 px 클리핑 */
        int new_h = (int)(bin_mv / FFT_MV_PER_PX);
        if (new_h > FFT_BAR_MAX_H) new_h = FFT_BAR_MAX_H;

        int x_pos = FFT_START_X + (b * FFT_BAR_PITCH);

        /* 이전 높이와 달라진 구간만 지우거나 추가로 칠해서 깜빡임 제거 및 고속화 */
        if (g_old_fft_h[b] > new_h) {
            for (int dy = new_h + 1; dy <= g_old_fft_h[b]; dy++) {
                for (int dx = 0; dx < FFT_BAR_WIDTH; dx++) {
                    vga_draw_pixel(x_pos + dx, FFT_BASELINE - dy,
                                   get_background_color(x_pos + dx, FFT_BASELINE - dy));
                }
            }
        } else if (new_h > g_old_fft_h[b]) {
            for (int dy = g_old_fft_h[b] + 1; dy <= new_h; dy++) {
                for (int dx = 0; dx < FFT_BAR_WIDTH; dx++) {
                    vga_draw_pixel(x_pos + dx, FFT_BASELINE - dy, COLOR_GREEN);
                }
            }
        }
        g_old_fft_h[b] = new_h;
    }

    /* [6단계] 잡음 컷오프 적용 Peak Hz(D5) 산출 및 Mode 2 이상 감지 + 2초 홀드 + LoRa 래치 */
    uint32_t peak_hz = 0u;
    if (total >= 64u && fft_peak_mv >= NOISE_CUTOFF_MV) {
        peak_hz = ((uint32_t)max_bin * AUDIO_SAMPLE_RATE) / 64u; /* bin당 125 Hz */
    }
    g_live_peak_hz = peak_hz;
    g_live_mag_mv  = time_peak_mv;

    if (g_op_mode == OP_MODE_2) {
        uint32_t limit_mv = (uint32_t)(TIME_CENTER_Y - g_mode2_lim_y) * (uint32_t)TIME_MV_PER_PX;
        uint8_t frame_flags = 0u;

        /* 이상 조건 1: 유효 신호(>=15 mVpk)이면서 피크 주파수가 LimF 초과 -> OVER_FREQ */
        if (total >= 64u && fft_peak_mv >= NOISE_CUTOFF_MV && peak_hz > g_lim_freq_hz) {
            frame_flags |= FLAG_OVER_FREQ;
        }
        /* 이상 조건 2: 시간축 221샘플 최대 절대 진폭이 LimA 이상 -> OVER_AMP */
        if (total > 0u && time_peak_mv >= limit_mv) {
            frame_flags |= FLAG_OVER_AMP;
        }

        if (frame_flags != 0u) {
            /* 이상 감지 시: 경보 2초 홀드 연장 + 경보 활성화 + 래치 플래그/최대치 보존(D7) */
            g_alarm_hold_until = now + ALARM_HOLD_MS;
            g_alarm_active = 1;
            g_latched_flags |= frame_flags;
            if (peak_hz > g_latched_peak_hz) g_latched_peak_hz = peak_hz;
            if (time_peak_mv > g_latched_mag_mv) g_latched_mag_mv = time_peak_mv;
        } else if (g_alarm_active && (int32_t)(now - g_alarm_hold_until) >= 0) {
            /* 2초 홀드 만료 시 스피커/HUD 경보만 해제 (래치는 LoRa 송신 성공 시까지 유지, D7) */
            g_alarm_active = 0;
        }
    }

    /* [7단계] 우측 HUD 텍스트 수치 갱신 */
    update_hud_text(peak_hz, time_peak_mv, triggered);

    /* [8단계] 청록색 V1 점선 커서 & 빨간색 트리거/LimA 점선 커서 + 우측 삼각 화살표 다시 그리기 */
    for (int x = WAVE_LEFT + 1; x < WAVE_RIGHT; x += 4) {
        vga_draw_pixel(x, g_scope.v1_cursor_y, COLOR_CYAN);
    }
    g_scope.prev_v1_cursor_y = g_scope.v1_cursor_y;

    for (int x = WAVE_LEFT + 1; x < WAVE_RIGHT; x += 8) {
        vga_draw_pixel(x, g_scope.trigger_level_y, COLOR_RED);
    }
    vga_draw_pixel(WAVE_RIGHT + 1, g_scope.trigger_level_y,     COLOR_RED);
    vga_draw_pixel(WAVE_RIGHT + 2, g_scope.trigger_level_y - 1, COLOR_RED);
    vga_draw_pixel(WAVE_RIGHT + 2, g_scope.trigger_level_y + 1, COLOR_RED);
    vga_draw_pixel(WAVE_RIGHT + 3, g_scope.trigger_level_y - 2, COLOR_RED);
    vga_draw_pixel(WAVE_RIGHT + 3, g_scope.trigger_level_y + 2, COLOR_RED);
    g_scope.prev_trigger_y = g_scope.trigger_level_y;

    /* [9단계] 최상위 레이어에 마우스 커서 배경 백업 후 그리기 */
    vga_save_mouse_bg(g_mouse.x, g_mouse.y);
    vga_draw_mouse_pointer(g_mouse.x, g_mouse.y);
    g_mouse.prev_x = g_mouse.x;
    g_mouse.prev_y = g_mouse.y;
}

/* ============================================================================
 * [SECTION 14] 메인 진입점 (main) - 부팅 초기화 시퀀스 및 슈퍼 루프
 * - 주변장치 안전 정지 -> GUI/코덱/포인터/UART/타이머 초기화 -> 10ms/33ms/LoRa 비차단 루프
 * ============================================================================ */
int main(void) {
    /* 주변장치 및 GUI 초기화가 끝날 때까지 CPU 전역 인터럽트(PIE) 및 ienable 완전 차단 */
    __builtin_wrctl(0, 0u);
    __builtin_wrctl(3, 0u);

    /* 마우스 초기 위치: 화면 정중앙 (160, 120) */
    g_mouse.x = 160;
    g_mouse.y = 120;
    g_mouse.prev_x = 160;
    g_mouse.prev_y = 120;

    /* 스코프 커서 초기 위치 설정 */
    g_mode1_trig_y = MODE1_TRIG_INIT_Y;
    g_mode2_lim_y  = MODE2_LIM_INIT_Y;
    g_scope.v1_cursor_y      = V1_INIT_Y;
    g_scope.prev_v1_cursor_y = V1_INIT_Y;
    g_scope.trigger_level_y  = g_mode1_trig_y;
    g_scope.prev_trigger_y   = g_mode1_trig_y;
    g_scope.is_dragging_v1   = 0;
    g_scope.is_dragging_trig = 0;

    /* 부팅 기본 상태 초기화 (D9: Mode 1, Freq=0.00 kHz, Level=0/5, LimF=1.50 kHz) */
    g_op_mode         = OP_MODE_1;
    g_gen_freq_hz     = 0u;
    g_amp_level       = 0;
    g_lim_freq_hz     = LIM_FREQ_INIT_HZ;
    g_alarm_active    = 0;
    g_latched_flags   = 0u;
    g_latched_peak_hz = 0u;
    g_latched_mag_mv  = 0u;
    g_live_peak_hz    = 0u;
    g_live_mag_mv     = 0u;

    /* 이전 디버그 실행에서 켜져 있을 수 있는 타이머/오디오 주변장치 강제 정지 */
    HW_REGS(TIMER0_BASE)[1] = 0x8u;
    HW_REGS(TIMER1_BASE)[1] = 0x8u;
    HW_REGS(AUDIO_BASE)[0]  = 0u;

    /* 주변장치 및 GUI 순차 초기화 */
    g_codec_ok = (codec_init() == 0);
    ps2_init();
    joystick_init();
    uart_init();
    gui_init();

    /* WM8731 코덱 초기화 실패 시 HUD에 "Codec: ERROR"를 띄운 채 안전 정지 */
    if (!g_codec_ok) {
        for (;;) {}
    }

    /* 실시간 인터럽트 소스(Timer 0, Audio Core) 시작 */
    timer_init();
    audio_init();

    /* Nios II 인터럽트 허용: IRQ0(Timer 0) + IRQ6(Audio) 및 전역 PIE=1 활성화 */
    __builtin_wrctl(3, TIMER_IRQ | AUDIO_IRQ);
    __builtin_wrctl(0, 1u);

    uint32_t last_render_tick = g_jiffies;
    uint32_t frame_counter = 0;
    uint32_t prev_gen_freq = 0xFFFFFFFFu;
    g_uart_last_tick = g_jiffies;

    /* 메인 슈퍼 루프 (Non-blocking 폴링 스케줄링) */
    while (1) {
        /* 1) 10 ms 주기로 PS/2 + 조이스틱 + KEY0 폴링 -> 갱신 시 버튼/커서 상호작용 처리 */
        if (input_poll_pointer()) {
            handle_gui_interaction();
        }

        /* 2) Mode 1 DDS 주파수가 변경되었을 때만 64비트 나눗셈으로 위상 증가량 재계산 */
        if (prev_gen_freq != g_gen_freq_hz) {
            prev_gen_freq = g_gen_freq_hz;
            g_dac_phase_inc = (uint32_t)(((uint64_t)g_gen_freq_hz << 32) / AUDIO_SAMPLE_RATE);
        }

        /* 3) 33 ms (~30 FPS)마다 오실로스코프 스냅샷/트리거/파형/FFT/이상감지/HUD 갱신 */
        uint32_t now = g_jiffies;
        if ((uint32_t)(now - last_render_tick) >= 33u) {
            last_render_tick = now;
            render_frame(frame_counter++);
        }

        /* 4) LoRa 주기(Mode 1: 1초, Mode 2: 2초) 도래 및 AUX==1 확인 시 비동기 패킷 송신 */
        uart_poll_tx();
    }
}
