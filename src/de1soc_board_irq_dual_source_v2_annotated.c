/* ============================================================================
 * ============================================================================
 *  DE1-SoC 오실로스코프 & LoRa 원격 이상 감지 시스템 펌웨어 (v2.0 Final 실보드용)
 *  타깃 CPU : Nios II (Intel FPGA Monitor Program, 베어메탈, 8 kS/s 오디오 코어)
 *  구현 기준: C:\mj_term\spec\spec_v2_final.md
 * ============================================================================
 * [시스템 핵심 동작 요약]
 * 1. 단일 LINE IN 입력 (WM8731 0 dB, 풀스케일 보정 상수 ADC_FS_MV_PEAK = 1414 mVpk, 기본 4배율)
 *    - 시간축 파형 : 0.25 V/div (1 px = 10 mVpk, 가시 범위 ±0.49 Vpk, 25 px 격자)
 *    - 64점 FFT   : 0.10 V/div (1 px =  5 mVpk, 최대 높이 85 px = 0.425 Vpk, 20 px 격자)
 *    - 통합 MAG   : 화면 표시 구간 221샘플의 최대 절대 진폭 (HUD Mag, UART MAG, OVER_AMP 1:1 통일)
 * 2. MODE 1 (계측기 + 함수발생기)
 *    - Armed 상태 머신 기반 상승 에지 소프트웨어 트리거 (상태 표시: TRIG / AUTO)
 *    - LINE OUT DDS 사인파 발생기 (0.00 ~ 3.50 kHz, 볼륨 Level 0 ~ 5)
 *    - LoRa SW UART TX 매 1000 ms(1초)마다 송신
 * 3. MODE 2 (원격 이상 감지 + 고저볼륨 경보)
 *    - 이상 조건: OVER_FREQ (Peak > LimF, 잡음 컷오프 >= 15 mVpk) | OVER_AMP (Mag >= LimA)
 *    - 빨간색 커서: 0.01 ~ 0.46 Vpk 범위 제한, [+A]/[-A] 버튼(±0.05 Vpk)과 양방향 동기화
 *    - 2초 경보 유지(Hold) + 1.00 kHz 고저볼륨 교대 경보음 (Level 5 <-> 1, 250 ms 간격)
 *    - 이상 플래그 및 구간 내 최대 PEAK/MAG를 래치(Latch)하여 2000 ms(2초)마다 LoRa 송신 후 클리어
 * 4. 듀얼 포인터 입력 (10 ms 주기 통합 폴링)
 *    - ADC 조이스틱 (ch0 = X, ch1 = Y) + KEY0 (20 ms 디바운스)
 *    - PS/2 마우스 (0xFF200100, Non-blocking 0xF4 초기화, 좌클릭 KEY0 || PS2_L OR 병합)
 * 5. LoRa E220-900T22D SW UART TX (115200 bps 8N1, JP1 D0=TX, D1=AUX, Timer 1 사용)
 *    - 패킷 시작 전 Non-blocking AUX==1 확인 -> 바이트 단위 Non-Stop 송신(바이트 간 AUX==1 대기)
 *    - 바이트당 86.8 us 동안만 PIE=0 차단, 바이트 종료 즉시 PIE=1 복원하여 오디오/타이머 IRQ 무손실 보장
 *
 * [빌드 주의사항]
 *  - Intel FPGA Monitor Program GUI 설정에서 -mno-hw-mul, -mno-hw-div 옵션을 반드시 제거할 것!
 *    (하드웨어 곱셈/나눗셈을 사용해야 오디오 ISR 및 FFT가 실시간 처리 시간 내에 완료됨)
 *
 * ============================================================================
 * [코드 섹션 목차 - Ctrl+F로 "SECTION XX" 검색하여 즉시 이동!]
 * ============================================================================
 *  [SECTION 01] 하드웨어 / 보정 / 타이밍 / 동작 파라미터 상수 (#define)
 *  [SECTION 02] Nios II 리셋 및 예외(인터럽트) 벡터 (인라인 어셈블리)
 *  [SECTION 03] DE1-SoC 메모리 맵(MMIO 주소), RGB565 색상 및 화면 레이아웃 상수
 *  [SECTION 04] 구조체, 전역 상태 변수 및 룩업 테이블 (사인파 LUT / 마우스 / FFT 회전인자)
 *  [SECTION 05] VGA 저수준 그래픽 드라이버 (픽셀, 배경/격자, 텍스트, 마우스, 박스)
 *  [SECTION 06] 고정소수점 64-Point FFT 엔진 및 전압(Vpk) 환산 함수
 *  [SECTION 07] 오디오 코어 & WM8731 코덱 드라이버 (IRQ6 실시간 ADC/DAC ISR)
 *  [SECTION 08] 듀얼 포인터 입력 드라이버 (PS/2 마우스 + ADC 조이스틱 + KEY0 디바운스)
 *  [SECTION 09] LoRa SW UART TX 저수준 드라이버 (JP1 D0=TX, D1=AUX, Timer 1 비트뱅잉)
 *  [SECTION 10] 시스템 타이머 드라이버 (Timer 0: 1 ms SysTick, IRQ0) & 통합 인터럽트 핸들러
 *  [SECTION 11] 경량 정수-ASCII 변환 & LoRa 패킷 조립 / 주기 송신 스케줄러
 *  [SECTION 12] 오실로스코프 GUI 초기화, HUD 텍스트 갱신, 모드 전환 및 버튼/커서 상호작용
 *  [SECTION 13] 프레임 렌더링 파이프라인 (스냅샷 -> 트리거 -> 파형 -> FFT -> 이상감지 -> 커서)
 *  [SECTION 14] 메인 진입점 (main) - 부팅 초기화 시퀀스 및 메인 슈퍼 루프
 *
 * ============================================================================
 * [발표 현장 라이브 수정 예상 문제 퀵 인덱스 - Ctrl+F로 "[예상" 검색!]
 * ============================================================================
 *  01. [+F]/[-F] 주파수 조절 간격(스텝) / 최소·최대 주파수 변경      -> [SECTION 01]
 *  02. 경보음 주파수 / 경보 유지시간(Hold) / 볼륨 깜빡임 속도 변경   -> [SECTION 01]
 *  03. LoRa 전송 주기(1초/2초) / 보레이트(115200->9600) / AUX 무시   -> [SECTION 01], [SECTION 09]
 *  04. 시간축·FFT 세로 배율(V/div) / 1포인트 전압 보정 상수 변경     -> [SECTION 01], [SECTION 06]
 *  05. 잡음 컷오프(15 mV) / 트리거 히스테리시스(15 mV) 변경          -> [SECTION 01]
 *  06. 파형·FFT·커서·배경 색상 변경 / 상단 배너(제목/팀명) 수정      -> [SECTION 03], [SECTION 13]
 *  07. Mode 2 LimA 초기 임계전압 / [+A][-A] 스텝(0.05 V) 변경        -> [SECTION 03]
 *  08. 함수발생기/경보음 파형을 구형파·삼각파·톱니파로 변경          -> [SECTION 04]
 *  09. 경보음 볼륨 패턴(5<->0 비프음) 또는 2음 사이렌(1k<->2k) 변경  -> [SECTION 07]
 *  10. 입력 채널(Left->Right) 변경 / DAC 출력 크기 조절 / 코덱 게인  -> [SECTION 07]
 *  11. 조이스틱 속도·방향 반전·데드존 / PS2 우클릭·KEY1~3 기능 추가  -> [SECTION 01], [SECTION 08]
 *  12. LoRa 패킷 문자열 포맷 수정 / 경보 발생 즉시 송신 / OK 미송신  -> [SECTION 11]
 *  13. Mode 1 최대 볼륨 단계(5단계->9단계) 변경 / HUD 새 항목 추가   -> [SECTION 12]
 *  14. 트리거를 상승 에지 -> 하강 에지로 변경 / Mode 2 트리거 허용   -> [SECTION 13]
 *  15. 이상 감지 조건 변경 (OR -> AND, 초과 -> 이상/미만, 경보 색상) -> [SECTION 13]
 *  16. 부팅 초기 모드(Mode 2 시작)·초기 주파수 / 화면 FPS(33ms) 변경 -> [SECTION 14]
 * ============================================================================
 * ============================================================================ */
#include <stdint.h>

/* ============================================================================
 * [SECTION 01] 하드웨어 / 보정 / 타이밍 / 동작 파라미터 상수 (#define)
 * ============================================================================
 * - 펌웨어 동작의 숫자 상수 대부분이 여기에 모여 있습니다.
 * - 교수님이 "숫자/주기/범위/배율/감도"를 바꾸라고 하면 1순위로 이 섹션을 확인하세요!
 *
 * ★ [예상문제 01-A] "[+F]/[-F] 버튼을 눌렀을 때 주파수가 250 Hz 말고 100 Hz(또는 500 Hz)씩 변하게 해라"
 *   -> 아래 FREQ_STEP_HZ 를 100u 또는 500u 로 수정.
 *      (최대/최소 주파수도 바꾸라고 하면 GEN_FREQ_MAX_HZ, LIM_FREQ_MIN_HZ, LIM_FREQ_MAX_HZ 수정)
 *      (Mode 2 초기 제한 주파수 LimF 기본값을 1.50 kHz -> 2.00 kHz로 바꾸라면 LIM_FREQ_INIT_HZ 를 2000u 로 수정)
 *
 * ★ [예상문제 01-B] "경보음 주파수를 2 kHz로, 경보 유지시간을 5초로, 깜빡임 주기를 0.5초로 바꿔라"
 *   -> ALARM_FREQ_HZ 를 2000u 로 수정 (ALARM_PHASE_INC는 자동 계산됨!)
 *   -> ALARM_HOLD_MS 를 5000u 로 수정 (2초 -> 5초 유지)
 *   -> ALARM_MOD_MS  를 500u  로 수정 (250 ms -> 500 ms마다 볼륨 5 <-> 1 교대)
 *
 * ★ [예상문제 01-C] "LoRa 전송 주기를 Mode 1은 0.5초, Mode 2는 1초로 / 보레이트를 9600 bps로 바꿔라"
 *   -> UART_PERIOD_MODE1_MS 를 500u, UART_PERIOD_MODE2_MS 를 1000u 로 수정
 *   -> UART_BAUD_RATE 를 9600u 로 수정 (UART_BIT_TICKS는 자동 재계산됨!)
 *   -> E220 모듈 없이 테스트하거나 AUX 핀이 고장났다면 UART_IGNORE_AUX 를 1 로 수정
 *
 * ★ [예상문제 01-D] "화면 세로 스케일(배율)을 2배 줄이거나(0.50 V/div) 키워라 / 전압 보정값을 바꿔라"
 *   -> TIME_MV_PER_PX 를 20 으로 바꾸면 1 px = 20 mVpk -> 25 px 격자당 0.50 V/div (표시 범위 ±0.98 Vpk)
 *      (단, 상단 배너 문자열 BANNER_MODE1/2 의 "0.25V/div" 글자도 SECTION 03에서 맞춰주면 깔끔함)
 *   -> FFT_MV_PER_PX 를 10u 로 바꾸면 FFT 막대 1 px = 10 mVpk (세로 절반 축소)
 *   -> 실제 전압계 측정값과 차이가 나면 ADC_FS_MV_PEAK (기본 1414u)를 비례 보정
 *
 * ★ [예상문제 01-E] "작은 노이즈에도 Peak 주파수가 튀는데 잡음 컷오프를 30 mV로 높여라 / 트리거 안정화 폭 변경"
 *   -> NOISE_CUTOFF_MV 를 30u 로 수정 (30 mV 미만일 때 Peak=0.00 kHz 및 OVER_FREQ 무시)
 *   -> TRIG_HYST_MV 를 30 으로 수정 (트리거 히스테리시스 폭 확대)
 *
 * ★ [예상문제 01-F] "조이스틱 X/Y 방향이 반대다 / 데드존이 너무 크다 / PS/2 마우스가 너무 빠르다"
 *   -> JOYSTICK_INVERT_X 또는 JOYSTICK_INVERT_Y 를 1 로 변경
 *   -> JOYSTICK_DEADZONE 을 256 (민감) 또는 700 (둔감) 으로 변경
 *   -> PS2_MOVE_DIV 를 2 로 바꾸면 마우스 이동 속도가 절반으로 줄어듦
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
 * ============================================================================
 * - 베어메탈 Nios II에서 리셋(0x00)과 예외/인터럽트(0x20) 진입점을 직접 정의합니다.
 * - [주의] 현장 발표 중 이 섹션은 절대 임의로 수정하지 마세요! (수정 시 부팅/ISR 즉시 크래시)
 *
 * [교수님 구두 질문 대비 핵심 정리]
 *  Q. 예외 핸들러에서 왜 "subi ea, ea, 4"를 실행하나요?
 *  A. 하드웨어 인터럽트(ipending != 0) 발생 시 Nios II CPU는 복귀 주소(ea)에
 *     "현재 중단된 명령어 주소 + 4"를 저장합니다. 따라서 eret으로 복귀했을 때
 *     중단된 명령어를 빠뜨리지 않고 다시 실행하기 위해 ea에서 4를 빼줍니다.
 *  Q. 왜 r1~r31 레지스터를 스택(sp)에 128바이트만큼 저장하고 복원하나요?
 *  A. C 함수(interrupt_handler)를 호출하면 레지스터 값이 덮어쓰이므로,
 *     메인 루프의 실행 문맥(Context)을 완벽히 보존하기 위해 진입 시 stw, 복귀 시 ldw를 수행합니다.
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
 * ============================================================================
 * - 모든 주변장치 베이스 주소, 16비트 RGB565 색상표, 스코프/FFT 픽셀 좌표가 정의됩니다.
 *
 * ★ [예상문제 03-A] "파형/FFT/커서/버튼 색상을 파란색·보라색·주황색 등으로 바꿔라"
 *   -> RGB565 구성: R(5비트: 15..11) | G(6비트: 10..5) | B(5비트: 4..0)
 *   -> 바로 복붙 가능한 추가 색상 상수 참고:
 *        파랑(BLUE)    = 0x001F    자홍(MAGENTA) = 0xF81F
 *        주황(ORANGE)  = 0xFD20    연두(LIME)    = 0x87E0
 *        하늘(SKY)     = 0x5DFF    보라(PURPLE)  = 0x8010
 *        분홍(PINK)    = 0xF810    밝은회색      = 0xC618
 *   -> 색상 사용 위치:
 *        파형 색(노랑): SECTION 13 render_frame() 내 COLOR_YELLOW
 *        FFT 색(초록) : SECTION 13 render_frame() 내 COLOR_GREEN
 *        커서 색      : SECTION 13 render_frame() 내 COLOR_CYAN(V1), COLOR_RED(트리거/LimA)
 *        버튼 테두리  : SECTION 12 gui_init() 내 draw_box(..., COLOR_CYAN)
 *
 * ★ [예상문제 03-B] "상단 제목 배너에 팀 이름이나 학번을 넣어라"
 *   -> 아래 BANNER_MODE1, BANNER_MODE2 문자열을 수정하세요.
 *   -> [중요] 모드 전환 시 이전 글자 잔상이 남지 않도록 두 문자열 길이를 똑같이(40자 이내, 공백 패딩) 맞추세요!
 *
 * ★ [예상문제 03-C] "Mode 2 LimA 초기 임계전압을 0.25 Vpk -> 0.30 Vpk로, 버튼 증감폭을 0.02 Vpk로 바꿔라"
 *   -> 1 px = TIME_MV_PER_PX (10 mV = 0.01 V) 이므로:
 *      MODE2_LIM_INIT_Y  를 (TIME_CENTER_Y - 30) 으로 수정 (64 - 30 = 34 -> 0.30 Vpk)
 *      MODE2_LIM_STEP_PX 를 2 로 수정 (2 px = 0.02 Vpk)
 *
 * ★ [예상문제 03-D] "청록색 V1 커서 초기 위치를 0.00 V 또는 +0.10 V로 바꿔라"
 *   -> V1_INIT_Y 를 TIME_CENTER_Y (64 -> 0.00 V) 또는 (TIME_CENTER_Y - 10) (54 -> +0.10 V) 로 수정.
 *
 * ★ [예상문제 03-E] "보드 LED(LEDR)나 스위치(SW)를 추가 제어하고 싶다"
 *   -> DE1-SoC Computer 추가 MMIO 주소 참고 (필요시 아래 #define 추가):
 *      LEDR_BASE = 0xFF200000u  (빨간 LED 10개: bit 0..9, 쓰기: HW_REGS(0xFF200000u)[0] = 0x3FFu;)
 *      HEX3_HEX0_BASE = 0xFF200020u (7-세그먼트 HEX0~HEX3)
 *      SW_BASE   = 0xFF200040u  (슬라이드 스위치 SW0~SW9: bit 0..9 읽기)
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
 * ============================================================================
 * - 마우스/커서 상태 구조체, ISR과 메인 루프 간 공유 volatile 변수,
 *   DDS 사인파 테이블(SINE_LUT), 마우스 화살표 비트맵, FFT 회전인자(Q2.14)가 위치합니다.
 *
 * ★ [예상문제 04-A] "함수발생기(또는 경보음) 파형을 사인파 말고 구형파(Square) / 삼각파(Triangle) / 톱니파(Sawtooth)로 바꿔라!"
 *   -> 아래 SINE_LUT[32] 배열의 32개 숫자(-35 ~ +35 범위)만 교체하면 즉시 파형이 바뀝니다!
 *   -> [구형파 예시] 앞 16개는 +35, 뒤 16개는 -35:
 *        35, 35, 35, 35, 35, 35, 35, 35, 35, 35, 35, 35, 35, 35, 35, 35,
 *       -35,-35,-35,-35,-35,-35,-35,-35,-35,-35,-35,-35,-35,-35,-35,-35
 *   -> [삼각파 예시] 0 -> +35 -> 0 -> -35 선형 증감:
 *         0,  4,  9, 13, 18, 22, 26, 31, 35, 31, 26, 22, 18, 13,  9,  4,
 *         0, -4, -9,-13,-18,-22,-26,-31,-35,-31,-26,-22,-18,-13, -9, -4
 *   -> [톱니파 예시] -35 -> +35 단조 증가:
 *       -35,-33,-30,-28,-26,-24,-21,-19,-17,-15,-12,-10, -8, -6, -3, -1,
 *         1,  3,  6,  8, 10, 12, 15, 17, 19, 21, 24, 26, 28, 30, 33, 35
 *   -> (교수님이 "구형파/사인파 전환 기능"을 원하면 배열을 2개 두고 스위치/버튼으로 선택하면 됩니다!)
 *
 * ★ [예상문제 04-B] "전역 변수에 왜 volatile을 붙였나요?" (구두 질문 단골!)
 *   -> g_jiffies, g_adc_ring, g_adc_total 등은 인터럽트 핸들러(ISR)가 백그라운드에서 갱신하고
 *      메인 루프가 읽기 때문에, volatile이 없으면 -O1 최적화 시 컴파일러가 레지스터에 캐싱하여
 *      변경된 값을 영영 못 읽는 버그가 발생합니다.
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
 * ============================================================================
 * - VGA 픽셀 버퍼 주소 공식: BASE + (y * 1024) + (x * 2)  ==  BASE + ((y << 10) + (x << 1))
 * - VGA 문자 버퍼 주소 공식: BASE + (row * 128) + col     ==  BASE + ((row << 7) + col)
 * - 화면 전체를 매번 지우지 않고 get_background_color()로 이전 파형/커서 픽셀만 복원하여
 *   깜빡임 없이 30 FPS를 달성합니다.
 *
 * ★ [예상문제 05-A] "격자(Grid) 간격이나 색상을 바꾸거나, 격자를 실선으로 그려라"
 *   -> get_background_color() 내부를 수정:
 *      시간축 격자: ((y - TIME_TOP) % 25 == 0) && ((x - WAVE_LEFT) % 27 == 0)
 *        - 점선 대신 십자/실선 격자로 바꾸려면 && 를 || 로 변경!
 *        - 격자 색상 변경: COLOR_GRID_GRAY -> COLOR_DARK_GRAY 등
 *      FFT 격자   : (y % 20 == 0) && ((x - FFT_START_X) % 36 == 0)
 *
 * ★ [예상문제 05-B] "마우스 커서 색상을 눈에 띄는 빨간색/노란색으로 바꿔라"
 *   -> vga_draw_mouse_pointer() 내부의 COLOR_WHITE(내부색) / COLOR_BLACK(외곽선) 수정.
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
 * ============================================================================
 * - 부동소수점(float/double) 연산기가 없는 Nios II에서 초고속으로 스펙트럼을 계산하기 위해
 *   Radix-2 DIT 64-Point FFT를 Q2.14 고정소수점 정수로 구현했습니다.
 * - 샘플링 레이트 8000 Hz / 64점 = bin 1개당 주파수 해상도 125 Hz (0 ~ 3.875 kHz).
 *
 * [전압 환산 수식 원리 (교수님 구두 질문 대비)]
 *  1) pcm_to_mv(pcm):
 *     PCM 16비트 풀스케일 = 32768 (= 2^15) -> 1414 mVpk
 *     따라서 mV = (pcm * 1414) >> 15
 *  2) fft_mag_to_mv(mag):
 *     64점 비정규화 DFT에 진폭 A인 정현파를 넣으면 해당 bin 크기 = (N/2)*A = 32*A (= 2^5 * A)
 *     32 * 32768 = 2^5 * 2^15 = 2^20 이므로 mV = (mag * 1414) >> 20
 *
 * ★ [예상문제 06-A] "FFT 복소수 크기(sqrt(r^2+i^2)) 근사식을 다른 계수로 바꿔보라"
 *   -> get_magnitude() 내부:
 *      현재(개선식, 오차 -2.8% ~ +6.8%): hi + (lo >> 2) + (lo >> 3)  (= hi + 0.375 * lo)
 *      단순식(기존식, 오차 최대 +11.8%): hi + (lo >> 1)              (= hi + 0.500 * lo)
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
 * ============================================================================
 * - 오디오 코어는 8000 Hz로 동작하며 입력 FIFO가 75% 차거나 출력 FIFO가 75% 비면 IRQ6을 발생시킵니다.
 * - audio_isr()가 두 가지 일을 동시에 수행합니다:
 *     (1) 입력: Stereo Line-In FIFO 드레인 -> 좌채널(Left) 샘플을 g_adc_ring에 저장
 *     (2) 출력: Mode 1이면 DDS 사인파, Mode 2이면 정상 시 무음 / 경보 시 1 kHz 고저볼륨 경보음 출력
 *
 * ★ [예상문제 07-A] "Mode 2 경보음을 '고저볼륨(5<->1)' 말고 '삐- 삐- 단속 비프음(5<->0)' 또는 '항상 최대음(5)'으로 바꿔라!"
 *   -> audio_isr() 안의 아래 줄 수정:
 *        현재: out_lvl = (((g_jiffies / ALARM_MOD_MS) & 1u) == 0u) ? 5 : 1;
 *        삐-삐- 단속음: out_lvl = (((g_jiffies / ALARM_MOD_MS) & 1u) == 0u) ? 5 : 0;
 *        항상 최대음  : out_lvl = 5;
 *
 * ★ [예상문제 07-B] "Mode 2 경보음을 소방차/구급차처럼 2음 사이렌(1 kHz <-> 2 kHz 교대)으로 바꿔라!"
 *   -> audio_isr() 안의 else if (g_alarm_active) 블록을 아래처럼 수정:
 *        int phase_hi = (((g_jiffies / ALARM_MOD_MS) & 1u) == 0u);
 *        out_inc = phase_hi ? ALARM_PHASE_INC : (ALARM_PHASE_INC * 2u); // 1kHz <-> 2kHz 교대
 *        out_lvl = 5;
 *
 * ★ [예상문제 07-C] "입력 오디오를 Left 채널이 아니라 Right 채널(또는 L+R 평균)로 바꿔라!"
 *   -> audio_isr() 입력 루프 수정:
 *        Right 채널만 사용: (void)audio[2]; int16_t right = audio_to_s16(audio[3]); -> g_adc_ring[...] = right;
 *        L+R 모노 평균    : int16_t l = audio_to_s16(audio[2]); int16_t r = audio_to_s16(audio[3]);
 *                           g_adc_ring[...] = (int16_t)(((int32_t)l + (int32_t)r) >> 1);
 *
 * ★ [예상문제 07-D] "DAC 출력 크기가 너무 크다/작다 (스피커 볼륨 또는 루프백 진폭 조절)"
 *   -> audio_isr() 출력 루프의 `s = (int16_t)(val * 850);` 에서 850을 조절!
 *      (최대 안전값: val 최대가 35이므로 35 * 936 = 32760 미만 유지, 절반으로 줄이려면 425)
 *
 * ★ [예상문제 07-E] "WM8731 코덱 Line-In 게인을 높이거나(예: +6 dB) 마이크(MIC) 입력으로 바꿔라"
 *   -> codec_init() 레지스터 참고:
 *      R0/R1 (Line-In 볼륨): 0x017 = 0 dB (1스텝 = 1.5 dB, 0x01B = +6 dB, 0x01F = +12 dB, 0x013 = -6 dB)
 *      R4 (아날로그 경로)  : 0x012 = Line-In 선택, 0x014 = Mic 선택(부스트 끔), 0x015 = Mic +20 dB 부스트
 *      R6 (전원 관리)      : 0x002 = Mic 끔 / Line-In 켬, 0x001 = Line-In 끔 / Mic 켬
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
 * ============================================================================
 * - PS/2 마우스와 ADC 조이스틱을 인터럽트 없이 메인 루프에서 10 ms 주기로 통합 폴링합니다.
 * - 마우스가 연결되지 않았어도 ps2_init()이 유한 타임아웃으로 빠져나와 조이스틱 단독(JOY ONLY)으로 동작합니다.
 * - 좌클릭은 KEY0(20 ms 디바운스)과 PS/2 좌클릭을 논리합(OR)하여 둘 다 동시에 쓸 수 있습니다.
 *
 * ★ [예상문제 08-A] "조이스틱 커서 이동 속도를 더 빠르게(또는 더 부드럽고 느리게) 바꿔라"
 *   -> joystick_axis_step() 내부:
 *      int speed = 1 + (magnitude - JOYSTICK_DEADZONE - 1) / 384;
 *      if (speed > 4) speed = 4;
 *      - 빠르게: 384 -> 200 으로 줄이고, 최대 속도 4 -> 8 로 증가 (또는 SECTION 01 JOYSTICK_MOVE_MS 20u -> 10u)
 *      - 느리게: 최대 속도 4 -> 2 로 줄이거나 JOYSTICK_MOVE_MS 를 30u 로 증가
 *
 * ★ [예상문제 08-B] "PS/2 마우스 우클릭을 누르면 Mode 1/2가 바로 전환되게(또는 커서를 중앙 초기화하게) 추가해라!"
 *   -> input_poll_pointer()의 PS/2 3바이트 완성 블록에서:
 *      uint8_t right_btn = (uint8_t)((status >> 1) & 0x01u); // bit 1이 우클릭!
 *      이전 우클릭 상태(static uint8_t prev_right = 0;)와 비교해 (!prev_right && right_btn) 일 때
 *      switch_operating_mode(); 를 호출하거나 커서 초기화 코드를 넣으면 됩니다!
 *      (단, switch_operating_mode()가 아래 SECTION 12에 있으므로 위쪽에 프로토타입 선언 필요)
 *
 * ★ [예상문제 08-C] "보드의 KEY1/KEY2/KEY3 물리 푸시버튼으로 모드 전환이나 주파수 조절을 추가해라!"
 *   -> HW_REGS(KEY_BASE)[0] 레지스터:
 *      bit 0 (0x1u) = KEY0 (현재 좌클릭)
 *      bit 1 (0x2u) = KEY1 -> ((HW_REGS(KEY_BASE)[0] >> 1) & 1u) == KEY0_PRESSED_LEVEL
 *      bit 2 (0x4u) = KEY2 -> ((HW_REGS(KEY_BASE)[0] >> 2) & 1u) == KEY0_PRESSED_LEVEL
 *      bit 3 (0x8u) = KEY3 -> ((HW_REGS(KEY_BASE)[0] >> 3) & 1u) == KEY0_PRESSED_LEVEL
 *      input_poll_pointer() 또는 main()에서 KEY1 상승 에지를 검출해 동작을 연결하면 즉시 구현 가능!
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
 * ============================================================================
 * - 하드웨어 UART 대신 JP1 GPIO 핀과 Timer 1 Continuous 폴링을 이용한 115200 bps 8N1 비트뱅잉 송신기입니다.
 * - 핵심 실시간 설계:
 *     1) 글리치 방지: D0 출력 방향을 켜기 전에 먼저 D0=HIGH(UART Idle)를 출력
 *     2) 1바이트(10비트 = 86.8 us) 동안만 PIE=0으로 인터럽트 차단 -> 정밀 비트 타이밍 확보
 *     3) 1바이트가 끝나면 즉시 PIE=1 복원 -> 밀린 Timer 0(1 ms) / Audio IRQ6 처리
 *     4) 다음 바이트 전 E220 AUX==1 확인 -> 단일 LoRa 패킷 무손실 연속 적재
 *
 * ★ [예상문제 09-A] "LoRa 모듈 없이 테스트할 때 AUX가 LOW라 송신이 안 된다!"
 *   -> SECTION 01의 #define UART_IGNORE_AUX 0 을 1 로 바꾸면 uart_aux_ready()가 항상 1 반환!
 *
 * ★ [예상문제 09-B] "JP1 핀 배치를 D0(TX)/D1(AUX)에서 D2(TX)/D3(AUX)로 바꿔라!"
 *   -> 3곳의 비트 마스크만 수정하면 됩니다:
 *      (1) uart_init()      : jp1[0] |= (1u << 2);  jp1[1] = (jp1[1] & ~(3u << 2)) | (1u << 2);
 *      (2) uart_aux_ready() : (HW_REGS(JP1_BASE)[0] >> 3) & 1u
 *      (3) uart_tx_byte()   : base_out = jp1[0] & ~(1u << 2);
 *                             출력: jp1[0] = base_out | (((frame >> bit) & 1u) << 2);
 *                             종료: jp1[0] = base_out | (1u << 2);
 *
 * ★ [예상문제 09-C] "왜 패킷 전체가 아니라 1바이트마다 PIE=0/1을 껐다 켰다 하나요?" (구두 질문 단골!)
 *   -> 패킷이 ~60바이트일 때 전체를 PIE=0으로 막으면 ~5.2 ms 동안 Timer 0(1 ms) 틱을 5번 놓치고
 *      오디오 FIFO도 밀립니다. 1바이트(86.8 us)만 막고 사이에 PIE=1을 열어두면
 *      Timer/Audio 인터럽트 누락이 0%이면서 E220 3바이트 유휴 분할 시간(~260 us)보다 짧아 단일 패킷이 유지됩니다!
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
 * ============================================================================
 * - Timer 0가 매 1 ms마다 IRQ0을 발생시켜 g_jiffies를 1씩 증가시킵니다.
 * - 이 g_jiffies가 입력 폴링(10 ms), 화면 렌더링(33 ms), LoRa 전송 주기(1초/2초),
 *   Mode 2 경보 2초 홀드 및 250 ms 볼륨 교대의 모든 시간 기준이 됩니다.
 *
 * ★ [예상문제 10-A] "인터럽트 우선순위를 오디오(IRQ6)가 타이머(IRQ0)보다 먼저 처리되게 바꿔라"
 *   -> interrupt_handler() 내부의 두 if 문 순서를 바꾸면 됩니다!
 *      (if (pending & AUDIO_IRQ) audio_isr(); 를 위로 이동)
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
 * ============================================================================
 * - <stdio.h>의 sprintf/printf는 코드 크기가 크고 느리며 스택을 많이 쓰므로,
 *   순수 정수 나눗셈 기반의 경량 문자열 포매터(append_*, fmt_*)를 직접 구현했습니다.
 * - uart_poll_tx()는 Mode 1(1초) / Mode 2(2초) 주기로 패킷을 조립해 LoRa로 송신합니다.
 * - Mode 2에서 이상이 한 번이라도 발생하면 래치(g_latched_flags)에 기록되며,
 *   실제로 LoRa 패킷 송신이 성공(res == 1)한 직후에만 래치를 초기화합니다(D7).
 *
 * ★ [예상문제 11-A] "LoRa 전송 패킷 문구를 바꿔라 (예: 팀명/노드ID 추가, LimF/LimA 포함, CSV 형식)"
 *   -> uart_poll_tx() 내부의 append_str() 호출 부분을 수정하세요!
 *      예: "[MODE1] SRC=LINE IN PEAK=" -> "[TEAM3][MODE1] PEAK="
 *      (버퍼 크기는 char pkt[96]; 이므로 총 길이가 95바이트를 넘지 않게 주의!)
 *
 * ★ [예상문제 11-B] "Mode 2에서 경보([ALERT!])가 뜨면 2초 주기를 기다리지 말고 즉시 LoRa로 쏴라!"
 *   -> uart_poll_tx() 상단의 pending 조건을 아래처럼 추가하세요:
 *      if (!g_uart_tx_pending &&
 *          ((uint32_t)(now - g_uart_last_tick) >= period_ms ||
 *           (g_op_mode == OP_MODE_2 && g_latched_flags != 0u))) {
 *          g_uart_tx_pending = 1;
 *      }
 *      (단, 연속 폭주를 막으려면 최소 쿨다운 예: (now - g_uart_last_tick) >= 300u 조건을 같이 걸어주면 안전!)
 *
 * ★ [예상문제 11-C] "Mode 2에서는 정상([OK]) 패킷은 안 보내고 이상([ALERT!])일 때만 보내게 바꿔라!"
 *   -> uart_poll_tx() 안의 `if (tx_flags == 0u)` 블록에서 패킷을 보내는 대신
 *      `g_uart_tx_pending = 0; g_uart_last_tick = now; return;` 으로 바로 리턴하면 됩니다!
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
 * ============================================================================
 * - VGA 화면의 정적 UI(테두리, 버튼 박스, 우측 HUD 라벨)를 그리고,
 *   매 프레임 HUD 수치를 갱신하며, 버튼 클릭과 빨간/청록 커서 드래그를 처리합니다.
 * - [좌표 환산 팁] VGA 픽셀(320x240)과 문자 버퍼(80x60)는 정확히 4:1 비율!
 *   즉, 문자 좌표 (col, row)는 픽셀 좌표 (col*4, row*4) 위치에 그려집니다.
 *
 * ★ [예상문제 12-A] "Mode 1 볼륨 레벨(Level)을 0~5단계가 아니라 0~9단계(또는 0~3단계)로 바꿔라!"
 *   -> 연동되는 3곳을 함께 수정해야 합니다!
 *      (1) 여기 handle_gui_interaction(): `if (g_amp_level < 5)` -> `< 9`
 *      (2) 여기 update_hud_text()       : `"Level: 0/5    "` -> `"Level: 0/9    "` (gui_init 포함)
 *      (3) SECTION 07 audio_isr()       : `(SINE_LUT[idx] * out_lvl) / 5` -> `/ 9`
 *          (주의: Mode 2 경보음의 `out_lvl = ... ? 5 : 1;` 도 9단계에 맞게 9 : 2 등으로 맞추기!)
 *
 * ★ [예상문제 12-B] "우측 HUD에 새 정보(예: Mode 1 트리거 전압값, LoRa 송신 횟수, 이상 원인)를 표시해라!"
 *   -> 우측 패널 row 40 ~ 50 (col 61)이 빈 공간으로 남아 있습니다!
 *      update_hud_text() 끝에 아래처럼 추가하면 바로 뜹니다:
 *      - Mode 1 트리거 전압 표시 예:
 *          int32_t trig_mv = (int32_t)(TIME_CENTER_Y - g_mode1_trig_y) * TIME_MV_PER_PX;
 *          fmt_v1_line(buf, trig_mv); buf[0]='T'; buf[1]='r'; buf[2]='g';
 *          vga_draw_text(61, 41, buf);
 *      - Mode 2 이상 사유(FREQ/AMP) 표시 예:
 *          if (g_op_mode == OP_MODE_2) {
 *              vga_draw_text(61, 41, (g_latched_flags & FLAG_OVER_FREQ) ? "FREQ : OVER   " : "FREQ : OK     ");
 *              vga_draw_text(61, 43, (g_latched_flags & FLAG_OVER_AMP)  ? "AMP  : OVER   " : "AMP  : OK     ");
 *          }
 *
 * ★ [예상문제 12-C] "버튼을 하나 더 추가하거나(예: 커서 리셋 버튼), 버튼 위치/크기를 바꿔라!"
 *   -> gui_init()에서 draw_box(x1, y1, x2, y2, COLOR_CYAN) + vga_draw_text(col, row, "[LABEL]") 추가,
 *      handle_gui_interaction()의 `if (click)` 블록에 똑같은 (x1..x2, y1..y2) 좌표 조건을 else if로 추가!
 *      (빈 공간 추천: x=246..314, y=184..197, 문자 위치 col=64, row=47)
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
 * ============================================================================
 * - 오실로스코프의 핵심 신호처리 및 화면 출력이 9단계 파이프라인으로 순서대로 실행됩니다:
 *     [1] 477샘플 원자적 스냅샷 복사 (PIE=0 ~30 us)
 *     [2] Mode 1 상승 에지 소프트웨어 트리거 탐색 (D6)
 *     [3] 이동한 V1 / 빨간 커서 잔상 지우기
 *     [4] 시간축 파형 221픽셀 그리기 + time_peak_mv(D4 통합 MAG) 산출
 *     [5] 최신 64샘플 고정소수점 FFT 계산 + 32개 막대 차분 렌더링
 *     [6] 잡음 컷오프 Peak Hz(D5) + Mode 2 이상 판정(OVER_FREQ/OVER_AMP) + 2초 홀드 + 래치(D7)
 *     [7] 우측 HUD 텍스트 갱신
 *     [8] 청록 V1 커서 & 빨간 트리거/LimA 커서(+우측 화살표) 다시 그리기
 *     [9] 마우스 커서 배경 저장 및 렌더링
 *
 * ★ [예상문제 13-A] "Mode 1 트리거를 상승 에지(Rising)가 아니라 하강 에지(Falling)로 바꿔라!"
 *   -> 아래 [2단계] 코드에서 딱 3줄만 반대로 바꾸면 됩니다!
 *        (1) int32_t arm_th = trig_mv + TRIG_HYST_MV;   (기존 - 를 + 로)
 *        (2) if (mv > arm_th) armed = 1;                (기존 < 를 > 로: 위에서 먼저 무장)
 *        (3) if (mv <= trig_mv) { ... }                 (기존 >= 를 <= 로: 내려올 때 발동)
 *
 * ★ [예상문제 13-B] "Mode 2에서도 트리거가 걸리게(파형이 멈춰 보이게) 바꿔라!"
 *   -> 아래 [2단계]의 `if (g_op_mode == OP_MODE_1 && total >= (uint32_t)SNAP_LEN)` 에서
 *      `g_op_mode == OP_MODE_1 &&` 를 제거하고, `g_mode1_trig_y` 대신 `g_scope.trigger_level_y` 사용!
 *
 * ★ [예상문제 13-C] "파형/FFT 색상을 바꾸거나, Mode 2 경보 발생 시 파형과 FFT를 빨간색으로 깜빡이게 해라!"
 *   -> [4단계] 파형 그리기: `COLOR_YELLOW` 를 `(g_alarm_active ? COLOR_RED : COLOR_YELLOW)` 로 변경!
 *   -> [5단계] FFT 막대  : `COLOR_GREEN`  을 `(g_alarm_active ? COLOR_RED : COLOR_GREEN)` 으로 변경!
 *      (단, FFT는 차분 렌더링이므로 경보 색 변경 시 높이 변화 없는 막대도 색 바꾸려면 전체 막대 다시 그리기)
 *
 * ★ [예상문제 13-D] "Mode 2 이상 판정 조건을 OR(둘 중 하나)에서 AND(주파수·진폭 둘 다 초과할 때만 경보)로 바꿔라!"
 *   -> [6단계]의 `if (frame_flags != 0u)` 를
 *      `if (frame_flags == (FLAG_OVER_FREQ | FLAG_OVER_AMP))` 로 수정!
 *   -> 만약 "주파수가 LimF 미만(저주파 이상)일 때 경보"로 바꾸라면:
 *      `peak_hz > g_lim_freq_hz` 를 `peak_hz < g_lim_freq_hz` (단, peak_hz > 0u 조건 포함)로 수정!
 *   -> 만약 "진폭이 LimA 초과(>= 말고 >)"로 바꾸라면 `time_peak_mv > limit_mv` 로 수정!
 *
 * ★ [예상문제 13-E] "Mode 2에서 빨간색 LimA 선보다 위로 튄 파형 샘플만 빨간색으로 칠해라!" (단골 응용!)
 *   -> [4단계] 루프에서 `vga_draw_pixel(x, y, COLOR_YELLOW);` 대신:
 *      uint16_t wcol = (g_op_mode == OP_MODE_2 && y <= g_mode2_lim_y) ? COLOR_RED : COLOR_YELLOW;
 *      vga_draw_pixel(x, y, wcol);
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
 * ============================================================================
 * - 부팅 순서가 매우 중요합니다:
 *     1) PIE=0, ienable=0 차단 -> 전역 변수 초기값 설정 -> 이전 디버그 잔여 주변장치 정지
 *     2) 코덱(I2C) -> PS/2(유한 타임아웃) -> 조이스틱/KEY -> SW UART -> VGA GUI 초기화
 *     3) 코덱 실패 시 무한 대기 (오디오 IRQ 오동작 방지)
 *     4) Timer 0(1 ms) -> Audio Core(FIFO 프라이밍 + RE/WE) -> IRQ0|IRQ6 및 PIE=1 일괄 활성화
 *     5) 메인 슈퍼 루프: 입력 폴링(10 ms) -> DDS 주파수 갱신 -> 프레임 렌더링(33 ms) -> LoRa 송신
 *
 * ★ [예상문제 14-A] "부팅하자마자 Mode 2로 시작하게(또는 Mode 1에서 1 kHz / Level 3을 바로 출력하게) 바꿔라!"
 *   -> Mode 2로 시작하려면 main() 초기값에서:
 *        g_op_mode = OP_MODE_2;
 *        g_scope.trigger_level_y = g_mode2_lim_y;
 *        g_scope.prev_trigger_y  = g_mode2_lim_y;
 *   -> Mode 1 부팅 즉시 1.00 kHz / Level 3 출력하려면:
 *        g_gen_freq_hz = 1000u;
 *        g_amp_level   = 3;
 *
 * ★ [예상문제 14-B] "화면 갱신 속도(FPS)를 30 FPS에서 60 FPS(또는 10 FPS)로 바꿔라!"
 *   -> 메인 루프 아래쪽의 `if ((uint32_t)(now - last_render_tick) >= 33u)` 수정:
 *        60 FPS -> 16u (16 ms)
 *        20 FPS -> 50u (50 ms)
 *        10 FPS -> 100u (100 ms)
 *
 * ★ [예상문제 14-C] "Mode 2 경보 발생 시 DE1-SoC 보드의 빨간 LED(LEDR0~9)를 켜지게/깜빡이게 해라!"
 *   -> 메인 루프 while(1) 안에 딱 1줄만 추가하면 됩니다!
 *        HW_REGS(0xFF200000u)[0] = g_alarm_active ? 0x3FFu : 0x000u;
 *      (250 ms마다 깜빡이게 하려면:
 *        HW_REGS(0xFF200000u)[0] = (g_alarm_active && (((g_jiffies / 250u) & 1u) == 0u)) ? 0x3FFu : 0x000u; )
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
