/*
 * DE1-SoC / Intel FPGA Monitor Program v2.0 Final Board Build (Nios II, 8 kS/s).
 * Implements C:\mj_term\spec\spec_v2_final.md:
 *
 * - Single LINE IN input (WM8731 0 dB, ADC_FS_MV_PEAK = 1414 mVpk, 4x default):
 *     Time domain : 0.25 V/div (1 px = 10 mVpk, +/-0.49 Vpk visible)
 *     64-pt FFT   : 0.10 V/div (1 px = 5 mVpk, max 85 px = 0.425 Vpk)
 *     Unified MAG : time-domain 221-sample peak (matches HUD Mag, UART MAG, OVER_AMP)
 * - MODE 1 (Instrument + Function Generator):
 *     Armed rising-edge software trigger (State: TRIG / AUTO)
 *     LINE OUT DDS sine generator (0..3.50 kHz, Level 0..5)
 *     LoRa SW UART TX every 1000 ms
 * - MODE 2 (Remote Anomaly Detector + Alarm):
 *     OVER_FREQ (Peak > LimF, noise-gated >= 15 mVpk) | OVER_AMP (Mag >= LimA)
 *     Red cursor (0.01..0.46 Vpk, synced with [+A]/[-A] +/-0.05 Vpk)
 *     2-second alarm hold + 1.00 kHz alternating Hi/Lo (Level 5 <-> 1 @ 250 ms)
 *     Latched alert flags + latched max PEAK/MAG sent over LoRa every 2000 ms
 * - Dual Pointer Input (10 ms polled):
 *     ADC Joystick (+0 = X, +1 = Y) + KEY0 debounced
 *     PS/2 Mouse (0xFF200100, non-blocking 0xF4 init, OR-merged left click)
 * - LoRa E220-900T22D SW UART TX (115200 bps 8N1 on JP1 D0, AUX on JP1 D1, Timer 1):
 *     Non-blocking pre-packet AUX check + byte-by-byte non-stop TX with inter-byte AUX==1 check
 *     PIE=0 only for 86.8 us per byte, PIE=1 restored between bytes.
 *
 * Build note: Remove -mno-hw-mul and -mno-hw-div in Monitor Program GUI settings.
 */
#include <stdint.h>

/* ============================================================================
 * Hardware & Calibration Configuration
 * ============================================================================ */
#ifndef CODEC_CONFIG_MMIO
#define CODEC_CONFIG_MMIO        1
#endif
#ifndef AUDIO_SAMPLE_RATE
#define AUDIO_SAMPLE_RATE        8000u /* Standard DE1-SoC Computer image */
#endif
#ifndef TIMER_CLOCK_HZ
#define TIMER_CLOCK_HZ           100000000u
#endif
#ifndef UART_TIMER_CLOCK_HZ
#define UART_TIMER_CLOCK_HZ      TIMER_CLOCK_HZ /* Set 50000000u if Timer 1 is 50 MHz */
#endif
#ifndef UART_IGNORE_AUX
#define UART_IGNORE_AUX          0 /* Set 1 for standalone bench test without E220 */
#endif
#ifndef JOYSTICK_INVERT_X
#define JOYSTICK_INVERT_X        0
#endif
#ifndef JOYSTICK_INVERT_Y
#define JOYSTICK_INVERT_Y        0
#endif
#ifndef KEY0_PRESSED_LEVEL
#define KEY0_PRESSED_LEVEL       1u /* DE1-SoC Computer exports ~KEY (pressed == 1) */
#endif
#ifndef PS2_MOVE_DIV
#define PS2_MOVE_DIV             1
#endif
#ifndef ADC_FS_MV_PEAK
#define ADC_FS_MV_PEAK           1414u /* 1-point board calibration constant (mVpk @ FS=32768) */
#endif
#ifndef TIME_MV_PER_PX
#define TIME_MV_PER_PX           5 /* 4x default: 25 px grid = 0.25 V/div */
#endif
#ifndef FFT_MV_PER_PX
#define FFT_MV_PER_PX            5u /* 4x default: 20 px grid = 0.10 V/div */
#endif

#if AUDIO_SAMPLE_RATE != 8000u
#error This v2.0 firmware targets the 8000 Hz DE1-SoC Computer Audio Core.
#endif

#define AUDIO_CORE_WIDTH         32
#define ADC_RING_SIZE            1024u /* power of two */
#define ADC_RING_MASK            (ADC_RING_SIZE - 1u)

#define AUDIO_IRQ                (1u << 6)
#define TIMER_IRQ                (1u << 0)

/* Input polling timings */
#define INPUT_POLL_MS            10u
#define JOYSTICK_MOVE_MS         20u
#define KEY0_DEBOUNCE_MS         20u
#define JOYSTICK_CENTER          2048
#define JOYSTICK_DEADZONE        512
#define PS2_DRAIN_MAX            128
#define PS2_ACK_TIMEOUT          1000000u
#define PS2_BAT_TIMEOUT          10000000u

/* SW UART / E220 LoRa timings */
#define UART_BAUD_RATE           115200u
#define UART_BIT_TICKS           ((UART_TIMER_CLOCK_HZ + (UART_BAUD_RATE / 2u)) / UART_BAUD_RATE)
#define UART_AUX_BYTE_TIMEOUT_MS 50u
#define UART_PERIOD_MODE1_MS     1000u
#define UART_PERIOD_MODE2_MS     2000u

/* Operating modes & Mode 2 alert flags */
#define OP_MODE_1                0
#define OP_MODE_2                1
#define FLAG_OVER_FREQ           (1u << 0)
#define FLAG_OVER_AMP            (1u << 1)

/* DSP, Trigger & Alarm constants */
#define NOISE_CUTOFF_MV          15u
#define TRIG_HYST_MV             15
#define GEN_FREQ_MAX_HZ          3500u
#define LIM_FREQ_MIN_HZ          250u
#define LIM_FREQ_MAX_HZ          3500u
#define LIM_FREQ_INIT_HZ         1500u
#define FREQ_STEP_HZ             250u

#define ALARM_FREQ_HZ            1000u
#define ALARM_PHASE_INC          ((uint32_t)(((uint64_t)ALARM_FREQ_HZ << 32) / AUDIO_SAMPLE_RATE))
#define ALARM_HOLD_MS            2000u
#define ALARM_MOD_MS             250u

/* ============================================================================
 * Reset & Exception Vectors (Nios II bare-metal Monitor Program build)
 * ============================================================================ */
void interrupt_handler(void);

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
 * DE1-SoC Computer Memory Map & Base Addresses (address_map_nios2.h)
 * ============================================================================ */
#define KEY_BASE                 0xFF200050u /* Pushbuttons (KEY0) */
#define JP1_BASE                 0xFF200060u /* Expansion JP1 (D0=TX, D1=AUX) */
#define PS2_BASE                 0xFF200100u /* PS/2 Mouse Controller */
#define TIMER0_BASE              0xFF202000u /* Interval Timer 0 (1 ms SysTick, IRQ0) */
#define TIMER1_BASE              0xFF202020u /* Interval Timer 1 (SW UART bit timer) */
#define AV_CONFIG_BASE           0xFF203000u /* Audio/Video I2C Config (WM8731) */
#define AUDIO_BASE               0xFF203040u /* Audio Core (Line In/Out FIFO, IRQ6) */
#define JOYSTICK_ADC_BASE        0xFF204000u /* 12-bit ADC (ch0=X, ch1=Y) */
#define VGA_PIXEL_BUF_BASE       0x08000000u /* FPGA On-chip Pixel Buffer (320x240) */
#define VGA_CHAR_BASE            0x09000000u /* VGA Character Buffer (80x60) */

#define HW_REGS(base)            ((volatile uint32_t *)(base))

#define VGA_WIDTH                320
#define VGA_HEIGHT               240

/* 16-bit RGB565 Colors */
#define COLOR_BLACK              0x0000
#define COLOR_WHITE              0xFFFF
#define COLOR_YELLOW             0xFFE0
#define COLOR_CYAN               0x07FF
#define COLOR_GREEN              0x07E0
#define COLOR_RED                0xF800
#define COLOR_DARK_GRAY          0x39E7
#define COLOR_GRID_GRAY          0x2104

/* Scope Display Bounds */
#define WAVE_LEFT                15
#define WAVE_RIGHT               235
#define DISPLAY_LEN              (WAVE_RIGHT - WAVE_LEFT + 1) /* 221 samples */
#define TRIG_SEARCH_WIN          256
#define SNAP_LEN                 (TRIG_SEARCH_WIN + DISPLAY_LEN) /* 477 samples */

/* Split-View Layout Boundaries */
#define TIME_TOP                 14
#define TIME_BOTTOM              114
#define TIME_CENTER_Y            64

#define MODE1_TRIG_MIN_Y         (TIME_TOP + 4)      /* 18 -> +0.46 Vpk */
#define MODE1_TRIG_MAX_Y         (TIME_BOTTOM - 4)   /* 110 -> -0.46 Vpk */
#define MODE1_TRIG_INIT_Y        TIME_CENTER_Y       /* 64 -> 0.00 Vpk */

#define MODE2_LIM_MIN_Y          (TIME_TOP + 4)      /* 18 -> 0.46 Vpk */
#define MODE2_LIM_MAX_Y          (TIME_CENTER_Y - 1) /* 63 -> 0.01 Vpk */
#define MODE2_LIM_INIT_Y         (TIME_CENTER_Y - 25)/* 39 -> 0.25 Vpk */
#define MODE2_LIM_STEP_PX        5                   /* 0.05 Vpk per [+A]/[-A] click */

#define V1_MIN_Y                 (TIME_TOP + 4)      /* 18 -> +0.46 Vpk */
#define V1_MAX_Y                 (TIME_BOTTOM - 4)   /* 110 -> -0.46 Vpk */
#define V1_INIT_Y                40                  /* +0.24 Vpk */

#define DIVIDER_Y                119

#define FFT_TOP                  124
#define FFT_BOTTOM               228
#define FFT_BASELINE             224
#define FFT_BINS                 32
#define FFT_BAR_WIDTH            4
#define FFT_BAR_PITCH            6
#define FFT_START_X              25
#define FFT_BAR_MAX_H            85                  /* 85 px * 5 mV/px = 0.425 Vpk */

/* Fixed 40-char top banners (no trailing ghosts on mode switch) */
#define BANNER_MODE1             "[MODE1] LINE IN  8kS/s  0.125V/div  FFT64"
#define BANNER_MODE2             "[MODE2] ALERT    8kS/s  0.125V/div  FFT64"

/* ============================================================================
 * Data Structures
 * ============================================================================ */
typedef struct {
    int x;
    int y;
    int prev_x;
    int prev_y;
    uint8_t left_btn;
    uint8_t prev_left_btn;
} mouse_state_t;

typedef struct {
    int v1_cursor_y;       /* Cyan V1 cursor Y */
    int prev_v1_cursor_y;
    int trigger_level_y;   /* Active red cursor Y (Trigger in Mode 1, LimA in Mode 2) */
    int prev_trigger_y;
    int is_dragging_v1;
    int is_dragging_trig;
} scope_state_t;

/* ============================================================================
 * Global State Variables (spec_v2_final.md §6)
 * ============================================================================ */
static volatile uint32_t g_jiffies = 0;
static volatile uint32_t g_adc_total = 0;
static volatile int16_t  g_adc_ring[ADC_RING_SIZE];
static volatile uint32_t g_adc_irq_count = 0;
static volatile uint32_t g_audio_irq_count = 0;
static volatile uint32_t g_dac_sent = 0;

/* Shared main <-> audio_isr control state */
static volatile int      g_op_mode = OP_MODE_1;
static volatile uint32_t g_dac_phase_inc = 0;
static volatile int      g_amp_level = 0;         /* Mode 1 DDS level: 0..5 */
static volatile int      g_alarm_active = 0;      /* Mode 2 alarm sound/state active */

/* Diagnostics inspectable from Monitor Program */
static volatile int      g_codec_ok = 0;
static volatile int      g_ps2_ok = 0;
static volatile uint32_t g_joystick_x = JOYSTICK_CENTER;
static volatile uint32_t g_joystick_y = JOYSTICK_CENTER;
static volatile uint32_t g_uart_tx_count = 0;
static volatile uint32_t g_uart_abort_count = 0;

/* Mode 1 / Mode 2 parameters & cursor persistence */
static uint32_t          g_gen_freq_hz = 0;
static uint32_t          g_lim_freq_hz = LIM_FREQ_INIT_HZ;
static int               g_mode1_trig_y = MODE1_TRIG_INIT_Y;
static int               g_mode2_lim_y  = MODE2_LIM_INIT_Y;

/* Mode 2 hold, latch & latest measurements for LoRa telemetry */
static uint32_t          g_alarm_hold_until = 0;
static uint8_t           g_latched_flags = 0;
static uint32_t          g_latched_peak_hz = 0;
static uint32_t          g_latched_mag_mv = 0;
static uint32_t          g_live_peak_hz = 0;
static uint32_t          g_live_mag_mv = 0;

/* LoRa periodic scheduler */
static uint32_t          g_uart_last_tick = 0;
static int               g_uart_tx_pending = 0;

/* Dual-input polling state (ADC joystick + KEY0 + PS/2 mouse) */
static uint32_t          g_input_last_tick = 0;
static uint32_t          g_pointer_last_tick = 0;
static uint32_t          g_key0_changed_tick = 0;
static uint8_t           g_key0_candidate = 0;
static uint8_t           g_key0_pressed = 0;
static uint8_t           g_ps2_left_btn = 0;
static uint8_t           g_ps2_packet[3];
static int               g_ps2_idx = 0;

static mouse_state_t     g_mouse;
static scope_state_t     g_scope;

static uint32_t          g_audio_phase = 0;
static uint16_t          g_mouse_bg[8][8];
static int               g_old_wave_y[DISPLAY_LEN];
static int               g_old_fft_h[FFT_BINS];

/* 32-step Integer Sine Lookup Table (Amp: +/-35) */
static const int8_t SINE_LUT[32] = {
      0,   7,  13,  19,  25,  29,  32,  35,
     35,  35,  32,  29,  25,  19,  13,   7,
      0,  -7, -13, -19, -25, -29, -32, -35,
    -35, -35, -32, -29, -25, -19, -13,  -7
};

/* 8x8 Mouse Arrow Cursor */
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

/* Signed Q2.14 twiddle values: +/-1 is exactly representable. */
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
 * VGA Low-Level Driver
 * ============================================================================ */
static inline void vga_draw_pixel(int x, int y, uint16_t color) {
    if (x >= 0 && x < VGA_WIDTH && y >= 0 && y < VGA_HEIGHT) {
        volatile uint16_t *pixel_addr = (volatile uint16_t *)(VGA_PIXEL_BUF_BASE + ((y << 10) + (x << 1)));
        *pixel_addr = color;
    }
}

static inline uint16_t vga_get_pixel(int x, int y) {
    if (x >= 0 && x < VGA_WIDTH && y >= 0 && y < VGA_HEIGHT) {
        volatile uint16_t *pixel_addr = (volatile uint16_t *)(VGA_PIXEL_BUF_BASE + ((y << 10) + (x << 1)));
        return *pixel_addr;
    }
    return COLOR_BLACK;
}

static inline uint16_t get_background_color(int x, int y) {
    if (x < WAVE_LEFT || x > WAVE_RIGHT || y < TIME_TOP || y > FFT_BOTTOM) {
        return (x >= 240) ? COLOR_DARK_GRAY : COLOR_BLACK;
    }
    if (y == DIVIDER_Y) return COLOR_WHITE;
    if (y == FFT_BASELINE && x >= WAVE_LEFT && x <= WAVE_RIGHT) return COLOR_WHITE;

    if (y >= TIME_TOP && y <= TIME_BOTTOM) {
        if (((y - TIME_TOP) % 25 == 0) && ((x - WAVE_LEFT) % 27 == 0)) {
            return COLOR_GRID_GRAY;
        }
    }
    if (y >= FFT_TOP && y <= FFT_BOTTOM) {
        if ((y % 20 == 0) && ((x - FFT_START_X) % 36 == 0)) {
            return COLOR_GRID_GRAY;
        }
    }
    return COLOR_BLACK;
}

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

static void vga_save_mouse_bg(int x, int y) {
    for (int r = 0; r < 8; r++) {
        for (int c = 0; c < 8; c++) {
            g_mouse_bg[r][c] = vga_get_pixel(x + c, y + r);
        }
    }
}

static void vga_restore_mouse_bg(int x, int y) {
    for (int r = 0; r < 8; r++) {
        for (int c = 0; c < 8; c++) {
            if (MOUSE_ARROW[r][c] != 0) {
                vga_draw_pixel(x + c, y + r, g_mouse_bg[r][c]);
            }
        }
    }
}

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
 * Fixed-Point 64-Point FFT Engine & Calibrated Vpk Helpers
 * ============================================================================ */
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

/* Improved alpha-max + beta-min magnitude approximation (-2.8% .. +6.8%). */
static inline uint32_t get_magnitude(int32_t r, int32_t i) {
    uint32_t a = (uint32_t)(r < 0 ? -r : r);
    uint32_t b = (uint32_t)(i < 0 ? -i : i);
    uint32_t hi = (a > b) ? a : b;
    uint32_t lo = (a > b) ? b : a;
    return hi + (lo >> 2) + (lo >> 3);
}

static inline int32_t pcm_to_mv(int16_t pcm) {
    return ((int32_t)pcm * (int32_t)ADC_FS_MV_PEAK) >> 15;
}

static inline uint32_t fft_mag_to_mv(uint32_t mag) {
    return (uint32_t)(((uint64_t)mag * ADC_FS_MV_PEAK) >> 20);
}

/* ============================================================================
 * Audio Core & WM8731 Codec Driver (IRQ6)
 * ============================================================================ */
static inline int16_t audio_to_s16(uint32_t word) {
#if AUDIO_CORE_WIDTH == 32
    return (int16_t)(((int32_t)word) >> 16);
#else
    return (int16_t)(word & 0xFFFFu);
#endif
}

static inline uint32_t audio_from_s16(int16_t s) {
#if AUDIO_CORE_WIDTH == 32
    return (uint32_t)((int32_t)s * 65536);
#else
    return (uint32_t)(uint16_t)s;
#endif
}

static void audio_isr(void) {
    volatile uint32_t *audio = HW_REGS(AUDIO_BASE);
    g_audio_irq_count++;

    /* Drain stereo Line-In FIFOs; retain left channel for scope/FFT. */
    uint32_t fs = audio[1];
    uint32_t n_l = (fs >> 8) & 0xFFu;
    uint32_t n_r = fs & 0xFFu;
    uint32_t n = (n_l < n_r) ? n_l : n_r;
    while (n--) {
        int16_t left = audio_to_s16(audio[2]);
        (void)audio[3]; /* Right channel must also be drained. */
        g_adc_ring[g_adc_total & ADC_RING_MASK] = left;
        g_adc_total++;
        g_adc_irq_count++;
    }

    /* Resolve Line-Out parameters once before refilling output FIFOs. */
    uint32_t out_inc = 0u;
    int out_lvl = 0;
    if (g_op_mode == OP_MODE_1) {
        out_inc = g_dac_phase_inc;
        out_lvl = g_amp_level;
    } else if (g_alarm_active) {
        out_inc = ALARM_PHASE_INC;
        out_lvl = (((g_jiffies / ALARM_MOD_MS) & 1u) == 0u) ? 5 : 1;
    }

    /* Refill paired output FIFOs to clear write IRQ level. */
    fs = audio[1];
    uint32_t w_l = (fs >> 24) & 0xFFu;
    uint32_t w_r = (fs >> 16) & 0xFFu;
    uint32_t w = (w_l < w_r) ? w_l : w_r;
    while (w--) {
        int16_t s = 0;
        if (out_inc != 0u && out_lvl > 0) {
            g_audio_phase += out_inc;
            uint32_t idx = (g_audio_phase >> 27) & 31u;
            int val = ((int)SINE_LUT[idx] * out_lvl) / 5;
            s = (int16_t)(val * 850); /* abs max = 29,750 < 32,768 */
        }
        uint32_t d = audio_from_s16(s);
        audio[2] = d;
        audio[3] = d;
        g_dac_sent++;
    }
}

static int codec_write_reg(unsigned reg, unsigned val) {
#if CODEC_CONFIG_MMIO
    volatile uint32_t *cfg = HW_REGS(AV_CONFIG_BASE);
    uint32_t timeout = 1000000u;
    while (((cfg[1] & 2u) == 0u) && --timeout) {}
    if (!timeout) return -1;
    cfg[0] = 0u;            /* DEV = 0: on-board WM8731 audio codec */
    cfg[2] = reg & 0x7Fu;   /* 7-bit register address */
    cfg[3] = val & 0x1FFu;  /* 9-bit register payload */
    timeout = 1000000u;
    while (((cfg[1] & 2u) == 0u) && --timeout) {}
    if (!timeout || (cfg[1] & 1u)) return -1; /* ACK=0 means success */
    return 0;
#else
    (void)reg; (void)val;
    return 0;
#endif
}

static int codec_init(void) {
#if CODEC_CONFIG_MMIO
    /* Wait until Audio/Video auto-init completes (AIS + ready in STATUS +4).
     * Preserve R7/R8 configured by the FPGA image. */
    volatile uint32_t *cfg = HW_REGS(AV_CONFIG_BASE);
    uint32_t timeout = 10000000u;
    while (((cfg[1] & 0x102u) != 0x102u) && --timeout) {}
    if (!timeout) return -1;
#endif
    if (codec_write_reg(0, 0x017)) return -1; /* Left Line-In 0 dB */
    if (codec_write_reg(1, 0x017)) return -1; /* Right Line-In 0 dB */
    if (codec_write_reg(4, 0x012)) return -1; /* DAC on, Line-In, bypass/sidetone off */
    if (codec_write_reg(5, 0x000)) return -1; /* ADC HPF on, DAC unmuted */
    if (codec_write_reg(6, 0x002)) return -1; /* Mic off; Line-In/ADC/DAC on */
    return 0;
}

static void audio_init(void) {
    volatile uint32_t *a = HW_REGS(AUDIO_BASE);
    a[0] = 0x0Cu; /* clear input/output FIFOs */
    a[0] = 0x00u; /* release clear */
    audio_isr();  /* prime output FIFOs before enabling IRQ */
    a[0] = 0x03u; /* RE=1, WE=1 */
}

/* ============================================================================
 * Dual Input Driver: ADC Joystick + KEY0 + PS/2 Mouse (10 ms Polled, D10)
 * ============================================================================ */
static int ps2_wait_byte(volatile uint32_t *ps2, uint8_t expected, uint32_t timeout) {
    while (timeout--) {
        uint32_t reg = ps2[0];
        if (reg & 0x8000u) {
            if ((uint8_t)(reg & 0xFFu) == expected) {
                return 1;
            }
        }
    }
    return 0;
}

static void ps2_init(void) {
    volatile uint32_t *ps2 = HW_REGS(PS2_BASE);
    ps2[1] = 0u; /* Polling only; keep PS/2 IRQ disabled */

    /* Flush stale bytes from RX FIFO */
    for (int n = 0; n < 256; n++) {
        if ((ps2[0] & 0x8000u) == 0u) break;
    }

    g_ps2_idx = 0;
    g_ps2_left_btn = 0;
    g_ps2_ok = 0;

    /* 1. Reset mouse (0xFF) -> wait for ACK (0xFA), BAT pass (0xAA), ID (0x00) */
    ps2[0] = 0xFFu;
    if (ps2_wait_byte(ps2, 0xFAu, PS2_ACK_TIMEOUT)) {
        if (ps2_wait_byte(ps2, 0xAAu, PS2_BAT_TIMEOUT)) {
            (void)ps2_wait_byte(ps2, 0x00u, PS2_ACK_TIMEOUT);
        }
    }

    /* 2. Set Stream Mode (0xEA) -> wait for ACK (0xFA) */
    ps2[0] = 0xEAu;
    (void)ps2_wait_byte(ps2, 0xFAu, PS2_ACK_TIMEOUT);

    /* 3. Enable Data Reporting (0xF4) -> wait for ACK (0xFA) */
    ps2[0] = 0xF4u;
    if (ps2_wait_byte(ps2, 0xFAu, PS2_ACK_TIMEOUT)) {
        g_ps2_ok = 1;
    }
}

static void joystick_init(void) {
    volatile uint32_t *adc = HW_REGS(JOYSTICK_ADC_BASE);
    volatile uint32_t *keys = HW_REGS(KEY_BASE);
    keys[2] = 0u;   /* KEY is polled; no KEY IRQ */
    keys[3] = 0xFu; /* Clear stale edge capture flags */
    adc[1] = 1u;    /* Auto-update conversions */
    adc[0] = 1u;    /* Start first conversion */

    g_mouse.left_btn = 0;
    g_mouse.prev_left_btn = 0;
    g_key0_pressed = 0;
    g_key0_candidate = 0;
    g_input_last_tick = g_jiffies;
    g_pointer_last_tick = g_jiffies;
    g_key0_changed_tick = g_jiffies;
}

static int joystick_axis_step(uint32_t sample) {
    int delta = (int)sample - JOYSTICK_CENTER;
    int magnitude = delta < 0 ? -delta : delta;
    if (magnitude <= JOYSTICK_DEADZONE) return 0;
    int speed = 1 + (magnitude - JOYSTICK_DEADZONE - 1) / 384;
    if (speed > 4) speed = 4;
    return delta < 0 ? -speed : speed;
}

static int input_poll_pointer(void) {
    uint32_t now = g_jiffies;
    if ((uint32_t)(now - g_input_last_tick) < INPUT_POLL_MS) return 0;
    g_input_last_tick = now;

    int acc_dx = 0;
    int acc_dy = 0;

    /* 1. Drain PS/2 mouse packets (if mouse detected at boot) */
    if (g_ps2_ok) {
        volatile uint32_t *ps2 = HW_REGS(PS2_BASE);
        int reads = 0;
        while (reads < PS2_DRAIN_MAX) {
            uint32_t reg_val = ps2[0];
            if ((reg_val & 0x8000u) == 0u) break;
            reads++;

            uint8_t byte = (uint8_t)(reg_val & 0xFFu);
            /* Bit 3 (0x08) must be 1 on byte 0; resync automatically if misaligned */
            if (g_ps2_idx == 0 && (byte & 0x08u) == 0u) continue;

            g_ps2_packet[g_ps2_idx++] = byte;
            if (g_ps2_idx >= 3) {
                g_ps2_idx = 0;
                uint8_t status = g_ps2_packet[0];
                g_ps2_left_btn = (uint8_t)(status & 0x01u); /* D10: right click ignored */

                int ps2_dx = (status & 0x10u) ? ((int)g_ps2_packet[1] - 256) : (int)g_ps2_packet[1];
                int ps2_dy = (status & 0x20u) ? ((int)g_ps2_packet[2] - 256) : (int)g_ps2_packet[2];

                /* Physical PS/2 +Y is UP, VGA +Y is DOWN -> subtract dy */
                acc_dx += ps2_dx / PS2_MOVE_DIV;
                acc_dy -= ps2_dy / PS2_MOVE_DIV;
            }
        }
    }

    /* 2. Sample ADC joystick every 10 ms, apply step every 20 ms */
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

    /* 3. Clamp merged pointer position to VGA bounds */
    int new_x = g_mouse.x + acc_dx;
    int new_y = g_mouse.y + acc_dy;
    if (new_x < 0) new_x = 0;
    if (new_x > VGA_WIDTH - 8) new_x = VGA_WIDTH - 8;
    if (new_y < 0) new_y = 0;
    if (new_y > VGA_HEIGHT - 8) new_y = VGA_HEIGHT - 8;
    g_mouse.x = new_x;
    g_mouse.y = new_y;

    /* 4. Independent KEY0 debounce + logical OR merge with PS/2 left button */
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
 * LoRa SW UART TX Driver (JP1 D0=TX, D1=AUX, Timer 1 @ 115200 bps 8N1, D8)
 * ============================================================================ */
static void uart_init(void) {
    volatile uint32_t *timer1 = HW_REGS(TIMER1_BASE);
    volatile uint32_t *jp1    = HW_REGS(JP1_BASE);
    uint32_t period = UART_BIT_TICKS - 1u;

    /* Stop Timer 1 and preload 1-bit period (polling mode, ITO=0) */
    timer1[1] = 0x8u; /* STOP */
    timer1[0] = 0u;   /* clear TO */
    timer1[2] = period & 0xFFFFu;
    timer1[3] = period >> 16;

    /* Glitch-free GPIO setup: drive D0 HIGH (UART idle) BEFORE enabling output */
    jp1[0] |= 0x1u;
    jp1[1] = (jp1[1] & ~0x3u) | 0x1u; /* D0 = output (TX), D1 = input (AUX) */

    g_uart_last_tick = g_jiffies;
    g_uart_tx_pending = 0;
}

static inline int uart_aux_ready(void) {
#if UART_IGNORE_AUX
    return 1;
#else
    return (int)((HW_REGS(JP1_BASE)[0] >> 1) & 1u);
#endif
}

/* Transmit 1 byte (10 bits = 86.8 us @ 115200 bps).
 * Masks IRQ (PIE=0) only for this single byte and restores PIE=1 immediately after. */
static void uart_tx_byte(uint8_t byte) {
    volatile uint32_t *timer1 = HW_REGS(TIMER1_BASE);
    volatile uint32_t *jp1    = HW_REGS(JP1_BASE);
    uint32_t period = UART_BIT_TICKS - 1u;
    uint32_t frame  = ((uint32_t)byte << 1) | 0x200u; /* bit0=0(Start), bit1..8=Data, bit9=1(Stop) */

    uint32_t saved_status = __builtin_rdctl(0);
    __builtin_wrctl(0, saved_status & ~1u); /* PIE = 0 */

    uint32_t base_out = jp1[0] & ~0x1u;

    timer1[1] = 0x8u; /* STOP */
    timer1[0] = 0u;   /* clear TO */
    timer1[2] = period & 0xFFFFu;
    timer1[3] = period >> 16;

    /* Emit Start bit (0) and start Continuous timer for jitter-free 10-bit framing */
    jp1[0] = base_out;
    timer1[1] = 0x6u; /* START | CONT (ITO=0) */
    while ((timer1[0] & 1u) == 0u) {}
    timer1[0] = 0u;

    for (int bit = 1; bit < 10; bit++) {
        jp1[0] = base_out | ((frame >> bit) & 1u);
        while ((timer1[0] & 1u) == 0u) {}
        timer1[0] = 0u;
    }

    timer1[1] = 0x8u;        /* STOP */
    jp1[0] = base_out | 0x1u; /* Keep line Idle HIGH */

    __builtin_wrctl(0, saved_status); /* PIE = 1 restored between bytes */
}

/* Byte-by-byte non-stop LoRa packet transmission with inter-byte AUX==1 check:
 *   Pre-check: non-blocking AUX==1 (returns 0 if busy; caller keeps pending/latch).
 *   In-packet: byte[0] -> (PIE=1) AUX==1 -> byte[1] -> ... -> byte[len-1].
 *   Returns  1 on full packet transmitted, 0 if busy before start, -1 on mid-packet timeout. */
static int uart_tx_packet(const char *buf, uint32_t len) {
    if (!uart_aux_ready()) return 0;

    for (uint32_t i = 0; i < len; i++) {
        uart_tx_byte((uint8_t)buf[i]);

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
 * Timer Driver (IRQ0: 1 ms SysTick)
 * ============================================================================ */
static void timer_init(void) {
    volatile uint32_t *timer = HW_REGS(TIMER0_BASE);
    const uint32_t ticks_per_ms = TIMER_CLOCK_HZ / 1000u;
    timer[1] = 0x8u; /* STOP */
    timer[0] = 0u;   /* clear pending timeout */
    timer[2] = (ticks_per_ms - 1u) & 0xFFFFu;
    timer[3] = (ticks_per_ms - 1u) >> 16;
    timer[1] = 0x7u; /* START | CONT | ITO */
}

static void timer_isr(void) {
    HW_REGS(TIMER0_BASE)[0] = 0u; /* clear TO source first */
    g_jiffies++;
}

void interrupt_handler(void) {
    uint32_t pending = __builtin_rdctl(4); /* ipending */
    if (pending & TIMER_IRQ) timer_isr();
    if (pending & AUDIO_IRQ) audio_isr();
}

/* ============================================================================
 * Lightweight Integer-to-ASCII Formatting (HUD & LoRa Packets, No stdio)
 * ============================================================================ */
static char *append_str(char *p, const char *s) {
    while (*s) *p++ = *s++;
    return p;
}

/* Append "X.XX" where val100 is hundredths (clamped 0..999 -> "0.00".."9.99") */
static char *append_fixed_x_xx(char *p, uint32_t val100) {
    if (val100 > 999u) val100 = 999u;
    *p++ = (char)('0' + (val100 / 100u));
    *p++ = '.';
    *p++ = (char)('0' + ((val100 / 10u) % 10u));
    *p++ = (char)('0' + (val100 % 10u));
    return p;
}

/* Format: "<4-char>: X.XX kHz" (14 chars + NUL) */
static void fmt_khz_line(char *buf, const char *label4, uint32_t hz) {
    uint32_t khz100 = (hz + 5u) / 10u;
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

/* Format: "<4-char>: X.XX Vpk" (14 chars + NUL) */
static void fmt_vpk_line(char *buf, const char *label4, uint32_t mv) {
    uint32_t v100 = (mv + 5u) / 10u;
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

/* Format: "V1  : +X.XX Vpk" / "V1  : -X.XX Vpk" (15 chars + NUL) */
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

static void uart_poll_tx(void) {
    uint32_t now = g_jiffies;
    uint32_t period_ms = (g_op_mode == OP_MODE_1) ? UART_PERIOD_MODE1_MS : UART_PERIOD_MODE2_MS;

    if (!g_uart_tx_pending && (uint32_t)(now - g_uart_last_tick) >= period_ms) {
        g_uart_tx_pending = 1;
    }
    if (!g_uart_tx_pending) return;
    if (!uart_aux_ready()) return; /* Non-blocking defer; preserve pending & Mode 2 latch */

    char pkt[96];
    char *p = pkt;
    uint32_t tx_peak_hz;
    uint32_t tx_mag_mv;
    uint8_t  tx_flags = 0u;

    if (g_op_mode == OP_MODE_1) {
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
            tx_peak_hz = g_live_peak_hz;
            tx_mag_mv  = g_live_mag_mv;
            p = append_str(p, "[MODE2] [OK] SRC=LINE IN PEAK=");
            p = append_fixed_x_xx(p, (tx_peak_hz + 5u) / 10u);
            p = append_str(p, "kHz MAG=");
            p = append_fixed_x_xx(p, (tx_mag_mv + 5u) / 10u);
            p = append_str(p, "V\r\n");
        } else {
            /* D7: report peak values captured during the latched anomaly window */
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
 * Oscilloscope GUI & Interaction Manager (spec_v2_final.md §5)
 * ============================================================================ */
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

static void gui_init(void) {
    for (int y = 0; y < VGA_HEIGHT; y++) {
        for (int x = 0; x < VGA_WIDTH; x++) {
            vga_draw_pixel(x, y, (x >= 240) ? COLOR_DARK_GRAY : COLOR_BLACK);
        }
    }

    /* Clear character buffer so stale text from previous runs disappears */
    for (int r = 0; r < 60; r++) {
        for (int c = 0; c < 80; c++) {
            *((volatile char *)VGA_CHAR_BASE + ((r << 7) + c)) = ' ';
        }
    }

    /* Scope outer border & divider */
    for (int x = WAVE_LEFT; x <= WAVE_RIGHT; x++) {
        vga_draw_pixel(x, TIME_TOP, COLOR_WHITE);
        vga_draw_pixel(x, DIVIDER_Y, COLOR_WHITE);
        vga_draw_pixel(x, FFT_BOTTOM, COLOR_WHITE);
    }
    for (int y = TIME_TOP; y <= FFT_BOTTOM; y++) {
        vga_draw_pixel(WAVE_LEFT, y, COLOR_WHITE);
        vga_draw_pixel(WAVE_RIGHT, y, COLOR_WHITE);
    }

    /* FFT baseline */
    for (int x = WAVE_LEFT + 1; x < WAVE_RIGHT; x++) {
        vga_draw_pixel(x, FFT_BASELINE, COLOR_WHITE);
    }

    /* Control button boxes (CYAN) */
    draw_box(246, 14, 276, 23, COLOR_CYAN); /* [+F] */
    draw_box(284, 14, 314, 23, COLOR_CYAN); /* [-F] */
    draw_box(246, 26, 276, 35, COLOR_CYAN); /* [+A] */
    draw_box(284, 26, 314, 35, COLOR_CYAN); /* [-A] */

    /* Bottom-right [MODE 1/2] button */
    draw_box(246, 208, 314, 221, COLOR_CYAN);

    /* Right-panel labels (spec_v2_final.md §5.2) */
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

    for (int i = 0; i < DISPLAY_LEN; i++) {
        g_old_wave_y[i] = TIME_CENTER_Y;
    }
    for (int b = 0; b < FFT_BINS; b++) {
        g_old_fft_h[b] = 0;
    }

    vga_save_mouse_bg(g_mouse.x, g_mouse.y);
    vga_draw_mouse_pointer(g_mouse.x, g_mouse.y);
}

static void update_hud_text(uint32_t peak_hz, uint32_t time_peak_mv, int triggered) {
    char buf[16];

    if (g_op_mode == OP_MODE_1) {
        fmt_khz_line(buf, "Freq", g_gen_freq_hz);
        vga_draw_text(61, 10, buf);

        char level_text[] = "Level: 0/5    ";
        level_text[7] = (char)('0' + g_amp_level);
        vga_draw_text(61, 12, level_text);

        vga_draw_text(61, 30, triggered ? "State: TRIG   " : "State: AUTO   ");
    } else {
        uint32_t limit_mv = (uint32_t)(TIME_CENTER_Y - g_mode2_lim_y) * (uint32_t)TIME_MV_PER_PX;

        fmt_khz_line(buf, "LimF", g_lim_freq_hz);
        vga_draw_text(61, 10, buf);

        fmt_vpk_line(buf, "LimA", limit_mv);
        vga_draw_text(61, 12, buf);

        vga_draw_text(61, 30, g_alarm_active ? "State: ALERT! " : "State: OK     ");
    }

    /* Spectrum Peak (D5 noise-gated) & Time-domain Peak Mag (D4 unified) */
    fmt_khz_line(buf, "Peak", peak_hz);
    vga_draw_text(61, 17, buf);

    fmt_vpk_line(buf, "Mag ", time_peak_mv);
    vga_draw_text(61, 19, buf);

    /* Cyan V1 cursor readout (D11) */
    int32_t v1_mv = (int32_t)(TIME_CENTER_Y - g_scope.v1_cursor_y) * TIME_MV_PER_PX;
    fmt_v1_line(buf, v1_mv);
    vga_draw_text(61, 23, buf);

    /* Live LoRa AUX status */
    vga_draw_text(61, 38, uart_aux_ready() ? "LoRa : READY  " : "LoRa : BUSY   ");
}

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
        g_scope.trigger_level_y = g_mode2_lim_y;
    } else {
        g_op_mode = OP_MODE_1;
        g_scope.trigger_level_y = g_mode1_trig_y;
    }
    update_mode_text();
}

static void handle_gui_interaction(void) {
    int click = (!g_mouse.prev_left_btn && g_mouse.left_btn);

    if (click) {
        /* [+F] button (246..276, 14..23) */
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
        /* [-F] button (284..314, 14..23) */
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
        /* [+A] button (246..276, 26..35) */
        else if (g_mouse.x >= 246 && g_mouse.x <= 276 && g_mouse.y >= 26 && g_mouse.y <= 35) {
            if (g_op_mode == OP_MODE_1) {
                if (g_amp_level < 5) g_amp_level++;
            } else {
                /* D2: raise LimA by 0.05 Vpk (5 px UP), synced with red cursor */
                g_mode2_lim_y -= MODE2_LIM_STEP_PX;
                if (g_mode2_lim_y < MODE2_LIM_MIN_Y) g_mode2_lim_y = MODE2_LIM_MIN_Y;
                g_scope.trigger_level_y = g_mode2_lim_y;
            }
        }
        /* [-A] button (284..314, 26..35) */
        else if (g_mouse.x >= 284 && g_mouse.x <= 314 && g_mouse.y >= 26 && g_mouse.y <= 35) {
            if (g_op_mode == OP_MODE_1) {
                if (g_amp_level > 0) g_amp_level--;
            } else {
                /* D2: lower LimA by 0.05 Vpk (5 px DOWN), synced with red cursor */
                g_mode2_lim_y += MODE2_LIM_STEP_PX;
                if (g_mode2_lim_y > MODE2_LIM_MAX_Y) g_mode2_lim_y = MODE2_LIM_MAX_Y;
                g_scope.trigger_level_y = g_mode2_lim_y;
            }
        }
        /* Bottom-right [MODE 1/2] button (246..314, 208..221) */
        else if (g_mouse.x >= 246 && g_mouse.x <= 314 &&
                 g_mouse.y >= 208 && g_mouse.y <= 221) {
            switch_operating_mode();
        }
    }

    /* Cursor drag interaction (red Trigger/LimA cursor & cyan V1 cursor) */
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
                /* D1: Mode 2 LimA clamped to upper half (0.01..0.46 Vpk) */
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
        g_scope.is_dragging_trig = 0;
        g_scope.is_dragging_v1   = 0;
    }

    g_mouse.prev_left_btn = g_mouse.left_btn;
}

static void render_frame(uint32_t frame_count) {
    (void)frame_count;
    uint32_t now = g_jiffies;

    /* 1. Copy coherent 477-sample snapshot of LINE IN under brief PIE=0 (~25-35 us). */
    int16_t snap[SNAP_LEN];
    uint32_t saved_status = __builtin_rdctl(0);
    __builtin_wrctl(0, saved_status & ~1u);
    uint32_t total = g_adc_total;
    for (uint32_t j = 0; j < (uint32_t)SNAP_LEN; ++j) {
        uint32_t age = (uint32_t)SNAP_LEN - 1u - j;
        snap[j] = (total > age) ? g_adc_ring[(total - 1u - age) & ADC_RING_MASK] : 0;
    }
    __builtin_wrctl(0, saved_status);

    /* 2. Mode 1 armed rising-edge trigger search (D6); Mode 2 shows latest 221 samples. */
    int start_idx = TRIG_SEARCH_WIN;
    int triggered = 0;
    if (g_op_mode == OP_MODE_1 && total >= (uint32_t)SNAP_LEN) {
        int32_t trig_mv = (int32_t)(TIME_CENTER_Y - g_mode1_trig_y) * TIME_MV_PER_PX;
        int32_t arm_th  = trig_mv - TRIG_HYST_MV;
        int armed = 0;
        for (int i = 0; i <= TRIG_SEARCH_WIN; ++i) {
            int32_t mv = pcm_to_mv(snap[i]);
            if (!armed) {
                if (mv < arm_th) armed = 1;
            } else {
                if (mv >= trig_mv) {
                    start_idx = i;
                    triggered = 1;
                    break;
                }
            }
        }
    }

    vga_restore_mouse_bg(g_mouse.prev_x, g_mouse.prev_y);

    /* 3. Erase moved cursors */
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

    /* 4. Time-domain waveform (1 px = 10 mVpk, 0.25 V/div) + time_peak_mv (D4) */
    uint32_t time_peak_mv = 0u;
    for (int i = 0; i < DISPLAY_LEN; ++i) {
        int x = WAVE_LEFT + i;
        vga_draw_pixel(x, g_old_wave_y[i], get_background_color(x, g_old_wave_y[i]));

        int32_t sample_mv = pcm_to_mv(snap[start_idx + i]);
        uint32_t abs_mv = (uint32_t)(sample_mv < 0 ? -sample_mv : sample_mv);
        if (abs_mv > time_peak_mv) time_peak_mv = abs_mv;

        int y = TIME_CENTER_Y - (int)(sample_mv / TIME_MV_PER_PX);
        if (y < TIME_TOP + 1) y = TIME_TOP + 1;
        if (y > TIME_BOTTOM - 1) y = TIME_BOTTOM - 1;
        vga_draw_pixel(x, y, COLOR_YELLOW);
        g_old_wave_y[i] = y;
    }

    /* 5. 64-point FFT on newest 64 samples (independent of trigger offset) */
    int32_t fft_real[64];
    int32_t fft_imag[64];
    for (int i = 0; i < 64; ++i) {
        fft_real[i] = snap[SNAP_LEN - 64 + i];
        fft_imag[i] = 0;
    }
    fixed_fft_64(fft_real, fft_imag);

    int max_bin = 1;
    uint32_t fft_peak_mv = 0u;

    for (int b = 0; b < FFT_BINS; b++) {
        uint32_t bin_mv = 0u;
        if (total >= 64u) {
            uint32_t mag = get_magnitude(fft_real[b], fft_imag[b]);
            bin_mv = fft_mag_to_mv(mag);
            if (b > 0 && bin_mv > fft_peak_mv) {
                fft_peak_mv = bin_mv;
                max_bin = b;
            }
        }

        /* 1 px = 5 mVpk (0.10 V/div @ 20 px grid), clipped to 85 px */
        int new_h = (int)(bin_mv / FFT_MV_PER_PX);
        if (new_h > FFT_BAR_MAX_H) new_h = FFT_BAR_MAX_H;

        int x_pos = FFT_START_X + (b * FFT_BAR_PITCH);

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

    /* 6. Noise-gated Peak Hz (D5) & Mode 2 anomaly detection + 2s hold + LoRa latch */
    uint32_t peak_hz = 0u;
    if (total >= 64u && fft_peak_mv >= NOISE_CUTOFF_MV) {
        peak_hz = ((uint32_t)max_bin * AUDIO_SAMPLE_RATE) / 64u;
    }
    g_live_peak_hz = peak_hz;
    g_live_mag_mv  = time_peak_mv;

    if (g_op_mode == OP_MODE_2) {
        uint32_t limit_mv = (uint32_t)(TIME_CENTER_Y - g_mode2_lim_y) * (uint32_t)TIME_MV_PER_PX;
        uint8_t frame_flags = 0u;

        if (total >= 64u && fft_peak_mv >= NOISE_CUTOFF_MV && peak_hz > g_lim_freq_hz) {
            frame_flags |= FLAG_OVER_FREQ;
        }
        if (total > 0u && time_peak_mv >= limit_mv) {
            frame_flags |= FLAG_OVER_AMP;
        }

        if (frame_flags != 0u) {
            g_alarm_hold_until = now + ALARM_HOLD_MS;
            g_alarm_active = 1;
            g_latched_flags |= frame_flags;
            if (peak_hz > g_latched_peak_hz) g_latched_peak_hz = peak_hz;
            if (time_peak_mv > g_latched_mag_mv) g_latched_mag_mv = time_peak_mv;
        } else if (g_alarm_active && (int32_t)(now - g_alarm_hold_until) >= 0) {
            /* Hold expires for speaker/HUD; latched flags persist until LoRa TX succeeds (D7). */
            g_alarm_active = 0;
        }
    }

    /* 7. HUD update */
    update_hud_text(peak_hz, time_peak_mv, triggered);

    /* 8. Redraw cyan V1 cursor & red Trigger/LimA cursor + right arrow marker */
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

    /* 9. Mouse cursor rendering */
    vga_save_mouse_bg(g_mouse.x, g_mouse.y);
    vga_draw_mouse_pointer(g_mouse.x, g_mouse.y);
    g_mouse.prev_x = g_mouse.x;
    g_mouse.prev_y = g_mouse.y;
}

/* ============================================================================
 * Main Entry Point
 * ============================================================================ */
int main(void) {
    /* Keep PIE disabled during peripheral and GUI initialization. */
    __builtin_wrctl(0, 0u);
    __builtin_wrctl(3, 0u);

    g_mouse.x = 160;
    g_mouse.y = 120;
    g_mouse.prev_x = 160;
    g_mouse.prev_y = 120;

    g_mode1_trig_y = MODE1_TRIG_INIT_Y;
    g_mode2_lim_y  = MODE2_LIM_INIT_Y;
    g_scope.v1_cursor_y      = V1_INIT_Y;
    g_scope.prev_v1_cursor_y = V1_INIT_Y;
    g_scope.trigger_level_y  = g_mode1_trig_y;
    g_scope.prev_trigger_y   = g_mode1_trig_y;
    g_scope.is_dragging_v1   = 0;
    g_scope.is_dragging_trig = 0;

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

    /* Stop stale peripherals left by an earlier debug session. */
    HW_REGS(TIMER0_BASE)[1] = 0x8u;
    HW_REGS(TIMER1_BASE)[1] = 0x8u;
    HW_REGS(AUDIO_BASE)[0]  = 0u;

    g_codec_ok = (codec_init() == 0);
    ps2_init();
    joystick_init();
    uart_init();
    gui_init();

    /* Do not start audio IRQs if WM8731 codec initialization failed. */
    if (!g_codec_ok) {
        for (;;) {}
    }

    timer_init();
    audio_init();

    __builtin_wrctl(3, TIMER_IRQ | AUDIO_IRQ); /* ienable bits 0,6 */
    __builtin_wrctl(0, 1u);                    /* status.PIE = 1 */

    uint32_t last_render_tick = g_jiffies;
    uint32_t frame_counter = 0;
    uint32_t prev_gen_freq = 0xFFFFFFFFu;
    g_uart_last_tick = g_jiffies;

    while (1) {
        if (input_poll_pointer()) {
            handle_gui_interaction();
        }

        /* Recalculate Mode 1 DDS tuning word only when frequency changes. */
        if (prev_gen_freq != g_gen_freq_hz) {
            prev_gen_freq = g_gen_freq_hz;
            g_dac_phase_inc = (uint32_t)(((uint64_t)g_gen_freq_hz << 32) / AUDIO_SAMPLE_RATE);
        }

        uint32_t now = g_jiffies;
        if ((uint32_t)(now - last_render_tick) >= 33u) {
            last_render_tick = now;
            render_frame(frame_counter++);
        }

        uart_poll_tx();
    }
}
