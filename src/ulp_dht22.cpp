#include "ulp_sensor.h"
#include "board_config.h"
#if defined(ULP_DHT22)

#include <string.h>
#include <esp_attr.h>
#include <esp32/ulp.h>
#include <driver/rtc_io.h>
#include <soc/rtc.h>
#include <soc/rtc_cntl_reg.h>
#include <soc/rtc_io_reg.h>
#include <soc/rtc_io_channel.h>
#include <soc/sens_reg.h>

#define POW_PIN     BC_GPIO(SENSOR_POW)
#define GND_PIN     BC_GPIO(SENSOR_GND)
// The data pin is fixed: the pull-up register used below (X32P) is GPIO32's.
#define DATA_PIN    GPIO_NUM_32
#define POW_CH      BC_RTCCH(SENSOR_POW)
#define DATA_CH     RTCIO_GPIO32_CHANNEL

#define ULP_WAKE_DELTA  10      // 1.0 degC, in the sensor's tenths
#define WARMUP_US   (2100 * 1000UL)     // same settle time as the light-sleep path

// Measured, not derived: capture 044 showed both ULP periods running 1.99x
// what ulp_set_wakeup_period() was asked for (4.18 s warm-up for 2.1 s,
// 115.1 s rest for 57.9 s), while the main cores' RTC timer wakeup on the same
// board is on time. Cause not found yet; remove once it is.
#define ULP_TIMER_SLOWDOWN  2

// Words shared with the ULP. The ULP only sees the low 16 bits of each word
// (its stores put the PC in the upper half), so always mask on this side.
enum {
    U_STATE,        // 0: sensor off, power it up; 1: warmed up, read it;
                    // 2: just (re)started, sleep a full period first
    U_COUNT,        // samples in U_BUF
    U_FORCE,        // wake on the next good sample regardless
    U_ERRORS,       // failed reads since the last drain
    U_THRESH,       // per-read bit threshold, half the 80 us response pulse
    U_HUM,          // last frame, raw
    U_TEMP,
    U_T0,           // signed tenths of the first buffered sample
    U_BUF,          // ULP_BUF_LEN pairs of (hum, temp) raw
    U_SIZE = U_BUF + 2 * ULP_BUF_LEN,
};

// RTC_DATA_ATTR lands in RTC slow memory on the ESP32, past the 512 bytes the
// Arduino libs reserve for ULP code, so the data does not eat program space.
static RTC_DATA_ATTR volatile uint32_t ulp_mem[U_SIZE];

static inline uint16_t mem(int i) { return ulp_mem[i] & 0xffff; }

enum {
    L_READ, L_W1, L_W2, L_W3, L_BIT, L_LOW, L_HIGH, L_ONE, L_NEXT,
    L_ST_HUM, L_ST_TEMP, L_OFF, L_FAIL, L_GOOD, L_CHECK, L_POS, L_HAVE_T0,
    L_ABS, L_WAKE, L_SKIP,
};

// Every wait loop counts in R1 and gives up when the 16-bit counter
// overflows: a few hundred ms of ULP time, vs. a 60 s period.
#define READ_DATA_PIN                                               \
    I_RD_REG(RTC_GPIO_IN_REG, RTC_GPIO_IN_NEXT_S + DATA_CH,         \
                              RTC_GPIO_IN_NEXT_S + DATA_CH)
#define WAIT_WHILE_HIGH(label)                                      \
    I_MOVI(R1, 0),                                                  \
    M_LABEL(label),                                                 \
        I_ADDI(R1, R1, 1),                                          \
        M_BXF(L_OFF),                                               \
        READ_DATA_PIN,                                              \
        M_BGE(label, 1)
#define WAIT_WHILE_LOW(label)                                       \
    I_MOVI(R1, 0),                                                  \
    M_LABEL(label),                                                 \
        I_ADDI(R1, R1, 1),                                          \
        M_BXF(L_OFF),                                               \
        READ_DATA_PIN,                                              \
        M_BL(label, 1)

static bool load_program()
{
    const uint16_t base = ((uint32_t)ulp_mem - SOC_RTC_DATA_LOW) / sizeof(uint32_t);

    const ulp_insn_t program[] = {
        I_MOVI(R3, base),
        I_LD(R0, R3, U_STATE),
        M_BGE(L_SKIP, 2),
        M_BGE(L_READ, 1),

        // ---- State 0: power the sensor, sleep through its warm-up ----------
        I_WR_REG_BIT(RTC_GPIO_OUT_REG, RTC_GPIO_OUT_DATA_S + POW_CH, 1),
        // Data pull-up only while the sensor has power, otherwise it would
        // feed the unpowered sensor through its data pin.
        I_WR_REG_BIT(RTC_IO_XTAL_32K_PAD_REG, RTC_IO_X32P_RUE_S, 1),
        I_MOVI(R0, 1),
        I_ST(R0, R3, U_STATE),
        I_SLEEP_CYCLE_SEL(0),
        I_HALT(),

        // ---- State 1: read one frame ---------------------------------------
        M_LABEL(L_READ),
        I_STAGE_RST(),
        // Start signal: hold the line low ~2 ms (output latch is preset low).
        I_WR_REG_BIT(RTC_GPIO_ENABLE_REG, RTC_GPIO_ENABLE_S + DATA_CH, 1),
        I_DELAY(16000),
        I_WR_REG_BIT(RTC_GPIO_ENABLE_REG, RTC_GPIO_ENABLE_S + DATA_CH, 0),

        WAIT_WHILE_HIGH(L_W1),    // pull-up high until the sensor answers
        WAIT_WHILE_LOW(L_W2) ,    // response: 80 us low
        WAIT_WHILE_HIGH(L_W3),    // response: 80 us high, R1 = its length
        // A 0 bit is 26-28 us high, a 1 bit 70 us. Measuring the 80 us pulse
        // with the same loop gives a threshold that ignores the RC clock's
        // tolerance and the loop's exact cycle count.
        I_RSHI(R1, R1, 1),
        I_ST(R1, R3, U_THRESH),
        I_MOVI(R2, 0),

        M_LABEL(L_BIT),
        WAIT_WHILE_LOW(L_LOW) ,   // 50 us low before every bit
        WAIT_WHILE_HIGH(L_HIGH),  // the bit itself, R1 = its length
        I_LD(R0, R3, U_THRESH),
        I_SUBR(R0, R1, R0),     // high - threshold: wraps to >= 0x8000 for a 0
        M_BL(L_ONE, 0x8000),
        I_LSHI(R2, R2, 1),
        M_BX(L_NEXT),
        M_LABEL(L_ONE),
        I_LSHI(R2, R2, 1),
        I_ORI(R2, R2, 1),
        M_LABEL(L_NEXT),
        I_STAGE_INC(1),
        M_BSEQ(L_ST_HUM, 16),
        M_BSEQ(L_ST_TEMP, 32),
        M_BSLT(L_BIT, 40),
        M_BX(L_OFF),            // all 40 bits in; R2 holds the checksum byte

        M_LABEL(L_ST_HUM),
        I_ST(R2, R3, U_HUM),
        I_MOVI(R2, 0),
        M_BX(L_BIT),
        M_LABEL(L_ST_TEMP),
        I_ST(R2, R3, U_TEMP),
        I_MOVI(R2, 0),
        M_BX(L_BIT),

        // ---- Power off; stage counter tells a full frame from a timeout -----
        M_LABEL(L_OFF),
        I_WR_REG_BIT(RTC_GPIO_OUT_REG, RTC_GPIO_OUT_DATA_S + POW_CH, 0),
        I_WR_REG_BIT(RTC_IO_XTAL_32K_PAD_REG, RTC_IO_X32P_RUE_S, 0),
        I_MOVI(R0, 0),
        I_ST(R0, R3, U_STATE),
        I_SLEEP_CYCLE_SEL(1),
        M_BSLT(L_FAIL, 40),

        // checksum: low byte of the sum of the four data bytes
        I_LD(R1, R3, U_HUM),
        I_RSHI(R0, R1, 8),
        I_ANDI(R1, R1, 0xff),
        I_ADDR(R1, R1, R0),
        I_LD(R0, R3, U_TEMP),
        I_RSHI(R0, R0, 8),
        I_ADDR(R1, R1, R0),
        I_LD(R0, R3, U_TEMP),
        I_ANDI(R0, R0, 0xff),
        I_ADDR(R1, R1, R0),
        I_ANDI(R1, R1, 0xff),
        I_SUBR(R0, R1, R2),
        M_BXZ(L_GOOD),

        M_LABEL(L_FAIL),
        I_LD(R0, R3, U_ERRORS),
        I_ADDI(R0, R0, 1),
        I_ST(R0, R3, U_ERRORS),
        I_HALT(),

        // ---- Buffer the sample unless the main cores have not drained yet ---
        M_LABEL(L_GOOD),
        I_LD(R1, R3, U_COUNT),
        I_MOVR(R0, R1),
        M_BGE(L_CHECK, ULP_BUF_LEN),
        I_LSHI(R0, R1, 1),
        I_ADDR(R0, R0, R3),
        I_LD(R2, R3, U_HUM),
        I_ST(R2, R0, U_BUF),
        I_LD(R2, R3, U_TEMP),
        I_ST(R2, R0, U_BUF + 1),
        I_ADDI(R1, R1, 1),
        I_ST(R1, R3, U_COUNT),

        // ---- Decide whether to wake ----------------------------------------
        M_LABEL(L_CHECK),
        // R2 = temperature as two's complement (the sensor sends sign+magnitude)
        I_LD(R0, R3, U_TEMP),
        M_BL(L_POS, 0x8000),
        I_ANDI(R0, R0, 0x7fff),
        I_MOVI(R1, 0),
        I_SUBR(R0, R1, R0),
        M_LABEL(L_POS),
        I_MOVR(R2, R0),
        I_LD(R0, R3, U_COUNT),
        M_BGE(L_HAVE_T0, 2),
        I_ST(R2, R3, U_T0),     // first sample in the buffer is the reference
        M_LABEL(L_HAVE_T0),
        M_BGE(L_WAKE, ULP_BUF_LEN),
        I_LD(R0, R3, U_FORCE),
        M_BGE(L_WAKE, 1),
        I_LD(R1, R3, U_T0),
        I_SUBR(R0, R2, R1),
        M_BL(L_ABS, 0x8000),
        I_MOVI(R1, 0),
        I_SUBR(R0, R1, R0),
        M_LABEL(L_ABS),
        M_BGE(L_WAKE, ULP_WAKE_DELTA),
        I_HALT(),

        // Wake the SoC once it is actually asleep, then stop the timer: the
        // main code restarts us with ulp_sensor_start() after draining.
        M_LABEL(L_WAKE),
        I_RD_REG(RTC_CNTL_LOW_POWER_ST_REG, RTC_CNTL_RDY_FOR_WAKEUP_S,
                                            RTC_CNTL_RDY_FOR_WAKEUP_S),
        M_BL(L_WAKE, 1),
        I_WAKE(),
        I_END(),
        I_HALT(),

        // ulp_run() starts the program at once. After a send that would take
        // a second sample ~2 s after the one just sent; wait a period instead.
        M_LABEL(L_SKIP),
        I_MOVI(R0, 0),
        I_ST(R0, R3, U_STATE),
        I_SLEEP_CYCLE_SEL(1),
        I_HALT(),
    };

    size_t size = sizeof(program) / sizeof(ulp_insn_t);
    return ulp_process_macros_and_load(0, program, &size) == ESP_OK;
}

static void config_pins()
{
    // An older image may have left the rails latched with the pad hold.
    rtc_gpio_hold_dis(POW_PIN);
    rtc_gpio_hold_dis(GND_PIN);

    // rtc_gpio_init() leaves the pad's pulls alone, and GPIO14/15 come out of
    // reset with their pull-ups on (both are JTAG/strapping pins). Driving them
    // low against those costs ~73 uA each for the whole deep sleep.
    rtc_gpio_init(POW_PIN);
    rtc_gpio_pullup_dis(POW_PIN);
    rtc_gpio_pulldown_dis(POW_PIN);
    rtc_gpio_set_level(POW_PIN, 0);
    rtc_gpio_set_direction(POW_PIN, RTC_GPIO_MODE_OUTPUT_ONLY);

    rtc_gpio_init(GND_PIN);
    rtc_gpio_pullup_dis(GND_PIN);
    rtc_gpio_pulldown_dis(GND_PIN);
    rtc_gpio_set_level(GND_PIN, 0);
    rtc_gpio_set_direction(GND_PIN, RTC_GPIO_MODE_OUTPUT_ONLY);

    // Input; the ULP drives it low for the start signal by flipping the
    // output enable, so the latch must be low beforehand.
    rtc_gpio_init(DATA_PIN);
    rtc_gpio_set_level(DATA_PIN, 0);
    rtc_gpio_set_direction(DATA_PIN, RTC_GPIO_MODE_INPUT_ONLY);
    rtc_gpio_pullup_dis(DATA_PIN);
    rtc_gpio_pulldown_dis(DATA_PIN);
}

void ulp_sensor_stop()
{
    CLEAR_PERI_REG_MASK(RTC_CNTL_STATE0_REG, RTC_CNTL_ULP_CP_SLP_TIMER_EN);
    config_pins();
}

bool ulp_sensor_start(bool force_wake, bool sample_now, uint32_t sample_period_us)
{
    ulp_sensor_stop();

    // Cold boot: sample right away so the first frame goes out in ~2 s.
    // Otherwise we were just woken by a sample; the next is a period away.
    ulp_mem[U_STATE] = sample_now ? 0 : 2;
    if (force_wake) ulp_mem[U_FORCE] = 1;

    if (! load_program()) return false;

    ulp_set_wakeup_period(0, WARMUP_US / ULP_TIMER_SLOWDOWN);
    ulp_set_wakeup_period(1, (sample_period_us - WARMUP_US) / ULP_TIMER_SLOWDOWN);

    return ulp_run(0) == ESP_OK;
}

size_t ulp_sensor_drain(ulp_sample* out, size_t max, uint16_t* errors)
{
    size_t n = mem(U_COUNT);
    if (n > ULP_BUF_LEN) n = ULP_BUF_LEN;
    if (n > max) n = max;

    for (size_t i = 0; i < n; i++)
    {
        uint16_t hum  = mem(U_BUF + 2 * i);
        uint16_t temp = mem(U_BUF + 2 * i + 1);
        float t = (temp & 0x7fff) / 10.0f;
        out[i].temperature = (temp & 0x8000) ? -t : t;
        out[i].humidity    = hum / 10.0f;
    }

    *errors = mem(U_ERRORS);
    ulp_mem[U_COUNT]  = 0;
    ulp_mem[U_ERRORS] = 0;
    ulp_mem[U_FORCE]  = 0;
    return n;
}

#endif // ULP_DHT22
