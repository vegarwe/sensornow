#include "ulp_sensor.h"
#if defined(ULP_SHT41)

// SHT4x on the ULP: one wake per sample, ~15 ms of ULP time.
//
//   power up (2 ms) -> write 0xFD (measure T+RH, high precision) -> 10 ms ->
//   read 6 bytes -> power off
//
// I2C is bit-banged open-drain: both output latches stay low and the ULP
// pulls a line down by enabling its output driver, releases it by disabling
// it. The breakout's own 10k pull-ups (fed from VIN = GPIO14) pull up, so the
// bus is dead, and draws nothing, while the sensor is off. The SHT4x never
// stretches the clock, so SCL is never read back.
//
// The ULP does not check the CRCs (too many instructions); it stores the six
// bytes and the main cores check them in ulp_sensor_drain().

#include <initializer_list>
#include <stdio.h>
#include <string.h>
#include <esp_attr.h>
#include <esp32/ulp.h>
#include <driver/rtc_io.h>
#include <soc/rtc.h>
#include <soc/rtc_cntl_reg.h>
#include <soc/rtc_io_reg.h>
#include <soc/rtc_io_channel.h>
#include <soc/sens_reg.h>

#define POW_PIN     GPIO_NUM_14
#define GND_PIN     GPIO_NUM_15
// I2C pins: any RTC GPIOs, set per env with -DSHT_SDA=n -DSHT_SCL=n.
#ifndef SHT_SDA
#define SHT_SDA     32
#endif
#ifndef SHT_SCL
#define SHT_SCL     33
#endif
#define GPIO_(n)    GPIO_NUM_ ## n
#define RTCCH_(n)   RTCIO_GPIO ## n ## _CHANNEL
#define GPIO(n)     GPIO_(n)
#define RTCCH(n)    RTCCH_(n)
#define SDA_PIN     GPIO(SHT_SDA)
#define SCL_PIN     GPIO(SHT_SCL)
#define POW_CH      RTCIO_GPIO14_CHANNEL
#define SDA_CH      RTCCH(SHT_SDA)
#define SCL_CH      RTCCH(SHT_SCL)

#define SHT_ADDR    0x44
#define SHT_MEASURE 0xFD    // T + RH, high repeatability, 8.3 ms max

// 1.0 degC in raw counts: T = -45 + 175 * raw / 65535
#define ULP_WAKE_DELTA  374

// See ulp_dht22.cpp: the ULP timer measured 1.99x slow on these boards.
#define ULP_TIMER_SLOWDOWN  2

// Words shared with the ULP. The ULP only sees the low 16 bits of each word
// (its stores put the PC in the upper half), so always mask on this side.
enum {
    U_SKIP,         // 1: just (re)started by ulp_run(), skip this run
    U_COUNT,        // samples in U_BUF
    U_FORCE,        // wake on the next good read regardless
    U_ERRORS,       // reads the sensor did not acknowledge
    U_T0,           // raw temperature of the first buffered sample
    U_END,          // scratch: one past the slot being read into
    U_BUF,          // ULP_BUF_LEN + 1 slots of 6 words; the extra one takes
                    // reads while the buffer is full
    U_SLOT = 6,
    U_SIZE = U_BUF + U_SLOT * (ULP_BUF_LEN + 1),
};
// Each slot holds one received byte per word, in the low 8 bits. Because the
// ULP shifts every bit into one 16-bit register, word 1 holds bytes 0-1 (the
// raw temperature) and word 4 bytes 3-4 (raw humidity) whole.

static RTC_DATA_ATTR volatile uint32_t ulp_mem[U_SIZE];

static inline uint16_t mem(int i) { return ulp_mem[i] & 0xffff; }

enum {
    L_SKIP, L_FAIL, L_WAKE, L_CHECK, L_HAVE_T0, L_ABS,
    L_RET1, L_RET2, L_RET3,
    L_SLOT, L_RBYTE, L_RBIT, L_LAST,
    L_WB, L_WBIT, L_W0, L_WCLK,
};

#define LINE(ch, v) I_WR_REG_BIT(RTC_GPIO_ENABLE_REG, RTC_GPIO_ENABLE_S + (ch), (v))
#define SDA_LOW     LINE(SDA_CH, 1)
#define SDA_REL     LINE(SDA_CH, 0)
#define SCL_LOW     LINE(SCL_CH, 1)
#define SCL_REL     LINE(SCL_CH, 0)
#define READ_SDA    I_RD_REG(RTC_GPIO_IN_REG, RTC_GPIO_IN_NEXT_S + SDA_CH, \
                                              RTC_GPIO_IN_NEXT_S + SDA_CH)

// Call the write-byte routine with R1 = byte; it returns through R2.
#define WRITE_BYTE(byte, ret)   \
    I_MOVI(R1, (byte)),         \
    M_MOVL(R2, ret),            \
    M_BX(L_WB),                 \
    M_LABEL(ret)

static bool load_program()
{
    const uint16_t base = ((uint32_t)ulp_mem - SOC_RTC_DATA_LOW) / sizeof(uint32_t);

    const ulp_insn_t program[] = {
        I_MOVI(R3, base),
        I_LD(R0, R3, U_SKIP),
        M_BGE(L_SKIP, 1),

        // ---- Power up and start a measurement ------------------------------
        I_WR_REG_BIT(RTC_GPIO_OUT_REG, RTC_GPIO_OUT_DATA_S + POW_CH, 1),
        I_DELAY(16000),                 // ~2 ms: LDO, then the SHT's 1 ms
        SDA_LOW, SCL_LOW,               // START
        WRITE_BYTE(SHT_ADDR << 1, L_RET1),
        WRITE_BYTE(SHT_MEASURE, L_RET2),
        SDA_LOW, SCL_REL, SDA_REL,      // STOP
        I_DELAY(65535),                 // ~8.2 ms
        I_DELAY(20000),                 // + ~2.5 ms
        SDA_LOW, SCL_LOW,               // START
        WRITE_BYTE((SHT_ADDR << 1) | 1, L_RET3),

        // ---- Read 6 bytes into this sample's slot ---------------------------
        I_LD(R0, R3, U_COUNT),
        M_BL(L_SLOT, ULP_BUF_LEN),
        I_MOVI(R0, ULP_BUF_LEN),        // full: read into the spare slot
        M_LABEL(L_SLOT),
        I_LSHI(R1, R0, 2),
        I_LSHI(R0, R0, 1),
        I_ADDR(R2, R1, R0),             // count * 6
        I_ADDI(R2, R2, base + U_BUF),
        I_ADDI(R0, R2, U_SLOT),
        I_ST(R0, R3, U_END),

        M_LABEL(L_RBYTE),
        I_STAGE_RST(),
        M_LABEL(L_RBIT),
        SCL_REL,
        READ_SDA,
        SCL_LOW,
        I_LSHI(R1, R1, 1),
        I_ORR(R1, R1, R0),
        I_STAGE_INC(1),
        M_BSLT(L_RBIT, 8),
        I_ST(R1, R2, 0),
        I_ADDI(R2, R2, 1),
        I_LD(R0, R3, U_END),
        I_SUBR(R0, R0, R2),
        M_BXZ(L_LAST),
        SDA_LOW, SCL_REL, SCL_LOW, SDA_REL,     // ACK
        M_BX(L_RBYTE),
        M_LABEL(L_LAST),
        SCL_REL, SCL_LOW,               // NACK the last byte
        SDA_LOW, SCL_REL, SDA_REL,      // STOP
        I_WR_REG_BIT(RTC_GPIO_OUT_REG, RTC_GPIO_OUT_DATA_S + POW_CH, 0),

        // ---- Buffer it, unless the main cores have not drained yet ----------
        I_SUBI(R2, R2, 5),
        I_LD(R1, R2, 0),                // raw temperature
        I_LD(R0, R3, U_COUNT),
        M_BGE(L_CHECK, ULP_BUF_LEN),
        I_ADDI(R0, R0, 1),
        I_ST(R0, R3, U_COUNT),
        M_BGE(L_HAVE_T0, 2),
        I_ST(R1, R3, U_T0),             // first sample is the reference
        M_LABEL(L_HAVE_T0),

        // ---- Decide whether to wake ----------------------------------------
        M_LABEL(L_CHECK),
        M_BGE(L_WAKE, ULP_BUF_LEN),
        I_LD(R0, R3, U_FORCE),
        M_BGE(L_WAKE, 1),
        I_LD(R2, R3, U_T0),
        I_SUBR(R0, R1, R2),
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

        // ulp_run() starts the program at once; wait a period instead.
        M_LABEL(L_SKIP),
        I_MOVI(R0, 0),
        I_ST(R0, R3, U_SKIP),
        I_HALT(),

        // ---- No ACK: release the bus, power off, count it -------------------
        M_LABEL(L_FAIL),
        SCL_REL, SDA_REL,
        I_WR_REG_BIT(RTC_GPIO_OUT_REG, RTC_GPIO_OUT_DATA_S + POW_CH, 0),
        I_LD(R0, R3, U_ERRORS),
        I_ADDI(R0, R0, 1),
        I_ST(R0, R3, U_ERRORS),
        I_HALT(),

        // ---- Write R1's low byte, MSB first; SCL is low on entry and exit ---
        M_LABEL(L_WB),
        I_STAGE_RST(),
        M_LABEL(L_WBIT),
        I_ANDI(R0, R1, 0x80),
        M_BL(L_W0, 1),
        SDA_REL,
        M_BX(L_WCLK),
        M_LABEL(L_W0),
        SDA_LOW,
        M_LABEL(L_WCLK),
        SCL_REL, SCL_LOW,
        I_LSHI(R1, R1, 1),
        I_STAGE_INC(1),
        M_BSLT(L_WBIT, 8),
        SDA_REL, SCL_REL,               // ninth clock: the sensor's ACK
        READ_SDA,
        SCL_LOW,
        M_BGE(L_FAIL, 1),
        I_BXR(R2),
    };

    size_t size = sizeof(program) / sizeof(ulp_insn_t);
    return ulp_process_macros_and_load(0, program, &size) == ESP_OK;
}

static void config_pins()
{
    rtc_gpio_hold_dis(POW_PIN);
    rtc_gpio_hold_dis(GND_PIN);

    // rtc_gpio_init() leaves the pad's pulls alone; see README (GPIO14/15
    // come out of reset pulled up, ~73 uA each when driven low).
    const gpio_num_t out[] = {POW_PIN, GND_PIN};
    for (gpio_num_t p : out)
    {
        rtc_gpio_init(p);
        rtc_gpio_pullup_dis(p);
        rtc_gpio_pulldown_dis(p);
        rtc_gpio_set_level(p, 0);
        rtc_gpio_set_direction(p, RTC_GPIO_MODE_OUTPUT_ONLY);
    }

    // Open drain: latch low, the ULP flips the output enable. No internal
    // pulls; they would feed the unpowered breakout.
    const gpio_num_t bus[] = {SDA_PIN, SCL_PIN};
    for (gpio_num_t p : bus)
    {
        rtc_gpio_init(p);
        rtc_gpio_set_level(p, 0);
        rtc_gpio_set_direction(p, RTC_GPIO_MODE_INPUT_ONLY);
        rtc_gpio_pullup_dis(p);
        rtc_gpio_pulldown_dis(p);
    }
}

void ulp_sensor_stop()
{
    CLEAR_PERI_REG_MASK(RTC_CNTL_STATE0_REG, RTC_CNTL_ULP_CP_SLP_TIMER_EN);
    config_pins();
}

bool ulp_sensor_start(bool force_wake, bool sample_now, uint32_t sample_period_us)
{
    ulp_sensor_stop();

    // Cold boot: sample right away. Otherwise we were just woken by a sample;
    // the next is a period away.
    ulp_mem[U_SKIP] = sample_now ? 0 : 1;
    if (force_wake) ulp_mem[U_FORCE] = 1;

    if (! load_program()) return false;

    ulp_set_wakeup_period(0, sample_period_us / ULP_TIMER_SLOWDOWN);

    return ulp_run(0) == ESP_OK;
}

static uint8_t crc8(uint8_t a, uint8_t b)    // Sensirion: poly 0x31, init 0xFF
{
    uint8_t crc = 0xFF;
    for (uint8_t d : {a, b})
    {
        crc ^= d;
        for (int i = 0; i < 8; i++) crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : crc << 1;
    }
    return crc;
}

size_t ulp_sensor_drain(ulp_sample* out, size_t max, uint16_t* errors)
{
    size_t n = mem(U_COUNT);
    if (n > ULP_BUF_LEN) n = ULP_BUF_LEN;

    uint16_t bad = 0;
    size_t good = 0;
    for (size_t i = 0; i < n && good < max; i++)
    {
        uint8_t b[6];
        for (int j = 0; j < 6; j++) b[j] = mem(U_BUF + U_SLOT * i + j) & 0xff;
        if (crc8(b[0], b[1]) != b[2] || crc8(b[3], b[4]) != b[5])
        {
            printf("ULP CRC error, raw %02x %02x %02x  %02x %02x %02x\n",
                   b[0], b[1], b[2], b[3], b[4], b[5]);
            bad++;
            continue;
        }
        float rh = -6.0f + 125.0f * ((b[3] << 8) | b[4]) / 65535.0f;
        out[good].temperature = -45.0f + 175.0f * ((b[0] << 8) | b[1]) / 65535.0f;
        out[good].humidity    = rh < 0 ? 0 : rh > 100 ? 100 : rh;
        good++;
    }

    *errors = mem(U_ERRORS) + bad;
    ulp_mem[U_COUNT]  = 0;
    ulp_mem[U_ERRORS] = 0;
    ulp_mem[U_FORCE]  = 0;
    return good;
}

#endif // ULP_SHT41
