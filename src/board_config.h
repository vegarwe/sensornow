#pragma once
// Per-board settings. Every value here comes from platformio.ini, where each
// physical board has its own env (see BOARDS.md); these are only defaults.

// Pin numbers are plain GPIO numbers, e.g. -DSHT_SDA=4.
#define BC_GPIO_(n)     GPIO_NUM_ ## n
#define BC_RTCCH_(n)    RTCIO_GPIO ## n ## _CHANNEL
#define BC_STR_(x)      #x
#define BC_GPIO(n)      BC_GPIO_(n)         // 14 -> GPIO_NUM_14
#define BC_RTCCH(n)     BC_RTCCH_(n)        // 14 -> RTCIO_GPIO14_CHANNEL
#define BC_STR(x)       BC_STR_(x)

// Sensor power and ground, switched so the sensor draws nothing between
// samples. Must be RTC GPIOs for the ULP builds.
#ifndef SENSOR_POW
#define SENSOR_POW      14
#endif
#ifndef SENSOR_GND
#define SENSOR_GND      15
#endif

// SHT4x I2C lines; any RTC GPIOs (not 12, a strapping pin).
#ifndef SHT_SDA
#define SHT_SDA         32
#endif
#ifndef SHT_SCL
#define SHT_SCL         33
#endif

// Battery divider tap, read when BATT_VOLT_DIV is set. Use an ADC1 pin
// (32-39): ADC2 is unavailable while the radio is on.
#ifndef BATT_PIN
#define BATT_PIN        35
#endif

// Where frames go: -DGATEWAY_MAC=0x30,0xAE,... -DGATEWAY_CHANNEL=1. The
// gateways are listed once, in the [gateways] section of platformio.ini.
#ifndef GATEWAY_MAC
#error "GATEWAY_MAC not set; pick one from [gateways] in platformio.ini"
#endif
#ifndef GATEWAY_CHANNEL
#error "GATEWAY_CHANNEL not set; pick one from [gateways] in platformio.ini"
#endif

// The board this build is for. BOARD_MAC is checked against the chip at boot.
#ifndef BOARD_NAME
#define BOARD_NAME      generic
#endif
