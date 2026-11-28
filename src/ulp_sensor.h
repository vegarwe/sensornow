#pragma once
// Temperature/humidity sampling on the ESP32's ULP (FSM) coprocessor.
//
// The ULP powers the sensor, reads it, and stores the raw result in RTC slow
// memory. It only wakes the main cores when the buffer is full, the
// temperature has moved ~1.0 degC from the first buffered sample, or the main
// code asked for the next sample (ulp_sensor_start(true)).
//
// One implementation is built, picked by the env:
//   ULP_DHT22  src/ulp_dht22.cpp  DHT22, data GPIO32
//   ULP_SHT41  src/ulp_sht41.cpp  SHT4x over bit-banged I2C, SDA 32, SCL 33
// Both power the sensor from GPIO14 and ground it on GPIO15. Only RTC GPIOs
// are reachable from the ULP.

#include <stdint.h>
#include <stddef.h>

#if defined(ULP_DHT22) || defined(ULP_SHT41)
#define ULP_SENSOR      1
#endif

#define ULP_BUF_LEN     10      // samples, matches readings[] in main.cpp

typedef struct {
    float temperature;
    float humidity;
} ulp_sample;

// (Re)load the program, configure the pins and start the ULP timer. Call it
// right before deep sleep. force_wake makes the next good sample wake the
// main cores regardless of the buffer (until the first frame is sent).
// sample_now takes that sample at once (cold boot) instead of a period from
// now; after a failed read, waiting keeps a dead sensor from looping.
// Returns false if the program could not be loaded.
bool ulp_sensor_start(bool force_wake, bool sample_now, uint32_t sample_period_us);

// Stop the ULP timer and cut the sensor's power (e.g. battery protection).
void ulp_sensor_stop();

// Copy the good samples out and empty the buffer. Returns the count, and in
// *errors the reads that failed (no answer, or a bad checksum/CRC) since the
// last drain.
size_t ulp_sensor_drain(ulp_sample* out, size_t max, uint16_t* errors);
