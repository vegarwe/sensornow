#pragma once
// DHT22 sampling on the ESP32's ULP (FSM) coprocessor.
//
// The ULP powers the sensor, waits out its 2 s warm-up asleep, bit-bangs the
// 40-bit frame, and stores the raw words in RTC slow memory. It only wakes the
// main cores when the buffer is full, the temperature has moved by
// ULP_WAKE_DELTA tenths of a degree from the first buffered sample, or the
// main code asked for the next sample (ulp_dht22_start(true)).
//
// Only RTC GPIOs are reachable from the ULP, so the data line must be on one
// of them (GPIO32 here); power and ground are GPIO14 and GPIO15 as before.

#include <stdint.h>
#include <stddef.h>

#define ULP_BUF_LEN     10      // samples, matches readings[] in main.cpp
#define ULP_WAKE_DELTA  10      // 1.0 degC, in the sensor's tenths

typedef struct {
    float temperature;
    float humidity;
} ulp_sample;

// (Re)load the program, configure the pins and start the ULP timer. Call it
// right before deep sleep. force_wake makes the next good sample wake the
// main cores regardless of the buffer (used on cold boot).
// Returns false if the program could not be loaded.
bool ulp_dht22_start(bool force_wake, uint32_t sample_period_us);

// Stop the ULP timer and cut the sensor's power (e.g. battery protection).
void ulp_dht22_stop();

// Copy the buffered samples out and empty the buffer. Returns the count, and
// in *errors the reads that failed (timeout or checksum) since the last drain.
size_t ulp_dht22_drain(ulp_sample* out, size_t max, uint16_t* errors);
