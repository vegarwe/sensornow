#pragma once
// Every ESP-NOW receiver. A send starts at the last gateway that ACKed (the
// first entry after a cold boot) and walks the list once until one ACKs.
// The channel must match the gateway's; its boot log prints the pair it
// expects. Keep BOARDS.md in step.
#include <stdint.h>

struct gateway {
    const char* name;       // goes in the frame as "gw"
    uint8_t     mac[6];
    uint8_t     channel;
};

static const gateway GATEWAYS[] = {
    {"ams_garage",   {0x30, 0xAE, 0xA4, 0x1A, 0x68, 0xC0},  1},   // AmsToMqtt, garage power meter
    {"ams_basement", {0xA4, 0xCF, 0x12, 0x17, 0xC0, 0x98},  6},   // AmsToMqtt, basement power meter
    {"tempsensorgw", {0x40, 0x4C, 0xCA, 0x49, 0x8D, 0x64},  1},   // TempSensorGateway (nanoESP32-C6)
    {"ams_display",  {0x24, 0x6F, 0x28, 0x60, 0x37, 0x29}, 10},   // AMS Display
    {"walter_modem", {0x4A, 0x27, 0xE2, 0x8A, 0xBE, 0x8C},  1},   // Walter modem
};
static const uint8_t GATEWAY_COUNT = sizeof(GATEWAYS) / sizeof(GATEWAYS[0]);
