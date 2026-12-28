#include <Arduino.h>
//#include <adc.h>
//#include <bt/esp_bt.h>
#include <esp_idf_version.h>
#include <esp_wifi.h>
#include <esp_now.h>
//#include "esp_sleep.h"
#include "driver/rtc_io.h"
#include <Wire.h>
#include <WiFi.h>
#include <esp_mac.h>
#include "board_config.h"
#include "gateways.h"

#ifndef GIT_REV
    #define GIT_REV "unknown"   // set by git_rev.py
#endif


#if defined(BME280_SENSOR)
    #include <Adafruit_Sensor.h>
    #include <Adafruit_BME280.h>

    #define POWPIN BC_GPIO(SENSOR_POW)
    static Adafruit_BME280 bme;
#elif defined(DHT22_SENSOR)
    #include <DHT.h>

    #define POWPIN BC_GPIO(SENSOR_POW)
    #define GNDPIN BC_GPIO(SENSOR_GND)
    #ifndef DHTPIN
    #define DHTPIN GPIO_NUM_21      // what pin we're connected to
    #endif
    static DHT dht(DHTPIN, DHT22);  // Initialize DHT sensor for normal 16mhz Arduino
#elif defined(SHT41_SENSOR)
    // SHT4x breakout, read by the main cores; pins in board_config.h. The
    // breakout's LDO and 10k pull-ups hang off VIN, so it is only powered
    // while measuring.
    #define POWPIN  BC_GPIO(SENSOR_POW)
    #define GNDPIN  BC_GPIO(SENSOR_GND)
    #define SDAPIN  SHT_SDA
    #define SCLPIN  SHT_SCL
    #define SHT_ADDR 0x44
#elif defined(ULP_DHT22) || defined(ULP_SHT41)
    // Read by the ULP; see ulp_sensor.h for sensors and pins
    #include "ulp_sensor.h"
    static uint16_t ulp_errors = 0;
#endif


#if !defined(SLEEP_TIME_S)  // seconds between samples; envs may override
#if defined(SIMULATOR)
    #define SLEEP_TIME_S    (     20UL)
#else
    #define SLEEP_TIME_S    ( 1 * 60UL)
#endif
#endif
#define     SLEEP_TIME      ( SLEEP_TIME_S * 1000 * 1000UL)


typedef struct {
    float temperature;
    float humidity;
    float pressure;
} reading;


static HardwareSerial*          debugger            = NULL;
static RTC_DATA_ATTR uint8_t    gw_last             = 0;    // index in GATEWAYS of the last one that ACKed
static volatile int8_t          send_status         = -1;   // -1 pending, 0 ACKed, 1 failed
static RTC_DATA_ATTR bool       very_first_reading  = true;
static RTC_DATA_ATTR uint8_t    reading_count       = 0;
static RTC_DATA_ATTR reading    readings[10]        = {0};
static RTC_DATA_ATTR uint32_t   send_count          = 0;
static RTC_DATA_ATTR uint32_t   battery_value_sum   = 0;
static RTC_DATA_ATTR uint32_t   battery_samples     = 0;


void print_wakeup_reason()
{
    if (! debugger) return;

    esp_sleep_wakeup_cause_t wakeup_reason;

    wakeup_reason = esp_sleep_get_wakeup_cause();

    // ~/.platformio/packages/framework-arduinoespressif32@3.10004.201016/tools/sdk/include/esp32/rom/rtc.h
    //RESET_REASON rtc_get_reset_reason(int cpu_no);
    //RTCWDT_BROWN_OUT_RESET = 15,    //!<15, Reset when the vdd voltage is not stable.

    debugger->printf("%08lx ", millis());
    switch(wakeup_reason)
    {
        case ESP_SLEEP_WAKEUP_EXT0:     debugger->println("Wakeup caused by external signal using RTC_IO"); break;
        case ESP_SLEEP_WAKEUP_EXT1:     debugger->println("Wakeup caused by external signal using RTC_CNTL"); break;
        case ESP_SLEEP_WAKEUP_TIMER:    debugger->println("Wakeup caused by timer"); break;
        case ESP_SLEEP_WAKEUP_TOUCHPAD: debugger->println("Wakeup caused by touchpad"); break;
        case ESP_SLEEP_WAKEUP_ULP:      debugger->println("Wakeup caused by ULP program"); break;
        default:                        debugger->printf( "Wakeup was not caused by deep sleep: %d\n", wakeup_reason); break;
    }
}


void goto_sleep(const char* reason)
{
    Serial.begin(115200); // TODO: Test power consumption with Serial on and off!
    Serial.printf("%08lx goto_sleep reading_count%4u send_count%4lu %s\n", millis(), reading_count, send_count, reason);
    Serial.flush();

    //WiFi.disconnect(true);
    //WiFi.mode(WIFI_OFF);
    //btStop();

    //adc_power_off();
    //esp_wifi_stop();
    //esp_bt_controller_disable();

#if defined(ULP_SENSOR)
    if (ulp_sensor_start(very_first_reading,
                         esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_UNDEFINED,
                         SLEEP_TIME))
    {
        esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
        esp_sleep_enable_ulp_wakeup();
        // Normally the ULP wakes us at least every ULP_BUF_LEN samples. This
        // only fires if it hangs or every read fails, and restarts it.
        esp_sleep_enable_timer_wakeup((ULP_BUF_LEN + 5) * SLEEP_TIME);
    }
    else
    {
        Serial.println("ERR: could not load the ULP program");
        Serial.flush();
        esp_sleep_enable_timer_wakeup(SLEEP_TIME);
    }
#else
    esp_sleep_enable_timer_wakeup(SLEEP_TIME);
#endif
    esp_deep_sleep_start();
}


// The first argument of esp_now_send_cb_t changed shape twice upstream:
// const uint8_t* mac_addr (IDF <= 5.2), const esp_now_send_info_t* (5.3/5.4),
// const wifi_tx_info_t* (5.5+). We never look at it, so just match the header.
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
void OnDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status)
#elif ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 3, 0)
void OnDataSent(const esp_now_send_info_t *tx_info, esp_now_send_status_t status)
#else
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status)
#endif
{
    // Runs in the WiFi task: only report, the retry loop is in setup().
    send_status = status == ESP_NOW_SEND_SUCCESS ? 0 : 1;
}


void vTaskFunction(void * pvParameters)
{
    TickType_t wakeTime = xTaskGetTickCount();
    TickType_t giveUpSecondsInTickgs = (15000) / portTICK_PERIOD_MS;

    vTaskDelayUntil(&wakeTime, giveUpSecondsInTickgs);

    goto_sleep("giving up");

    vTaskDelete(NULL);
}

#if defined(SHT41_SENSOR)
static uint8_t sht_crc8(const uint8_t* d)    // Sensirion CRC-8, poly 0x31, init 0xFF
{
    uint8_t crc = 0xFF;
    for (int i = 0; i < 2; i++)
    {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : crc << 1;
    }
    return crc;
}
#endif

#if defined(FEATHER_EZSBC)
double EzSBCReadVoltage(byte pin)
{
    double reading = analogRead(pin); // Reference voltage is 3v3 so maximum reading is 3v3 = 4095 in range 0 to 4095
    if (reading < 1 || reading > 4095)
    {
        return 0;
    }

    // Return the voltage after fixin the ADC non-linearity
    return
        - 0.000000000000016 * pow(reading, 4)
        + 0.000000000118171 * pow(reading, 3)
        - 0.000000301211691 * pow(reading, 2)
        + 0.001109019271794 * reading
        + 0.034143524634089;
}
#endif


// Warn loudly if this image was built for another board (BOARD_MAC set).
static void check_board_mac()
{
#if defined(BOARD_MAC)
    const uint8_t want[6] = {BOARD_MAC};
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    if (memcmp(mac, want, sizeof(mac)) != 0)
    {
        debugger->printf("WARNING: built for " BC_STR(BOARD_NAME)
                         " (%02x:%02x:%02x:%02x:%02x:%02x), running on %02x:%02x:%02x:%02x:%02x:%02x\n",
                         want[0], want[1], want[2], want[3], want[4], want[5],
                         mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }
#endif
}


void setup()
{
//#if defined(SIMULATOR)
//    debugger = &Serial;
//#endif
    debugger = &Serial;

    if (debugger)
    {
        debugger->begin(115200);
        debugger->println("\nesp_now sensor " GIT_REV " for " BC_STR(BOARD_NAME) "\n");
        check_board_mac();
    }
    else
    {
        Serial.end();
    }

#if defined(FEATHER_EZSBC)
    pinMode(GPIO_NUM_13, OUTPUT);
    digitalWrite(GPIO_NUM_13, HIGH);    // Turn off the blased red LED...!
#endif

    uint16_t battery_value = 0;
#if defined(BATT_VOLT_DIV)
#if defined(FEATHER_EZSBC)
    // The Feather's 100k/100k divider sits behind a load switch (U8) whose
    // enable is GPIO2. Switch it on for the reading only, then hold GPIO2 low
    // through deep sleep: left on, the divider draws ~20 uA from the cell.
    rtc_gpio_hold_dis(GPIO_NUM_2);
    pinMode(GPIO_NUM_2, OUTPUT);
    digitalWrite(GPIO_NUM_2, HIGH);
    delay(10);                          // Allow voltage to settle
#endif
    battery_value = analogRead(BATT_PIN);
#if defined(FEATHER_EZSBC)
    digitalWrite(GPIO_NUM_2, LOW);
    rtc_gpio_hold_en(GPIO_NUM_2);
#endif
#if defined(BATT_PROTECTION)
    if (battery_value < BATT_PROTECTION)
    {
        // No wake-up just shutdown and protect the battery
        if (debugger) debugger->printf("Battery too low(%d), going to sleep\n", battery_value);
#if defined(ULP_SENSOR)
        ulp_sensor_stop();
#endif
        esp_deep_sleep_start();
    }
#endif
#endif

    battery_value_sum += battery_value;
    battery_samples++;

    if (debugger && battery_value != 0)
    {
        debugger->print("battery measurement: ");
        debugger->println(battery_value);
    }

    print_wakeup_reason();

    // Start background timeout
    xTaskCreate(vTaskFunction, "vTaskFunction", 10000, (void *)1, tskIDLE_PRIORITY, NULL);

#if   defined(BME280_SENSOR)
    pinMode(POWPIN, OUTPUT);
    digitalWrite(POWPIN, HIGH);

    // status = bme.begin(0x76, &Wire2)
    if (! bme.begin(BME280_ADDRESS_ALTERNATE)) {
        if (debugger)
        {
            debugger->print("SensorID was: 0x"); Serial.println(bme.sensorID(), 16);
            debugger->print("        ID of 0xFF probably means a bad address, a BMP 180 or BMP 085\n");
            debugger->print("   ID of 0x56-0x58 represents a BMP 280,\n");
            debugger->print("        ID of 0x60 represents a BME 280.\n");
            debugger->print("        ID of 0x61 represents a BME 680.\n");
        }
        goto_sleep("ERR: Could not find a valid BME280 sensor, check wiring, address, sensor ID!");
    }

    readings[reading_count].temperature = bme.readTemperature();
    readings[reading_count].pressure    = bme.readPressure() / 100.0F;
    readings[reading_count].humidity    = bme.readHumidity();
    reading_count++;

    digitalWrite(POWPIN, LOW);
#elif defined(DHT22_SENSOR)
    // POWPIN/GNDPIN are RTC GPIOs, so they come out of deep sleep still held
    // from the previous cycle. Release the hold before touching them.
    // DHTPIN (GPIO21) is *not* an RTC GPIO on the ESP32, so it cannot be held
    // and needs nothing here: deep sleep powers the digital IO domain down and
    // the pin is high-Z regardless. Its pull-up goes to the sensor's own VCC
    // (POWPIN), which is held low, so a floating data line leaks nothing.
    rtc_gpio_hold_dis(POWPIN);
    rtc_gpio_hold_dis(GNDPIN);

    pinMode(POWPIN, OUTPUT);
    pinMode(GNDPIN, OUTPUT);

    digitalWrite(POWPIN, HIGH);
    digitalWrite(GNDPIN, LOW);

    rtc_gpio_hold_en(POWPIN);
    rtc_gpio_hold_en(GNDPIN);

    dht.begin();

    if (debugger) debugger->flush();

    // Keep POWPIN at 3.3V during light sleep to allow the sensor to stabilize
    esp_sleep_enable_timer_wakeup(2100 * 1000);
    esp_light_sleep_start();

    readings[reading_count].temperature = dht.readTemperature();
    readings[reading_count].humidity    = dht.readHumidity();
    readings[reading_count].pressure    = NAN;

    // Cut the sensor's power and keep both rails pinned low through deep sleep.
    rtc_gpio_hold_dis(POWPIN);
    rtc_gpio_hold_dis(GNDPIN);

    digitalWrite(POWPIN, LOW);
    digitalWrite(GNDPIN, LOW);

    rtc_gpio_hold_en(POWPIN);
    rtc_gpio_hold_en(GNDPIN);

    if (isnan(readings[reading_count].temperature) || isnan(readings[reading_count].humidity))
    {
        goto_sleep("Did not get a valid reading");
    }
    reading_count++;
#elif defined(SHT41_SENSOR)
    rtc_gpio_hold_dis(POWPIN);
    rtc_gpio_hold_dis(GNDPIN);
    pinMode(GNDPIN, OUTPUT);
    digitalWrite(GNDPIN, LOW);
    pinMode(POWPIN, OUTPUT);
    digitalWrite(POWPIN, HIGH);
    delay(5);                           // SHT4x: 1 ms power-up, plus the LDO

    Wire.begin(SDAPIN, SCLPIN, 100000);

    if (very_first_reading && debugger)
    {
        debugger->print("I2C scan:");
        for (uint8_t a = 1; a < 0x7f; a++)
        {
            Wire.beginTransmission(a);
            if (Wire.endTransmission() == 0) debugger->printf(" 0x%02x", a);
        }
        debugger->println();
    }

    bool sht_ok = false;
    uint8_t buf[6];
    for (uint8_t cmd : {(uint8_t)0x89, (uint8_t)0xFD})   // serial, then T/RH high precision
    {
        if (cmd == 0x89 && !(very_first_reading && debugger)) continue;
        Wire.beginTransmission(SHT_ADDR);
        Wire.write(cmd);
        if (Wire.endTransmission() != 0) break;
        delay(10);                      // 8.3 ms max for high precision
        if (Wire.requestFrom(SHT_ADDR, 6) != 6) break;
        for (int i = 0; i < 6; i++) buf[i] = Wire.read();
        if (sht_crc8(&buf[0]) != buf[2] || sht_crc8(&buf[3]) != buf[5])
        {
            if (debugger) debugger->printf("SHT CRC error on 0x%02x\n", cmd);
            break;
        }
        if (cmd == 0x89)
        {
            if (debugger) debugger->printf("SHT serial %02x%02x%02x%02x\n", buf[0], buf[1], buf[3], buf[4]);
            continue;
        }
        float rh = -6.0f + 125.0f * ((buf[3] << 8) | buf[4]) / 65535.0f;
        readings[reading_count].temperature = -45.0f + 175.0f * ((buf[0] << 8) | buf[1]) / 65535.0f;
        readings[reading_count].humidity    = rh < 0 ? 0 : rh > 100 ? 100 : rh;
        readings[reading_count].pressure    = NAN;
        sht_ok = true;
    }

    // Power off, and leave the bus floating so nothing feeds the breakout.
    Wire.end();
    pinMode(SDAPIN, INPUT);
    pinMode(SCLPIN, INPUT);
    digitalWrite(POWPIN, LOW);
    rtc_gpio_hold_en(POWPIN);
    rtc_gpio_hold_en(GNDPIN);

    if (!sht_ok)
    {
        goto_sleep("Did not get a valid SHT reading");
    }
    if (debugger) debugger->printf("SHT: %.2f C, %.2f %%RH\n",
        readings[reading_count].temperature, readings[reading_count].humidity);
    reading_count++;
#elif defined(ULP_SENSOR)
    // Cold boot: nothing buffered yet, let the ULP take (and send) the first
    // sample. Any other wake (ULP, or the fallback timer) drains its buffer.
    if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_UNDEFINED)
    {
        goto_sleep("starting ULP");
    }

    ulp_sample samples[ULP_BUF_LEN];
    reading_count = ulp_sensor_drain(samples, ULP_BUF_LEN, &ulp_errors);
    for (uint8_t i = 0; i < reading_count; i++)
    {
        readings[i].temperature = samples[i].temperature;
        readings[i].humidity    = samples[i].humidity;
        readings[i].pressure    = NAN;
    }
    if (debugger) debugger->printf("ULP: %u samples, %u failed reads\n", reading_count, ulp_errors);

    if (reading_count == 0)
    {
        goto_sleep("ULP had nothing to send");
    }
#elif defined(INTERNAL_SENSOR)
    //temp_sensor_config_t temp_sensor = TSENS_CONFIG_DEFAULT();
    //temp_sensor.dac_offset = TSENS_DAC_L2;  // TSENS_DAC_L2 is default; L4(-40°C ~ 20°C), L2(-10°C ~ 80°C), L1(20°C ~ 100°C), L0(50°C ~ 125°C)
    //temp_sensor_set_config(temp_sensor);
    //temp_sensor_start();

    //temp_sensor_read_celsius(&readings[reading_count].temperature);
    readings[reading_count].humidity    = NAN;
    readings[reading_count].pressure    = NAN;
    reading_count++;
#else
    readings[reading_count].temperature = millis();
    readings[reading_count].humidity    = NAN;
    readings[reading_count].pressure    = NAN;
    reading_count++;
#endif

#if !defined(ULP_SENSOR) // the ULP has already decided this is worth sending
    auto temp_diff = abs(readings[0].temperature - readings[reading_count - 1].temperature);
    if ((! very_first_reading)
        &&
        (temp_diff < 1.0f)
        &&
        (reading_count < (sizeof(readings) / sizeof(readings[0])))
        )
    {
        goto_sleep("caching");
    }
#endif
    very_first_reading = false;

    // Build the frame body once; each attempt prefixes the gateway's name.
    static char body[ESP_NOW_MAX_DATA_LEN];
    int idx = 0;
    idx += snprintf(&body[idx], sizeof(body) - idx, "\"batt\":%lu,\"sleep_s\":%lu,", battery_value_sum / battery_samples, SLEEP_TIME_S);
#if defined(ULP_SENSOR)
    idx += snprintf(&body[idx], sizeof(body) - idx, "\"ulp_err\":%u,", ulp_errors);
#endif
    idx += snprintf(&body[idx], sizeof(body) - idx, "\"temp_humidity\":[");
    for (uint8_t i = 0; i < reading_count; i++)
    {
        idx += snprintf(&body[idx], sizeof(body) - idx, "[%.2f,%.2f],",
                readings[i].temperature,
                //readings[i].pressure,
                readings[i].humidity);
    }
    idx--; // Ignore superfluous comma
    snprintf(&body[idx], sizeof(body) - idx, "]}");

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_now_init();
    esp_now_register_send_cb(OnDataSent);

    // Start at the gateway that took the last frame, walk the list once.
    if (gw_last >= GATEWAY_COUNT) gw_last = 0;
    for (uint8_t attempt = 0; attempt < GATEWAY_COUNT; attempt++)
    {
        uint8_t gi = (gw_last + attempt) % GATEWAY_COUNT;
        const gateway& gw = GATEWAYS[gi];

        ESP_ERROR_CHECK(esp_wifi_set_channel(gw.channel, WIFI_SECOND_CHAN_NONE));
        esp_now_peer_info_t peerInfo = {0};
        memcpy(peerInfo.peer_addr, gw.mac, sizeof(gw.mac));
        peerInfo.channel = gw.channel;
        peerInfo.encrypt = false;
        if (esp_now_add_peer(&peerInfo) != ESP_OK)
        {
            if (debugger) debugger->printf("%s: failed to add peer\n", gw.name);
            continue;
        }

        static char payload[ESP_NOW_MAX_DATA_LEN + 1];
        int len = snprintf(payload, sizeof(payload), "{\"gw\":\"%s\",%s", gw.name, body);
        if (len > ESP_NOW_MAX_DATA_LEN) len = ESP_NOW_MAX_DATA_LEN;  // truncated: sensorlog stores it as unparseable
        if (debugger)
        {
            debugger->printf("payload size: %d: ", len);
            debugger->print(payload);
            debugger->println();
        }

        send_status = -1;
        uint32_t t0 = millis();
        esp_err_t result = esp_now_send(gw.mac, (uint8_t*)payload, len);
        if (result == ESP_OK)
        {
            while (send_status < 0 && millis() - t0 < 500) delay(1);
        }
        esp_now_del_peer(gw.mac);

        if (debugger)
        {
            debugger->printf("%s (ch %u): %s after %lu ms\n", gw.name, gw.channel,
                             result != ESP_OK ? "send error" : send_status == 0 ? "ACK" :
                             send_status < 0 ? "no callback" : "no ACK", millis() - t0);
        }
        if (result == ESP_OK && send_status == 0)
        {
            gw_last = gi;
            send_count++;
            reading_count = 0;
            battery_value_sum = 0;
            battery_samples = 0;
            goto_sleep("Delivery Success");
        }
    }

    // Nobody answered; the readings are dropped, as before.
    reading_count = 0;
    battery_value_sum = 0;
    battery_samples = 0;
    goto_sleep("Delivery Fail on all gateways");
}

void loop()
{
    delay(10); // Wait for message sent callback
}

