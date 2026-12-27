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

#ifndef GIT_REV
    #define GIT_REV "unknown"   // set by git_rev.py
#endif


#if defined(BME280_SENSOR)
    #include <Adafruit_Sensor.h>
    #include <Adafruit_BME280.h>

    #define POWPIN GPIO_NUM_14      // what pin is providing 3.3V power
    static Adafruit_BME280 bme;
#elif defined(DHT22_SENSOR)
    #include <DHT.h>

    #define POWPIN GPIO_NUM_14      // what pin is providing 3.3V power
    #define GNDPIN GPIO_NUM_15      // what pin is providing 3.3V power
    #ifndef DHTPIN
    #define DHTPIN GPIO_NUM_21      // what pin we're connected to
    #endif
    static DHT dht(DHTPIN, DHT22);  // Initialize DHT sensor for normal 16mhz Arduino
#elif defined(SHT41_SENSOR)
    // SHT4x breakout: VIN GPIO14, GND GPIO15, SDA GPIO32, SCL GPIO33 (all RTC
    // GPIOs, so a later ULP build can use the same wiring). The breakout's LDO
    // and 10k pull-ups hang off VIN, so it is only powered while measuring.
    #define POWPIN  GPIO_NUM_14
    #define GNDPIN  GPIO_NUM_15
    #ifndef SHT_SDA
    #define SHT_SDA 32
    #endif
    #ifndef SHT_SCL
    #define SHT_SCL 33
    #endif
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
//atic uint8_t                  broadcastAddress[]  = {0x24, 0x6F, 0x28, 0x60, 0x37, 0x29}; // AMS Display
//atic uint8_t                  broadcastChannel    = 10; // Restart AMS display, look at the serial output!
//atic uint8_t                  broadcastAddress[]  = {0x30, 0xAE, 0xA4, 0x1A, 0x68, 0xC1}; // Feather ESP Now GW
//atic uint8_t                  broadcastChannel    = 6;
//atic uint8_t                  broadcastAddress[]  = {0x4A, 0x27, 0xE2, 0x8A, 0xBE, 0x8C}; // Walter Modem
//atic uint8_t                  broadcastChannel    = 1;
//atic uint8_t                  broadcastAddress[]  = {0x40, 0x4C, 0xCA, 0x49, 0x8D, 0x64}; // TempSensorGateway (nanoESP32-C6)
//atic uint8_t                  broadcastChannel    = 1;
static uint8_t                  broadcastAddress[]  = {0x30, 0xAE, 0xA4, 0x1A, 0x68, 0xC0}; // garage bridge
static uint8_t                  broadcastChannel    = 1;  // Gateway boot log prints the pair it expects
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
    send_count++;

    goto_sleep(status == ESP_NOW_SEND_SUCCESS ? "Delivery Success" : "Delivery Fail");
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


void setup()
{
//#if defined(SIMULATOR)
//    debugger = &Serial;
//#endif
    debugger = &Serial;

    if (debugger)
    {
        debugger->begin(115200);
        debugger->println("\nesp_now sensor " GIT_REV "\n");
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
    pinMode(GPIO_NUM_2, OUTPUT);        // Turn on voltage divider curcuit
    digitalWrite(GPIO_NUM_2, HIGH);
    delay(10);                          // Allow voltage to settle
    //battery_value = EzSBCReadVoltage(35);
#endif
    battery_value = analogRead(35);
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

    // Connect to gateway, send data
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    ESP_ERROR_CHECK(esp_wifi_set_channel(broadcastChannel, WIFI_SECOND_CHAN_NONE));
    esp_now_init();
    esp_now_register_send_cb(OnDataSent);

    esp_now_peer_info_t peerInfo = {0};
    memcpy(peerInfo.peer_addr, broadcastAddress, sizeof(broadcastAddress));
    peerInfo.channel = broadcastChannel;
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) != ESP_OK){
        goto_sleep("Failed to add peer");
    }

    static char payload[ESP_NOW_MAX_DATA_LEN]; // Max payload for ESP NOW
    int idx = 0;
    idx += sprintf(&payload[idx], "{\"batt\":%lu,\"sleep_s\":%lu,", battery_value_sum / battery_samples, SLEEP_TIME_S);
#if defined(ULP_SENSOR)
    idx += sprintf(&payload[idx], "\"ulp_err\":%u,", ulp_errors);
#endif
    idx += sprintf(&payload[idx], "\"temp_humidity\":[");
    for (uint8_t i = 0; i < reading_count; i++)
    {
        idx += sprintf(&payload[idx], "[%.2f,%.2f],",
                readings[i].temperature,
                //readings[i].pressure,
                readings[i].humidity);
    }
    idx--; // Ignore superfluous comma
    idx += sprintf(&payload[idx], "]}");

    if (debugger)
    {
        debugger->printf("payload size: %d: ", strnlen(payload, sizeof(payload)));
        debugger->print(payload);
        debugger->println();
    }

    esp_err_t result = esp_now_send(broadcastAddress, (uint8_t*)payload, strnlen(payload, sizeof(payload)));
    if (result != ESP_OK && debugger)
    {
        debugger->println("Error sending the data");
    }

    reading_count = 0;
    battery_value_sum = 0;
    battery_samples = 0;
}

void loop()
{
    delay(10); // Wait for message sent callback
}

