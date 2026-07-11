#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include "driver/gpio.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include "config.h"

#define SLEEP_US  ((uint64_t)SLEEP_SECONDS * 1000000)
#define CMD_MEASURE_HIGH_PREC 0xFD
#define MEASURE_DELAY_MS      10
#define SOFT_I2C_DELAY_US     5

// RTC memory survives deep sleep
RTC_DATA_ATTR bool    relayOn      = false;
RTC_DATA_ATTR bool    hasBssid     = false;
RTC_DATA_ATTR uint8_t savedBssid[6] = {};
RTC_DATA_ATTR uint8_t savedChannel  = 0;

// ESP32-C3 has only one hardware I2C peripheral, already claimed by bus1
// (SDA1_PIN/SCL1_PIN). The second sensor on SDA2_PIN/SCL2_PIN is driven by
// a bit-banged software I2C implementation below instead.
TwoWire bus1 = TwoWire(0);

static void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
    if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED)
        Serial.printf("WiFi disconnect reason: %d\n", info.wifi_sta_disconnected.reason);
}

static uint8_t crc8(uint8_t a, uint8_t b) {
    uint8_t crc = 0xFF;
    for (uint8_t byte : {a, b}) {
        crc ^= byte;
        for (int i = 0; i < 8; i++)
            crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : (crc << 1);
    }
    return crc;
}

static bool readSHT40(TwoWire &bus, float &tempC, float &humPct) {
    bus.beginTransmission(SHT40_ADDR);
    bus.write(CMD_MEASURE_HIGH_PREC);
    if (bus.endTransmission() != 0) return false;

    delay(MEASURE_DELAY_MS);

    if (bus.requestFrom((uint8_t)SHT40_ADDR, (uint8_t)6) != 6) return false;

    uint8_t buf[6];
    for (int i = 0; i < 6; i++) buf[i] = bus.read();

    if (crc8(buf[0], buf[1]) != buf[2]) return false;
    if (crc8(buf[3], buf[4]) != buf[5]) return false;

    uint16_t rawT = ((uint16_t)buf[0] << 8) | buf[1];
    uint16_t rawH = ((uint16_t)buf[3] << 8) | buf[4];

    tempC  = -45.0f + 175.0f * rawT / 65535.0f;
    humPct = -6.0f  + 125.0f * rawH / 65535.0f;
    humPct = constrain(humPct, 0.0f, 100.0f);

    return true;
}

// Bit-banged I2C for bus2 — the ESP32-C3 has only one hardware I2C
// peripheral (already used by bus1), so this drives SDA2_PIN/SCL2_PIN
// directly as open-drain lines instead of a second TwoWire instance.
static inline void softRelease(uint8_t pin) { pinMode(pin, INPUT_PULLUP); }
static inline void softLow(uint8_t pin)     { pinMode(pin, OUTPUT); digitalWrite(pin, LOW); }

static void softI2CStart() {
    softRelease(SDA2_PIN); softRelease(SCL2_PIN); delayMicroseconds(SOFT_I2C_DELAY_US);
    softLow(SDA2_PIN);     delayMicroseconds(SOFT_I2C_DELAY_US);
    softLow(SCL2_PIN);     delayMicroseconds(SOFT_I2C_DELAY_US);
}

static void softI2CStop() {
    softLow(SDA2_PIN);     delayMicroseconds(SOFT_I2C_DELAY_US);
    softRelease(SCL2_PIN); delayMicroseconds(SOFT_I2C_DELAY_US);
    softRelease(SDA2_PIN); delayMicroseconds(SOFT_I2C_DELAY_US);
}

static bool softI2CWriteByte(uint8_t b) {
    for (int i = 7; i >= 0; i--) {
        if ((b >> i) & 1) softRelease(SDA2_PIN); else softLow(SDA2_PIN);
        delayMicroseconds(SOFT_I2C_DELAY_US);
        softRelease(SCL2_PIN); delayMicroseconds(SOFT_I2C_DELAY_US);
        softLow(SCL2_PIN);
    }
    softRelease(SDA2_PIN); delayMicroseconds(SOFT_I2C_DELAY_US);
    softRelease(SCL2_PIN); delayMicroseconds(SOFT_I2C_DELAY_US);
    bool ack = (digitalRead(SDA2_PIN) == LOW);
    softLow(SCL2_PIN);
    return ack;
}

static uint8_t softI2CReadByte(bool ack) {
    uint8_t b = 0;
    softRelease(SDA2_PIN);
    for (int i = 0; i < 8; i++) {
        delayMicroseconds(SOFT_I2C_DELAY_US);
        softRelease(SCL2_PIN); delayMicroseconds(SOFT_I2C_DELAY_US);
        b = (b << 1) | digitalRead(SDA2_PIN);
        softLow(SCL2_PIN);
    }
    if (ack) softLow(SDA2_PIN); else softRelease(SDA2_PIN);
    delayMicroseconds(SOFT_I2C_DELAY_US);
    softRelease(SCL2_PIN); delayMicroseconds(SOFT_I2C_DELAY_US);
    softLow(SCL2_PIN);
    softRelease(SDA2_PIN);
    return b;
}

static bool readSHT40Soft(float &tempC, float &humPct) {
    softI2CStart();
    if (!softI2CWriteByte(SHT40_ADDR << 1)) { softI2CStop(); return false; }
    if (!softI2CWriteByte(CMD_MEASURE_HIGH_PREC)) { softI2CStop(); return false; }
    softI2CStop();

    delay(MEASURE_DELAY_MS);

    softI2CStart();
    if (!softI2CWriteByte((SHT40_ADDR << 1) | 1)) { softI2CStop(); return false; }

    uint8_t buf[6];
    for (int i = 0; i < 6; i++) buf[i] = softI2CReadByte(i < 5);
    softI2CStop();

    if (crc8(buf[0], buf[1]) != buf[2]) return false;
    if (crc8(buf[3], buf[4]) != buf[5]) return false;

    uint16_t rawT = ((uint16_t)buf[0] << 8) | buf[1];
    uint16_t rawH = ((uint16_t)buf[3] << 8) | buf[4];

    tempC  = -45.0f + 175.0f * rawT / 65535.0f;
    humPct = -6.0f  + 125.0f * rawH / 65535.0f;
    humPct = constrain(humPct, 0.0f, 100.0f);

    return true;
}

static float absHumidity(float tempC, float relHumPct) {
    float es = 6.1078f * expf(17.2694f * tempC / (tempC + 237.3f));
    return 2165.0f * (es * relHumPct / 100.0f) / (273.16f + tempC);
}

static void updateRelay(float insideAH, float outsideAH) {
    float diff = insideAH - outsideAH;
    if (!relayOn && diff > AH_ON_THRESHOLD) {
        relayOn = true;
        Serial.printf("Relay ON  — inside %.2f g/m³, outside %.2f g/m³, diff +%.2f\n", insideAH, outsideAH, diff);
    } else if (relayOn && diff < AH_OFF_THRESHOLD) {
        relayOn = false;
        Serial.printf("Relay OFF — inside %.2f g/m³, outside %.2f g/m³, diff +%.2f\n", insideAH, outsideAH, diff);
    } else {
        Serial.printf("Relay %s  — diff %.2f g/m³ (on>%.1f off<%.1f)\n",
            relayOn ? "ON " : "OFF", diff, (float)AH_ON_THRESHOLD, (float)AH_OFF_THRESHOLD);
    }
    digitalWrite(RELAY_PIN, relayOn ? LOW : HIGH);
}

static bool connectWiFi() {
    WiFi.mode(WIFI_STA);

    // Auto-reconnect fires a fresh connect attempt on every single
    // disconnect event, independent of our own retry loop below — that's
    // what caused the rapid-fire "disconnect reason" flood. We drive
    // reconnection manually instead, at a rate that won't look like a
    // flood attack to the AP.
    WiFi.setAutoReconnect(false);

    // ESP32-C3 has a documented issue where full TX power causes the AP to
    // fail to decode auth frames, manifesting as repeated AUTH_EXPIRE —
    // see espressif/arduino-esp32#6767. Lower power works around it.
    WiFi.setTxPower(WIFI_POWER_8_5dBm);
    esp_wifi_set_ps(WIFI_PS_NONE);

    WiFi.disconnect();
    delay(1000);

    if (!hasBssid) {
        Serial.printf("Scanning for %s...\n", WIFI_SSID);
        int found = WiFi.scanNetworks();
        int32_t bestRssi = -999;

        for (int i = 0; i < found; i++) {
            int ch = WiFi.channel(i);
            if (WiFi.SSID(i) == WIFI_SSID && ch <= 13 && WiFi.RSSI(i) > bestRssi) {
                bestRssi      = WiFi.RSSI(i);
                savedChannel  = ch;
                memcpy(savedBssid, WiFi.BSSID(i), 6);
                hasBssid = true;
            }
        }
        WiFi.scanDelete();

        if (!hasBssid) {
            Serial.println("No 2.4GHz AP found");
            return false;
        }
        Serial.printf("AP found on ch%d (%d dBm) — saved to RTC\n", savedChannel, bestRssi);
    }

    Serial.printf("Connecting to %s", WIFI_SSID);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD, savedChannel, savedBssid);

    // Disable PMF (802.11w) — some routers negotiate it even under plain
    // WPA2, and it's a known cause of repeated AUTH_EXPIRE on this stack.
    wifi_config_t conf;
    if (esp_wifi_get_config(WIFI_IF_STA, &conf) == ESP_OK) {
        conf.sta.pmf_cfg.capable  = false;
        conf.sta.pmf_cfg.required = false;
        esp_wifi_set_config(WIFI_IF_STA, &conf);
        esp_wifi_disconnect();
        esp_wifi_connect();
    }

    for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) {
        delay(500);
        Serial.print(".");
    }

    if (WiFi.status() != WL_CONNECTED) {
        Serial.printf("\nFailed to connect — wl_status_t=%d\n", WiFi.status());
        hasBssid = false;
        return false;
    }

    Serial.printf("\nConnected! IP: %s\n", WiFi.localIP().toString().c_str());

    // Keep DHCP-assigned IP/gateway but override DNS — some routers' own
    // resolver is flaky right after a fresh connection, causing
    // intermittent hostByName() failures on the first request.
    WiFi.config(IPAddress((uint32_t)0), IPAddress((uint32_t)0), IPAddress((uint32_t)0),
                IPAddress(8, 8, 8, 8), IPAddress(1, 1, 1, 1));

    delay(500);
    return true;
}

static void postToThingSpeak(float t1, bool ok1, float h1, float t2, bool ok2, float h2,
                              float ahOutside, float ahInside) {
    String url = "http://api.thingspeak.com/update?api_key=";
    url += TS_API_KEY;
    if (ok1) { url += "&field1=" + String(t1, 2); url += "&field2=" + String(h1, 2); url += "&field7=" + String(ahOutside, 2); }
    if (ok2) { url += "&field3=" + String(t2, 2); url += "&field4=" + String(h2, 2); url += "&field6=" + String(ahInside, 2); }
    if (ok1 && ok2) url += "&field8=" + String(ahInside - ahOutside, 2);
    url += "&field5=" + String(relayOn ? 1 : 0);

    HTTPClient http;
    http.setTimeout(5000);
    http.begin(url);
    int code = http.GET();
    if (code != 200) {
        http.end();
        delay(2000);
        http.begin(url);
        code = http.GET();
    }
    if (code == 200)
        Serial.printf("ThingSpeak OK — entry #%s\n", http.getString().c_str());
    else
        Serial.printf("ThingSpeak error: HTTP %d\n", code);
    http.end();
}

static void runCycle() {
    Serial.println("\n--- SHT40 cycle ---");

    gpio_hold_dis((gpio_num_t)RELAY_PIN);
    pinMode(RELAY_PIN, OUTPUT);
    digitalWrite(RELAY_PIN, relayOn ? LOW : HIGH);

    bus1.beginTransmission(SHT40_ADDR);
    bool outsidePresent = (bus1.endTransmission() == 0);

    float t1 = 0, h1 = 0, t2 = 0, h2 = 0;
    bool ok1 = outsidePresent && readSHT40(bus1, t1, h1);
    bool ok2 = readSHT40Soft(t2, h2);

    if (ok1) Serial.printf("Outside — %.2f °C  %.2f %%\n", t1, h1);
    if (ok2) Serial.printf("Inside  — %.2f °C  %.2f %%\n", t2, h2);

    float ahOutside = ok1 ? absHumidity(t1, h1) : 0;
    float ahInside  = ok2 ? absHumidity(t2, h2) : 0;

    if (ok1 && ok2)
        updateRelay(ahInside, ahOutside);

    if (ok1 || ok2)
        if (connectWiFi())
            postToThingSpeak(t1, ok1, h1, t2, ok2, h2, ahOutside, ahInside);
}

void setup() {
    Serial.begin(115200);
    unsigned long t0 = millis();
    while (!Serial && millis() - t0 < 3000) delay(10);

    esp_log_level_set("wifi", ESP_LOG_VERBOSE);
    esp_log_level_set("wpa", ESP_LOG_VERBOSE);

    bus1.begin(SDA1_PIN, SCL1_PIN); bus1.setTimeOut(1000);

    WiFi.onEvent(onWiFiEvent);

    runCycle();

#if DEEP_SLEEP_ENABLED
    gpio_hold_en((gpio_num_t)RELAY_PIN);
    gpio_deep_sleep_hold_en();

    Serial.printf("Sleeping %d s...\n", SLEEP_SECONDS);
    Serial.flush();
    esp_sleep_enable_timer_wakeup(SLEEP_US);
    esp_deep_sleep_start();
#endif
}

void loop() {
#if !DEEP_SLEEP_ENABLED
    Serial.printf("Waiting %d s...\n", SLEEP_SECONDS);
    delay(SLEEP_SECONDS * 1000);
    runCycle();
#endif
}
