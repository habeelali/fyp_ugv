#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>
#include <esp_task_wdt.h>

enum SystemState
{
    STATE_OFF,
    STATE_READY,
    STATE_RUNNING,
    STATE_ERROR
};
SystemState currentState = STATE_OFF;

#define BUZZER_PIN 25

#define RELAY_R1 4
#define RELAY_R2 16
#define RELAY_R3 17
#define RELAY_R4 5

#define LED_D12 12
#define LED_D14 14
#define LED_D27 27

const char *ssid = "redmi";
const char *password = "pakistan1337";
IPAddress local_IP(192, 168, 100, 99);
IPAddress gateway(192, 168, 100, 1);
IPAddress subnet(255, 255, 255, 0);

WebServer server(80);

Adafruit_INA219 ina_24v(0x40);
Adafruit_INA219 ina_5v1(0x41);
Adafruit_INA219 ina_5v2(0x44);
Adafruit_INA219 ina_3v3(0x45);

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
Adafruit_SH1106G display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

#define ACS712_PIN 34
#define ACS712_SENSITIVITY 185.0
float acs_zero_mV = 0;

#define V24_CRITICAL 18.5
#define V24_MIN 20.0
#define V24_MAX 25.0

#define V5_MIN 4.80
#define V5_MAX 5.10

#define V3_MIN 3.20
#define V3_MAX 3.35

#define CURRENT_TOLERANCE 0.05
#define MAX_24V_CURRENT 15.0

struct FaultCounters
{
    uint8_t v24_fault_count;
    uint8_t v5_fault_count;
    uint8_t v3_fault_count;
    uint8_t overcurrent_count;
    unsigned long last_fault_time;
};
FaultCounters faultCounters = {0, 0, 0, 0, 0};

#define FAULT_THRESHOLD 3
#define FAULT_RESET_TIME 5000

struct SensorData
{
    float v24, v51, v52, v33, i51, i52, i33, iACS;
    float power_24v;
    float power_5v1;
    float power_5v2;
    float power_3v3;
    float total_power;
};
SensorData currentData;

struct RelayStatus
{
    bool r1, r2, r3, r4;
};
RelayStatus relayState = {false, false, false, false};

static bool initial_sequence_complete = false;
static bool emergency_stop_active = false;
static unsigned long system_start_time = 0;
static unsigned long last_watchdog_reset = 0;
static String last_error_message = "";

float readACS712();
bool run_post();
String check_fault_detailed();
void update_sensors();
void handle_powerstats();
void handle_status();
void handle_setrelay();
void handle_start();
void handle_stop();
void handle_estop();
void safe_halt(const char *reason);
void set_relays(bool r1, bool r2, bool r3, bool r4);
void buzz(int count, int duration_ms, int pause_ms);
void run_relay_sequence();
void setup_wifi();
void setup_webserver();
void reset_fault_counters();

void sendCORSResponse(int code, const String &contentType, const String &content)
{
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(code, contentType, content);
}

void buzz(int count, int duration_ms, int pause_ms)
{
    for (int i = 0; i < count; i++)
    {
        digitalWrite(BUZZER_PIN, HIGH);
        delay(duration_ms);
        digitalWrite(BUZZER_PIN, LOW);
        if (i < count - 1)
            delay(pause_ms);
    }
}

void set_relays(bool r1, bool r2, bool r3, bool r4)
{
    digitalWrite(RELAY_R1, r1 ? LOW : HIGH);
    digitalWrite(RELAY_R2, r2 ? LOW : HIGH);
    digitalWrite(RELAY_R3, r3 ? LOW : HIGH);
    digitalWrite(RELAY_R4, r4 ? LOW : HIGH);

    relayState = {r1, r2, r3, r4};
    Serial.printf("Relays set: R1=%d R2=%d R3=%d R4=%d\n", r1, r2, r3, r4);
}

void run_relay_sequence()
{
    Serial.println("Executing Relay Sequence...");

    set_relays(true, false, false, false);
    buzz(1, 50, 0);
    delay(1000);
    set_relays(true, true, false, false);
    buzz(1, 50, 0);
    delay(1000);
    set_relays(true, true, true, false);
    buzz(1, 50, 0);
    delay(1000);
    set_relays(true, true, true, true);
    buzz(1, 50, 0);
    delay(1000);

    initial_sequence_complete = true;
}

float readACS712()
{
    int mV = analogReadMilliVolts(ACS712_PIN);
    float current = (mV - acs_zero_mV) / ACS712_SENSITIVITY;
    if (current < 0)
        current = 0;
    return current;
}

void update_sensors()
{
    currentData.v24 = ina_24v.getBusVoltage_V();
    currentData.v51 = ina_5v1.getBusVoltage_V();
    currentData.i51 = ina_5v1.getCurrent_mA() / 1000.0;
    currentData.v52 = ina_5v2.getBusVoltage_V();
    currentData.i52 = ina_5v2.getCurrent_mA() / 1000.0;
    currentData.v33 = ina_3v3.getBusVoltage_V();
    currentData.i33 = ina_3v3.getCurrent_mA() / 1000.0;
    currentData.iACS = readACS712();

    currentData.power_24v = currentData.v24 * currentData.iACS;
    currentData.power_5v1 = currentData.v51 * currentData.i51;
    currentData.power_5v2 = currentData.v52 * currentData.i52;
    currentData.power_3v3 = currentData.v33 * currentData.i33;
    currentData.total_power = currentData.power_24v + currentData.power_5v1 +
                              currentData.power_5v2 + currentData.power_3v3;
}

void reset_fault_counters()
{
    faultCounters.v24_fault_count = 0;
    faultCounters.v5_fault_count = 0;
    faultCounters.v3_fault_count = 0;
    faultCounters.overcurrent_count = 0;
    faultCounters.last_fault_time = millis();
}

String check_fault_detailed()
{
    update_sensors();

    if (millis() - faultCounters.last_fault_time > FAULT_RESET_TIME)
    {
        reset_fault_counters();
    }

    if (currentData.v24 < V24_CRITICAL)
    {
        return "CRITICAL: V24 below 18.5V";
    }

    if (currentData.iACS > MAX_24V_CURRENT)
    {
        faultCounters.overcurrent_count++;
        faultCounters.last_fault_time = millis();
        if (faultCounters.overcurrent_count >= FAULT_THRESHOLD)
        {
            return "CRITICAL: Over-current >15A";
        }
    }

    if (currentData.v24 < V24_MIN || currentData.v24 > V24_MAX)
    {
        faultCounters.v24_fault_count++;
        faultCounters.last_fault_time = millis();
        if (faultCounters.v24_fault_count >= FAULT_THRESHOLD)
        {
            return "FAULT: V24 out of range";
        }
    }

    if (currentData.v51 < V5_MIN || currentData.v51 > V5_MAX ||
        currentData.v52 < V5_MIN || currentData.v52 > V5_MAX)
    {
        faultCounters.v5_fault_count++;
        faultCounters.last_fault_time = millis();
        if (faultCounters.v5_fault_count >= FAULT_THRESHOLD)
        {
            return "FAULT: 5V rail out of range";
        }
    }

    if (currentData.v33 < V3_MIN || currentData.v33 > V3_MAX)
    {
        faultCounters.v3_fault_count++;
        faultCounters.last_fault_time = millis();
        if (faultCounters.v3_fault_count >= FAULT_THRESHOLD)
        {
            return "FAULT: 3.3V rail out of range";
        }
    }

    return "OK";
}

void handle_powerstats()
{
    update_sensors();

    const size_t capacity = JSON_OBJECT_SIZE(32);
    StaticJsonDocument<capacity> doc;

    doc["state"] = (currentState == STATE_READY) ? "READY" : (currentState == STATE_RUNNING) ? "RUNNING"
                                                         : (currentState == STATE_ERROR)     ? "ERROR"
                                                                                             : "OFF";
    doc["ip"] = WiFi.localIP().toString();
    doc["uptime_sec"] = (millis() - system_start_time) / 1000;
    doc["emergency_stop"] = emergency_stop_active;

    doc["v24"] = round(currentData.v24 * 100) / 100.0;
    doc["v51"] = round(currentData.v51 * 100) / 100.0;
    doc["v52"] = round(currentData.v52 * 100) / 100.0;
    doc["v33"] = round(currentData.v33 * 100) / 100.0;

    doc["i51"] = round(currentData.i51 * 1000) / 1000.0;
    doc["i52"] = round(currentData.i52 * 1000) / 1000.0;
    doc["i33"] = round(currentData.i33 * 1000) / 1000.0;
    doc["iACS"] = round(currentData.iACS * 100) / 100.0;

    doc["power_24v"] = round(currentData.power_24v * 10) / 10.0;
    doc["power_5v1"] = round(currentData.power_5v1 * 10) / 10.0;
    doc["power_5v2"] = round(currentData.power_5v2 * 10) / 10.0;
    doc["power_3v3"] = round(currentData.power_3v3 * 10) / 10.0;
    doc["total_power"] = round(currentData.total_power * 10) / 10.0;

    doc["v24_status"] = (currentData.v24 < V24_CRITICAL) ? "CRITICAL" : (currentData.v24 < V24_MIN) ? "WARNING"
                                                                                                    : "OK";
    doc["fault_v24"] = faultCounters.v24_fault_count;
    doc["fault_v5"] = faultCounters.v5_fault_count;
    doc["fault_v3"] = faultCounters.v3_fault_count;
    doc["fault_overcurrent"] = faultCounters.overcurrent_count;

    doc["R1_D4"] = relayState.r1;
    doc["R2_D16"] = relayState.r2;
    doc["R3_D17"] = relayState.r3;
    doc["R4_D5"] = relayState.r4;

    if (currentState == STATE_ERROR && last_error_message.length() > 0)
    {
        doc["last_error"] = last_error_message;
    }

    String output;
    serializeJson(doc, output);
    sendCORSResponse(200, "application/json", output);
}

void handle_status()
{
    update_sensors();
    String fault = check_fault_detailed();

    const size_t capacity = JSON_OBJECT_SIZE(20);
    StaticJsonDocument<capacity> doc;

    doc["state"] = (currentState == STATE_READY) ? "READY" : (currentState == STATE_RUNNING) ? "RUNNING"
                                                         : (currentState == STATE_ERROR)     ? "ERROR"
                                                                                             : "OFF";
    doc["health"] = fault;
    doc["emergency_stop"] = emergency_stop_active;
    doc["uptime_sec"] = (millis() - system_start_time) / 1000;

    doc["v24"] = round(currentData.v24 * 100) / 100.0;
    doc["v51"] = round(currentData.v51 * 100) / 100.0;
    doc["v52"] = round(currentData.v52 * 100) / 100.0;
    doc["v33"] = round(currentData.v33 * 100) / 100.0;

    doc["i24"] = round(currentData.iACS * 100) / 100.0;
    doc["i51"] = round(currentData.i51 * 1000) / 1000.0;
    doc["i52"] = round(currentData.i52 * 1000) / 1000.0;
    doc["i33"] = round(currentData.i33 * 1000) / 1000.0;

    doc["total_power"] = round(currentData.total_power * 10) / 10.0;

    doc["relays"] = String(relayState.r1) + String(relayState.r2) +
                    String(relayState.r3) + String(relayState.r4);

    if (currentState == STATE_ERROR)
    {
        doc["error_msg"] = last_error_message;
    }

    String output;
    serializeJson(doc, output);
    sendCORSResponse(200, "application/json", output);
}

void handle_start()
{
    StaticJsonDocument<128> doc;

    if (emergency_stop_active)
    {
        doc["success"] = false;
        doc["error"] = "Emergency stop active - reset required";
        String output;
        serializeJson(doc, output);
        sendCORSResponse(403, "application/json", output);
        return;
    }

    if (currentState == STATE_OFF || currentState == STATE_READY)
    {
        Serial.println("Start endpoint called. Running POST...");
        bool post_result = run_post();

        if (post_result && currentState == STATE_READY)
        {
            currentState = STATE_RUNNING;
            run_relay_sequence();
            system_start_time = millis();

            doc["success"] = true;
            doc["message"] = "System started";
            doc["state"] = "RUNNING";
        }
        else
        {
            doc["success"] = false;
            doc["error"] = "POST failed";
            doc["state"] = "ERROR";
        }
    }
    else if (currentState == STATE_RUNNING)
    {
        doc["success"] = true;
        doc["message"] = "Already running";
        doc["state"] = "RUNNING";
    }
    else
    {
        doc["success"] = false;
        doc["error"] = "Cannot start from current state";
        doc["state"] = "ERROR";
    }

    String output;
    serializeJson(doc, output);
    sendCORSResponse(200, "application/json", output);
}

void handle_stop()
{
    StaticJsonDocument<128> doc;

    if (currentState != STATE_OFF)
    {
        currentState = STATE_OFF;
        initial_sequence_complete = false;

        digitalWrite(LED_D12, LOW);
        digitalWrite(LED_D14, LOW);
        digitalWrite(LED_D27, LOW);
        set_relays(false, false, false, false);

        display.clearDisplay();
        display.setCursor(0, 0);
        display.setTextSize(2);
        display.println("STOPPED");
        display.setTextSize(1);
        display.println("Use /start");
        display.display();

        Serial.println("System stopped via endpoint.");

        doc["success"] = true;
        doc["message"] = "System stopped";
        doc["state"] = "OFF";
    }
    else
    {
        doc["success"] = true;
        doc["message"] = "Already off";
        doc["state"] = "OFF";
    }

    String output;
    serializeJson(doc, output);
    sendCORSResponse(200, "application/json", output);
}

void handle_estop()
{
    emergency_stop_active = true;
    currentState = STATE_ERROR;
    last_error_message = "EMERGENCY STOP";

    set_relays(false, false, false, false);
    digitalWrite(LED_D12, HIGH);
    digitalWrite(LED_D14, LOW);
    digitalWrite(LED_D27, HIGH);
    buzz(5, 100, 100);

    display.clearDisplay();
    display.setCursor(0, 0);
    display.setTextSize(2);
    display.println("E-STOP!");
    display.setTextSize(1);
    display.println("Reset required");
    display.display();

    Serial.println("!!! EMERGENCY STOP ACTIVATED !!!");

    StaticJsonDocument<128> doc;
    doc["success"] = true;
    doc["message"] = "Emergency stop activated";
    doc["state"] = "ERROR";
    doc["reset_required"] = true;

    String output;
    serializeJson(doc, output);
    sendCORSResponse(200, "application/json", output);
}

void handle_setrelay()
{
    StaticJsonDocument<128> doc;

    if (currentState != STATE_RUNNING && currentState != STATE_READY)
    {
        doc["success"] = false;
        doc["error"] = "System not operational";
        String output;
        serializeJson(doc, output);
        sendCORSResponse(403, "application/json", output);
        return;
    }

    if (!server.hasArg("r1") || !server.hasArg("r2") ||
        !server.hasArg("r3") || !server.hasArg("r4"))
    {
        doc["success"] = false;
        doc["error"] = "Missing parameters (r1,r2,r3,r4)";
        String output;
        serializeJson(doc, output);
        sendCORSResponse(400, "application/json", output);
        return;
    }

    bool r1 = server.arg("r1").toInt();
    bool r2 = server.arg("r2").toInt();
    bool r3 = server.arg("r3").toInt();
    bool r4 = server.arg("r4").toInt();

    set_relays(r1, r2, r3, r4);

    doc["success"] = true;
    doc["message"] = "Relays set";
    doc["r1"] = r1;
    doc["r2"] = r2;
    doc["r3"] = r3;
    doc["r4"] = r4;

    String output;
    serializeJson(doc, output);
    sendCORSResponse(200, "application/json", output);
}

void safe_halt(const char *reason)
{
    if (currentState == STATE_ERROR && emergency_stop_active)
        return;

    currentState = STATE_ERROR;
    last_error_message = String(reason);
    set_relays(false, false, false, false);

    digitalWrite(LED_D12, HIGH);
    digitalWrite(LED_D14, LOW);
    digitalWrite(LED_D27, HIGH);
    buzz(4, 150, 150);

    Serial.printf("\n!!! SYSTEM HALTED: %s !!!\n", reason);
    Serial.printf("V24=%.2f V51=%.2f V52=%.2f V33=%.2f I24=%.2f\n",
                  currentData.v24, currentData.v51, currentData.v52,
                  currentData.v33, currentData.iACS);

    display.clearDisplay();
    display.setCursor(0, 0);
    display.setTextSize(2);
    display.println("ERROR!");
    display.setTextSize(1);
    display.println(reason);
    display.printf("V24: %.2fV\n", currentData.v24);
    display.display();
}

bool run_post()
{
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SH110X_WHITE);
    display.setCursor(0, 0);
    display.println("Running POST...");
    display.display();

    long sum = 0;
    const int samples = 200;
    for (int i = 0; i < samples; i++)
    {
        sum += analogReadMilliVolts(ACS712_PIN);
        delay(2);
    }
    acs_zero_mV = sum / (float)samples;
    Serial.printf("ACS712 calibrated: %.2f mV\n", acs_zero_mV);

    bool post_success = true;
    if (!ina_24v.begin() || !ina_5v1.begin() || !ina_5v2.begin() || !ina_3v3.begin())
    {
        post_success = false;
        Serial.println("INA219 initialization failed!");
    }
    else
    {
        ina_24v.setCalibration_32V_2A();
        ina_5v1.setCalibration_32V_2A();
        ina_5v2.setCalibration_32V_2A();
        ina_3v3.setCalibration_32V_2A();
    }

    unsigned long start_time = millis();
    const unsigned long post_duration = 4000;
    while (millis() - start_time < post_duration)
    {

        if ((millis() / 200) % 2)
        {
            digitalWrite(LED_D12, HIGH);
            digitalWrite(LED_D14, HIGH);
            digitalWrite(LED_D27, HIGH);
        }
        else
        {
            digitalWrite(LED_D12, LOW);
            digitalWrite(LED_D14, LOW);
            digitalWrite(LED_D27, LOW);
        }

        update_sensors();
        bool fail = false;

        if (currentData.v24 < V24_CRITICAL)
        {
            Serial.println("POST FAIL: V24 below critical!");
            fail = true;
        }
        if (currentData.v24 < V24_MIN || currentData.v24 > V24_MAX)
            fail = true;
        if (currentData.v51 < V5_MIN || currentData.v51 > V5_MAX)
            fail = true;
        if (currentData.v52 < V5_MIN || currentData.v52 > V5_MAX)
            fail = true;
        if (currentData.v33 < V3_MIN || currentData.v33 > V3_MAX)
            fail = true;
        if (fabs(currentData.i51) > CURRENT_TOLERANCE)
            fail = true;
        if (fabs(currentData.i52) > CURRENT_TOLERANCE)
            fail = true;
        if (fabs(currentData.i33) > CURRENT_TOLERANCE)
            fail = true;
        if (fail)
            post_success = false;

        display.fillRect(0, 10, SCREEN_WIDTH, 54, SH110X_BLACK);
        display.setCursor(0, 10);
        display.printf("V24:%.2fV V51:%.2fV\n", currentData.v24, currentData.v51);
        display.printf("V52:%.2fV V33:%.2fV\n", currentData.v52, currentData.v33);
        display.printf("Status: %s\n", (post_success && !fail) ? "PASSED" : "FAILED");
        display.printf("Time: %.1fs", (float)(millis() - start_time) / 1000.0);
        display.display();
    }

    digitalWrite(LED_D12, LOW);
    digitalWrite(LED_D14, LOW);
    digitalWrite(LED_D27, LOW);

    display.clearDisplay();
    display.setCursor(0, 0);
    display.setTextSize(2);

    if (post_success)
    {
        digitalWrite(LED_D12, HIGH);
        digitalWrite(LED_D14, HIGH);
        buzz(1, 200, 0);
        currentState = STATE_READY;
        reset_fault_counters();
        display.println("READY!");
        display.setTextSize(1);
        display.println("System Ready");
        Serial.println("POST PASSED");
    }
    else
    {
        digitalWrite(LED_D27, HIGH);
        buzz(4, 100, 100);
        currentState = STATE_ERROR;
        last_error_message = "POST failed";
        display.println("POST FAILED!");
        display.setTextSize(1);
        display.println("Check connections");
        Serial.println("POST FAILED");
    }
    display.display();
    return post_success;
}

void setup_wifi()
{
    display.clearDisplay();
    display.setCursor(0, 0);
    display.println("Initializing...");
    display.display();

    WiFi.config(local_IP, gateway, subnet);
    WiFi.begin(ssid, password);

    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 20)
    {
        delay(500);
        Serial.print(".");
        attempts++;
    }

    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println("Power Mgmt System");
    display.println("-----------------");

    if (WiFi.status() == WL_CONNECTED)
    {
        display.println("WiFi: OK");
        display.print("IP: ");
        display.println(WiFi.localIP());
        Serial.print("\nWiFi: ");
        Serial.println(WiFi.localIP());
    }
    else
    {
        display.println("WiFi: FAILED");
        Serial.println("\nWiFi failed!");
    }
    display.println("Use /start");
    display.display();
    delay(1500);
}

void setup_webserver()
{
    server.on("/powerstats", HTTP_GET, handle_powerstats);
    server.on("/status", HTTP_GET, handle_status);
    server.on("/setrelay", HTTP_GET, handle_setrelay);
    server.on("/start", HTTP_GET, handle_start);
    server.on("/stop", HTTP_GET, handle_stop);
    server.on("/estop", HTTP_GET, handle_estop);

    server.on("/powerstats", HTTP_OPTIONS, []()
              {
        server.sendHeader("Access-Control-Allow-Origin", "*");
        server.sendHeader("Access-Control-Allow-Methods", "GET, OPTIONS");
        server.send(200); });

    server.begin();
    Serial.println("HTTP server started");
    Serial.println("Endpoints: /powerstats /status /start /stop /estop /setrelay");
}

void setup()
{
    Serial.begin(115200);
    Wire.begin();

    esp_task_wdt_init(10, true);
    esp_task_wdt_add(NULL);

    pinMode(LED_D12, OUTPUT);
    pinMode(LED_D14, OUTPUT);
    pinMode(LED_D27, OUTPUT);
    pinMode(RELAY_R1, OUTPUT);
    pinMode(RELAY_R2, OUTPUT);
    pinMode(RELAY_R3, OUTPUT);
    pinMode(RELAY_R4, OUTPUT);
    pinMode(BUZZER_PIN, OUTPUT);

    digitalWrite(LED_D12, LOW);
    digitalWrite(LED_D14, LOW);
    digitalWrite(LED_D27, LOW);
    digitalWrite(BUZZER_PIN, LOW);
    set_relays(false, false, false, false);

    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);

    if (!display.begin(0x3C, true))
    {
        Serial.println("SH1106 failed");
    }
    display.setTextSize(1);
    display.setTextColor(SH110X_WHITE);

    setup_wifi();
    setup_webserver();

    Serial.println("\n=== System Initialized ===");
    Serial.println("Use /start to begin");
    system_start_time = millis();
}

void loop()
{
    server.handleClient();

    if (millis() - last_watchdog_reset > 5000)
    {
        esp_task_wdt_reset();
        last_watchdog_reset = millis();
    }

    if (emergency_stop_active)
    {
        if ((millis() / 300) % 2 == 0)
        {
            buzz(2, 50, 50);
        }
        return;
    }

    if (currentState == STATE_ERROR)
    {
        if ((millis() / 500) % 2 == 0)
        {
            buzz(2, 50, 50);
        }
        return;
    }

    switch (currentState)
    {
    case STATE_OFF:
        display.clearDisplay();
        display.setCursor(0, 0);
        display.setTextSize(2);
        display.println("OFF");
        display.setTextSize(1);
        display.println("Use /start");
        display.display();
        delay(1000);
        break;

    case STATE_READY:
        digitalWrite(LED_D12, HIGH);
        digitalWrite(LED_D14, HIGH);
        digitalWrite(LED_D27, LOW);

        display.clearDisplay();
        display.setCursor(0, 0);
        display.setTextSize(2);
        display.println("READY");
        display.setTextSize(1);
        display.println("Awaiting start");
        display.display();
        delay(500);
        break;

    case STATE_RUNNING:
    {
        digitalWrite(LED_D12, HIGH);
        digitalWrite(LED_D14, HIGH);
        digitalWrite(LED_D27, HIGH);

        String fault = check_fault_detailed();

        if (fault.startsWith("CRITICAL:") || fault.startsWith("FAULT:"))
        {
            safe_halt(fault.c_str());
        }
        else
        {
            update_sensors();
            display.clearDisplay();
            display.setCursor(0, 0);
            display.setTextSize(1);

            display.println("RUNNING");
            display.printf("Up: %lus\n", (millis() - system_start_time) / 1000);

            display.setCursor(0, 20);
            display.printf("V24:%.2f V51:%.2f\n", currentData.v24, currentData.v51);
            display.printf("V33:%.2f V52:%.2f\n", currentData.v33, currentData.v52);

            display.setCursor(0, 48);
            display.setTextSize(2);
            display.printf("%.1fW", currentData.total_power);

            display.display();
            delay(500);
        }
    }
    break;

    case STATE_ERROR:
        break;
    }
}
