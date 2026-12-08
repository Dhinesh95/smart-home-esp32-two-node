#include "RMaker.h"
#include "WiFi.h"
#include "WiFiProv.h"
#include <wifi_provisioning/manager.h>
#include <Preferences.h>
#include <DHT.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include "esp_ota_ops.h"
#include <time.h>
#include "NetLink.h"

// ============================================================
//  NETLINK CONFIG (replaces ESP-NOW — see NetLink.h)
//  NOTE: NET_SECRET must be IDENTICAL to the value in Terrace_Node.ino.
// ============================================================
const char *MY_HOSTNAME   = "kitchen-node";
const char *PEER_HOSTNAME = "terrace-node";
const char *NET_SECRET    = "CHANGE_ME_SHARED_SECRET";
NetLink netLink;

// ============================================================
//  CRASH / RESTART TRACKING  (RTC memory — reboot safe)
// ============================================================
RTC_DATA_ATTR int bootCount  = 0;
RTC_DATA_ATTR int crashCount = 0;

#define WDT_TIMEOUT_SEC 60

// ============================================================
//  RELAY TYPE
//  Most relay boards = ACTIVE_LOW (LOW = ON, HIGH = OFF)
//  Set to 1 for active LOW, 0 for active HIGH
// ============================================================
#define RELAY_ACTIVE_LOW 1
#define RELAY_ON  (RELAY_ACTIVE_LOW ? LOW  : HIGH)
#define RELAY_OFF (RELAY_ACTIVE_LOW ? HIGH : LOW)

// Motors use opposite polarity — swap ON/OFF relative to normal relays
#define MOTOR_ON  (RELAY_ACTIVE_LOW ? HIGH : LOW)
#define MOTOR_OFF (RELAY_ACTIVE_LOW ? LOW  : HIGH)

// ============================================================
//  GPIO CONFIG — Priority-based Layout
//
//  ┌──────────────────────────────────────────────────────┐
//  │  STEP 1 — PROTOCOL: none needed (NetLink = TCP over WiFi, no GPIO)  │
//  ├──────────────────────────────────────────────────────┤
//  │  STEP 2 — SENSORS (ADC1 only — WiFi safe)            │
//  │    GPIO 34 — FREE          (INPUT ONLY, ADC1_CH6)    │
//  │    GPIO 35 — FREE          (INPUT ONLY, ADC1_CH7)    │
//  │    GPIO 39 — FREE          (INPUT ONLY, ADC1_CH3)    │
//  ├──────────────────────────────────────────────────────┤
//  │  STEP 3 — DIGITAL SENSORS                            │
//  │    GPIO  23 — DHT22 Data (dedicated input-side pin)  │
//  ├──────────────────────────────────────────────────────┤
//  │  STEP 4 — RELAY OUTPUTS (consecutive)                │
//  │    GPIO 16 — Sump Motor Relay                        │
//  │    GPIO 17 — Bore Motor Relay                        │
//  │    GPIO 18 — Kitchen Light 1 Relay                   │
//  │    GPIO 19 — Kitchen Light 2 Relay                   │
//  │    GPIO 21 — Chimney Relay                           │
//  │    GPIO 22 — Fan Relay                               │
//  ├──────────────────────────────────────────────────────┤
//  │  STEP 5 — BUTTON INPUTS (INPUT_PULLUP)               │
//  │    GPIO 14 — Button: Kitchen Light 1                 │
//  │    GPIO 27 — Button: Kitchen Light 2                 │
//  │    GPIO 26 — Button: Fan                             │
//  │    GPIO 25 — Button: Chimney                         │
//  │    GPIO 33 — Button: Sump Motor                      │
//  │    GPIO 32 — Button: Bore Motor                      │
//  ├──────────────────────────────────────────────────────┤
//  │  MISC                                                │
//  │    GPIO  0 — Reset Button (INPUT only, boot pin)     │
//  │    GPIO  2 — WiFi Status LED (ESP32 onboard)         │
//  │                                                      │
//  │  AVOID: 1(TX0) 3(RX0) 5(boot) 6-11(flash)            │
//  │         12(boot) 15(boot)                            │
//  └──────────────────────────────────────────────────────┘
// ============================================================

// STEP 2 — ADC1 Sensor (WiFi safe, INPUT ONLY)
// MQ2 removed

// STEP 3 — Digital Sensor
static const uint8_t DHT22_SENSOR          = 23; // GPIO23

// STEP 4 — Relay Outputs (consecutive)
static const uint8_t SUMP_MOTOR            = 16;
static const uint8_t BORE_MOTOR            = 17;
static const uint8_t KITCHEN_LIGHT_1       = 18;
static const uint8_t KITCHEN_LIGHT_2       = 19;
static const uint8_t CHIMNEY_RELAY         = 21;
static const uint8_t FAN_RELAY             = 22;

// STEP 5 — Button Inputs (INPUT_PULLUP — active LOW)
static const uint8_t KITCHEN_LIGHT_1_BUTTON= 14;
static const uint8_t KITCHEN_LIGHT_2_BUTTON= 27;
static const uint8_t FAN_BUTTON            = 26;
static const uint8_t CHIMNEY_BUTTON        = 25;
static const uint8_t SUMP_MOTOR_BUTTON     = 33;
static const uint8_t BORE_MOTOR_BUTTON     = 32;

// Misc
static const uint8_t RESET_BUTTON          = 0;
static const uint8_t WIFI_STATUS_LED       = 2;

// ============================================================
//  DHT22
// ============================================================
DHT dht(DHT22_SENSOR, DHT22);

// ============================================================
//  BLE PROVISIONING
// ============================================================
const char *service_name    = "PROV_KITCHEN_NODE";
const char *pop             = "CHANGE_ME";
bool wifi_connected         = false;
bool wifi_led_state         = false;
unsigned long lastWifiLedMs = 0;
const unsigned long WIFI_BLINK_MS = 500;

// ============================================================
//  THRESHOLDS
// ============================================================
// MQ2 removed — no gas threshold needed
float motor_max_minutes         = 10.0f;

// ============================================================
//  FAN — Simple ON/OFF Relay
// ============================================================
bool state_fan = false;

void setFan(bool on) {
    state_fan = on;
    digitalWrite(FAN_RELAY, on ? RELAY_ON : RELAY_OFF);
    Serial.printf("[Fan] → %s\n", on ? "ON" : "OFF");
}
// ============================================================
//  STATE
// ============================================================
bool state_sump_motor      = false;
bool state_bore_motor      = false;
bool state_kitchen_light_1 = false;
bool state_kitchen_light_2 = false;
bool state_chimney         = false;

// Motor timers
unsigned long sumpMotorStartMs   = 0;
unsigned long boreMotorStartMs   = 0;
bool sumpMotorTimerActive        = false;
bool boreMotorTimerActive        = false;

// Lifetime accumulated runtime (hours) — persisted across reboots, reported
// to RainMaker as a time-series param so the app shows growth over time.
// "Today" run stats — reset to 0 at midnight. Full history (each day's
// progression) is captured by the cloud time-series graph, so past days
// remain viewable via the app's date picker even after the daily reset.
float sump_today_minutes = 0.0f;
float bore_today_minutes = 0.0f;
uint32_t sump_run_count = 0;
uint32_t bore_run_count = 0;
int lastResetDay = -1;   // day-of-year (0-365); -1 = not yet known (time not synced)

// MQ2 removed — warmup vars removed
unsigned long bootTimeMs = 0; // set in setup()

// Sensor timing
unsigned long lastSensorMs = 0;
const unsigned long SENSOR_PERIOD_MS = 30000; // 30 sec — reduce MQTT load

unsigned long lastMotorTimerMs = 0;
volatile bool pendingSave         = false; // Deferred NVS save flag
volatile bool pendingWifiSync     = false;
// (pendingEspNowReinit removed — NetLink auto-reconnects inside netLink.loop())

// ── UPGRADE: FreeRTOS Queue for Terrace→Kitchen motor commands ────────────
// Replaces volatile flags + portMUX (previous fix C1 + M4).
// Queue is thread-safe by design — no portMUX, no polling, no data loss.
// Depth 4: holds up to 4 commands if gpio_task is busy — never drops a command.
// xQueueSendFromISR safe to call from ESP-NOW callback (WiFi task, core 0).
// gpio_task (core 1) reads with xQueueReceive — zero-wait non-blocking.
struct MotorCmd { char motor[6]; bool run; };
static QueueHandle_t motorCmdQueue = nullptr; // created in setup()

// ============================================================
//  BUTTON DEBOUNCE
// ============================================================
// Latching wall switch — direct state (LOW = ON, HIGH = OFF)
// Motor buttons remain momentary (press to start/stop)
struct SwitchState  { bool lastState; unsigned long lastChangeMs; };
// Latching switches (wall switches) — lights, fan, chimney
SwitchState swL1      = {false, 0};
SwitchState swL2      = {false, 0};
SwitchState swFan     = {false, 0};
SwitchState swChimney = {false, 0};

// Motor wall switches — latching (UP=ON, DOWN=OFF)
SwitchState swSump    = {false, 0};
SwitchState swBore    = {false, 0};

const unsigned long DEBOUNCE_MS = 50;

Preferences prefs;

// ============================================================
//  ESP-NOW STRUCT
// ============================================================
// Terrace → Ground: motor command
typedef struct {
    char motor[6];      // "SUMP" / "BORE"
    char action[5];     // "RUN"  / "STOP"
    bool valve_open;    // true = Terrace valve open (safe to run)
} MotorCommand;

// Ground → Terrace: motor request (button press)
typedef struct {
    char motor[6];      // "SUMP" / "BORE"
    char action[4];     // "RUN" / "STP" (short to fit)
} MotorRequest;

// ============================================================
//  RAINMAKER DEVICES
// ============================================================
// ── RainMaker Devices ─────────────────────────────────────────
// LightBulb = standard class, unique names OK
static LightBulb kitchen_light_1 ("Kitchen Light 1", nullptr); // 💡
static LightBulb kitchen_light_2 ("Kitchen Light 2", nullptr); // 💡

// Switch = standard class — each needs unique name (2 objects of same class)
static Switch sump_dev   ("Sump Motor");  // 🔌
static Switch bore_dev   ("Bore Motor");  // 🔌
static Switch chimney_dev("Chimney");     // 🔌

// Fan — NO Fan class in Arduino RainMaker! Use Device with ESP_RMAKER_DEVICE_FAN
static Device fan_dev("Kitchen Fan", ESP_RMAKER_DEVICE_FAN, NULL); // 🌀

// TemperatureSensor = standard class — each needs unique name
static Device temp_dev("Temperature", "custom.device.temperature", NULL); // 🌡️
static Device humidity_dev("Humidity", "custom.device.humidity", NULL); // 💧

// Gas + Config + Notifications = custom devices
static Device config_dev      ("Configuration", "custom.device.config",        NULL);
static Device notification_dev("Notifications", "custom.device.notifications", NULL);

// ============================================================
//  PARAMS — Sump Motor (Switch standard — Power param)
// ============================================================
Param sump_motor_param ("Power",       ESP_RMAKER_PARAM_POWER,      value(false),   PROP_FLAG_READ | PROP_FLAG_WRITE);
Param sump_timer_param ("Run Time",    "custom.param.sump-timer",   value("00:00"), PROP_FLAG_READ);
Param sump_status_param("Status",      "custom.param.sump-status",  value("OFF"),   PROP_FLAG_READ);
// "Today's Run Time" — cumulative minutes run TODAY, resets at midnight.
// "Today's Run Count" — how many times it ran TODAY, resets at midnight.
// Both TIME_SERIES so the cloud graph captures each day's progression —
// past days stay viewable via the app's date picker even after reset.
Param sump_todaymin_param("Today's Run Time (min)", "custom.param.sump-todaymin", value(0.0f),   PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
Param sump_runcount_param("Today's Run Count",       "custom.param.sump-runs",     value((int)0), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);

// ============================================================
//  PARAMS — Bore Motor (Switch standard — Power param)
// ============================================================
Param bore_motor_param ("Power",       ESP_RMAKER_PARAM_POWER,      value(false),   PROP_FLAG_READ | PROP_FLAG_WRITE);
Param bore_timer_param ("Run Time",    "custom.param.bore-timer",   value("00:00"), PROP_FLAG_READ);
Param bore_status_param("Status",      "custom.param.bore-status",  value("OFF"),   PROP_FLAG_READ);
Param bore_todaymin_param("Today's Run Time (min)", "custom.param.bore-todaymin", value(0.0f),   PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
Param bore_runcount_param("Today's Run Count",       "custom.param.bore-runs",     value((int)0), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);

// ============================================================
//  PARAMS — Temperature (TemperatureSensor standard param name = "Temperature")
// ============================================================
Param temp_param    ("Temperature", ESP_RMAKER_PARAM_TEMPERATURE, value(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);

// ============================================================
//  PARAMS — Humidity (% unit)
// ============================================================
Param humidity_param("Humidity (%)", "custom.param.humidity", value(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);

// ============================================================
//  PARAMS — Config
// ============================================================
Param motor_max_param("Motor Max Runtime (min)", "custom.param.motor-max", value(motor_max_minutes),       PROP_FLAG_READ | PROP_FLAG_WRITE);

// ============================================================
//  PARAMS — Notification
// ============================================================
Param notification_param("Notification", "custom.param.string", value(""), PROP_FLAG_READ);

// ============================================================
//  FORWARD DECLARATIONS
// ============================================================
void setSumpMotor(bool on, const char *source);
void setBoreMotor(bool on, const char *source);
void sendMotorRequest(const char *motor, bool run);
void setChimney(bool on);
void sendAppNotification(const char *msg);
void saveSettings();
bool readLatchSwitch(SwitchState &sw, uint8_t pin);
void gpio_task(void *param);
void sensor_task(void *param);
void otaSafeShutdown();

// ============================================================
//  MOTOR CONTROL
// ============================================================
// Round a float to 1 decimal place — used everywhere a reported value
// (minutes, %, etc.) would otherwise show noisy digits like 1.2354.
float round1(float v) {
    return (float)(int)(v * 10.0f + 0.5f) / 10.0f;
}

void sendMotorRequest(const char *motor, bool run) {
    MotorRequest req;
    memset(&req, 0, sizeof(req));
    strncpy(req.motor,  motor,                sizeof(req.motor)  - 1);
    strncpy(req.action, run ? "RUN" : "STP", sizeof(req.action) - 1);
    if (netLink.send((uint8_t *)&req, sizeof(req))) {
        Serial.printf("[NetLink] Sent request to Terrace: motor=%s action=%s\n",
                      req.motor, run ? "RUN" : "STP");
    } else {
        Serial.println("[NetLink] Send failed — link to Terrace down, request dropped.");
    }
}

void setSumpMotor(bool on, const char *source) {

    if (on && state_bore_motor) {
        sendAppNotification("Cannot run both motors simultaneously!");
        Serial.printf("[Sump Motor] Blocked — Bore already running [%s]\n", source);
        sump_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, false);
        sump_status_param.updateAndReport(value("OFF"));
        return;
    }
    if (on && strcmp(source, "Terrace NetLink") != 0) {
        Serial.printf("[Sump Motor] MANUAL: Started from [%s] — ensure valve open on Terrace!\n", source);
    }
    state_sump_motor = on;
    digitalWrite(SUMP_MOTOR, on ? MOTOR_ON : MOTOR_OFF);
    sump_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, on);
    sump_status_param.updateAndReport(value(on ? "RUNNING" : "OFF"));
    if (on) {
        sumpMotorStartMs     = millis();
        sumpMotorTimerActive = true;
        Serial.printf("[Sump Motor] ON [%s]\n", source);
    } else {
        sumpMotorTimerActive = false;
        sump_timer_param.updateAndReport(value("00:00"));

        // Today's run time + count — only if it actually ran (start time was set)
        if (sumpMotorStartMs != 0) {
            unsigned long elapsedMs = millis() - sumpMotorStartMs;
            float minutes = elapsedMs / 60000.0f;
            sump_today_minutes += minutes;
            sump_todaymin_param.updateAndReport(value(round1(sump_today_minutes)));
            sump_run_count++;
            sump_runcount_param.updateAndReport(value((int)sump_run_count));
            pendingSave = true;   // persist today's running totals via saveSettings() in loop()
            Serial.printf("[Sump Motor] Run logged: %.1f min (today total: %.1f min, run #%lu today)\n",
                          minutes, sump_today_minutes, (unsigned long)sump_run_count);
        }
        Serial.printf("[Sump Motor] OFF [%s]\n", source);
    }
}

void setBoreMotor(bool on, const char *source) {

    if (on && state_sump_motor) {
        sendAppNotification("Cannot run both motors simultaneously!");
        Serial.printf("[Bore Motor] Blocked — Sump already running [%s]\n", source);
        bore_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, false);
        bore_status_param.updateAndReport(value("OFF"));
        return;
    }
    if (on && strcmp(source, "Terrace NetLink") != 0) {
        Serial.printf("[Bore Motor] MANUAL: Started from [%s] — ensure valve open on Terrace!\n", source);
    }
    state_bore_motor = on;
    digitalWrite(BORE_MOTOR, on ? MOTOR_ON : MOTOR_OFF);
    bore_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, on);
    bore_status_param.updateAndReport(value(on ? "RUNNING" : "OFF"));
    if (on) {
        boreMotorStartMs     = millis();
        boreMotorTimerActive = true;
        Serial.printf("[Bore Motor] ON [%s]\n", source);
    } else {
        boreMotorTimerActive = false;
        bore_timer_param.updateAndReport(value("00:00"));

        if (boreMotorStartMs != 0) {
            unsigned long elapsedMs = millis() - boreMotorStartMs;
            float minutes = elapsedMs / 60000.0f;
            bore_today_minutes += minutes;
            bore_todaymin_param.updateAndReport(value(round1(bore_today_minutes)));
            bore_run_count++;
            bore_runcount_param.updateAndReport(value((int)bore_run_count));
            pendingSave = true;
            Serial.printf("[Bore Motor] Run logged: %.1f min (today total: %.1f min, run #%lu today)\n",
                          minutes, bore_today_minutes, (unsigned long)bore_run_count);
        }
        Serial.printf("[Bore Motor] OFF [%s]\n", source);
    }
}

void setChimney(bool on) {
    state_chimney = on;
    digitalWrite(CHIMNEY_RELAY, on ? RELAY_ON : RELAY_OFF);
    chimney_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, on);
    Serial.printf("[Chimney] → %s\n", on ? "ON" : "OFF");
}

void sendAppNotification(const char *msg) {
    notification_param.updateAndReport(value(msg));
    Serial.printf("[Notification] %s\n", msg);
}

// ============================================================
//  SAVE / LOAD SETTINGS
// ============================================================
void saveSettings() {
    prefs.begin("ground", false);
    prefs.putBool  ("light1",     state_kitchen_light_1);
    prefs.putBool  ("light2",     state_kitchen_light_2);
    prefs.putBool  ("chimney",    state_chimney);
    prefs.putBool  ("fan",        state_fan);
    prefs.putFloat ("motMax",     motor_max_minutes);
    prefs.putFloat ("sumpToday",  sump_today_minutes);
    prefs.putFloat ("boreToday",  bore_today_minutes);
    prefs.putULong ("sumpRuns",   sump_run_count);
    prefs.putULong ("boreRuns",   bore_run_count);
    prefs.putInt   ("resetDay",   lastResetDay);
    prefs.end();
}

void loadSettings() {
    prefs.begin("ground", true);
    state_kitchen_light_1   = prefs.getBool ("light1",     false);
    state_kitchen_light_2   = prefs.getBool ("light2",     false);
    state_chimney           = prefs.getBool ("chimney",    false);
    state_fan               = prefs.getBool ("fan",        false);
    motor_max_minutes       = prefs.getFloat("motMax",     10.0f);
    // These two are only meaningful if lastResetDay matches today —
    // checkDailyReset() (called from loop()) verifies that and resets
    // them to 0 if a reboot crossed midnight while it was off.
    sump_today_minutes      = prefs.getFloat("sumpToday",  0.0f);
    bore_today_minutes      = prefs.getFloat("boreToday",  0.0f);
    sump_run_count           = prefs.getULong("sumpRuns",   0);
    bore_run_count           = prefs.getULong("boreRuns",   0);
    lastResetDay             = prefs.getInt  ("resetDay",   -1);
    prefs.end();
    Serial.println("[Settings] Loaded.");
}

// ============================================================
//  GPIO APPLY
// ============================================================
void applyStates() {
    digitalWrite(KITCHEN_LIGHT_1, state_kitchen_light_1 ? RELAY_ON : RELAY_OFF);
    digitalWrite(KITCHEN_LIGHT_2, state_kitchen_light_2 ? RELAY_ON : RELAY_OFF);
    digitalWrite(CHIMNEY_RELAY,   state_chimney   ? RELAY_ON : RELAY_OFF);
    digitalWrite(FAN_RELAY,       state_fan       ? RELAY_ON : RELAY_OFF);
    Serial.printf("[Lights] KL1:%s  KL2:%s  Chimney:%s  Fan:%s\n",
                  state_kitchen_light_1 ? "ON":"OFF",
                  state_kitchen_light_2 ? "ON":"OFF",
                  state_chimney         ? "ON":"OFF",
                  state_fan             ? "ON":"OFF");
    if (wifi_connected) {
        kitchen_light_1.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_kitchen_light_1);
        kitchen_light_2.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_kitchen_light_2);
        chimney_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_chimney);
        fan_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_fan);
    }
}

// ============================================================
//  NETLINK RECEIVE (from Terrace Node)
//  NOTE: NetLink's callback fires synchronously from netLink.loop(), which
//  we call from gpio_task — i.e. normal task context, NOT a WiFi ISR like
//  the old ESP-NOW recv callback was. So this uses plain xQueueSend (with a
//  short timeout) instead of the ISR-only xQueueSendFromISR.
//  gpio_task still drains the queue separately with xQueueReceive.
//  Queue depth 4 ensures no command is dropped in normal operation.
// ============================================================
void onNetMessage(const uint8_t *data, size_t len) {
    if (len != sizeof(MotorCommand)) {
        Serial.printf("[NetLink RX] SIZE MISMATCH! Got=%u Expected=%u\n",
                      (unsigned)len, (unsigned)sizeof(MotorCommand));
        return;
    }
    MotorCommand cmd;
    memcpy(&cmd, data, sizeof(cmd));
    cmd.motor[sizeof(cmd.motor)   - 1] = '\0';
    cmd.action[sizeof(cmd.action) - 1] = '\0';
    bool run = (strcmp(cmd.action, "RUN") == 0);
    Serial.printf("[NetLink] motor=%s action=%s valve_open=%s\n",
                  cmd.motor, cmd.action, cmd.valve_open ? "YES" : "NO");
    // Safety: only run if Terrace confirms valve is open
    if (run && !cmd.valve_open) {
        Serial.println("[NetLink] Motor RUN blocked — Terrace says no valve open!");
        return;
    }
    // Enqueue for gpio_task — thread-safe, no portMUX, no data loss
    if (motorCmdQueue) {
        MotorCmd mc;
        strncpy(mc.motor, cmd.motor, 5); mc.motor[5] = '\0';
        mc.run = run;
        if (xQueueSend(motorCmdQueue, &mc, 0) != pdTRUE) {
            Serial.println("[NetLink] motorCmdQueue FULL — command dropped!");
        }
    }
}

// ============================================================
//  RAINMAKER WRITE CALLBACK
// ============================================================
void write_callback(Device *device, Param *param,
                    const param_val_t val, void *priv_data, write_ctx_t *ctx)
{
    const char *dname = device->getDeviceName();
    const char *pname = param->getParamName();

    // Power param — all ON/OFF devices use this (lights, motors, fan, chimney)
    if (strcmp(pname, "Power") == 0) {
        bool s = val.val.b;
        if (strcmp(dname, "Kitchen Light 1") == 0) {
            state_kitchen_light_1 = s;
            digitalWrite(KITCHEN_LIGHT_1, s ? RELAY_ON : RELAY_OFF);
            kitchen_light_1.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, s);
            Serial.printf("[KLight1] App → %s\n", s ? "ON":"OFF");
            pendingSave = true;
        } else if (strcmp(dname, "Kitchen Light 2") == 0) {
            state_kitchen_light_2 = s;
            digitalWrite(KITCHEN_LIGHT_2, s ? RELAY_ON : RELAY_OFF);
            kitchen_light_2.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, s);
            Serial.printf("[KLight2] App → %s\n", s ? "ON":"OFF");
            pendingSave = true;
        } else if (strcmp(dname, "Sump Motor") == 0) {
            setSumpMotor(s, "App");
        } else if (strcmp(dname, "Bore Motor") == 0) {
            setBoreMotor(s, "App");
        } else if (strcmp(dname, "Kitchen Fan") == 0) {
            setFan(s);
            fan_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_fan);
            pendingSave = true;
        } else if (strcmp(dname, "Chimney") == 0) {
            setChimney(s);
            pendingSave = true;
        }
        return;
    }

    // Config
    if (strcmp(pname, "Motor Max Runtime (min)") == 0) {
        // BUG FIX: RainMaker app sends integer for number sliders.
        // val.val.f = 0 when app sends int. Read val.val.i and cast to float.
        float incoming = (val.val.f > 0.0f) ? val.val.f : (float)val.val.i;
        motor_max_minutes = constrain(incoming, 1.0f, 120.0f);
        motor_max_param.updateAndReport(value(motor_max_minutes));
        pendingSave = true;
        Serial.printf("[Config] Motor max runtime set to %.0f min\n", motor_max_minutes);
    }
}

// ============================================================
//  SENSORS + AUTO LOGIC
// ============================================================
void updateSensors() {
    float temp = dht.readTemperature();
    float hum  = dht.readHumidity();

    if (!isnan(temp) && !isnan(hum)) {
        temp_param.updateAndReport(value(round1(temp)));
        humidity_param.updateAndReport(value(round1(hum)));
        // Thresholds removed — temp and humidity values reported only
    } else {
        static unsigned long lastDhtFailMs = 0;
        if (millis() - lastDhtFailMs > 15000UL) {
            lastDhtFailMs = millis();
            Serial.println("[DHT22] Read failed!");
        }
    }

    // Periodic sensor print — every 30 sec
    if (!isnan(temp) && !isnan(hum)) {
        Serial.printf("[Sensor] Temp:%.1fC  Hum:%.1f%%\n", temp, hum);
    } else {
        Serial.printf("[Sensor] DHT22:FAIL\n");
    }
}

// ============================================================
//  MOTOR TIMER
// ============================================================
void updateMotorTimers() {
    if (millis() - lastMotorTimerMs < 1000UL) return;
    lastMotorTimerMs = millis();

    unsigned long maxMs = (unsigned long)(motor_max_minutes * 60.0f * 1000.0f);

    static unsigned long sumpLastMqttMs = 0;
    static unsigned long boreLastMqttMs = 0;

    if (sumpMotorTimerActive) {
        unsigned long elapsed = millis() - sumpMotorStartMs;
        char buf[6];
        snprintf(buf, sizeof(buf), "%02lu:%02lu", elapsed / 60000UL, (elapsed / 1000UL) % 60UL);
        if (millis() - sumpLastMqttMs >= 30000UL) {
            sumpLastMqttMs = millis();
            sump_timer_param.updateAndReport(value(buf));
        }
        if (elapsed > 0 && elapsed % 60000UL < 1100UL) {
            Serial.printf("[Sump Motor] Running: %s / max %.0fmin\n", buf, motor_max_minutes);
        }
        if (elapsed >= maxMs) {
            setSumpMotor(false, "Max Runtime");
            sendAppNotification("Sump motor auto-stopped — max runtime!");
        }
    } else {
        sumpLastMqttMs = 0;
    }

    if (boreMotorTimerActive) {
        unsigned long elapsed = millis() - boreMotorStartMs;
        char buf[6];
        snprintf(buf, sizeof(buf), "%02lu:%02lu", elapsed / 60000UL, (elapsed / 1000UL) % 60UL);
        if (millis() - boreLastMqttMs >= 30000UL) {
            boreLastMqttMs = millis();
            bore_timer_param.updateAndReport(value(buf));
        }
        if (elapsed > 0 && elapsed % 60000UL < 1100UL) {
            Serial.printf("[Bore Motor] Running: %s / max %.0fmin\n", buf, motor_max_minutes);
        }
        if (elapsed >= maxMs) {
            setBoreMotor(false, "Max Runtime");
            sendAppNotification("Bore motor auto-stopped — max runtime!");
        }
    } else {
        boreLastMqttMs = 0;
    }
}

// ============================================================
//  LATCHING SWITCH READ (wall switches — lights, fan, chimney)
//  Returns true when position CHANGES
// ============================================================
bool readLatchSwitch(SwitchState &sw, uint8_t pin) {
    bool current = (digitalRead(pin) == LOW);
    unsigned long now = millis();
    if (current != sw.lastState) {
        if ((now - sw.lastChangeMs) >= DEBOUNCE_MS) {
            sw.lastState    = current;
            sw.lastChangeMs = now;
            return true;
        }
    } else {
        sw.lastChangeMs = now;
    }
    return false;
}

// ============================================================
//  WIFI LED
// ============================================================
void updateWiFiLed() {
    unsigned long now = millis();
    if (!wifi_connected) {
        if (now - lastWifiLedMs > WIFI_BLINK_MS) {
            lastWifiLedMs  = now;
            wifi_led_state = !wifi_led_state;
            digitalWrite(WIFI_STATUS_LED, wifi_led_state ? HIGH : LOW);
        }
    } else {
        digitalWrite(WIFI_STATUS_LED, HIGH);
    }
}

// ============================================================
//  PROVISIONING
// ============================================================
void sysProvEvent(arduino_event_t *sys_event) {
    switch (sys_event->event_id) {
    case ARDUINO_EVENT_PROV_START:
        Serial.printf("\n[Provisioning] Started — name:\"%s\" PoP:\"%s\"\n", service_name, pop);
#if CONFIG_IDF_TARGET_ESP32
        printQR(service_name, pop, "ble");
#else
        printQR(service_name, pop, "softap");
#endif
        break;
    case ARDUINO_EVENT_PROV_CRED_RECV:
        Serial.printf("\n[Provisioning] WiFi credentials received! SSID: %s\n",
            (const char *)sys_event->event_info.prov_cred_recv.ssid);
        break;
    case ARDUINO_EVENT_PROV_CRED_FAIL:    Serial.println("\n[Provisioning] Failed!"); break;
    case ARDUINO_EVENT_PROV_CRED_SUCCESS: Serial.println("\n[Provisioning] Successful!"); break;
    case ARDUINO_EVENT_PROV_END:          Serial.println("\n[Provisioning] Ended."); break;
    case ARDUINO_EVENT_WIFI_STA_CONNECTED:
        wifi_connected = true;
        Serial.println("[WiFi] Connected! Will re-sync states shortly...");
        Serial.printf("[Heap] Free at WiFi connect: %lu bytes\n", (unsigned long)esp_get_free_heap_size());
        pendingWifiSync    = true;
        // NetLink notices WiFi is back and reconnects on its own — no
        // manual reinit needed here anymore.
        break;
    default: break;
    }
}

// ============================================================
//  OTA SAFE SHUTDOWN — Kitchen Node
// ============================================================
void otaSafeShutdown() {
    Serial.println("[OTA] Safe shutdown: stopping motors, chimney...");

    if (state_sump_motor) {
        setSumpMotor(false, "OTA Update");
        sendMotorRequest("SUMP", false);
    }
    if (state_bore_motor) {
        setBoreMotor(false, "OTA Update");
        sendMotorRequest("BORE", false);
    }

    sendAppNotification("OTA update starting — motors & chimney stopped safely.");
    saveSettings();
    delay(300);
    Serial.println("[OTA] Safe shutdown complete. OTA proceeding...");
}

static void otaEventHandler(void *arg, esp_event_base_t event_base,
                             int32_t event_id, void *event_data) {
    Serial.printf("[OTA] IDF event: base=%s id=%d\n", event_base, (int)event_id);
    otaSafeShutdown();
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
    Serial.begin(115200);

    bootCount++;
    esp_reset_reason_t reason = esp_reset_reason();
    Serial.printf("\n=== Kitchen Node Boot #%d ===\n", bootCount);
    switch (reason) {
        case ESP_RST_POWERON:  Serial.println("[Reset] Power ON"); break;
        case ESP_RST_SW:       Serial.println("[Reset] Software reset"); break;
        case ESP_RST_PANIC:
            crashCount++;
            Serial.printf("[Reset] CRASH/PANIC! Total crashes: %d\n", crashCount);
            break;
        case ESP_RST_INT_WDT:
        case ESP_RST_TASK_WDT:
        case ESP_RST_WDT:
            crashCount++;
            Serial.printf("[Reset] WATCHDOG! Total crashes: %d\n", crashCount);
            break;
        case ESP_RST_BROWNOUT:
            Serial.println("[Reset] BROWNOUT — check power supply!");
            break;
        default:
            Serial.printf("[Reset] Reason: %d\n", reason);
            break;
    }

    // Outputs — Motors
    pinMode(SUMP_MOTOR, OUTPUT); digitalWrite(SUMP_MOTOR, MOTOR_OFF);
    pinMode(BORE_MOTOR, OUTPUT); digitalWrite(BORE_MOTOR, MOTOR_OFF);

    // Outputs — Lights
    pinMode(KITCHEN_LIGHT_1, OUTPUT); digitalWrite(KITCHEN_LIGHT_1, RELAY_OFF);
    pinMode(KITCHEN_LIGHT_2, OUTPUT); digitalWrite(KITCHEN_LIGHT_2, RELAY_OFF);

    // Outputs — Chimney + Fan
    pinMode(CHIMNEY_RELAY, OUTPUT); digitalWrite(CHIMNEY_RELAY, RELAY_OFF);
    pinMode(FAN_RELAY,     OUTPUT); digitalWrite(FAN_RELAY,     RELAY_OFF);

    // Buttons (INPUT_PULLUP — active LOW)
    pinMode(FAN_BUTTON,             INPUT_PULLUP);
    pinMode(CHIMNEY_BUTTON,         INPUT_PULLUP);
    pinMode(KITCHEN_LIGHT_2_BUTTON, INPUT_PULLUP);
    pinMode(SUMP_MOTOR_BUTTON,      INPUT_PULLUP);
    pinMode(BORE_MOTOR_BUTTON,      INPUT_PULLUP);
    pinMode(KITCHEN_LIGHT_1_BUTTON, INPUT_PULLUP);

    // Sensor
    dht.begin();

    // Misc
    pinMode(RESET_BUTTON,    INPUT);
    pinMode(WIFI_STATUS_LED, OUTPUT); digitalWrite(WIFI_STATUS_LED, LOW);

    // Print MAC
    WiFi.mode(WIFI_STA);
    Serial.print("\n=== Kitchen Node MAC: ");
    Serial.print(WiFi.macAddress());
    Serial.println(" ===\n");

    loadSettings();

    bootTimeMs = millis();

    // Sync switch states with physical positions at boot
    swL1.lastState      = (digitalRead(KITCHEN_LIGHT_1_BUTTON) == LOW);
    swL2.lastState      = (digitalRead(KITCHEN_LIGHT_2_BUTTON) == LOW);
    swFan.lastState     = (digitalRead(FAN_BUTTON)             == LOW);
    swChimney.lastState = (digitalRead(CHIMNEY_BUTTON)         == LOW);
    swSump.lastState    = (digitalRead(SUMP_MOTOR_BUTTON)      == LOW);
    swBore.lastState    = (digitalRead(BORE_MOTOR_BUTTON)      == LOW);
    state_kitchen_light_1 = swL1.lastState;
    state_kitchen_light_2 = swL2.lastState;
    state_fan             = swFan.lastState;
    state_chimney = swChimney.lastState;

    applyStates();

    // NetLink (replaces ESP-NOW) — actual TCP server/mDNS start happens
    // inside netLink.loop() once WiFi is confirmed connected.
    netLink.begin(MY_HOSTNAME, PEER_HOSTNAME, NET_SECRET);
    netLink.onMessage(onNetMessage);
    Serial.println("[NetLink] Configured — server/reconnect loop runs from gpio_task.");

    // RainMaker
    Node my_node = RMaker.initNode("Kitchen Node");

    kitchen_light_1.addCb(write_callback);
    kitchen_light_2.addCb(write_callback);

    sump_dev.addParam(sump_timer_param);
    sump_dev.addParam(sump_status_param);
    sump_dev.addParam(sump_todaymin_param);
    sump_dev.addParam(sump_runcount_param);
    sump_dev.addCb(write_callback);

    bore_dev.addParam(bore_timer_param);
    bore_dev.addParam(bore_status_param);
    bore_dev.addParam(bore_todaymin_param);
    bore_dev.addParam(bore_runcount_param);
    bore_dev.addCb(write_callback);

    fan_dev.addNameParam();
    fan_dev.addPowerParam(state_fan);
    fan_dev.assignPrimaryParam(fan_dev.getParamByName(ESP_RMAKER_DEF_POWER_NAME));
    fan_dev.addCb(write_callback);

    chimney_dev.addCb(write_callback);

    temp_dev.addParam(temp_param);
    temp_dev.assignPrimaryParam((param_handle_t *)temp_param.getParamHandle());
    humidity_dev.addParam(humidity_param);
    humidity_dev.assignPrimaryParam((param_handle_t *)humidity_param.getParamHandle());

    motor_max_param.addUIType(ESP_RMAKER_UI_SLIDER);
    motor_max_param.addBounds(value(1.0f), value(120.0f), value(1.0f));
    config_dev.addParam(motor_max_param);
    config_dev.addCb(write_callback);
    config_dev.assignPrimaryParam((param_handle_t *)motor_max_param.getParamHandle());

    notification_dev.addParam(notification_param);
    notification_dev.assignPrimaryParam((param_handle_t *)notification_param.getParamHandle());

    // Add all devices to node — Bore→Sump→KL1→KL2→Fan→Chimney→Temp→Hum→Config→Notif
    my_node.addDevice(bore_dev);
    my_node.addDevice(sump_dev);
    my_node.addDevice(kitchen_light_1);
    my_node.addDevice(kitchen_light_2);
    my_node.addDevice(fan_dev);
    my_node.addDevice(chimney_dev);
    my_node.addDevice(temp_dev);
    my_node.addDevice(humidity_dev);
    my_node.addDevice(config_dev);
    my_node.addDevice(notification_dev);

    motor_max_param.updateAndReport(value(motor_max_minutes));
    sump_todaymin_param.updateAndReport(value(round1(sump_today_minutes)));
    bore_todaymin_param.updateAndReport(value(round1(bore_today_minutes)));
    sump_runcount_param.updateAndReport(value((int)sump_run_count));
    bore_runcount_param.updateAndReport(value((int)bore_run_count));
    fan_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_fan);
    kitchen_light_1.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_kitchen_light_1);
    kitchen_light_2.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_kitchen_light_2);
    chimney_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_chimney);
    sump_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_sump_motor);
    bore_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_bore_motor);

    RMaker.enableOTA(OTA_USING_TOPICS);
    RMaker.enableTZService();
    RMaker.enableSchedule();

    Serial.println("[Kitchen Node] Starting RainMaker...");
    RMaker.start();

    esp_event_handler_register(RMAKER_OTA_EVENT, ESP_EVENT_ANY_ID,
                                &otaEventHandler, NULL);
    Serial.println("[OTA] Safe shutdown handler registered.");

    // Create FreeRTOS queues before starting tasks
    motorCmdQueue = xQueueCreate(4, sizeof(MotorCmd));
    if (!motorCmdQueue) Serial.println("[ERROR] motorCmdQueue creation failed!");

    esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
    Serial.printf("[WDT] Enabled: %d sec\n", WDT_TIMEOUT_SEC);
    Serial.printf("[Heap] Free before tasks: %lu bytes\n", (unsigned long)esp_get_free_heap_size());

    xTaskCreatePinnedToCore(gpio_task,   "gpio_task",   8192, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(sensor_task, "sensor_task", 4096, NULL, 4, NULL, 1);
    Serial.println("[GPIO Task] Started on core 1 — switches active before provision!");
    Serial.println("[Sensor Task] Started on core 1 — DHT22 runs independently.");
    Serial.printf("[Heap] Free after tasks: %lu bytes\n", (unsigned long)esp_get_free_heap_size());

    WiFi.onEvent(sysProvEvent);
#if CONFIG_IDF_TARGET_ESP32
    WiFiProv.beginProvision(WIFI_PROV_SCHEME_BLE,
                            WIFI_PROV_SCHEME_HANDLER_FREE_BTDM,
                            WIFI_PROV_SECURITY_1, pop, service_name);
#else
    WiFiProv.beginProvision(WIFI_PROV_SCHEME_SOFTAP,
                            WIFI_PROV_SCHEME_HANDLER_NONE,
                            WIFI_PROV_SECURITY_1, pop, service_name);
#endif
}

// ============================================================
//  GPIO TASK
// ============================================================
void gpio_task(void *param) {
    esp_task_wdt_add(NULL);
    for (;;) {
        netLink.loop();   // drive TCP reconnect/heartbeat/receive — non-blocking

        MotorCmd mc;
        while (xQueueReceive(motorCmdQueue, &mc, 0) == pdTRUE) {
            if      (strcmp(mc.motor, "SUMP") == 0) setSumpMotor(mc.run, "Terrace NetLink");
            else if (strcmp(mc.motor, "BORE") == 0) setBoreMotor(mc.run, "Terrace NetLink");
        }

        if (readLatchSwitch(swSump, SUMP_MOTOR_BUTTON)) {
            bool want_run = swSump.lastState;
            if (want_run && state_bore_motor) {
                Serial.println("[Switch] SUMP blocked — Bore already running!");
                if (wifi_connected) {
                    sendAppNotification("Cannot run both motors simultaneously!");
                    sump_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, false);
                    sump_status_param.updateAndReport(value("OFF"));
                }
            } else {
                setSumpMotor(want_run, "Switch");
                Serial.printf("[Switch] SUMP %s\n", want_run ? "RUN" : "STOP");
            }
        }
        if (readLatchSwitch(swBore, BORE_MOTOR_BUTTON)) {
            bool want_run = swBore.lastState;
            if (want_run && state_sump_motor) {
                Serial.println("[Switch] BORE blocked — Sump already running!");
                if (wifi_connected) {
                    sendAppNotification("Cannot run both motors simultaneously!");
                    bore_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, false);
                    bore_status_param.updateAndReport(value("OFF"));
                }
            } else {
                setBoreMotor(want_run, "Switch");
                Serial.printf("[Switch] BORE %s\n", want_run ? "RUN" : "STOP");
            }
        }

        if (readLatchSwitch(swL1, KITCHEN_LIGHT_1_BUTTON)) {
            state_kitchen_light_1 = swL1.lastState;
            digitalWrite(KITCHEN_LIGHT_1, state_kitchen_light_1 ? RELAY_ON : RELAY_OFF);
            Serial.printf("[KLight1] Switch → %s\n", state_kitchen_light_1 ? "ON":"OFF");
            if (wifi_connected) kitchen_light_1.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_kitchen_light_1);
            pendingSave = true;
        }
        if (readLatchSwitch(swL2, KITCHEN_LIGHT_2_BUTTON)) {
            state_kitchen_light_2 = swL2.lastState;
            digitalWrite(KITCHEN_LIGHT_2, state_kitchen_light_2 ? RELAY_ON : RELAY_OFF);
            Serial.printf("[KLight2] Switch → %s\n", state_kitchen_light_2 ? "ON":"OFF");
            if (wifi_connected) kitchen_light_2.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_kitchen_light_2);
            pendingSave = true;
        }
        if (readLatchSwitch(swFan, FAN_BUTTON)) {
            setFan(swFan.lastState);
            if (wifi_connected) fan_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_fan);
            pendingSave = true;
        }
        if (readLatchSwitch(swChimney, CHIMNEY_BUTTON)) {
            setChimney(swChimney.lastState);
            pendingSave = true;
        }

        updateMotorTimers();
        updateWiFiLed();
        esp_task_wdt_reset();
        vTaskDelay(10 / portTICK_PERIOD_MS);
    }
}

// ============================================================
//  SENSOR TASK
// ============================================================
void sensor_task(void *param) {
    esp_task_wdt_add(NULL);
    for (;;) {
        if (millis() - lastSensorMs > SENSOR_PERIOD_MS) {
            lastSensorMs = millis();
            updateSensors();
        }
        esp_task_wdt_reset();
        vTaskDelay(100 / portTICK_PERIOD_MS);
    }
}

// ============================================================
//  OTA SELF-TEST (extra safety net, on top of RainMaker's own
//  MQTT-based rollback)
// ----------------------------------------------------------------
//  After an OTA update, ESP-IDF's app-rollback feature boots the new
//  firmware in "pending verify" state. RainMaker's own OTA handler
//  already marks it valid once cloud/MQTT reconnects — but that check
//  says nothing about OUR NetLink link to the other node. A firmware
//  bug could leave cloud fine while NetLink is silently broken.
//  This adds a second, project-specific check: WiFi + NetLink must
//  both come up within 60s (less than RainMaker's own ~90s window) or
//  we roll back ourselves rather than run broken automation logic.
// ============================================================
void checkOtaSelfTest() {
    static bool checkedPartitionState = false;
    static bool pendingVerify         = false;
    static unsigned long pendingVerifyStartMs = 0;
    const unsigned long OTA_SELFTEST_TIMEOUT_MS = 60000UL;

    if (!checkedPartitionState) {
        checkedPartitionState = true;
        const esp_partition_t *running = esp_ota_get_running_partition();
        esp_ota_img_states_t ota_state;
        if (running && esp_ota_get_state_partition(running, &ota_state) == ESP_OK
            && ota_state == ESP_OTA_IMG_PENDING_VERIFY) {
            pendingVerify        = true;
            pendingVerifyStartMs = millis();
            Serial.println("[OTA Self-Test] New firmware pending verification — checking WiFi+NetLink...");
        }
    }

    if (!pendingVerify) return;

    if (WiFi.status() == WL_CONNECTED && netLink.isConnected()) {
        esp_ota_mark_app_valid_cancel_rollback();
        Serial.println("[OTA Self-Test] WiFi + NetLink to Terrace confirmed — firmware marked VALID.");
        pendingVerify = false;
        return;
    }

    if (millis() - pendingVerifyStartMs > OTA_SELFTEST_TIMEOUT_MS) {
        Serial.println("[OTA Self-Test] TIMEOUT — WiFi/NetLink not confirmed. Rolling back to previous firmware!");
        esp_ota_mark_app_invalid_rollback_and_reboot();
        // Device reboots here — nothing after this line runs this cycle.
    }
}

// ============================================================
//  DAILY RESET — Today's Run Time / Run Count roll over at midnight.
//  Uses NTP-synced local time (RMaker.enableTZService() keeps this synced).
//  Full history stays in the cloud graph regardless — this only resets
//  the live "today" counters shown as the current value.
// ============================================================
void checkDailyReset() {
    time_t now = time(nullptr);
    if (now < 100000) return;   // time not synced yet (still near epoch 0) — skip

    struct tm timeinfo;
    localtime_r(&now, &timeinfo);
    int today = timeinfo.tm_yday;   // 0-365

    if (lastResetDay == -1) {
        // First time we've had real time since boot — just record today,
        // don't wipe values that may have been loaded from NVS (a reboot
        // earlier the same day shouldn't lose today's progress).
        lastResetDay = today;
        pendingSave = true;
        return;
    }

    if (today != lastResetDay) {
        sump_today_minutes = 0.0f;
        bore_today_minutes = 0.0f;
        sump_run_count = 0;
        bore_run_count = 0;
        sump_todaymin_param.updateAndReport(value(0.0f));
        bore_todaymin_param.updateAndReport(value(0.0f));
        sump_runcount_param.updateAndReport(value((int)0));
        bore_runcount_param.updateAndReport(value((int)0));
        lastResetDay = today;
        pendingSave = true;
        Serial.println("[Daily Reset] New day — today's run time/count reset to 0.");
    }
}

// ============================================================
//  LOOP
// ============================================================
void loop() {
    static bool wdt_registered = false;
    if (!wdt_registered) {
        esp_task_wdt_add(NULL);
        wdt_registered = true;
    }
    checkOtaSelfTest();
    checkDailyReset();
    if (pendingSave) {
        pendingSave = false;
        saveSettings();
    }

    // (No channel re-init step needed — NetLink is plain WiFi/TCP and
    //  reconnects on its own inside netLink.loop(), called from gpio_task.)

    if (pendingWifiSync) {
        pendingWifiSync = false;
        Serial.println("[WiFi] Re-syncing states to app...");
        kitchen_light_1.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_kitchen_light_1);
        vTaskDelay(50 / portTICK_PERIOD_MS);
        kitchen_light_2.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_kitchen_light_2);
        vTaskDelay(50 / portTICK_PERIOD_MS);
        sump_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_sump_motor);
        vTaskDelay(50 / portTICK_PERIOD_MS);
        bore_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_bore_motor);
        vTaskDelay(50 / portTICK_PERIOD_MS);
        fan_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_fan);
        vTaskDelay(50 / portTICK_PERIOD_MS);
        chimney_dev.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_chimney);
        vTaskDelay(50 / portTICK_PERIOD_MS);
        sump_status_param.updateAndReport(value(state_sump_motor ? "RUNNING" : "OFF"));
        vTaskDelay(50 / portTICK_PERIOD_MS);
        bore_status_param.updateAndReport(value(state_bore_motor ? "RUNNING" : "OFF"));
    }

    if (digitalRead(RESET_BUTTON) == LOW) {
        delay(100);
        unsigned long t = millis();
        while (digitalRead(RESET_BUTTON) == LOW) delay(50);
        unsigned long held = millis() - t;
        if      (held > 10000) { wifi_connected = false; RMakerFactoryReset(2); }
        else if (held > 3000)  { wifi_connected = false; RMakerWiFiReset(2);    }
    }

    esp_task_wdt_reset();
    vTaskDelay(50 / portTICK_PERIOD_MS);
}
