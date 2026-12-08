#include "RMaker.h"
#include "WiFi.h"
#include "WiFiProv.h"
#include <wifi_provisioning/manager.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include "esp_ota_ops.h"
#include "NetLink.h"

// ============================================================
//  NETLINK CONFIG (replaces ESP-NOW — see NetLink.h)
//  Both nodes are on the same bridged LAN now, so we talk over
//  TCP + mDNS instead of a MAC-addressed ESP-NOW radio link.
//  NOTE: NET_SECRET must be IDENTICAL on Terrace_Node and
//  Kitchen_Node, and ideally longer/less guessable than this
//  placeholder before you flash it to real hardware.
// ============================================================
const char *MY_HOSTNAME   = "terrace-node";   // this node's mDNS name
const char *PEER_HOSTNAME = "kitchen-node";   // the other node's mDNS name
const char *NET_SECRET    = "CHANGE_ME_SHARED_SECRET";
NetLink netLink;

// ============================================================
//  CRASH / RESTART TRACKING  (RTC memory — reboot safe)
// ============================================================
RTC_DATA_ATTR int bootCount  = 0;
RTC_DATA_ATTR int crashCount = 0;

#define WDT_TIMEOUT_SEC 60

// ============================================================
//  RELAY TYPE — Active LOW or Active HIGH
//  Most relay boards = ACTIVE_LOW (LOW = ON, HIGH = OFF)
//  Set to 1 for active LOW relay board
//  Set to 0 for active HIGH relay board
// ============================================================
#define RELAY_ACTIVE_LOW 1
#define RELAY_ON  (RELAY_ACTIVE_LOW ? LOW  : HIGH)
#define RELAY_OFF (RELAY_ACTIVE_LOW ? HIGH : LOW)

//  GPIO CONFIG — Zero-PCB Physical Layout (ESP32 DevKit V1, 30-pin)
//  Each group sits on physically CONTIGUOUS header pins so wiring follows
//  a straight run — no jumping around the board.
//
//  ┌──────────────────────────────────────────────────────┐
//  │  LEFT SIDE — SENSORS ONLY                            │
//  │    GPIO 34 — Soil Moisture ADC  (ADC1_CH6, WiFi-safe)│
//  │    GPIO 35 — (skipped: input-only, can't drive TRIG) │
//  │    GPIO 32 — Solar Tank TRIG       (digital out)     │
//  │    GPIO 33 — Solar Tank ECHO       (digital in)      │
//  │    GPIO 25 — General Tank TRIG     (digital out)     │
//  │    GPIO 26 — General Tank ECHO     (digital in)      │
//  ├──────────────────────────────────────────────────────┤
//  │  RIGHT SIDE — BUTTONS + RELAYS                       │
//  │    GPIO 23 — Button: Terrace Light 1  (PULLUP)       │
//  │    GPIO 22 — Button: Terrace Light 2  (PULLUP)       │
//  │    GPIO 21 — Button: Garden Irrigation (PULLUP)      │
//  │    GPIO 19 — Solar Water Heater Tank Valve           │
//  │    GPIO 18 — General Water Tank Valve                │
//  │    GPIO  5 — Garden Irrigation Valve (strapping pin) │
//  │    GPIO 17 — Hot Water Access Valve                  │
//  │    GPIO 16 — Terrace Light 1                         │
//  │    GPIO  4 — Terrace Light 2                         │
//  │    GPIO  0 — Reset Button (fixed, native BOOT button)│
//  │    GPIO  2 — WiFi Status LED (fixed, onboard)        │
//  ├──────────────────────────────────────────────────────┤
//  │  SPARE (unused, free for future expansion)           │
//  │    LEFT:  36, 39, 27, 14, 12, 13                     │
//  │    RIGHT: 15                                         │
//  ├──────────────────────────────────────────────────────┤
//  │  AVOID: 1(TX0) 3(RX0) 6-11(flash) 34-39 as OUTPUT    │
//  └──────────────────────────────────────────────────────┘
// ============================================================

// STEP 1 — ADC1 Sensor (WiFi-safe — ADC2 pins are unreliable while WiFi is on)
static const uint8_t SOIL_MOISTURE_ADC             = 34; // ADC1_CH6 — LEFT side

// STEP 2 — Ultrasonic Sensors — LEFT side, one contiguous 4-pin block (32,33,25,26)
static const uint8_t SOLAR_TANK_TRIG               = 32;
static const uint8_t SOLAR_TANK_ECHO               = 33;
static const uint8_t GENERAL_TANK_TRIG              = 25;
static const uint8_t GENERAL_TANK_ECHO              = 26;

// STEP 3 — Relay Outputs — RIGHT side, one contiguous run (19,18,5,17,16,4)
static const uint8_t SOLAR_WATER_HEATER_TANK_VALVE = 19; // Valve 1
static const uint8_t GENERAL_WATER_TANK_VALVE      = 18; // Valve 2
static const uint8_t GARDEN_IRRIGATION_VALVE       = 5;  // Valve 3 — strapping pin, see note below
static const uint8_t HOT_WATER_ACCESS_VALVE        = 17; // Valve 4
static const uint8_t TERRACE_LIGHT_1               = 16; // Lights Relay 1
static const uint8_t TERRACE_LIGHT_2               = 4;  // Lights Relay 2

// STEP 4 — Button Inputs (INPUT_PULLUP — active LOW) — RIGHT side, contiguous (23,22,21)
static const uint8_t TERRACE_LIGHT_1_BUTTON        = 23;
static const uint8_t TERRACE_LIGHT_2_BUTTON        = 22;
static const uint8_t GARDEN_BUTTON                 = 21;

// Misc — RIGHT side, fixed positions (unchanged from original design)
// GPIO 0 and GPIO 2 are strapping pins. GPIO0 is the board's native BOOT
// button (safe, designed for exactly this). GPIO2 already drives the WiFi
// status LED in the proven working Terrace build — leave both as-is.
static const uint8_t RESET_BUTTON                  = 0;
static const uint8_t WIFI_STATUS_LED               = 2;

// NOTE — GPIO5 (Valve 3 / Garden) is a strapping pin (must read HIGH at the
// exact boot instant; internal pull-up handles this by default). Relay
// modules don't fight that pull, so this is safe — the only visible effect
// is a possible brief relay click during the ~1-2s power-on window before
// setup() runs, same as any other output pin whose state is undefined until
// pinMode()+digitalWrite() execute. Not a functional issue.

// ============================================================
//  TANK CONFIG
// ============================================================
float SOLAR_TANK_HEIGHT_CM      = 70.0f;   // Solar tank actual height (cm)
float GENERAL_TANK_HEIGHT_CM    = 130.0f;  // General tank actual height (cm)
const float SENSOR_DEAD_ZONE_CM = 20.0f;

float solar_low          = 30.0f;
float solar_full         = 90.0f;
float general_low        = 25.0f;
float general_full       = 90.0f;
float soil_dry_threshold = 30.0f;

float garden_irrigate_minutes = 5.0f;
unsigned long getGardenMaxMs() { return (unsigned long)(garden_irrigate_minutes * 60.0f * 1000.0f); }

// ============================================================
//  MOTOR SELECT — Single Common
//  "SUMP" = Corporation  |  "BORE" = Borewell
// ============================================================
String motor_select = "BORE";

// ============================================================
//  SAFETY CONFIG
// ============================================================
const unsigned long MAX_FILL_TIME_MS  = 30UL * 60UL * 1000UL; // 30 min max fill
const int           SENSOR_FAIL_LIMIT = 3;                       // 3 fails → stop
const unsigned long DRY_RUN_CHECK_MS  = 3UL * 60UL * 1000UL;    // 3 min — if no level rise → dry run → motor cut
const float         DRY_RUN_MIN_RISE  = 2.0f;                    // minimum % rise expected in 3 min

// ============================================================
//  AUTO / MANUAL MODE
// ============================================================
bool auto_mode = true;

// ============================================================
//  ESP-NOW
// ============================================================
// Terrace → Ground: motor command (existing)
typedef struct {
    char motor[6];      // "SUMP" / "BORE"
    char action[5];     // "RUN"  / "STOP"
    bool valve_open;    // true = at least one valve is open (safe to run)
} MotorCommand;

// Ground → Terrace: motor request (button press)
typedef struct {
    char motor[6];      // "SUMP" / "BORE"
    char action[4];     // "RUN" / "STP" (short to fit)
} MotorRequest;


// ============================================================
//  BLE PROVISIONING
// ============================================================
const char *service_name    = "PROV_TERRACE_NODE";
const char *pop             = "CHANGE_ME";
bool wifi_connected         = false;
bool wifi_led_state         = false;
unsigned long lastWifiLedMs = 0;
const unsigned long WIFI_BLINK_MS = 500;

// ============================================================
//  RAINMAKER DEVICES
// ============================================================
static LightBulb terrace_light_1    ("Terrace Light 1",  nullptr);
static LightBulb terrace_light_2    ("Terrace Light 2",  nullptr);
static Device hot_water_dev         ("Hot Water",         "custom.device.hot-water", NULL);
static Device water_tanks_dev       ("Water Tanks",       "custom.device.water-tanks",   NULL);
static Device valve_control_dev     ("Valve Control",     "custom.device.valve-control", NULL);
static Device garden_irr_dev        ("Garden Irrigation", "custom.device.garden-irr",    NULL);
static Device soil_moist_dev        ("Soil Moisture",     "custom.device.soil-moisture", NULL);
static Device config_dev            ("Configuration",     "custom.device.config",        NULL);
static Device system_status_dev     ("System Status",     "custom.device.sys-status",    NULL);
static Device notification_dev      ("Notifications",     "custom.device.notifications", NULL);

// ============================================================
//  PARAMS — Water Tanks
// ============================================================
Param solar_pct_param   ("Solar Water Heater Tank %", "custom.param.solar-pct",   value(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);
Param general_pct_param ("General Water Tank %",      "custom.param.general-pct", value(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);

// ============================================================
//  PARAMS — Valve Control
// ============================================================
Param solar_valve_param    ("Solar Water Heater Tank Valve", "custom.param.solar-valve",     value(false), PROP_FLAG_READ | PROP_FLAG_WRITE);
Param general_valve_param  ("General Water Tank Valve",      "custom.param.general-valve",   value(false), PROP_FLAG_READ | PROP_FLAG_WRITE);
Param garden_valve_param   ("Garden Irrigation Valve",       "custom.param.garden-valve",    value(false), PROP_FLAG_READ); // READ only — use Garden Irrigation button to control
Param hot_water_valve_param("Hot Water Access Valve",        "custom.param.hot-water-valve", value(false), PROP_FLAG_READ | PROP_FLAG_WRITE);

// ============================================================
//  PARAMS — Garden Irrigation
// ============================================================
Param garden_toggle_param("Garden Irrigation", "custom.param.garden-toggle", value(false),                   PROP_FLAG_READ | PROP_FLAG_WRITE);
Param garden_min_param   ("Duration (min)",    "custom.param.garden-min",    value(garden_irrigate_minutes), PROP_FLAG_READ | PROP_FLAG_WRITE);
Param garden_timer_param ("Timer",             "custom.param.garden-timer",  value("00:00"),                 PROP_FLAG_READ);

// ============================================================
//  PARAMS — Soil Moisture
// ============================================================
Param soil_param("Soil Moisture (%)", "custom.param.soil", value(0.0f), PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);

// ============================================================
//  PARAMS — Configuration
// ============================================================
Param auto_mode_param     ("System Mode",                         "custom.param.auto-mode",      value(true),                   PROP_FLAG_READ | PROP_FLAG_WRITE);
Param motor_select_param  ("Motor Select",                        "custom.param.motor-select",   value("BORE"),                 PROP_FLAG_READ | PROP_FLAG_WRITE);
Param solar_low_param     ("Solar Water Heater Tank Low %",       "custom.param.solar-low",      value(solar_low),              PROP_FLAG_READ | PROP_FLAG_WRITE);
Param solar_full_param    ("Solar Water Heater Tank Full %",      "custom.param.solar-full",     value(solar_full),             PROP_FLAG_READ | PROP_FLAG_WRITE);
Param general_low_param   ("General Water Tank Low %",            "custom.param.general-low",    value(general_low),            PROP_FLAG_READ | PROP_FLAG_WRITE);
Param general_full_param  ("General Water Tank Full %",           "custom.param.general-full",   value(general_full),           PROP_FLAG_READ | PROP_FLAG_WRITE);
Param soil_thr_param      ("Soil Dry %",                          "custom.param.soil-thr",       value(soil_dry_threshold),     PROP_FLAG_READ | PROP_FLAG_WRITE);
Param solar_height_param  ("Solar Water Heater Tank Height (cm)", "custom.param.solar-height",   value(SOLAR_TANK_HEIGHT_CM),   PROP_FLAG_READ | PROP_FLAG_WRITE);
Param general_height_param("General Water Tank Height (cm)",      "custom.param.general-height", value(GENERAL_TANK_HEIGHT_CM), PROP_FLAG_READ | PROP_FLAG_WRITE);

// ============================================================
//  PARAMS — System Status
// ============================================================
Param mode_status_param     ("System Mode",                          "custom.param.mode-status",      value("AUTO"), PROP_FLAG_READ);
Param solar_sensor_param    ("Solar Water Heater Tank Sensor",       "custom.param.solar-sensor",     value("OK"),   PROP_FLAG_READ);
Param general_sensor_param  ("General Water Tank Sensor",            "custom.param.general-sensor",   value("OK"),   PROP_FLAG_READ);
Param solar_valve_st_param  ("Solar Water Heater Tank Valve Status", "custom.param.solar-valve-st",   value("OK"),   PROP_FLAG_READ);
Param general_valve_st_param("General Water Tank Valve Status",      "custom.param.general-valve-st", value("OK"),   PROP_FLAG_READ);
Param motor_run_param       ("Motor Run",                            "custom.param.motor-run",        value(false),  PROP_FLAG_READ | PROP_FLAG_TIME_SERIES);

// ============================================================
//  PARAMS — Notification
// ============================================================
Param notification_param("Notification", "custom.param.string", value(""), PROP_FLAG_READ);

// ============================================================
//  STATE
// ============================================================
bool state_terrace_light_1 = false;
bool state_terrace_light_2 = false;
bool state_solar_valve     = false;
bool state_general_valve   = false;
bool state_garden_valve    = false;
bool state_hot_water_valve = false;

bool autofill_solar   = false;
bool autofill_general = false;

bool notified_soil_dry = false;

bool          gardenActive  = false;
unsigned long gardenStartMs = 0;

unsigned long solarFillStartMs   = 0;
unsigned long generalFillStartMs = 0;

int solarSensorFails   = 0;
int generalSensorFails = 0;

float lastKnownSolarPct   = -1.0f;
float lastKnownGeneralPct = -1.0f;

float solarLevelAtOpen   = -1.0f;
float generalLevelAtOpen = -1.0f;
unsigned long solarValveOpenMs   = 0;
unsigned long generalValveOpenMs = 0;
bool solarValveChecked   = false;
bool generalValveChecked = false;

unsigned long lastSensorMs = 0;
const unsigned long SENSOR_PERIOD_MS = 60000; // 60 sec — reduce MQTT load
volatile bool pendingSave         = false; // Flag for deferred NVS save
volatile bool pendingWifiSync     = false;
// (pendingEspNowReinit removed — NetLink auto-reconnects inside netLink.loop(),
//  no manual channel/peer re-sync needed since this is plain WiFi/TCP now)

// ── UPGRADE: FreeRTOS Queues replace all volatile flag patterns ───────────
//
// motorSignalQueue: sendMotorSignal() → gpio_task (ESP-NOW send)
//   Replaces: portMUX + pendingMotorRun/Pending/Name (FIX M4)
//   Queue depth 4: buffers burst commands without data loss
//
// gardenCmdQueue: write_callback → gpio_task (garden start/stop)
//   Replaces: pendingGardenStart/Stop (FIX C2)
//   Queue depth 2: start + stop is all that's needed
//
// closeAllQueue: closeAllTankValves() → gpio_task (motor STOP send)
//   Replaces: pendingCloseAll (FIX C3)
//   Queue depth 2: prevents concurrent esp_now_send collision
//
// All queues: thread-safe by design — no portMUX, no interrupt disable,
// no missed commands, no data loss even under rapid task switching.
struct MotorSignal  { char motor[6]; bool run; };
struct GardenCmd    { bool start; };                  // true=start false=stop
struct CloseAllCmd  { bool dummy; };                  // signal only, no data

static QueueHandle_t motorSignalQueue = nullptr;
static QueueHandle_t gardenCmdQueue   = nullptr;
static QueueHandle_t closeAllQueue    = nullptr;

// Latching wall switch — direct state read with debounce
// Switch ON (closed to GND) = LOW = true
// Switch OFF (open)         = HIGH = false
struct SwitchState { bool lastState; unsigned long lastChangeMs; };
SwitchState swL1      = {false, 0};
SwitchState swL2      = {false, 0};
SwitchState swGarden  = {false, 0};
const unsigned long DEBOUNCE_MS = 50;

Preferences prefs;

// ============================================================
//  FORWARD DECLARATIONS
// ============================================================
void apply_states_and_report();
void saveSettings();
void sendAppNotification(const char *msg);
void sendMotorSignal(const String &motor, bool run);
void setValve(uint8_t pin, bool &state, bool on, Param &param);
void closeAllTankValves(const char *reason);
void startGarden();
void stopGarden();
bool anyValveOpenForMotor();
String validateMotor(const char *val);
bool readLatchSwitch(SwitchState &sw, uint8_t pin);
void gpio_task(void *param);
void sensor_task(void *param);
void onNetMessage(const uint8_t *data, size_t len);
void otaSafeShutdown();
// ── NetLink receive from Kitchen Node (motor request in auto mode) ──

void onNetMessage(const uint8_t *data, size_t len) {
    if (len != sizeof(MotorRequest)) return;
    MotorRequest req;
    memcpy(&req, data, sizeof(req));
    req.motor[sizeof(req.motor)   - 1] = '\0';
    req.action[sizeof(req.action) - 1] = '\0';
    Serial.printf("[NetLink] Kitchen request: motor=%s action=%s\n", req.motor, req.action);

    if (!auto_mode) return; // Only handle in auto mode

    bool isRun = (strcmp(req.action, "RUN") == 0);

    if (isRun) {
        // Check which tank needs fill
        bool solarLow   = (lastKnownSolarPct   >= 0.0f && lastKnownSolarPct   <= solar_low);
        bool generalLow = (lastKnownGeneralPct  >= 0.0f && lastKnownGeneralPct <= general_low);
        bool solarFull  = (lastKnownSolarPct    >= 0.0f && lastKnownSolarPct   >= solar_full);
        bool generalFull= (lastKnownGeneralPct  >= 0.0f && lastKnownGeneralPct >= general_full);

        if (solarFull && generalFull) {
            // Both tanks full — block motor
            sendAppNotification("Both tanks full! Motor not needed.");
            Serial.println("[NetLink] Both tanks full — motor request denied.");
            return;
        }

        // Open valve for lowest tank (priority: solar first)
        if (solarLow && !state_solar_valve) {
            autofill_solar = true;
            solarFillStartMs = millis();
            solarLevelAtOpen = lastKnownSolarPct;
            solarValveOpenMs = millis();
            solarValveChecked = false;
            setValve(SOLAR_WATER_HEATER_TANK_VALVE, state_solar_valve, true, solar_valve_param);
            sendMotorSignal(String(req.motor), true); // Use requested motor, not app motor_select
            char buf[80];
            snprintf(buf, sizeof(buf), "Hot Water Tank low (%.0f%%) — auto fill via Ground %s!", lastKnownSolarPct, req.motor);
            sendAppNotification(buf);
        } else if (generalLow && !state_general_valve) {
            autofill_general = true;
            generalFillStartMs = millis();
            generalLevelAtOpen = lastKnownGeneralPct;
            generalValveOpenMs = millis();
            generalValveChecked = false;
            setValve(GENERAL_WATER_TANK_VALVE, state_general_valve, true, general_valve_param);
            sendMotorSignal(String(req.motor), true);
            char buf[80];
            snprintf(buf, sizeof(buf), "General Tank low (%.0f%%) — auto fill via Ground %s!", lastKnownGeneralPct, req.motor);
            sendAppNotification(buf);
        } else if (!solarFull || !generalFull) {
            // Not critically low but not full — open solar first
            if (!state_solar_valve && !solarFull) {
                autofill_solar = true;
                solarFillStartMs = millis();
                solarLevelAtOpen = lastKnownSolarPct;
                solarValveOpenMs = millis();
                solarValveChecked = false;
                setValve(SOLAR_WATER_HEATER_TANK_VALVE, state_solar_valve, true, solar_valve_param);
                sendMotorSignal(String(req.motor), true);
            } else if (!state_general_valve && !generalFull) {
                autofill_general = true;
                generalFillStartMs = millis();
                generalLevelAtOpen = lastKnownGeneralPct;
                generalValveOpenMs = millis();
                generalValveChecked = false;
                setValve(GENERAL_WATER_TANK_VALVE, state_general_valve, true, general_valve_param);
                sendMotorSignal(String(req.motor), true);
            }
        }
    } else {
        // REQUEST_STOP — close all tank valves, stop motor
        closeAllTankValves("Motor stopped via Ground button.");
    }
}

// NOTE: The old ESP-NOW per-packet delivery-status callback (onEspNowSendCb)
// and its 3-attempt retry state are gone. TCP itself guarantees in-order,
// acknowledged delivery for as long as the connection is alive — if the
// link drops mid-send, netLink.isConnected() goes false and the callers
// below already gate every send on that check. NetLink reconnects on its
// own (see NetLink::loop()), so there's no manual re-init step anymore.


// ============================================================
//  HELPERS
// ============================================================
String validateMotor(const char *val) {
    String s = String(val);
    if (s != "SUMP" && s != "BORE") return "BORE";
    return s;
}

// Check if any valve is open that requires motor to run
// Solar/General valves OR Garden valve = motor needed
// Hot water valve = NO motor needed
bool anyValveOpenForMotor() {
    return state_solar_valve || state_general_valve || state_garden_valve;
}

void setValve(uint8_t pin, bool &state, bool on, Param &param) {
    state = on;
    digitalWrite(pin, on ? RELAY_ON : RELAY_OFF);
    param.updateAndReport(value(on));
    Serial.printf("[Valve] %s → %s\n", param.getParamName(),
                  on ? "OPEN" : "CLOSED");
}

void closeAllTankValves(const char *reason) {
    // Close relays immediately — GPIO is safe from any task
    state_solar_valve   = false; digitalWrite(SOLAR_WATER_HEATER_TANK_VALVE, RELAY_OFF);
    state_general_valve = false; digitalWrite(GENERAL_WATER_TANK_VALVE,      RELAY_OFF);
    autofill_solar      = false;
    autofill_general    = false;

    // MQTT param updates
    solar_valve_param.updateAndReport(value(false));
    general_valve_param.updateAndReport(value(false));
    motor_run_param.updateAndReport(value(false));

    // UPGRADE: xQueueSend replaces pendingCloseAll volatile flag (was FIX C3).
    // Safe to call from sensor_task or write_callback — gpio_task sends motor STOP.
    // Prevents concurrent esp_now_send collision (ESP-NOW 3-packet queue limit).
    if (!gardenActive && closeAllQueue) {
        CloseAllCmd c = { true };
        xQueueSend(closeAllQueue, &c, 0);
    }

    if (reason && strlen(reason) > 0) {
        sendAppNotification(reason);
    }
}

// ============================================================
//  GARDEN
// ============================================================
void startGarden() {
    state_solar_valve   = false; digitalWrite(SOLAR_WATER_HEATER_TANK_VALVE, RELAY_OFF);
    state_general_valve = false; digitalWrite(GENERAL_WATER_TANK_VALVE,      RELAY_OFF);
    autofill_solar      = false;
    autofill_general    = false;
    state_garden_valve  = true;  digitalWrite(GARDEN_IRRIGATION_VALVE, RELAY_ON);
    gardenStartMs       = millis();
    gardenActive        = true;  // set BEFORE sendMotorSignal — sensor_task checks this

    // Motor signal — gardenActive=true ensures sensor_task won't interfere
    sendMotorSignal(motor_select, true);
    Serial.println("[Garden] Started — irrigation ON");

    // MQTT updates — only if wifi connected, no blocking delay needed here
    // write_callback context must not block — gpio_task context is fine
    if (wifi_connected) {
        garden_valve_param.updateAndReport(value(true));
        garden_toggle_param.updateAndReport(value(true));
        solar_valve_param.updateAndReport(value(false));
        general_valve_param.updateAndReport(value(false));
    }
    sendAppNotification("Garden irrigation started.");
}

void stopGarden() {
    state_garden_valve = false; digitalWrite(GARDEN_IRRIGATION_VALVE, RELAY_OFF);
    gardenActive       = false;

    garden_valve_param.updateAndReport(value(false));
    garden_toggle_param.updateAndReport(value(false));
    garden_timer_param.updateAndReport(value("00:00"));
    // Stop motor only if no tank autofill active
    if (!autofill_solar && !autofill_general) {
        sendMotorSignal(motor_select, false);
    }
    Serial.println("[Garden] Stopped — Garden valve CLOSED → Motor STOP");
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
    case ARDUINO_EVENT_PROV_CRED_FAIL:    Serial.println("\n[Provisioning] Failed! Retry..."); break;
    case ARDUINO_EVENT_PROV_CRED_SUCCESS: Serial.println("\n[Provisioning] Successful!"); break;
    case ARDUINO_EVENT_PROV_END:          Serial.println("\n[Provisioning] Ended."); break;
    case ARDUINO_EVENT_WIFI_STA_CONNECTED:
        wifi_connected = true;
        Serial.println("[WiFi] Connected! Will re-sync states shortly...");
        Serial.printf("[Heap] Free at WiFi connect: %lu bytes\n", (unsigned long)esp_get_free_heap_size());
        pendingWifiSync    = true;
        // NetLink's own loop() will notice WiFi is back and re-establish
        // its TCP connection + mDNS on its own — no manual reinit needed.
        break;
    default: break;
    }
}

// ============================================================
//  OTA SAFE SHUTDOWN — Terrace Node
//  Registered via esp_event_handler_register using RMAKER_OTA_EVENT
//  (Arduino RainMaker's correct OTA event base — compiler-suggested)
//  Triggered just before firmware download begins.
//
//  What it does:
//  • Stops garden irrigation
//  • Closes all tank valves
//  • Sends STOP for SUMP + BORE to Ground via ESP-NOW
//  • Saves settings to NVS
//  • 300ms delay → STOP packets reach Ground before reboot
// ============================================================
void otaSafeShutdown() {
    Serial.println("[OTA] Safe shutdown: closing all valves, stopping motor...");

    if (gardenActive) {
        stopGarden();
    }

    // closeAllTankValves() sends motor STOP internally
    closeAllTankValves("OTA update — valves closed safely.");

    // Extra safety: explicitly STOP both motors on Ground
    if (netLink.isConnected()) {
        MotorCommand stopCmd;
        memset(&stopCmd, 0, sizeof(stopCmd));
        strncpy(stopCmd.motor,  "SUMP", sizeof(stopCmd.motor)  - 1);
        strncpy(stopCmd.action, "STOP", sizeof(stopCmd.action) - 1);
        stopCmd.valve_open = false;
        netLink.send((uint8_t *)&stopCmd, sizeof(stopCmd));
        delay(20);
        strncpy(stopCmd.motor, "BORE", sizeof(stopCmd.motor) - 1);
        netLink.send((uint8_t *)&stopCmd, sizeof(stopCmd));
    }

    sendAppNotification("OTA update starting — all valves closed & motors stopped safely.");
    saveSettings();
    delay(300);
    Serial.println("[OTA] Safe shutdown complete. OTA proceeding...");
}

// IDF-level OTA event handler — catches ESP_HTTPS_OTA_START reliably
static void otaEventHandler(void *arg, esp_event_base_t event_base,
                             int32_t event_id, void *event_data) {
    Serial.printf("[OTA] IDF event: base=%s id=%d\n", event_base, (int)event_id);
    otaSafeShutdown();
}

// ============================================================
//  GPIO APPLY
// ============================================================
void apply_states_and_report() {
    digitalWrite(TERRACE_LIGHT_1, state_terrace_light_1 ? RELAY_ON : RELAY_OFF);
    digitalWrite(TERRACE_LIGHT_2, state_terrace_light_2 ? RELAY_ON : RELAY_OFF);
    Serial.printf("[Lights] TL1:%s  TL2:%s\n",
                  state_terrace_light_1 ? "ON" : "OFF",
                  state_terrace_light_2 ? "ON" : "OFF");
    if (wifi_connected) {
        terrace_light_1.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_terrace_light_1);
        terrace_light_2.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_terrace_light_2);
    }
}

// ============================================================
//  SAVE / LOAD
// ============================================================
void saveSettings() {
    prefs.begin("terrace", false);
    prefs.putBool  ("light1",      state_terrace_light_1);
    prefs.putBool  ("light2",      state_terrace_light_2);
    prefs.putBool  ("autoMode",    auto_mode);
    prefs.putString("motorSelect", motor_select);
    prefs.putFloat ("solarLow",    solar_low);
    prefs.putFloat ("solarFull",   solar_full);
    prefs.putFloat ("generalLow",  general_low);
    prefs.putFloat ("generalFull", general_full);
    prefs.putFloat ("soilThr",     soil_dry_threshold);
    prefs.putFloat ("solarH",      SOLAR_TANK_HEIGHT_CM);
    prefs.putFloat ("generalH",    GENERAL_TANK_HEIGHT_CM);
    prefs.putFloat ("gardenMin",   garden_irrigate_minutes);
    prefs.end();
}

void loadSettings() {
    prefs.begin("terrace", true);
    state_terrace_light_1  = prefs.getBool  ("light1",      false);
    state_terrace_light_2  = prefs.getBool  ("light2",      false);
    auto_mode              = prefs.getBool  ("autoMode",    true);
    motor_select           = prefs.getString("motorSelect", "BORE");
    solar_low              = prefs.getFloat ("solarLow",    30.0f);
    solar_full             = prefs.getFloat ("solarFull",   90.0f);
    general_low            = prefs.getFloat ("generalLow",  25.0f);
    general_full           = prefs.getFloat ("generalFull", 90.0f);
    soil_dry_threshold     = prefs.getFloat ("soilThr",     30.0f);
    SOLAR_TANK_HEIGHT_CM   = prefs.getFloat ("solarH",      70.0f);
    GENERAL_TANK_HEIGHT_CM = prefs.getFloat ("generalH",    130.0f);
    garden_irrigate_minutes= prefs.getFloat ("gardenMin",   5.0f);
    prefs.end();
    Serial.println("[Settings] Loaded.");
}

// ============================================================
//  NOTIFICATION
// ============================================================
void sendAppNotification(const char *msg) {
    notification_param.updateAndReport(value(msg));
    Serial.printf("[Notification] %s\n", msg);
}

// ============================================================
//  sendMotorSignal (after sendAppNotification — uses it)
// ============================================================
void sendMotorSignal(const String &motor, bool run) {
    // Safety check — only in AUTO mode: block motor if no valve open
    if (run && auto_mode && !anyValveOpenForMotor()) {
        Serial.println("[Motor Signal] BLOCKED (AUTO) — no valve open!");
        motor_run_param.updateAndReport(value(false));
        return;
    }

    // UPGRADE: xQueueSend replaces portMUX volatile flag pattern (was FIX M4).
    // Thread-safe — safe to call from any task (sensor_task, write_callback, gpio_task).
    // gpio_task drains queue with xQueueReceive — no portMUX, no interrupt disable.
    if (motorSignalQueue) {
        MotorSignal ms;
        strncpy(ms.motor, motor.c_str(), 5); ms.motor[5] = '\0';
        ms.run = run;
        if (xQueueSend(motorSignalQueue, &ms, 0) != pdTRUE) {
            Serial.println("[Motor Signal] motorSignalQueue FULL — command dropped!");
        }
    }

    // MQTT update (non-critical, can be slow)
    motor_run_param.updateAndReport(value(run));
    Serial.printf("[Motor Signal] %s → %s\n", motor.c_str(), run ? "RUN" : "STOP");
}

// ============================================================
//  WRITE CALLBACK
// ============================================================
void write_callback(Device *device, Param *param,
                    const param_val_t val, void *priv_data, write_ctx_t *ctx)
{
    const char *pname = param->getParamName();

    if (strcmp(pname, "Power") == 0) {
        const char *dname = device->getDeviceName();
        if      (strcmp(dname, "Terrace Light 1") == 0) { state_terrace_light_1 = val.val.b; apply_states_and_report(); pendingSave = true; }
        else if (strcmp(dname, "Terrace Light 2") == 0) { state_terrace_light_2 = val.val.b; apply_states_and_report(); pendingSave = true; }
        return;
    }

    if (strcmp(pname, "Hot Water Access Valve") == 0) {
        state_hot_water_valve = val.val.b;
        digitalWrite(HOT_WATER_ACCESS_VALVE, val.val.b ? RELAY_ON : RELAY_OFF);
        hot_water_valve_param.updateAndReport(value(val.val.b));
        Serial.printf("[Hot Water] → %s\n", val.val.b ? "OPEN" : "CLOSED");
        return;
    }

    if (strcmp(pname, "System Mode") == 0) {
        auto_mode = val.val.b;
        auto_mode_param.updateAndReport(value(auto_mode));
        mode_status_param.updateAndReport(value(auto_mode ? "AUTO" : "MANUAL"));
        Serial.printf("[Mode] → %s\n", auto_mode ? "AUTO" : "MANUAL");
        if (auto_mode) {
            closeAllTankValves("");
            stopGarden();
            sendAppNotification("AUTO mode — system manages tanks automatically.");
        } else {
            sendAppNotification("MANUAL mode — control valves from app.");
        }
        pendingSave = true;
        return;
    }

    if (strcmp(pname, "Motor Select") == 0) {
        motor_select = validateMotor(val.val.s);
        motor_select_param.updateAndReport(value(motor_select.c_str()));
        Serial.printf("[Motor Select] → %s\n", motor_select.c_str());
        pendingSave = true;
        return;
    }

    if (strcmp(pname, "Solar Water Heater Tank Valve") == 0) {
        // Manual valve — open/close valve only, no motor signal
        autofill_solar = false;
        setValve(SOLAR_WATER_HEATER_TANK_VALVE, state_solar_valve, val.val.b, solar_valve_param);
        return;
    }
    if (strcmp(pname, "General Water Tank Valve") == 0) {
        // Manual valve — open/close valve only, no motor signal
        autofill_general = false;
        setValve(GENERAL_WATER_TANK_VALVE, state_general_valve, val.val.b, general_valve_param);
        return;
    }

    // Garden Irrigation Valve — READ only, ignore any write
    if (strcmp(pname, "Garden Irrigation Valve") == 0) {
        return; // ignore — controlled by Garden Irrigation toggle only
    }

    if (strcmp(pname, "Garden Irrigation") == 0) {
        // UPGRADE: xQueueSend replaces pendingGardenStart/Stop volatile flags (was FIX C2).
        // write_callback runs on WiFi/MQTT task — direct startGarden()/stopGarden() causes
        // re-entrant MQTT mutex deadlock. Queue enqueue is thread-safe from any context.
        if (gardenCmdQueue) {
            GardenCmd gc = { val.val.b };
            xQueueSend(gardenCmdQueue, &gc, 0);
        }
        return;
    }

    if (strcmp(pname, "Duration (min)") == 0) {
        garden_irrigate_minutes = constrain(val.val.f, 1.0f, 120.0f);
        garden_min_param.updateAndReport(value(garden_irrigate_minutes));
        pendingSave = true;
        return;
    }

    if      (strcmp(pname, "Solar Water Heater Tank Low %")       == 0) { solar_low             = constrain(val.val.f, 0.0f, 100.0f);  solar_low_param.updateAndReport(value(solar_low));               pendingSave = true; }
    else if (strcmp(pname, "Solar Water Heater Tank Full %")      == 0) { solar_full            = constrain(val.val.f, 0.0f, 100.0f);  solar_full_param.updateAndReport(value(solar_full));             pendingSave = true; }
    else if (strcmp(pname, "General Water Tank Low %")            == 0) { general_low           = constrain(val.val.f, 0.0f, 100.0f);  general_low_param.updateAndReport(value(general_low));           pendingSave = true; }
    else if (strcmp(pname, "General Water Tank Full %")           == 0) { general_full          = constrain(val.val.f, 0.0f, 100.0f);  general_full_param.updateAndReport(value(general_full));         pendingSave = true; }
    else if (strcmp(pname, "Soil Dry %")                          == 0) { soil_dry_threshold    = constrain(val.val.f, 0.0f, 100.0f);  soil_thr_param.updateAndReport(value(soil_dry_threshold));       pendingSave = true; }
    else if (strcmp(pname, "Solar Water Heater Tank Height (cm)") == 0) { SOLAR_TANK_HEIGHT_CM  = constrain(val.val.f, 10.0f, 500.0f); solar_height_param.updateAndReport(value(SOLAR_TANK_HEIGHT_CM));   pendingSave = true; }
    else if (strcmp(pname, "General Water Tank Height (cm)")      == 0) { GENERAL_TANK_HEIGHT_CM= constrain(val.val.f, 10.0f, 500.0f); general_height_param.updateAndReport(value(GENERAL_TANK_HEIGHT_CM)); pendingSave = true; }
}

// ============================================================
//  SENSOR READ
// ============================================================
float readUltrasonicCm(uint8_t trigPin, uint8_t echoPin, float tankHeightCm, const char *label) {
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);
    // 40000µs = ~6.8m max range — safe for all tank sizes
    long dur = pulseIn(echoPin, HIGH, 40000UL);
    if (dur == 0) { Serial.printf("[Calib:%s] No echo (timeout)\n", label); return -1.0f; }

    float dist = (float)dur * 0.034f / 2.0f;

    // Plausibility check — catches a FLOATING/disconnected Echo pin.
    // A disconnected sensor doesn't go silent (dur==0); it picks up
    // stray EMI/noise that pulseIn() happily reports as a "pulse", giving
    // a duration that looks real but corresponds to an impossible
    // distance. Reject anything outside the sensor's real physical range
    // instead of silently clamping it into a fake-but-plausible number.
    // Only reject truly-impossible readings (near-zero noise glitches) —
    // NOT the sensor's normal 20cm dead zone. Distances between this floor
    // and SENSOR_DEAD_ZONE_CM are real, valid close-range echoes; they fall
    // through to the dead-zone logic below, which correctly reports them
    // as "tank full" instead of a sensor failure.
    const float SENSOR_MIN_RANGE_CM = 2.0f;    // no real echo is physically shorter than this
    const float SENSOR_MAX_RANGE_CM = 600.0f;  // generous upper bound (~6m)
    if (dist < SENSOR_MIN_RANGE_CM || dist > SENSOR_MAX_RANGE_CM) {
        Serial.printf("[Calib:%s] Out-of-range raw distance: %.1f cm — treated as fail\n", label, dist);
        return -1.0f;  // treated as a failed reading — feeds the existing fail-counter
    }

    // Calibration visibility: raw sensor-to-water-surface distance, before
    // dead-zone adjustment. Watch this while manually filling/emptying the
    // tank to confirm SENSOR_DEAD_ZONE_CM and tank height match reality.
    Serial.printf("[Calib:%s] Raw distance to water: %.1f cm  (tank height: %.0f cm, dead zone: %.0f cm)\n",
                  label, dist, tankHeightCm, SENSOR_DEAD_ZONE_CM);

    float usable  = tankHeightCm - SENSOR_DEAD_ZONE_CM;
    if (usable <= 0.0f) return 0.0f;
    float waterCm = (dist <= SENSOR_DEAD_ZONE_CM) ? usable
                  : constrain(tankHeightCm - dist, 0.0f, usable);
    return waterCm;
}

float pctFromCm(float cm, float tankH) {
    float usable = tankH - SENSOR_DEAD_ZONE_CM;
    if (usable <= 0.0f) return 0.0f;
    return constrain(cm / usable * 100.0f, 0.0f, 100.0f);
}

float readSoilPct() {
    return (float)constrain(map(analogRead(SOIL_MOISTURE_ADC), 3000, 1000, 0, 100), 0, 100);
}

// ============================================================
//  SINGLE TANK FILL HANDLER
// ============================================================
bool handleTankFill(
    float pct, float &lastKnown,
    int &sensorFails, bool &autofill,
    unsigned long &fillStartMs,
    float &levelAtOpen, unsigned long &valveOpenMs, bool &valveChecked,
    uint8_t valvePin, bool &valveState, Param &valveParam,
    Param &sensorSt, Param &valveSt,
    float lowThr, float fullThr,
    const char *tankName)
{
    if (pct < 0.0f) {
        sensorFails++;
        sensorSt.updateAndReport(value("FAIL"));
        if (sensorFails >= SENSOR_FAIL_LIMIT && valveState) {
            setValve(valvePin, valveState, false, valveParam);
            autofill = false;
            sendMotorSignal(motor_select, false);
            char buf[80];
            snprintf(buf, sizeof(buf), "%s sensor fail — valve closed!", tankName);
            sendAppNotification(buf);
        }
        return false;
    }
    sensorFails = 0;
    lastKnown   = pct;
    sensorSt.updateAndReport(value("OK"));

    if (valveState && pct >= 95.0f) {
        setValve(valvePin, valveState, false, valveParam);
        autofill = false;
        sendMotorSignal(motor_select, false);
        char buf[80];
        snprintf(buf, sizeof(buf), "%s overflow! Valve closed.", tankName);
        sendAppNotification(buf);
        return false;
    }

    if (autofill && pct >= fullThr) {
        setValve(valvePin, valveState, false, valveParam);
        autofill = false;
        sendMotorSignal(motor_select, false);
        valveSt.updateAndReport(value("OK"));
        char buf[80];
        snprintf(buf, sizeof(buf), "%s full — valve closed.", tankName);
        sendAppNotification(buf);
        return false;
    }

    if (autofill && (millis() - fillStartMs >= MAX_FILL_TIME_MS)) {
        setValve(valvePin, valveState, false, valveParam);
        autofill = false;
        sendMotorSignal(motor_select, false);
        char buf[80];
        snprintf(buf, sizeof(buf), "%s max fill time — valve closed!", tankName);
        sendAppNotification(buf);
        return false;
    }

    if (autofill && !valveChecked && (millis() - valveOpenMs >= DRY_RUN_CHECK_MS)) {
        valveChecked = true;
        float rise = pct - levelAtOpen;
        if (levelAtOpen >= 0.0f && rise < DRY_RUN_MIN_RISE) {
            // Water level did not rise in 2 min — dry run or valve stuck
            setValve(valvePin, valveState, false, valveParam);
            autofill = false;
            sendMotorSignal(motor_select, false);
            valveSt.updateAndReport(value("DRY RUN"));
            char buf[80];
            if (rise <= 0.0f) {
                snprintf(buf, sizeof(buf), "%s dry run! No water flow — motor cut!", tankName);
            } else {
                snprintf(buf, sizeof(buf), "%s low flow (%.1f%% in 3min) — motor cut!", tankName, rise);
            }
            sendAppNotification(buf);
            Serial.printf("[Safety] %s\n", buf);
            return false;
        }
        valveSt.updateAndReport(value("OK"));
        Serial.printf("[Safety] %s level rising OK (%.1f%% in 2min)\n", tankName, pct - levelAtOpen);
    }

    if (autofill) return true;

    if (pct <= lowThr) {
        // Garden has highest priority — wait for it to finish
        if (gardenActive) {
            Serial.println("[Auto Fill] Waiting — garden irrigation active (higher priority)");
            return false; // Don't start tank fill while garden is running
        }
        autofill     = true;
        fillStartMs  = millis();
        levelAtOpen  = pct;
        valveOpenMs  = millis();
        valveChecked = false;
        setValve(valvePin, valveState, true, valveParam);
        sendMotorSignal(motor_select, true);
        char buf[80];
        snprintf(buf, sizeof(buf), "%s low (%.0f%%) — auto fill started!", tankName, pct);
        sendAppNotification(buf);
        return true;
    }

    return false;
}

// ============================================================
//  SENSOR + LOGIC UPDATE
// ============================================================
void update_sensors_and_logic() {
    float solar_cm   = readUltrasonicCm(SOLAR_TANK_TRIG,   SOLAR_TANK_ECHO,   SOLAR_TANK_HEIGHT_CM,   "Solar");
    float general_cm = readUltrasonicCm(GENERAL_TANK_TRIG, GENERAL_TANK_ECHO, GENERAL_TANK_HEIGHT_CM, "General");

    float solar_pct   = (solar_cm   >= 0.0f) ? pctFromCm(solar_cm,   SOLAR_TANK_HEIGHT_CM)   : -1.0f;
    float general_pct = (general_cm >= 0.0f) ? pctFromCm(general_cm, GENERAL_TANK_HEIGHT_CM) : -1.0f;

    float soil_pct = readSoilPct();

    if (solar_pct   >= 0.0f) solar_pct_param.updateAndReport(value((float)(int)(solar_pct * 10 + 0.5f) / 10.0f));
    if (general_pct >= 0.0f) general_pct_param.updateAndReport(value((float)(int)(general_pct * 10 + 0.5f) / 10.0f));
    soil_param.updateAndReport(value(soil_pct));

    // ── Periodic sensor print ──────────────────────────────
    Serial.printf("[Sensor] Mode:%s  General:%s%%  Solar:%s%%  Soil:%.0f%%\n",
                  auto_mode ? "AUTO" : "MANUAL",
                  general_pct >= 0.0f ? String(general_pct, 0).c_str() : "FAIL",
                  solar_pct   >= 0.0f ? String(solar_pct,   0).c_str() : "FAIL",
                  soil_pct);

    if (!auto_mode) return;

    // ── PRIORITY LOGIC (AUTO mode only) ─────────────────────
    // Priority 1: Garden Irrigation  — highest, never interrupted
    // Priority 2: Hot Water Tank (Solar) — fills after garden done
    // Priority 3: General Water Tank — fills after solar done
    //
    // Garden ON  → tank fill logic waits
    // Garden OFF → Solar check first → then General

    if (gardenActive) {
        // Priority 1: Garden — highest, never interrupted
        // Tank levels still read & reported, but fill logic waits
        return;
    }

    // Priority 2: Hot Water Tank (Solar) — fills first
    bool solarFilling = handleTankFill(
        solar_pct, lastKnownSolarPct,
        solarSensorFails, autofill_solar,
        solarFillStartMs, solarLevelAtOpen, solarValveOpenMs, solarValveChecked,
        SOLAR_WATER_HEATER_TANK_VALVE, state_solar_valve, solar_valve_param,
        solar_sensor_param, solar_valve_st_param,
        solar_low, solar_full, "Hot Water Tank");

    if (!solarFilling) {
        // Priority 3: General Water Tank — only if Solar is not filling
        handleTankFill(
            general_pct, lastKnownGeneralPct,
            generalSensorFails, autofill_general,
            generalFillStartMs, generalLevelAtOpen, generalValveOpenMs, generalValveChecked,
            GENERAL_WATER_TANK_VALVE, state_general_valve, general_valve_param,
            general_sensor_param, general_valve_st_param,
            general_low, general_full, "General Water Tank");
    }

    if (soil_pct <= soil_dry_threshold && !notified_soil_dry) {
        sendAppNotification("Soil is dry — consider irrigation!");
        notified_soil_dry = true;
    } else if (soil_pct > soil_dry_threshold) {
        notified_soil_dry = false;
    }
}

// ============================================================
//  GARDEN TIMER
// ============================================================
unsigned long lastGardenTimerMs = 0;

void updateGardenTimer() {
    if (!gardenActive) return;
    unsigned long elapsed = millis() - gardenStartMs;

    // Check completion every second
    if (millis() - lastGardenTimerMs < 1000UL) return;
    lastGardenTimerMs = millis();

    if (elapsed >= getGardenMaxMs()) {
        stopGarden();
        sendAppNotification("Garden irrigation complete.");
        return;
    }

    // Update timer display every 10 sec only — reduce MQTT load
    static unsigned long lastTimerReportMs = 0;
    if (millis() - lastTimerReportMs >= 10000UL) {
        lastTimerReportMs = millis();
        char buf[6];
        snprintf(buf, sizeof(buf), "%02lu:%02lu", elapsed / 60000UL, (elapsed / 1000UL) % 60UL);
        garden_timer_param.updateAndReport(value(buf));
    }
}

// ============================================================
//  LATCHING SWITCH READ
//  Returns true when switch state CHANGES (for app/save sync)
//  Switch position directly = device state (LOW = ON)
// ============================================================
bool readLatchSwitch(SwitchState &sw, uint8_t pin) {
    bool current = (digitalRead(pin) == LOW); // LOW = switch ON
    unsigned long now = millis();
    if (current != sw.lastState) {
        if ((now - sw.lastChangeMs) >= DEBOUNCE_MS) {
            sw.lastState      = current;
            sw.lastChangeMs   = now;
            return true; // state changed
        }
        // Bug 3 fix — bouncing: do NOT reset lastChangeMs here
        // Keep it at first-bounce time so debounce window counts correctly
    } else {
        // Stable state — reset so next change starts a fresh debounce window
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
//  SETUP
// ============================================================
void setup() {
    Serial.begin(115200);

    bootCount++;
    esp_reset_reason_t reason = esp_reset_reason();

    Serial.printf("\n=== Terrace Node Boot #%d ===\n", bootCount);
    switch (reason) {
        case ESP_RST_POWERON:  Serial.println("[Reset] Power ON"); break;
        case ESP_RST_SW:       Serial.println("[Reset] Software"); break;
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

    if (reason != ESP_RST_POWERON && reason != ESP_RST_SW) {
        Serial.println("[Boot] Unsafe restart — all valves forced closed.");
    }

    // WDT init moved to after gpio_task start — see below

    // Outputs
    pinMode(SOLAR_WATER_HEATER_TANK_VALVE, OUTPUT); digitalWrite(SOLAR_WATER_HEATER_TANK_VALVE, RELAY_OFF);
    pinMode(GENERAL_WATER_TANK_VALVE,      OUTPUT); digitalWrite(GENERAL_WATER_TANK_VALVE,      RELAY_OFF);
    pinMode(GARDEN_IRRIGATION_VALVE,       OUTPUT); digitalWrite(GARDEN_IRRIGATION_VALVE,       RELAY_OFF);
    pinMode(HOT_WATER_ACCESS_VALVE,        OUTPUT); digitalWrite(HOT_WATER_ACCESS_VALVE,        RELAY_OFF);
    pinMode(TERRACE_LIGHT_1,               OUTPUT);
    pinMode(TERRACE_LIGHT_2,               OUTPUT);
    pinMode(WIFI_STATUS_LED,               OUTPUT); digitalWrite(WIFI_STATUS_LED, LOW);

    // Buttons
    pinMode(TERRACE_LIGHT_1_BUTTON, INPUT_PULLUP);
    pinMode(TERRACE_LIGHT_2_BUTTON, INPUT_PULLUP);
    pinMode(GARDEN_BUTTON,          INPUT_PULLUP); // GPIO 21 — internal pullup
    pinMode(RESET_BUTTON,           INPUT);

    // Ultrasonic
    pinMode(SOLAR_TANK_TRIG,   OUTPUT); pinMode(SOLAR_TANK_ECHO,   INPUT);
    pinMode(GENERAL_TANK_TRIG, OUTPUT); pinMode(GENERAL_TANK_ECHO, INPUT);

    // ADC
    pinMode(SOIL_MOISTURE_ADC, INPUT);

    // MAC print — just informational now (NetLink uses mDNS hostnames, not
    // MAC pairing, so you don't need to copy this into Kitchen_Node anymore)
    WiFi.mode(WIFI_STA);
    Serial.print("\n=== Terrace Node MAC: ");
    Serial.print(WiFi.macAddress());
    Serial.println(" ===\n");

    loadSettings();

    // Sync switch state with physical position at boot
    swL1.lastState    = (digitalRead(TERRACE_LIGHT_1_BUTTON) == LOW);
    swL2.lastState    = (digitalRead(TERRACE_LIGHT_2_BUTTON) == LOW);
    swGarden.lastState = (digitalRead(GARDEN_BUTTON) == LOW);
    // Physical switch overrides saved state
    state_terrace_light_1 = swL1.lastState;
    state_terrace_light_2 = swL2.lastState;

    // Boot safety — force all valves closed
    state_solar_valve     = false;
    state_general_valve   = false;
    state_garden_valve    = false;
    state_hot_water_valve = false;
    autofill_solar        = false;
    autofill_general      = false;
    gardenActive          = false;

    digitalWrite(SOLAR_WATER_HEATER_TANK_VALVE, RELAY_OFF);
    digitalWrite(GENERAL_WATER_TANK_VALVE,      RELAY_OFF);
    digitalWrite(GARDEN_IRRIGATION_VALVE,       RELAY_OFF);
    digitalWrite(HOT_WATER_ACCESS_VALVE,        RELAY_OFF);

    apply_states_and_report();

    Node my_node = RMaker.initNode("Terrace Node");

    terrace_light_1.addCb(write_callback);
    terrace_light_2.addCb(write_callback);
    hot_water_dev.addParam(hot_water_valve_param);
    hot_water_dev.assignPrimaryParam((param_handle_t *)hot_water_valve_param.getParamHandle());
    hot_water_dev.addCb(write_callback);

    water_tanks_dev.addParam(solar_pct_param);
    water_tanks_dev.addParam(general_pct_param);
    water_tanks_dev.assignPrimaryParam((param_handle_t *)general_pct_param.getParamHandle());

    valve_control_dev.addParam(solar_valve_param);
    valve_control_dev.addParam(general_valve_param);
    // hot_water_valve_param → hot_water_dev (separate LightBulb device)
    // garden_valve_param → in garden_irr_dev (read-only status)
    valve_control_dev.addCb(write_callback);

    garden_irr_dev.addParam(garden_toggle_param);
    garden_irr_dev.addParam(garden_min_param);
    garden_irr_dev.addParam(garden_timer_param);
    garden_irr_dev.addParam(garden_valve_param);  // Read-only valve status
    garden_irr_dev.addCb(write_callback);
    garden_irr_dev.assignPrimaryParam((param_handle_t *)garden_toggle_param.getParamHandle());

    soil_moist_dev.addParam(soil_param);
    soil_moist_dev.assignPrimaryParam((param_handle_t *)soil_param.getParamHandle());

    config_dev.addParam(auto_mode_param);
    config_dev.addParam(motor_select_param);
    config_dev.addParam(solar_low_param);
    config_dev.addParam(solar_full_param);
    config_dev.addParam(general_low_param);
    config_dev.addParam(general_full_param);
    config_dev.addParam(soil_thr_param);
    config_dev.addParam(solar_height_param);
    config_dev.addParam(general_height_param);
    config_dev.addCb(write_callback);
    config_dev.assignPrimaryParam((param_handle_t *)auto_mode_param.getParamHandle());

    motor_run_param.addUIType(ESP_RMAKER_UI_TOGGLE);
    system_status_dev.addParam(mode_status_param);
    system_status_dev.addParam(solar_sensor_param);
    system_status_dev.addParam(general_sensor_param);
    system_status_dev.addParam(solar_valve_st_param);
    system_status_dev.addParam(general_valve_st_param);
    system_status_dev.addParam(motor_run_param);
    system_status_dev.assignPrimaryParam((param_handle_t *)mode_status_param.getParamHandle());

    notification_dev.addParam(notification_param);
    notification_dev.assignPrimaryParam((param_handle_t *)notification_param.getParamHandle());

    my_node.addDevice(terrace_light_1);
    my_node.addDevice(terrace_light_2);
    my_node.addDevice(hot_water_dev);
    my_node.addDevice(garden_irr_dev);
    my_node.addDevice(water_tanks_dev);
    my_node.addDevice(valve_control_dev);
    my_node.addDevice(soil_moist_dev);
    my_node.addDevice(config_dev);
    my_node.addDevice(system_status_dev);
    my_node.addDevice(notification_dev);

    auto_mode_param.updateAndReport     (value(auto_mode));
    mode_status_param.updateAndReport   (value(auto_mode ? "AUTO" : "MANUAL"));
    motor_select_param.updateAndReport  (value(motor_select.c_str()));
    solar_low_param.updateAndReport     (value(solar_low));
    solar_full_param.updateAndReport    (value(solar_full));
    general_low_param.updateAndReport   (value(general_low));
    general_full_param.updateAndReport  (value(general_full));
    soil_thr_param.updateAndReport      (value(soil_dry_threshold));
    solar_height_param.updateAndReport  (value(SOLAR_TANK_HEIGHT_CM));
    general_height_param.updateAndReport(value(GENERAL_TANK_HEIGHT_CM));
    garden_min_param.updateAndReport    (value(garden_irrigate_minutes));
    // Bug 3 fix — report initial light state so app shows correct ON/OFF at startup
    terrace_light_1.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_terrace_light_1);
    terrace_light_2.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_terrace_light_2);
    hot_water_valve_param.updateAndReport(value(state_hot_water_valve));

    RMaker.enableOTA(OTA_USING_TOPICS);
    RMaker.enableTZService();
    RMaker.enableSchedule();

    Serial.println("\n[Terrace Node] Starting RainMaker...");
    RMaker.start();

    // Register RainMaker OTA event — fires just before firmware download
    // RMAKER_OTA_EVENT is the correct event base for Arduino RainMaker OTA
    esp_event_handler_register(RMAKER_OTA_EVENT, ESP_EVENT_ANY_ID,
                                &otaEventHandler, NULL);
    Serial.println("[OTA] Safe shutdown handler registered.");

    netLink.begin(MY_HOSTNAME, PEER_HOSTNAME, NET_SECRET);
    netLink.onMessage(onNetMessage);
    Serial.println("[NetLink] Configured — server/reconnect loop runs from gpio_task.");
    // NOTE: unlike the old ESP-NOW boot-time STOP send, we can't send anything
    // here yet — WiFi + mDNS + TCP handshake with Kitchen Node take a few
    // seconds. The equivalent "just booted, make sure Kitchen's motors are
    // off" STOP is sent once from gpio_task the FIRST time netLink connects
    // (see bootStopSent flag below).

    delay(500);
    {
        esp_reset_reason_t r = esp_reset_reason();
        char buf[80];
        if (r == ESP_RST_PANIC) {
            snprintf(buf, sizeof(buf), "ESP32 crash restart! Boot #%d Crashes:%d", bootCount, crashCount);
            sendAppNotification(buf);
        } else if (r == ESP_RST_TASK_WDT || r == ESP_RST_INT_WDT || r == ESP_RST_WDT) {
            snprintf(buf, sizeof(buf), "Watchdog restart! Boot #%d Crashes:%d", bootCount, crashCount);
            sendAppNotification(buf);
        } else if (r == ESP_RST_BROWNOUT) {
            sendAppNotification("Brownout restart! Check power supply.");
        }
    }

    // Init WDT here — after all blocking setup is done
    esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
    Serial.printf("[WDT] Enabled: %d sec\n", WDT_TIMEOUT_SEC);

    // Heap check before tasks — SSL needs ~40KB free heap
    Serial.printf("[Heap] Free before tasks: %lu bytes\n", (unsigned long)esp_get_free_heap_size());

    // UPGRADE: Create FreeRTOS queues before starting tasks
    motorSignalQueue = xQueueCreate(4, sizeof(MotorSignal));
    gardenCmdQueue   = xQueueCreate(2, sizeof(GardenCmd));
    closeAllQueue    = xQueueCreate(2, sizeof(CloseAllCmd));
    if (!motorSignalQueue) Serial.println("[ERROR] motorSignalQueue creation failed!");
    if (!gardenCmdQueue)   Serial.println("[ERROR] gardenCmdQueue creation failed!");
    if (!closeAllQueue)    Serial.println("[ERROR] closeAllQueue creation failed!");

    // UPGRADE: xTaskCreatePinnedToCore — explicit core 1 pinning
    // Core 0: WiFi stack + RainMaker MQTT (Espressif reserved)
    // Core 1: all user tasks — no WiFi interference on gpio/sensor timing
    xTaskCreatePinnedToCore(gpio_task,   "gpio_task",   4096, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(sensor_task, "sensor_task", 6144, NULL, 4, NULL, 1);
    Serial.println("[GPIO Task] Started on core 1.");
    Serial.println("[Sensor Task] Started on core 1.");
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
//  SENSOR TASK — Ultrasonic reads in separate task
//  Prevents gpio_task hang during pulseIn() blocking reads
// ============================================================
void sensor_task(void *param) {
    esp_task_wdt_add(NULL); // Register with WDT
    for (;;) {
        if (millis() - lastSensorMs > SENSOR_PERIOD_MS) {
            lastSensorMs = millis();
            update_sensors_and_logic();
        }
        esp_task_wdt_reset();
        vTaskDelay(100 / portTICK_PERIOD_MS);
    }
}

void gpio_task(void *param) {
    esp_task_wdt_add(NULL); // Register this task with WDT
    for (;;) {
        netLink.loop();   // drive TCP reconnect/heartbeat/receive first, so
                           // isConnected() checks below see fresh state

        // Latching wall switches — fast operations only
        if (readLatchSwitch(swL1, TERRACE_LIGHT_1_BUTTON)) {
            state_terrace_light_1 = swL1.lastState;
            apply_states_and_report();
            pendingSave = true;
        }
        if (readLatchSwitch(swL2, TERRACE_LIGHT_2_BUTTON)) {
            state_terrace_light_2 = swL2.lastState;
            apply_states_and_report();
            pendingSave = true;
        }

        // Garden button — latching switch (physical, immediate)
        if (readLatchSwitch(swGarden, GARDEN_BUTTON)) {
            if (swGarden.lastState) startGarden();
            else                    stopGarden();
            Serial.printf("[Garden Button] → %s\n", swGarden.lastState ? "ON" : "OFF");
        }

        // UPGRADE: Drain garden command queue from write_callback (WiFi task)
        // Replaces pendingGardenStart/Stop volatile flags (was FIX C2)
        if (gardenCmdQueue) {
            GardenCmd gc;
            while (xQueueReceive(gardenCmdQueue, &gc, 0) == pdTRUE) {
                if (gc.start) startGarden();
                else          stopGarden();
            }
        }

        // UPGRADE: Drain closeAll queue from closeAllTankValves (sensor_task/WiFi task)
        // Replaces pendingCloseAll volatile flag (was FIX C3)
        // gpio_task is sole ESP-NOW sender — no queue collision possible here.
        if (closeAllQueue && netLink.isConnected()) {
            CloseAllCmd c;
            while (xQueueReceive(closeAllQueue, &c, 0) == pdTRUE) {
                MotorCommand stopCmd;
                memset(&stopCmd, 0, sizeof(stopCmd));
                strncpy(stopCmd.motor,  "SUMP", sizeof(stopCmd.motor)  - 1);
                strncpy(stopCmd.action, "STOP", sizeof(stopCmd.action) - 1);
                stopCmd.valve_open = false;
                netLink.send((uint8_t *)&stopCmd, sizeof(stopCmd));
                vTaskDelay(20 / portTICK_PERIOD_MS);
                strncpy(stopCmd.motor, "BORE", sizeof(stopCmd.motor) - 1);
                netLink.send((uint8_t *)&stopCmd, sizeof(stopCmd));
                Serial.println("[NetLink] Motor STOP sent (from closeAllQueue)");
            }
        }

        // UPGRADE: Drain motor signal queue from sendMotorSignal (any task)
        // Replaces portMUX + pendingMotorPending/Run/Name (was FIX M4)
        // NOTE: no manual 3-attempt retry loop anymore — netLink.send() is
        // gated on an actual live TCP connection (isConnected() above), and
        // TCP itself already guarantees the bytes arrive in order as long as
        // that connection is up. If it's down, the command is dropped here
        // exactly like the old "all send attempts failed" case did — the
        // higher-level state (auto_mode / valve state) is unaffected, and
        // the next control-loop pass or switch press will re-signal it.
        if (motorSignalQueue && netLink.isConnected()) {
            MotorSignal ms;
            while (xQueueReceive(motorSignalQueue, &ms, 0) == pdTRUE) {
                MotorCommand cmd;
                memset(&cmd, 0, sizeof(cmd));
                strncpy(cmd.motor,  ms.motor, sizeof(cmd.motor)  - 1);
                strncpy(cmd.action, ms.run ? "RUN" : "STOP", sizeof(cmd.action) - 1);
                cmd.valve_open = anyValveOpenForMotor() || gardenActive;

                if (netLink.send((uint8_t *)&cmd, sizeof(cmd))) {
                    Serial.printf("[NetLink] Sent: %s %s valve=%s\n",
                                  cmd.motor, cmd.action,
                                  cmd.valve_open ? "OPEN" : "CLOSED");
                } else {
                    Serial.println("[NetLink] Send failed — link down, command dropped.");
                }
            }
        }

        // Boot-safety STOP: send once, the first time we get a live link to
        // Kitchen Node, to guarantee its motors start OFF after our own reboot
        // (mirrors what the old ESP-NOW boot-time send tried to do, but now
        // fires whenever the connection actually exists instead of a fixed
        // 200ms delay after WiFi that may run before the peer is reachable).
        static bool bootStopSent = false;
        if (!bootStopSent && netLink.isConnected()) {
            MotorCommand stopCmd;
            memset(&stopCmd, 0, sizeof(stopCmd));
            strncpy(stopCmd.motor,  "SUMP", sizeof(stopCmd.motor)  - 1);
            strncpy(stopCmd.action, "STOP", sizeof(stopCmd.action) - 1);
            stopCmd.valve_open = false;
            netLink.send((uint8_t *)&stopCmd, sizeof(stopCmd));
            vTaskDelay(20 / portTICK_PERIOD_MS);
            strncpy(stopCmd.motor, "BORE", sizeof(stopCmd.motor) - 1);
            netLink.send((uint8_t *)&stopCmd, sizeof(stopCmd));
            Serial.println("[Boot] Motor STOP sent to Kitchen Node (first connect).");
            bootStopSent = true;
        }

        updateGardenTimer();
        updateWiFiLed();
        esp_task_wdt_reset();
        vTaskDelay(10 / portTICK_PERIOD_MS);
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
        Serial.println("[OTA Self-Test] WiFi + NetLink to Kitchen confirmed — firmware marked VALID.");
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
//  LOOP — NVS save + Reset button (RainMaker calls safe here)
// ============================================================
void loop() {
    // Register main task with WDT on first run
    static bool wdt_registered = false;
    if (!wdt_registered) {
        esp_task_wdt_add(NULL);
        wdt_registered = true;
    }
    checkOtaSelfTest();
    // Deferred NVS save — safe to call from main task
    if (pendingSave) {
        pendingSave = false;
        saveSettings();
    }

    // (No more deferred ESP-NOW channel re-init step here — NetLink is plain
    //  WiFi/TCP, not tied to the ESP-NOW radio channel, so there's nothing
    //  to re-sync when WiFi reconnects. netLink.loop(), called from
    //  gpio_task, detects a dropped link and reconnects on its own.)

    // Deferred WiFi sync — spread MQTT messages with small delay
    if (pendingWifiSync) {
        pendingWifiSync = false;
        Serial.println("[WiFi] Re-syncing states to app...");
        terrace_light_1.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_terrace_light_1);
        vTaskDelay(50 / portTICK_PERIOD_MS);
        terrace_light_2.updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, state_terrace_light_2);
        vTaskDelay(50 / portTICK_PERIOD_MS);
        hot_water_valve_param.updateAndReport(value(state_hot_water_valve));
        vTaskDelay(50 / portTICK_PERIOD_MS);
        solar_valve_param.updateAndReport(value(state_solar_valve));
        vTaskDelay(50 / portTICK_PERIOD_MS);
        general_valve_param.updateAndReport(value(state_general_valve));
        vTaskDelay(50 / portTICK_PERIOD_MS);
        garden_valve_param.updateAndReport(value(state_garden_valve));
        vTaskDelay(50 / portTICK_PERIOD_MS);
        hot_water_valve_param.updateAndReport(value(state_hot_water_valve));
        vTaskDelay(50 / portTICK_PERIOD_MS);
        garden_toggle_param.updateAndReport(value(gardenActive));
        vTaskDelay(50 / portTICK_PERIOD_MS);
        auto_mode_param.updateAndReport(value(auto_mode));
        vTaskDelay(50 / portTICK_PERIOD_MS);
        mode_status_param.updateAndReport(value(auto_mode ? "AUTO" : "MANUAL"));
        vTaskDelay(50 / portTICK_PERIOD_MS);
        motor_select_param.updateAndReport(value(motor_select.c_str()));
    }

    // Reset button — RainMaker factory/wifi reset must be on main task
    if (digitalRead(RESET_BUTTON) == LOW) {
        delay(100);
        unsigned long t = millis();
        while (digitalRead(RESET_BUTTON) == LOW) delay(50);
        unsigned long held = millis() - t;
        if      (held > 10000) { wifi_connected = false; RMakerFactoryReset(2); }
        else if (held > 3000)  { wifi_connected = false; RMakerWiFiReset(2);    }
    }

    esp_task_wdt_reset(); // Main task WDT reset

    // Periodic heap monitor — print every 60 sec if heap drops below 30KB
    static unsigned long lastHeapMs = 0;
    if (millis() - lastHeapMs >= 60000UL) {
        lastHeapMs = millis();
        uint32_t freeHeap = esp_get_free_heap_size();
        Serial.printf("[Heap] Free: %lu bytes\n", (unsigned long)freeHeap);
        if (freeHeap < 30000) {
            Serial.println("[Heap] WARNING — low heap! SSL/Cloud may fail.");
        }
    }

    vTaskDelay(50 / portTICK_PERIOD_MS);
}
