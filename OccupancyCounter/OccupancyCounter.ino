// ============================================================================
// Occupancy Counter — VL53L5CX + ESP32-C6 + eduroam + Google Sheets
// ============================================================================
//
// Multi-blob tracking on an 8×8 ToF grid.  Occupancy snapshots are appended
// to a Google Sheet via the Sheets API (service-account auth over
// WPA2-Enterprise / eduroam).  Uploads only occur when the doorway is clear
// to avoid stalling the tracking pipeline.
//
// Hardware:  Pololu VL53L5CX carrier → ESP32-C6
//   VIN→3V3  GND→GND  SDA→GPIO6  SCL→GPIO7  LPn→3V3  INT→GPIO5
//   SD card: CS→GPIO1  SCK→GPIO18  MOSI→GPIO19  MISO→GPIO20
//   Reset button: GPIO3 → GND
//
// Board:    "ESP32C6 Dev Module"  (esp32 ≥ 3.x)
// Libraries:
//   SparkFun VL53L5CX Arduino Library
//   ESP-Google-Sheet-Client  (mobizt)
//   ESP32WiFiEnterprise      (racoonx65)
//
// Credentials: copy secrets_template.h → secrets.h, fill in your values.
// ============================================================================

#include <Wire.h>
#include <WiFi.h>
#include <esp_sleep.h>
#include "time.h"
#include <ESP_Google_Sheet_Client.h>    // Manages writing to Google Sheets documents
#include <SparkFun_VL53L5CX_Library.h>  // Manages interaction to the ToF sensor
#include <SPI.h>

#include <FS.h>
#include <LittleFS.h>                   // Manages flash filesystem

#include "config.h"
#include "secrets.h"

#include "tracking.h"

// ── hardware objects ────────────────────────────────────────────────────────
SparkFun_VL53L5CX       sensor;
VL53L5CX_ResultsData    sensorData;
OccupancyTracker        tracker;

// ── sensor interrupt ────────────────────────────────────────────────────────
volatile bool sensorDataReady = false;
void IRAM_ATTR onSensorInt() { sensorDataReady = true; }

// ── wifi / sheets state ─────────────────────────────────────────────────────
unsigned long lastWifiCheck   = 0;
unsigned long lastUpload      = 0;
unsigned long lastSDLog       = 0;
int           reconnectFails  = 0;
bool          wifiWasUp       = false;

// RTC Ram variables for storing 
// The packed operator removes padding that aligns the struct to natural memory addresses. This technically adds
//  latency to access times, but will allow a fair number of additional events in rtc ram
struct __attribute__((packed)) occupancy_event {
    uint32_t timestamp;     // utc timestamp of event
    uint8_t direction;      // boolean, direction of event (where true is entrance and false is exit)
};

RTC_DATA_ATTR uint16_t data_count = 0;  // How many data points we have in flash right now
RTC_DATA_ATTR occupancy_event tracking_events[MAX_RECORDED_EVENTS];

SemaphoreHandle_t semaphore_RTC = NULL;
QueueHandle_t detection_output_queue = NULL;

// Semaphore for whether a task is running, used for sleep logic
SemaphoreHandle_t semaphore_detection_task = NULL;
SemaphoreHandle_t semaphore_storage_task = NULL;
SemaphoreHandle_t semaphore_upload_task = NULL;

TaskHandle_T task_detection = NULL;
TaskHandle_T task_storage = NULL;
TaskHandle_T task_upload = NULL;

// ── forward declarations ────────────────────────────────────────────────────
void initSensor();
void initSD();
bool connectWifi();
void checkWifi();
void appendToSheet();
void logToSD();
void logToFlash();
void handleResetButton();
void printBaseline();
void checkSleepSchedule();
void enterDeepSleep(int sleepSeconds);
void tokenStatusCallback(TokenInfo info);

void uploadData();

unsigned long lastSleepCheck = 0;

unsigned long getEpoch() {
    time_t now;
    struct tm t;
    if (!getLocalTime(&t)) return 0;
    time(&now);
    return now;
}

// Thread handles running the detection logic
void detectionTask(void* param){
    // Create task to move queue to RTC_RAM
    xTaskCreate(storageTask, "Storage Manager", , );
    
    // Detection logic (runs indefinitely, task killed by sleep logic)
    // Bits to take in info for deletion request
    uint32_t notify_data = 0;

    while(notify_bits & 1 == 0){
        // Give some delay so the CPU isn't overloaded by busy waiting
        delay(500);

        // Attempt to write from queue to RTC ram. Is safe if queue is empty
        flushEventsRTC()

        // Check if we've been asked to stop
        xTaskNotifyWait(0x00, ULONG_MAX, &notify_data, 0)
    }

    // Deletion requested, kill this task
    vTaskDelete(NULL);
}

// Thread handles moving data from detection to rtc storage, or flash
void storageTask(void* param){

    // Bits to take in info for deletion request
    uint32_t notify_data = 0;

    while(notify_bits & 1 == 0){
        // Give some delay so the CPU isn't overloaded by busy waiting
        delay(500);

        // Attempt to write from queue to RTC ram. Is safe if queue is empty
        flushEventsRTC()

        // Check if we've been asked to stop
        xTaskNotifyWait(0x00, ULONG_MAX, &notify_data, 0)
    }

    // Kill this task
    vTaskDelete(NULL);
}

// Thread handles uploading stored data
void uploadTask(void* param){
    // Attempt a data upload
    uploadData();
    // Kill this task
    vTaskDelete(NULL);
}


// ============================================================================
// setup
// ============================================================================
void setup() {
    esp_sleep_wakeup_cause_t wakeReason = esp_sleep_get_wakeup_cause();

    if (wakeReason == ESP_SLEEP_WAKEUP_TIMER) {     // System woken by RTC check

    }
    else if(wakeReason == ESP_SLEEP_WAKEUP_EXT1){   // GPIO wake up check (not configured for actual wake up)
        if(! ((uint64_t)esp_sleep_get_ext1_wakeup_status() & (1ULL << 0 /*PIR pin*/))){
            // Wakeup was not caused by PIR
        }
            // Wakeup was from PIR, continue
    }
    else{       // System initial power on

    }

    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== Occupancy Counter VL53L5CX + Sheets ===");

    semaphore_RTC = xSemaphoreCreateMutex();
    semaphore_detection_task = xSemaphoreCreateBinary();
    semaphore_storage_task = xSemaphoreCreateBinary();
    semaphore_upload_task = xSemaphoreCreateBinary();

    // ── sensor bus + init ───────────────────────────────────────────────────
    pinMode(RESET_BUTTON_PIN, INPUT_PULLUP);
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(I2C_CLOCK_HZ);
    initSensor();

    // Initialize LittleFS File System
    LittleFS.begin(true);

    // ── wifi ─────────────────────────────────────────────────────────────────
    connectWifi();

    // ── NTP ─────────────────────────────────────────────────────────────────
    configTzTime(TZ_INFO, NTP_SERVER);
    Serial.println("[TIME] NTP configured");

    // ── Google Sheets auth ──────────────────────────────────────────────────
    GSheet.setTokenCallback(tokenStatusCallback);
    GSheet.setPrerefreshSeconds(10 * 60);
    GSheet.begin(GCP_CLIENT_EMAIL, GCP_PROJECT_ID, GCP_PRIVATE_KEY);

    // ── tracker ─────────────────────────────────────────────────────────────
    tracker.init();

    // Try to restore baseline from NVS (saved before last deep sleep).
    // If valid, skip calibration — mounting hasn't changed overnight.
    if (tracker.loadBaseline()) {
        Serial.println("[CAL]  Baseline restored from flash — skipping calibration");
        printBaseline();
    } else {
        Serial.println("[CAL]  No saved baseline — will calibrate (keep doorway clear)");
    }

    Serial.printf("[RUN]  Active — ceiling %d mm, shift %.1f rows, max %d tracks\n",
                  tracker.detect_ceiling, (float)MIN_CENTROID_SHIFT, MAX_TRACKS);

#if SLEEP_ENABLED
    // If we booted outside the active window, sleep immediately.
    // Wait briefly for NTP to sync so we have a valid clock.
    delay(2000);
    setenv("TZ", TZ_INFO, 1);
    tzset();
    struct tm bootTime;
    if (getLocalTime(&bootTime)) {
        int bootMin = bootTime.tm_hour * 60 + bootTime.tm_min;
        int sleepMin = SLEEP_HOUR * 60 + SLEEP_MINUTE;
        int wakeMin  = WAKE_HOUR * 60 + WAKE_MINUTE;

        bool inActiveWindow;
        if (wakeMin < sleepMin)
            inActiveWindow = (bootMin >= wakeMin && bootMin < sleepMin);
        else
            inActiveWindow = (bootMin >= wakeMin || bootMin < sleepMin);

        if (!inActiveWindow) {
            Serial.printf("[SLEEP] Booted at %02d:%02d — outside active window %02d:%02d–%02d:%02d\n",
                          bootTime.tm_hour, bootTime.tm_min,
                          WAKE_HOUR, WAKE_MINUTE, SLEEP_HOUR, SLEEP_MINUTE);
            int secsUntilWake;
            int nowSec = bootTime.tm_hour * 3600 + bootTime.tm_min * 60 + bootTime.tm_sec;
            int wakeSec = WAKE_HOUR * 3600 + WAKE_MINUTE * 60;
            secsUntilWake = (wakeSec - nowSec + 86400) % 86400;
            if (secsUntilWake < 60) secsUntilWake += 86400;
            enterDeepSleep(secsUntilWake);
        }
    } else {
        Serial.println("[SLEEP] NTP not ready — running without schedule");
    }
#endif
}

// ============================================================================
// loop
// ============================================================================
void loop() {
    unsigned long now = millis();

    // ── sleep schedule ──────────────────────────────────────────────────────
#if SLEEP_ENABLED
    checkSleepSchedule();
#endif

    // ── keep wifi alive ─────────────────────────────────────────────────────
    checkWifi();

    // ── reset button ────────────────────────────────────────────────────────
    handleResetButton();

    // ── sensor frame ────────────────────────────────────────────────────────
    if (!sensorDataReady) { delay(5); return; }
    sensorDataReady = false;

    if (!sensor.getRangingData(&sensorData)) return;

    int16_t dist[64];
    uint8_t stat[64];
    for (int i = 0; i < 64; i++) {
        dist[i] = sensorData.distance_mm[i];
        stat[i] = sensorData.target_status[i];
    }

    tracker.processFrame(dist, stat);

    if (!tracker.calibrated) {
        if (tracker.addCalibrationFrame(dist, stat)) {
            Serial.println("[CAL]  Calibration complete");
            printBaseline();
            if (tracker.saveBaseline())
                Serial.println("[CAL]  Baseline saved to flash");
        }
        return;
    }

    // ── periodic logging (only when doorway is clear to avoid stalling tracking) ──
    if (!tracker.tracking_active && now - lastUpload >= SHEETS_UPLOAD_INTERVAL_MS) {
        lastUpload = now;
        if (GSheet.ready()) appendToSheet();
    }
#if SD_ENABLED

    /*  !!! [TO DO] !!!
    *   Implement logic to write to flash, and when to do that. Unsure if that will be covered by this issue or not.
    */  

    //if (!tracker.tracking_active && now - lastSDLog >= SD_LOG_INTERVAL_MS) {
    //    lastSDLog = now;
    //    logToSD();
    //}
#endif
}

// ============================================================================
// sensor init
// ============================================================================
void initSensor() {
    Serial.println("[INIT] Connecting to VL53L5CX …");
    int retries = 5;
    while (retries--) {
        if (sensor.begin(SENSOR_I2C_ADDR, Wire)) { Serial.println("[INIT] Sensor found"); break; }
        Serial.println("[INIT] Retrying …");
        delay(2000);
    }
    if (retries < 0) {
        Serial.println("[INIT] ERROR — sensor not detected");
        while (true) delay(1000);
    }
    sensor.setResolution(64);
    sensor.setRangingFrequency(SENSOR_FREQ_HZ);
    sensor.startRanging();

    pinMode(INT_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(INT_PIN), onSensorInt, FALLING);

    Serial.printf("[INIT] 8x8 @ %d Hz, INT on GPIO%d\n", SENSOR_FREQ_HZ, INT_PIN);
}

// ============================================================================
// SD card
// ============================================================================
void initSD() {
    SPI.begin(SD_CLK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
    if (!SD.begin(SD_CS_PIN)) {
        Serial.println("[SD]   Card mount failed — continuing without SD");
        sdReady = false;
        return;
    }
    sdReady = true;
    Serial.printf("[SD]   Card mounted — %lluMB\n",
                  SD.cardSize() / (1024 * 1024));
}

/*
*   Writes the given event data to the RTC RAM and adds timestamp
*   Blocks until it is written
*/
void logEvent(bool direction){

    struct occupancy_event datapoint = {
        getEpoch(),
        direction
    };

    // thread safe queue, acts as middleman between detection logic and RTC storage logic
    xQueueSend(detection_output_queue, &datapoint, portMAX_DELAY);
    Serial.printf("Detected an %s\n",direction ? "entry" : "exit");
    
}

void flushEventsRTC(){

    // Wait for permission to edit data
    xSemaphoreTake(semaphore_RTC, portMAX_DELAY);
    // Pop data from detection queue and put it into RTC RAM
    while(uxQueueMessagesWaiting(detection_output_queue) != 0 && data_count < MAX_RECORDED_ATTEMPTS){
        struct occupancy_event value; 
        xQueueReceive(detection_output_queue, &value, portMAX_DELAY)

        tracking_events[data_count++] = value;
    }

    // Release control of RTC data
    xSemaphoreGive(semaphore_RTC);

    // Request data upload if at 80% or higher capacity used. Weird notation to get around needing floats
    if(((MAX_RECORDED_EVENTS - data_count)*100)/MAX_RECORDED_EVENTS < 20 ){
        /*TO-DO: Request data upload*/
    }
}


// ============================================================================
// WiFi — (WPA2-PSK)
// ============================================================================
bool connectWifi() {
    Serial.printf("[WIFI] Connecting to %s …\n", WIFI_SSID);
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    int tries = 40;
    while (WiFi.status() != WL_CONNECTED && tries-- > 0) { delay(500); Serial.print('.'); }
    Serial.println();
    bool ok = (WiFi.status() == WL_CONNECTED);

    if (ok) {
        Serial.printf("[WIFI] Connected — IP %s  RSSI %d dBm\n",
                      WiFi.localIP().toString().c_str(), WiFi.RSSI());
        wifiWasUp = true;
        reconnectFails = 0;
    } else {
        Serial.println("[WIFI] Connection failed");
    }
    return ok;
}

void checkWifi() {
    unsigned long now = millis();
    lastWifiCheck = now;

    bool connected;
    connected = WiFi.status();

    if (connected == WL_CONNECTED) {
        if (!wifiWasUp) {
            Serial.printf("[WIFI] Reconnected — IP %s\n",
                          WiFi.localIP().toString().c_str());
            reconnectFails = 0;
        }
        wifiWasUp = true;
    }
    else{
        wifiWasUp = false;
        Serial.printf("[WIFI] Attempted to connect to WiFi - Failed.");
    }

    return;
}

// ============================================================================
// Google Sheets append:
//   Column A = EpochTimestamp
//   Column B = Count (occupancy)
//   Column C = Entry (total_entries)
//   Column D = Exit  (total_exits)
//   Column E = Time (EST)  — human-readable
// ============================================================================
void appendToSheet() {
    unsigned long epoch = getEpoch();
    if (epoch == 0) {
        Serial.println("[SHEET] Skipped — no valid time yet");
        return;
    }

    setenv("TZ", TZ_INFO, 1);
    tzset();
    struct tm t;
    char timeStr[20];
    if (getLocalTime(&t))
        strftime(timeStr, sizeof(timeStr), "%m/%d/%Y %H:%M:%S", &t);
    else
        snprintf(timeStr, sizeof(timeStr), "unknown");

    FirebaseJson valueRange;
    valueRange.add("majorDimension", "COLUMNS");
    valueRange.set("values/[0]/[0]", epoch);                   // A
    valueRange.set("values/[1]/[0]", tracker.occupancy);       // B
    valueRange.set("values/[2]/[0]", tracker.total_entries);   // C
    valueRange.set("values/[3]/[0]", tracker.total_exits);     // D
    valueRange.set("values/[4]/[0]", timeStr);                 // E

    FirebaseJson response;
    bool ok = GSheet.values.append(&response,
                                   SPREADSHEET_ID,
                                   "Data!A2",
                                   &valueRange);
    if (ok) {
        Serial.printf("[SHEET] OK — occ:%d  in:%d  out:%d  heap:%lu\n",
                      tracker.occupancy, tracker.total_entries,
                      tracker.total_exits, (unsigned long)ESP.getFreeHeap());
    } else {
        Serial.printf("[SHEET] FAIL — %s\n", GSheet.errorReason().c_str());
    }
}

// ============================================================================
// sleep schedule
// ============================================================================
void checkSleepSchedule() {
    unsigned long now = millis();
    if (now - lastSleepCheck < SLEEP_CHECK_INTERVAL_MS) return;
    lastSleepCheck = now;

    setenv("TZ", TZ_INFO, 1);
    tzset();
    struct tm t;
    if (!getLocalTime(&t)) return;

    int nowMin   = t.tm_hour * 60 + t.tm_min;
    int sleepMin = SLEEP_HOUR * 60 + SLEEP_MINUTE;

    if (nowMin == sleepMin || (nowMin > sleepMin && nowMin <= sleepMin + 1)) {
        Serial.printf("[SLEEP] %02d:%02d — time to sleep\n", t.tm_hour, t.tm_min);
        Serial.printf("[SLEEP] Final: occ=%d  in=%d  out=%d\n",
                      tracker.occupancy, tracker.total_entries, tracker.total_exits);

        tracker.resetCount();
        appendToSheet();

        if (tracker.calibrated && tracker.saveBaseline())
            Serial.println("[SLEEP] Baseline saved to flash");

        sensor.stopRanging();

        int nowSec  = t.tm_hour * 3600 + t.tm_min * 60 + t.tm_sec;
        int wakeSec = WAKE_HOUR * 3600 + WAKE_MINUTE * 60;
        int sleepSecs = (wakeSec - nowSec + 86400) % 86400;
        if (sleepSecs < 60) sleepSecs += 86400;

        enterDeepSleep(sleepSecs);
    }
}

void enterDeepSleep(int sleepSeconds) {

    // End detection task, request storage task to end and wait
    vTaskNotify(task_detection, 1, eSetBits);
    vTaskNotify(task_storage, 1, eSetBits);

    // Wait for tasks to exit safely before sleeping
    xSemaphoreTake(semaphore_detection_task, portMAX_DELAY);
    xSemaphoreTake(semaphore_storage_task, portMAX_DELAY);
    xSemaphoreTake(semaphore_upload_task, portMAX_DELAY);

    // ESP32-C3 can be unreliable with very long deep sleep timers.
    // Cap each sleep to 1 hour; setup() re-checks the clock on wake
    // and sleeps again if still outside the active window.
    const int MAX_SLEEP_SEC = 3600;
    int actual = (sleepSeconds > MAX_SLEEP_SEC) ? MAX_SLEEP_SEC : sleepSeconds;

    Serial.printf("[SLEEP] Deep sleep for %dm (total remaining %dh %dm)\n",
                  actual / 60, sleepSeconds / 3600, (sleepSeconds % 3600) / 60);
    Serial.flush();

    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);

    esp_sleep_enable_timer_wakeup((uint64_t)actual * 1000000ULL);
    esp_deep_sleep_start();
}

// ============================================================================
// misc
// ============================================================================
unsigned long resetBtnDown   = 0;
bool          resetBtnActive = false;

void handleResetButton() {
    bool pressed = (digitalRead(RESET_BUTTON_PIN) == LOW);
    if (pressed && !resetBtnActive) { resetBtnDown = millis(); resetBtnActive = true; }
    if (!pressed) { resetBtnActive = false; return; }
    if (resetBtnActive && (millis() - resetBtnDown >= RESET_HOLD_MS)) {
        tracker.resetCount();
        tracker.clearSavedBaseline();
        tracker.resetCalibration();
        resetBtnActive = false;
        Serial.println("[BTN]  Reset — clear the doorway!");
        for (int i = 10; i > 0; i--) {
            Serial.printf("[BTN]  Calibrating in %d …\n", i);
            delay(1000);
        }
        Serial.println("[BTN]  Calibrating now");
    }
}

void printBaseline() {
    Serial.println("[CAL]  Baseline (mm):");
    for (int r = 0; r < 8; r++) {
        Serial.print("  ");
        for (int c = 0; c < 8; c++) Serial.printf("%5d", tracker.baseline[r * 8 + c]);
        Serial.println();
    }
}

void tokenStatusCallback(TokenInfo info) {
    if (info.status == token_status_error)
        GSheet.printf("[AUTH] ERROR — %s\n", GSheet.getTokenError(info).c_str());
    else
        GSheet.printf("[AUTH] %s — %s\n",
                      GSheet.getTokenType(info).c_str(),
                      GSheet.getTokenStatus(info).c_str());
}

/*
*   This function is responsible for
*   - Checking if it is connected to WiFi and Google's servers
*   - Getting data out of RTC Ram, using semaphore/mutex
*   - Uploading that data
*/
void uploadData(){

    // Check that we are good for an upload
    //checkWifi();
    //checkGPC();   // idk it'll probably check that google is reachable and we can write to the excel file

    int num_events;
    struct occupancy_event *local_events = NULL;

    // Wait for permission to edit data
    xSemaphoreTake(semaphore_RTC, portMAX_DELAY);

    // Copy all data events to RAM to free up RTC for tracking logic
    num_events = data_count;
    if(num_events > 0){
        local_events = (occupancy_event*)malloc(data_count*sizeof(struct occupancy_event));
        for(int i = 0; i < data_count; i++){
            local_events[i] = tracking_events[i];
        }
        // Reset data_count, marking buffer as empty.
        // Don't need to actually waste time clearing stale data as long as this is accurate.
        data_count = 0;

        // Release control of RTC data
        xSemaphoreGive(semaphore_RTC);

        // Write data to cloud
        for(int i = 0; i < num_events; i++){
            // This print statement is our fake test.
            Serial.printf("[Fake Upload] Event Uploaded: %s @ %lu\n", local_events[i].direction ? "Entry" : "Exited", (unsigned long)local_events[i].timestamp);
        }
        free(local_events);
    }
    else{
        // No data to write, release control of RTC data
        xSemaphoreGive(semaphore_RTC);
    }

    return;
}