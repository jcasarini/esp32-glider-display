// Artificial Horizon Indicator using ESP32S3 and MPU6050 with GC9A01 Round Display
// Screens: horizon (MPU6050), heading (QMC5883P), altitude and vertical speed (BMP280)
// Button on GPIO 6 (to GND, INPUT_PULLUP) cycles the screens
// An open source project by LazyDays Creation https://www.facebook.com/lazydayyt

#include <Arduino.h>
#include <lvgl.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_QMC5883P.h>
#include <Adafruit_BMP280.h>

#include <LovyanGFX.hpp>
#include "LGFX_GC9A01.hpp"

extern "C"
{
#include "ui.h"
#include "ui_Screen1.h"
#include "ui_Screen2.h"
#include "ui_Screen3.h"
}

#define PIN_BL  8 // Display backlight, not used for my display
#define PIN_SCL 3
#define PIN_SDA 4
#define PIN_BTN 6 // Screen button (to GND)

// ---------------- Display (GC9A01, config in LGFX_GC9A01.hpp) ----------------
LGFX display;

static const uint16_t screenWidth = 240;
static const uint16_t screenHeight = 240;

static lv_disp_draw_buf_t draw_buf;
static lv_color_t buf1[screenWidth * 20];
static lv_color_t buf2[screenWidth * 20];

void my_disp_flush(lv_disp_drv_t *disp, const lv_area_t *area, lv_color_t *color_p)
{
    uint32_t w = area->x2 - area->x1 + 1;
    uint32_t h = area->y2 - area->y1 + 1;

    display.startWrite();
    display.setAddrWindow(area->x1, area->y1, w, h);
    display.pushImage(area->x1, area->y1, w, h, (uint16_t *)&color_p->full);
    display.endWrite();

    lv_disp_flush_ready(disp);
}

void my_touchpad_read(lv_indev_drv_t *indev, lv_indev_data_t *data)
{
    data->state = LV_INDEV_STATE_RELEASED;
}

// ---------------- Attitude ----------------
// Globe image: 180 x 380, horizon at the image center (90, 190)
// Pitch scale: 12 px per 5 deg = 2.4 px/deg, max 20 deg (48 px up/down)
static const int GLOBE_W = 180;
static const int GLOBE_H = 380;
static const int HORIZON_X = GLOBE_W / 2;   // 90
static const int HORIZON_Y = GLOBE_H / 2;   // 190
static const float PX_PER_DEG = 2.4f;
static const float MAX_PITCH = 20.0f;
static const float MAX_ROLL = 45.0f;

static int32_t lastPy = -1000, lastAng = -1;

// pitch: deg, + = nose up (max +-20). roll: deg, + = right wing down (max +-45)
static void setAttitude(float pitch, float roll)
{
    if (pitch > MAX_PITCH) pitch = MAX_PITCH;
    if (pitch < -MAX_PITCH) pitch = -MAX_PITCH;
    if (roll > MAX_ROLL) roll = MAX_ROLL;
    if (roll < -MAX_ROLL) roll = -MAX_ROLL;

    int32_t py = HORIZON_Y - (int32_t)lroundf(pitch * PX_PER_DEG); // image row under screen center
    int32_t ang = (int32_t)lroundf(-roll * 10.0f) % 3600;          // 0.1 deg units
    if (ang < 0) ang += 3600;

    if (py == lastPy && ang == lastAng) return;
    lastPy = py;
    lastAng = ang;

    // Globe: pivot follows pitch so rotation stays about the screen center
    lv_img_set_pivot(ui_globe, HORIZON_X, py);
    lv_obj_set_y(ui_globe, HORIZON_Y - py); // globe is center-aligned
    lv_img_set_angle(ui_globe, ang);

    // Roll indicator: same angle as the globe (pivot set in SquareLine)
    lv_img_set_angle(ui_rollindicator, ang);
}

// ---------------- MPU6050 ----------------
// Flip these if the display moves the wrong way for your mounting
//  Disclaimer : This project is part of a cockpit dashboard for an FPV RC plane. It is a hobby build for unmanned model aircraft only.

static const float ROLL_SIGN = 1.0f;
static const float PITCH_SIGN = -1.0f;

static const float ALPHA = 0.98f; // complementary filter: gyro weight (higher = smoother, slower drift correction)

Adafruit_MPU6050 mpu;
static bool sensorOk = false;
static float gyroBiasX = 0, gyroBiasY = 0; // rad/s
static float rollOffset = 0, pitchOffset = 0; // accel angle offsets from startup calibration
static float rollDeg = 0, pitchDeg = 0;

static void accelAngles(const sensors_event_t &a, float &roll, float &pitch)
{
    float ax = a.acceleration.x, ay = a.acceleration.y, az = a.acceleration.z;
    roll = atan2f(ay, az) * RAD_TO_DEG - rollOffset;
    pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG - pitchOffset;
}

// Keep the board still: averages gyro bias and sets the starting angles from gravity
static void calibrateSensor()
{
    const int N = 200;
    float sgx = 0, sgy = 0, sr = 0, sp = 0;
    for (int i = 0; i < N; i++)
    {
        sensors_event_t a, g, t;
        mpu.getEvent(&a, &g, &t);
        float r, p;
        accelAngles(a, r, p);
        sgx += g.gyro.x;
        sgy += g.gyro.y;
        sr += r;
        sp += p;
        delay(5);
    }
    gyroBiasX = sgx / N;
    gyroBiasY = sgy / N;
    rollOffset = sr / N;   // whatever the board reads at boot becomes "zero"
    pitchOffset = sp / N;
    rollDeg = 0;
    pitchDeg = 0;
}

// ~100 Hz, non-blocking
static void updateSensor()
{
    static uint32_t lastUs = 0;
    uint32_t nowUs = micros();
    if (lastUs == 0) { lastUs = nowUs; return; }

    float dt = (nowUs - lastUs) * 1e-6f;
    if (dt < 0.01f) return;
    lastUs = nowUs;
    if (dt > 0.1f) dt = 0.1f;

    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);

    float accRoll, accPitch;
    accelAngles(a, accRoll, accPitch);

    float gx = (g.gyro.x - gyroBiasX) * RAD_TO_DEG; // roll rate
    float gy = (g.gyro.y - gyroBiasY) * RAD_TO_DEG; // pitch rate

    rollDeg = ALPHA * (rollDeg + gx * dt) + (1.0f - ALPHA) * accRoll;
    pitchDeg = ALPHA * (pitchDeg + gy * dt) + (1.0f - ALPHA) * accPitch;
}

// ---------------- Screens + button ----------------
static lv_obj_t *screens[4];
static lv_obj_t *varioValue, *compassStatus;
static bool collecting = false;
static void compassHold(uint32_t now);
static uint8_t currentScreen = 0;
static bool headingReset = true; // re-seed heading filter when screen 2 is entered
static bool altReset = true;     // re-seed altitude filter when screen 3 is entered
static int lastHeadingDeg = -1;
static int lastAltFt = -1;
static int lastNeedle = -1;

static void nextScreen()
{
    currentScreen = (currentScreen + 1) % 4;
    if (currentScreen == 1)
    {
        headingReset = true;
        lastHeadingDeg = -1;
        lv_label_set_text_static(ui_Label1, "---");
    }
    if (currentScreen == 2) { altReset = true; lastAltFt = -1; lastNeedle = -1; }
    lv_scr_load(screens[currentScreen]);
}

static void handleButton(uint32_t now)
{
    static bool raw = HIGH, stable = HIGH, held = false;
    static uint32_t changed = 0, pressed = 0;
    bool reading = digitalRead(PIN_BTN);
    if (reading != raw)
    {
        raw = reading;
        changed = now;
    }
    if (raw != stable && now - changed >= 30)
    {
        stable = raw;
        if (stable == LOW)
        {
            pressed = now;
            held = false;
        }
        else if (!held && !collecting) nextScreen();
    }
    if (stable == LOW && !held && currentScreen == 1 && now - pressed >= 1200)
    {
        held = true;
        compassHold(now);
    }
}

// ---------------- Heading (QMC5883P) ----------------
Adafruit_QMC5883P qmc;
static bool headingOk = false;

struct CompassCalibration
{
    float offset[3];
    float scale[3];
};

static CompassCalibration calibration = {{-521.5f, 364.0f, 0}, {1.100f, 0.927f, 1}};
static uint32_t calibrationStart, headingSample;
static int16_t minimum[3], maximum[3];
static unsigned samples;

static bool validCalibration(const CompassCalibration &candidate)
{
    for (int axis = 0; axis < 3; ++axis)
    {
        if (!isfinite(candidate.offset[axis]) || fabsf(candidate.offset[axis]) > 32768 ||
            !isfinite(candidate.scale[axis]) || candidate.scale[axis] < 0.25f ||
            candidate.scale[axis] > 4.0f) return false;
    }
    return true;
}

static void loadCalibration()
{
    Preferences prefs;
    CompassCalibration saved;
    if (prefs.begin("compass", true) &&
        prefs.getBytesLength("cal-v1") == sizeof(saved) &&
        prefs.getBytes("cal-v1", &saved, sizeof(saved)) == sizeof(saved) &&
        validCalibration(saved)) calibration = saved;
}

static void compassHold(uint32_t now)
{
    if (!headingOk) return;
    collecting = !collecting;
    headingReset = true;
    lastHeadingDeg = -1;
    if (collecting)
    {
        calibrationStart = now;
        samples = 0;
        lv_label_set_text(ui_Label1, "---");
    }
    lv_label_set_text(compassStatus, collecting ? "Rotate on all 3 axes" : "Calibration cancelled");
}

static void finishCalibration()
{
    collecting = false;
    CompassCalibration candidate;
    float spans[3];
    float meanSpan = 0;
    for (int axis = 0; axis < 3; ++axis)
    {
        spans[axis] = maximum[axis] - (float)minimum[axis];
        meanSpan += spans[axis] / 3.0f;
        candidate.offset[axis] = (maximum[axis] + (float)minimum[axis]) / 2.0f;
    }
    for (int axis = 0; axis < 3; ++axis)
    {
        if (samples < 100 || spans[axis] < 100 || spans[axis] < meanSpan * 0.5f)
        {
            lv_label_set_text(compassStatus, "Hold to retry");
            return;
        }
        candidate.scale[axis] = meanSpan / spans[axis];
    }
    Preferences prefs;
    if (!validCalibration(candidate) || !prefs.begin("compass", false) ||
        prefs.putBytes("cal-v1", &candidate, sizeof(candidate)) != sizeof(candidate))
    {
        lv_label_set_text(compassStatus, "Calibration save failed");
        return;
    }
    calibration = candidate;
    headingReset = true;
    lv_label_set_text(compassStatus, "Calibration saved");
}

static float filteredHeading = 0;
static const float FILTER_ALPHA = 0.20f;

static float angleDifference(float from, float to)
{
    float diff = to - from;
    while (diff > 180) diff -= 360;
    while (diff < -180) diff += 360;
    return diff;
}

static void updateHeading(uint32_t now)
{
    static uint32_t lastMs = 0;
    if (now - lastMs < 20) return;
    lastMs = now;

    if (collecting && now - calibrationStart >= 30000) finishCalibration();
    int16_t raw[3];
    if (!qmc.getRawMagnetic(&raw[0], &raw[1], &raw[2]))
    {
        if (!collecting && now - headingSample > 500 && lastHeadingDeg != -1)
        {
            lv_label_set_text(ui_Label1, "---");
            lastHeadingDeg = -1;
            headingReset = true;
        }
        return;
    }
    headingSample = now;
    if (collecting)
    {
        for (int axis = 0; axis < 3; ++axis)
        {
            if (samples == 0 || raw[axis] < minimum[axis]) minimum[axis] = raw[axis];
            if (samples == 0 || raw[axis] > maximum[axis]) maximum[axis] = raw[axis];
        }
        ++samples;
        return;
    }

    float x = (raw[0] - calibration.offset[0]) * calibration.scale[0];
    float y = (raw[1] - calibration.offset[1]) * calibration.scale[1];
    float heading = atan2f(-y, x) * RAD_TO_DEG;
    if (heading < 0) heading += 360.0f;

    if (headingReset)
    {
        filteredHeading = heading;
        headingReset = false;
    }
    filteredHeading += FILTER_ALPHA * angleDifference(filteredHeading, heading);
    if (filteredHeading < 0) filteredHeading += 360;
    if (filteredHeading >= 360) filteredHeading -= 360;

    int deg = (int)(filteredHeading + 0.5f);
    if (deg >= 360) deg = 0;
    if (deg == lastHeadingDeg) return; // redraw only when the degree changes
    lastHeadingDeg = deg;

    // Gauge rotates opposite to heading so the current heading sits at the top
    lv_img_set_angle(ui_Image1, ((360 - deg) % 360) * 10);

    char buf[8];
    snprintf(buf, sizeof(buf), "%03d", deg);
    lv_label_set_text(ui_Label1, buf);
}

// ---------------- Altitude (BMP280) ----------------
// 0 ft at the top, 36 deg per 1000 ft, clipped to 0..9000 ft
static const float ALT_MAX_FT = 9000.0f;
static const float ALT_FILTER = 0.2f;

Adafruit_BMP280 bmp;
static bool altOk = false;
static float pressureZero = 1013.25f; // hPa, set at startup
static float filteredAltFt = 0;

static bool calibrateAltitude()
{
    const int N = 40;
    float sum = 0;
    unsigned valid = 0;
    for (int i = 0; i < N; i++)
    {
        float pressure = bmp.readPressure() / 100.0f;
        if (isfinite(pressure) && pressure >= 300 && pressure <= 1100)
        {
            sum += pressure;
            ++valid;
        }
        delay(25);
    }
    if (valid > 0) pressureZero = sum / valid;
    return valid > 0;
}

static float varioAltitude, verticalSpeed;
static uint32_t altitudeSample;
static bool altitudeReady, varioReady;

static void updateAltitude(uint32_t now)
{
    static uint32_t lastMs = 0;
    if (now - lastMs < 50) return;
    lastMs = now;

    float p = bmp.readPressure() / 100.0f;
    if (!isfinite(p) || p < 300 || p > 1100) return;

    float altitude = 44330.0f * (1.0f - powf(p / pressureZero, 0.1903f));
    uint32_t elapsed = now - altitudeSample;
    if (!altitudeReady || elapsed > 500)
    {
        varioAltitude = altitude;
        verticalSpeed = 0;
        altitudeReady = true;
        varioReady = false;
    }
    else
    {
        float dt = elapsed * 0.001f;
        float change = (altitude - varioAltitude) * dt / (0.35f + dt);
        varioAltitude += change;
        verticalSpeed += (change / dt - verticalSpeed) * dt / (0.65f + dt);
        varioReady = true;
    }
    altitudeSample = now;
    if (currentScreen != 2) return;

    float altFt = altitude * 3.28084f;

    if (altReset)
    {
        filteredAltFt = altFt;
        altReset = false;
    }
    filteredAltFt += ALT_FILTER * (altFt - filteredAltFt);

    float ft = filteredAltFt;
    if (ft < 0) ft = 0;
    if (ft > ALT_MAX_FT) ft = ALT_MAX_FT;

    int needle = (int)lroundf(ft * 0.36f); // 0.1 deg units: 1000 ft = 360
    if (needle != lastNeedle)
    {
        lastNeedle = needle;
        lv_img_set_angle(ui_needle, needle);
    }

    int altInt = (int)lroundf(ft);
    if (altInt != lastAltFt)
    {
        lastAltFt = altInt;
        char buf[12];
        snprintf(buf, sizeof(buf), "%dft", altInt);
        lv_label_set_text(ui_labelfeet, buf);
    }
}

void setup()
{
    Serial.begin(115200);
    delay(500);

    pinMode(PIN_BL, OUTPUT);
    digitalWrite(PIN_BL, HIGH);

    display.init();
    display.setRotation(1);
    display.setSwapBytes(true);

    lv_init();
    lv_disp_draw_buf_init(&draw_buf, buf1, buf2, screenWidth * 20);

    static lv_disp_drv_t disp_drv;
    lv_disp_drv_init(&disp_drv);
    disp_drv.hor_res = screenWidth;
    disp_drv.ver_res = screenHeight;
    disp_drv.flush_cb = my_disp_flush;
    disp_drv.draw_buf = &draw_buf;
    lv_disp_drv_register(&disp_drv);

    static lv_indev_drv_t indev_drv;
    lv_indev_drv_init(&indev_drv);
    indev_drv.type = LV_INDEV_TYPE_POINTER;
    indev_drv.read_cb = my_touchpad_read;
    lv_indev_drv_register(&indev_drv);

    ui_init();
    screens[0] = ui_Screen1;
    screens[1] = ui_Screen2;
    screens[2] = ui_Screen3;
    compassStatus = lv_label_create(ui_Screen2);
    lv_obj_set_style_text_color(compassStatus, lv_color_hex(0xffffff), 0);
    lv_label_set_text(compassStatus, "Hold to calibrate");
    lv_obj_align(compassStatus, LV_ALIGN_BOTTOM_MID, 0, -28);
    lv_label_set_text(ui_Label1, "---");

    screens[3] = lv_obj_create(nullptr);
    lv_obj_set_style_bg_color(screens[3], lv_color_hex(0x121820), 0);
    lv_obj_set_style_text_color(screens[3], lv_color_hex(0xffffff), 0);
    lv_obj_t *title = lv_label_create(screens[3]);
    lv_label_set_text(title, "VARIOMETER");
    lv_obj_align(title, LV_ALIGN_CENTER, 0, -54);
    varioValue = lv_label_create(screens[3]);
    lv_label_set_text(varioValue, "--.-");
    lv_obj_align(varioValue, LV_ALIGN_CENTER, 0, 0);
    lv_obj_t *units = lv_label_create(screens[3]);
    lv_label_set_text(units, "m/s");
    lv_obj_align(units, LV_ALIGN_CENTER, 0, 34);
    setAttitude(0, 0);
    lv_img_set_angle(ui_needle, 0);

    pinMode(PIN_BTN, INPUT_PULLUP);

    Wire.setPins(PIN_SDA, PIN_SCL);
    if (mpu.begin())
    {
        Wire.setClock(400000);
        mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
        mpu.setGyroRange(MPU6050_RANGE_500_DEG);
        mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);
        delay(100);
        calibrateSensor(); // keep the board still for ~1 s
        sensorOk = true;
    }
    else
    {
        Serial.println("MPU6050 not found!");
    }

    if (qmc.begin())
    {
        qmc.setMode(QMC5883P_MODE_CONTINUOUS);
        qmc.setODR(QMC5883P_ODR_100HZ);
        qmc.setOSR(QMC5883P_OSR_8);
        qmc.setRange(QMC5883P_RANGE_8G);
        headingOk = true;
        loadCalibration();
    }
    else
    {
        Serial.println("QMC5883P not found!");
        lv_label_set_text(compassStatus, "Compass unavailable");
    }

    if (bmp.begin(0x76) || bmp.begin(0x77))
    {
        bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                        Adafruit_BMP280::SAMPLING_X2,
                        Adafruit_BMP280::SAMPLING_X16,
                        Adafruit_BMP280::FILTER_X16,
                        Adafruit_BMP280::STANDBY_MS_1);
        delay(100);
        altOk = calibrateAltitude(); // startup pressure = 0 ft
    }
    else
    {
        Serial.println("BMP280 not found!");
    }

    Serial.printf("Free heap: %u, largest block: %u\n",
                  (unsigned)ESP.getFreeHeap(),
                  (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
}

void loop()
{
    static uint32_t lastTick = 0;
    static uint32_t lastUpdate = 0;

    uint32_t now = millis();
    lv_tick_inc(now - lastTick);
    lastTick = now;

    handleButton(now);

    if (sensorOk) updateSensor();
    if (altOk) updateAltitude(now);
    if (headingOk && currentScreen == 1) updateHeading(now);

    if (currentScreen == 0 && now - lastUpdate >= 20)
    {
        lastUpdate = now;
        if (sensorOk) setAttitude(pitchDeg * PITCH_SIGN, rollDeg * ROLL_SIGN);
    }
    else if (currentScreen == 2 && (!altitudeReady || now - altitudeSample > 500))
    {
        lv_label_set_text_static(ui_labelfeet, "---");
        altReset = true;
        lastAltFt = -1;
    }
    else if (currentScreen == 3 && now - lastUpdate >= 100)
    {
        lastUpdate = now;
        if (varioReady && now - altitudeSample <= 500)
        {
            char value[16];
            snprintf(value, sizeof(value), "%+.1f", fabsf(verticalSpeed) < 0.05f ? 0.0f : verticalSpeed);
            lv_label_set_text(varioValue, value);
        }
        else lv_label_set_text(varioValue, "--.-");
    }
    static uint32_t lastPrint = 0;
    if (sensorOk && now - lastPrint >= 100)
    {
        lastPrint = now;
        Serial.printf("pitch: %.1f  roll: %.1f\n", pitchDeg, rollDeg);
    }
    lv_timer_handler();
}
