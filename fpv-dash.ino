// Artificial Horizon Indicator using ESP32S3 and MPU6050 with GC9A01 Round Display
// Screens: horizon, heading, altitude, barometric vario, IMU-assisted vario and sound vario
// XIAO ESP32S3 Plus button on D9 (to GND, INPUT_PULLUP) cycles the screens
// An open source project by LazyDays Creation https://www.facebook.com/lazydayyt

#include <Arduino.h>
#include <lvgl.h>

#if LVGL_VERSION_MAJOR != 9 || LVGL_VERSION_MINOR != 6
#error "This sketch requires LVGL 9.6.x"
#endif
#include <Wire.h>
#include <Preferences.h>
#include <esp_arduino_version.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_QMC5883P.h>
#include <Adafruit_BMP280.h>

#include <LovyanGFX.hpp>
#include "LGFX_GC9A01.hpp"
#include "xcsoar_ble.h"

extern "C"
{
#include "ui.h"
#include "ui_Screen1.h"
#include "ui_Screen2.h"
#include "ui_Screen3.h"
}

#define PIN_SCL    6 // XIAO D5
#define PIN_SDA    5 // XIAO D4
#define PIN_BTN    8 // XIAO D9, momentary switch to GND
#define PIN_BUZZER 1 // XIAO D0, passive piezo or buzzer driver input

// ---------------- Display (GC9A01, config in LGFX_GC9A01.hpp) ----------------
LGFX display;

static const uint16_t screenWidth = 240;
static const uint16_t screenHeight = 240;
static constexpr uint16_t DRAW_BUFFER_ROWS = 40;
static constexpr uint32_t DISPLAY_REFRESH_MS = 16;
static constexpr uint32_t VARIO_REDRAW_MS = 50;

alignas(4) static uint16_t buf1[screenWidth * DRAW_BUFFER_ROWS];
alignas(4) static uint16_t buf2[screenWidth * DRAW_BUFFER_ROWS];

static void flushDisplay(lv_display_t *disp, const lv_area_t *area, uint8_t *pixels)
{
    const int32_t width = area->x2 - area->x1 + 1;
    const int32_t height = area->y2 - area->y1 + 1;
    display.startWrite();
    display.pushImage(area->x1, area->y1, width, height, reinterpret_cast<uint16_t *>(pixels));
    display.endWrite();
    lv_display_flush_ready(disp);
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
    lv_image_set_pivot(ui_globe, HORIZON_X, py);
    lv_obj_set_y(ui_globe, HORIZON_Y - py); // globe is center-aligned
    lv_image_set_rotation(ui_globe, ang);

    // Roll indicator: same angle as the globe (pivot set in SquareLine)
    lv_image_set_rotation(ui_rollindicator, ang);
}

// ---------------- MPU6050 ----------------
// Flip these if the display moves the wrong way for your mounting
//  Disclaimer : This project is part of a cockpit dashboard for an FPV RC plane. It is a hobby build for unmanned model aircraft only.

static const float ROLL_SIGN = 1.0f;
static const float PITCH_SIGN = -1.0f;

static const float ALPHA = 0.98f; // complementary filter: gyro weight (higher = smoother, slower drift correction)

Adafruit_MPU6050 mpu;
static constexpr bool ALLOW_IMU_0X72_BENCH = true;
static bool benchImu;
static bool imuConfigured;
static bool sensorOk = false;
static float gyroBiasX = 0, gyroBiasY = 0; // rad/s
struct ImuVector { float x, y, z; };
static float dot(const ImuVector &a, const ImuVector &b);
static ImuVector cross(const ImuVector &a, const ImuVector &b);
static ImuVector unit(const ImuVector &v);
static ImuVector forwardAxis, leftAxis, upAxis;
static ImuVector mountingForward;
static bool applyAttitudeCalibration(const ImuVector &accelSum, const ImuVector &gyroSum,
                                     int valid, bool startup);
static float rollDeg = 0, pitchDeg = 0;
static float gravityReference = 9.80665f;
static float verticalAcceleration;
static bool accelerationValid;
static ImuVector latestRawAccel;
static uint32_t motionSampleMs;
static bool motionAvailable;

enum class Rezero { None, HorizonWaitRelease, Horizon, Altimeter };
static Rezero rezero = Rezero::None;
static uint32_t rezeroStarted;
static uint32_t rezeroStableSince;
static uint32_t rezeroLastSample;
static unsigned rezeroSamples;
static ImuVector rezeroAccelSum, rezeroGyroSum, rezeroFirstAccel;
static ImuVector rezeroFilteredAccel;
static bool rezeroFilterReady;
static void collectHorizonSample(const ImuVector &accel, const ImuVector &gyro, float dt);
static float rezeroPressureSum;
static constexpr uint32_t HORIZON_SETTLE_MS = 350;
static constexpr uint32_t HORIZON_STEADY_MS = 900;
static constexpr uint32_t HORIZON_REZERO_TIMEOUT_MS = 4500;

static bool readImuRegisters(uint8_t reg, uint8_t *data, size_t count)
{
    Wire.beginTransmission(MPU6050_I2CADDR_DEFAULT);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0 ||
        Wire.requestFrom((uint8_t)MPU6050_I2CADDR_DEFAULT, count) != count) return false;
    for (size_t i = 0; i < count; ++i) data[i] = Wire.read();
    return true;
}

static bool configureBenchImu()
{
    // MPU6050-style register layout, verified by the bench sketch on this module.
    const uint8_t settings[][2] = {
        {MPU6050_PWR_MGMT_1, 0x01}, // Wake and use gyro PLL
        {MPU6050_CONFIG, 0x03},     // 44 Hz accelerometer bandwidth
        {MPU6050_GYRO_CONFIG, 0x08}, // +/-500 deg/s
        {MPU6050_ACCEL_CONFIG, 0x00}, // +/-2 g
        {MPU6050_SMPLRT_DIV, 0x00}
    };
    for (const auto &setting : settings)
    {
        Wire.beginTransmission(MPU6050_I2CADDR_DEFAULT);
        Wire.write(setting[0]);
        Wire.write(setting[1]);
        if (Wire.endTransmission() != 0) return false;
        uint8_t value;
        if (!readImuRegisters(setting[0], &value, 1) || value != setting[1]) return false;
    }
    return true;
}

static bool readMotion(sensors_event_t &a, sensors_event_t &g)
{
    if (!benchImu)
    {
        sensors_event_t temperature;
        return mpu.getEvent(&a, &g, &temperature);
    }

    uint8_t raw[14];
    if (!readImuRegisters(MPU6050_ACCEL_OUT, raw, sizeof(raw))) return false;
    int16_t values[7];
    for (size_t i = 0; i < 7; ++i)
        values[i] = static_cast<int16_t>((uint16_t(raw[2 * i]) << 8) | raw[2 * i + 1]);
    const float accelScale = 9.80665f / 16384.0f;
    const float gyroScale = DEG_TO_RAD / 65.5f;
    a.acceleration.x = values[0] * accelScale;
    a.acceleration.y = values[1] * accelScale;
    a.acceleration.z = values[2] * accelScale;
    g.gyro.x = values[4] * gyroScale;
    g.gyro.y = values[5] * gyroScale;
    g.gyro.z = values[6] * gyroScale;
    return true;
}

static float dot(const ImuVector &a, const ImuVector &b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static ImuVector cross(const ImuVector &a, const ImuVector &b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

static ImuVector unit(const ImuVector &v)
{
    const float length = sqrtf(dot(v, v));
    return {v.x / length, v.y / length, v.z / length};
}

// Use gravity at startup to define up, including when the sensor PCB is vertical.
static bool calibrateSensor()
{
    const int N = 200;
    int valid = 0;
    ImuVector accelSum{}, gyroSum{};
    for (int i = 0; i < N; i++)
    {
        sensors_event_t a, g;
        delay(5);
        if (!readMotion(a, g)) continue;
        accelSum.x += a.acceleration.x;
        accelSum.y += a.acceleration.y;
        accelSum.z += a.acceleration.z;
        gyroSum.x += g.gyro.x;
        gyroSum.y += g.gyro.y;
        gyroSum.z += g.gyro.z;
        ++valid;
    }
    return valid >= 150 && applyAttitudeCalibration(accelSum, gyroSum, valid, true);
}

static bool applyAttitudeCalibration(const ImuVector &accelSum, const ImuVector &gyroSum,
                                     int valid, bool startup)
{
    const float measuredGravity = sqrtf(dot(accelSum, accelSum)) / valid;
    if (!isfinite(measuredGravity) || measuredGravity < 9.0f || measuredGravity > 10.6f)
        return false;
    const ImuVector newUp = unit(accelSum);
    // Upright: the component face looks toward the pilot, so forward is into the PCB.
    // Flat: retain the original sensor X direction as forward.
    if (startup)
        mountingForward = fabsf(newUp.z) < 0.7071f ? ImuVector{0, 0, -1} : ImuVector{1, 0, 0};
    const ImuVector newLeft = cross(newUp, mountingForward);
    if (dot(newLeft, newLeft) < 0.03f) return false;

    gravityReference = measuredGravity;
    upAxis = newUp;
    leftAxis = unit(newLeft);
    forwardAxis = cross(leftAxis, upAxis);
    gyroBiasX = dot(gyroSum, forwardAxis) / valid;
    gyroBiasY = dot(gyroSum, leftAxis) / valid;
    rollDeg = 0;
    pitchDeg = 0;
    return true;
}

static void collectHorizonSample(const ImuVector &accel, const ImuVector &gyro, float dt)
{
    const float magnitudeSquared = dot(accel, accel);
    if (!(magnitudeSquared >= 49.0f && magnitudeSquared <= 169.0f)) return;

    if (!rezeroFilterReady)
    {
        rezeroFilteredAccel = accel;
        rezeroFilterReady = true;
    }
    const ImuVector noise{accel.x - rezeroFilteredAccel.x,
                          accel.y - rezeroFilteredAccel.y,
                          accel.z - rezeroFilteredAccel.z};
    // Smooth the motion check over 150 ms. Average accepted raw samples for the zero.
    const float weight = dt / (0.15f + dt);
    rezeroFilteredAccel.x += weight * noise.x;
    rezeroFilteredAccel.y += weight * noise.y;
    rezeroFilteredAccel.z += weight * noise.z;
    const ImuVector movement{rezeroFilteredAccel.x - rezeroFirstAccel.x,
                             rezeroFilteredAccel.y - rezeroFirstAccel.y,
                             rezeroFilteredAccel.z - rezeroFirstAccel.z};
    if (rezeroSamples == 0 || motionSampleMs - rezeroLastSample > 150 ||
        dot(movement, movement) > 0.64f)
    {
        rezeroFirstAccel = rezeroFilteredAccel;
        rezeroStableSince = motionSampleMs;
        rezeroSamples = 0;
        rezeroAccelSum = {};
        rezeroGyroSum = {};
    }
    if (dot(noise, noise) > 2.25f) return;

    rezeroAccelSum.x += accel.x;
    rezeroAccelSum.y += accel.y;
    rezeroAccelSum.z += accel.z;
    rezeroGyroSum.x += gyro.x;
    rezeroGyroSum.y += gyro.y;
    rezeroGyroSum.z += gyro.z;
    rezeroLastSample = motionSampleMs;
    ++rezeroSamples;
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
    const bool timely = dt <= 0.1f;
    if (!timely) dt = 0.1f;

    sensors_event_t a, g;
    if (!readMotion(a, g))
    {
        accelerationValid = false;
        motionAvailable = false;
        return;
    }

    const ImuVector rawAccel{a.acceleration.x, a.acceleration.y, a.acceleration.z};
    latestRawAccel = rawAccel;
    motionSampleMs = millis();
    motionAvailable = true;
    const ImuVector rawGyro{g.gyro.x, g.gyro.y, g.gyro.z};
    if (rezero == Rezero::Horizon && motionSampleMs - rezeroStarted >= HORIZON_SETTLE_MS)
        collectHorizonSample(rawAccel, rawGyro, dt);
    if (!sensorOk) return;
    const float ax = dot(rawAccel, forwardAxis);
    const float ay = dot(rawAccel, leftAxis);
    const float az = dot(rawAccel, upAxis);
    const float accRoll = atan2f(ay, az) * RAD_TO_DEG;
    const float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
    const float gx = (dot(rawGyro, forwardAxis) - gyroBiasX) * RAD_TO_DEG;
    const float gy = (dot(rawGyro, leftAxis) - gyroBiasY) * RAD_TO_DEG;

    rollDeg = ALPHA * (rollDeg + gx * dt) + (1.0f - ALPHA) * accRoll;
    pitchDeg = ALPHA * (pitchDeg + gy * dt) + (1.0f - ALPHA) * accPitch;

    // Use the same mounting frame for the variometer's gravity projection.
    const float roll = rollDeg * DEG_TO_RAD;
    const float pitch = pitchDeg * DEG_TO_RAD;
    const float cp = cosf(pitch);
    const float up = -ax * sinf(pitch) + ay * sinf(roll) * cp + az * cosf(roll) * cp;
    verticalAcceleration = up - gravityReference;
    accelerationValid = timely && fabsf(roll) < PI / 4 && fabsf(pitch) < PI / 4 &&
                        fabsf(verticalAcceleration) <= 4.0f &&
                        fabsf(ax) < 18.0f && fabsf(ay) < 18.0f && fabsf(az) < 18.0f;
}

// ---------------- Screens + button ----------------
enum Screen : uint8_t { Horizon, Compass, Altimeter, BaroVario, FusedVario, SoundVario, ScreenCount };
static lv_obj_t *createVarioScreen(Screen index, const char *name, uint32_t accent);
static lv_obj_t *screens[ScreenCount];
static lv_obj_t *baroValue, *fusedValue, *fusionStatus, *compassStatus;
static lv_obj_t *compassProgress;
static lv_obj_t *soundValue, *soundStatus;
static lv_obj_t *attitudeReadout, *altitudeFeet;
static bool varioFaceValid;
static int varioFaceTenths;
static bool collecting = false;
static void compassHold(uint32_t now);
static void startRezero(uint32_t now);
static void releaseRezero(uint32_t now);
static Screen currentScreen = Horizon;
static bool headingReset = true; // re-seed heading filter when screen 2 is entered
static bool altReset = true;     // re-seed altitude filter when screen 3 is entered
static int lastHeadingDeg = -1;
static int lastAltFt = -1;
static int lastAltMeters = -1;
static int lastNeedle = -1;

static void nextScreen()
{
    currentScreen = static_cast<Screen>((currentScreen + 1) % ScreenCount);
    if (currentScreen == Compass)
    {
        headingReset = true;
        lastHeadingDeg = -1;
        lv_label_set_text_static(ui_Label1, "---");
    }
    if (currentScreen == Altimeter)
    {
        altReset = true;
        lastAltFt = lastAltMeters = lastNeedle = -1;
        lv_label_set_text_static(ui_labelfeet, "---");
        lv_label_set_text_static(altitudeFeet, "---");
    }
    if (currentScreen == BaroVario) lv_label_set_text_static(baroValue, "--.-");
    if (currentScreen == FusedVario)
    {
        lv_label_set_text_static(fusedValue, "--.-");
        lv_label_set_text_static(fusionStatus, "");
    }
    if (currentScreen == SoundVario)
    {
        lv_label_set_text_static(soundValue, "--.-");
        lv_label_set_text_static(soundStatus, "");
    }
    varioFaceValid = false;
    lv_screen_load(screens[currentScreen]);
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
        Serial.println(stable == LOW ? "D9: pressed" : "D9: released");
        if (stable == LOW)
        {
            pressed = now;
            held = false;
        }
        else if (rezero == Rezero::HorizonWaitRelease) releaseRezero(now);
        else if (!held && !collecting && rezero == Rezero::None) nextScreen();
    }
    if (stable == LOW && !held && now - pressed >= 1200 &&
        (currentScreen == Compass || currentScreen == Horizon || currentScreen == Altimeter))
    {
        held = true;
        if (currentScreen == Compass) compassHold(now);
        else if (rezero == Rezero::None) startRezero(now);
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

struct CompassMounting
{
    CompassCalibration field;
    int8_t sourceAxis[3]; // Signed, 1-based QMC axis for each MPU axis.
};

struct CompassSample
{
    int16_t magnetic[3];
    ImuVector gravity;
};

static bool validCalibration(const CompassCalibration &candidate);
static bool validMounting(const CompassMounting &candidate);
static bool fitCompassMounting(CompassMounting &candidate);
static ImuVector correctedMagnetic(const int16_t *raw, const CompassCalibration &field);
static ImuVector mapMagnetic(const ImuVector &magnetic, const int8_t *axes);

static CompassCalibration calibration = {{-521.5f, 364.0f, 0}, {1.100f, 0.927f, 1}};
static int8_t compassAxes[3];
static bool compassAligned;
static constexpr uint32_t COMPASS_CALIBRATION_MS = 30000;
static constexpr uint32_t COMPASS_SAVED_NOTICE_MS = 10000;
static uint32_t calibrationStart, headingSample;
static uint32_t compassSavedAt;
static bool compassSavedNotice;
static int16_t minimum[3], maximum[3];
static unsigned samples;
static CompassSample compassSamples[300];
static unsigned pairedSamples;
static uint32_t lastPairedSample;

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
    if (!prefs.begin("compass", true)) return;
    CompassMounting mounted{};
    if (prefs.getBytesLength("mount-v2") == sizeof(mounted) &&
        prefs.getBytes("mount-v2", &mounted, sizeof(mounted)) == sizeof(mounted) &&
        validMounting(mounted))
    {
        calibration = mounted.field;
        memcpy(compassAxes, mounted.sourceAxis, sizeof(compassAxes));
        compassAligned = true;
        return;
    }
    CompassCalibration saved;
    if (prefs.getBytesLength("cal-v1") == sizeof(saved) &&
        prefs.getBytes("cal-v1", &saved, sizeof(saved)) == sizeof(saved) &&
        validCalibration(saved)) calibration = saved;
}

static bool validMounting(const CompassMounting &candidate)
{
    int seen = 0;
    for (int8_t axis : candidate.sourceAxis)
    {
        if (abs(axis) < 1 || abs(axis) > 3) return false;
        seen |= 1 << (abs(axis) - 1);
    }
    return seen == 7 && validCalibration(candidate.field);
}

static ImuVector correctedMagnetic(const int16_t *raw, const CompassCalibration &field)
{
    return {(raw[0] - field.offset[0]) * field.scale[0],
            (raw[1] - field.offset[1]) * field.scale[1],
            (raw[2] - field.offset[2]) * field.scale[2]};
}

static ImuVector mapMagnetic(const ImuVector &magnetic, const int8_t *axes)
{
    const float values[] = {magnetic.x, magnetic.y, magnetic.z};
    return {values[abs(axes[0]) - 1] * (axes[0] < 0 ? -1 : 1),
            values[abs(axes[1]) - 1] * (axes[1] < 0 ? -1 : 1),
            values[abs(axes[2]) - 1] * (axes[2] < 0 ? -1 : 1)};
}

static bool fitCompassMounting(CompassMounting &candidate)
{
    if (pairedSamples < 60) return false;
    static ImuVector magneticDirections[300];
    for (unsigned i = 0; i < pairedSamples; ++i)
    {
        const ImuVector magnetic = correctedMagnetic(compassSamples[i].magnetic, candidate.field);
        if (dot(magnetic, magnetic) < 1.0f) return false;
        magneticDirections[i] = unit(magnetic);
    }

    // The angle between local gravity and Earth's field is constant while the
    // assembly is rotated. Test the 24 right-handed board orientations.
    const int permutations[][4] = {
        {1, 2, 3, 1}, {1, 3, 2, -1}, {2, 1, 3, -1},
        {2, 3, 1, 1}, {3, 1, 2, 1}, {3, 2, 1, -1}
    };
    float best = 2.0f, runnerUp = 2.0f;
    for (const auto &order : permutations)
    {
        for (int sx = -1; sx <= 1; sx += 2)
        {
            for (int sy = -1; sy <= 1; sy += 2)
            {
                const int8_t axes[] = {int8_t(sx * order[0]), int8_t(sy * order[1]),
                                       int8_t(sx * sy * order[3] * order[2])};
                float sum = 0, sumSquares = 0;
                for (unsigned i = 0; i < pairedSamples; ++i)
                {
                    const float alignment = dot(mapMagnetic(magneticDirections[i], axes),
                                                compassSamples[i].gravity);
                    sum += alignment;
                    sumSquares += alignment * alignment;
                }
                const float mean = sum / pairedSamples;
                const float score = sqrtf(fmaxf(0, sumSquares / pairedSamples - mean * mean));
                if (score < best)
                {
                    runnerUp = best;
                    best = score;
                    memcpy(candidate.sourceAxis, axes, sizeof(axes));
                }
                else if (score < runnerUp) runnerUp = score;
            }
        }
    }
    return best < 0.15f && runnerUp - best > 0.04f;
}

static void compassHold(uint32_t now)
{
    if (!headingOk) return;
    compassSavedNotice = false;
    collecting = !collecting;
    headingReset = true;
    lastHeadingDeg = -1;
    if (collecting)
    {
        calibrationStart = now;
        samples = 0;
        pairedSamples = 0;
        lastPairedSample = now - 100;
        lv_bar_set_value(compassProgress, 0, LV_ANIM_OFF);
        lv_label_set_text_static(ui_Label1, "0%");
    }
    else lv_label_set_text_static(ui_Label1, "---");
    lv_obj_set_hidden(compassProgress, !collecting);
    lv_label_set_text_static(compassStatus, collecting ? "Gira en los 3 ejes" : "Ajuste cancelado");
    lv_obj_invalidate(ui_Screen2);
}

static void finishCalibration()
{
    collecting = false;
    lv_obj_set_hidden(compassProgress, true);
    lv_label_set_text_static(ui_Label1, "---");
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
            lv_label_set_text_static(compassStatus, "Intenta de nuevo");
            return;
        }
        candidate.scale[axis] = meanSpan / spans[axis];
    }
    CompassMounting mounted{};
    mounted.field = candidate;
    if (!validCalibration(candidate) || !fitCompassMounting(mounted))
    {
        lv_label_set_text_static(compassStatus, "Gira despacio\nIntenta de nuevo");
        return;
    }
    Preferences prefs;
    if (!prefs.begin("compass", false) ||
        prefs.putBytes("mount-v2", &mounted, sizeof(mounted)) != sizeof(mounted))
    {
        lv_label_set_text_static(compassStatus, "No se pudo guardar");
        return;
    }
    calibration = candidate;
    memcpy(compassAxes, mounted.sourceAxis, sizeof(compassAxes));
    compassAligned = true;
    headingReset = true;
    lv_label_set_text_static(compassStatus, "Ajuste guardado");
    compassSavedAt = millis();
    compassSavedNotice = true;
}

static float filteredHeading = 0;
static uint32_t headingFilterMs;
static constexpr float HEADING_FILTER_SECONDS = 0.35f;
static constexpr float HEADING_DISPLAY_THRESHOLD = 0.70f;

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

    if (collecting)
    {
        const uint32_t elapsed = now - calibrationStart;
        if (elapsed >= COMPASS_CALIBRATION_MS) finishCalibration();
        else
        {
            const int32_t percent = elapsed * 100 / COMPASS_CALIBRATION_MS;
            if (lv_bar_get_value(compassProgress) != percent)
            {
                lv_bar_set_value(compassProgress, percent, LV_ANIM_OFF);
                lv_label_set_text_fmt(ui_Label1, "%d%%", static_cast<int>(percent));
            }
        }
    }
    int16_t raw[3];
    if (!qmc.getRawMagnetic(&raw[0], &raw[1], &raw[2]))
    {
        if (!collecting && now - headingSample > 500 && lastHeadingDeg != -1)
        {
            lv_label_set_text(ui_Label1, "---");
            lastHeadingDeg = -1;
            headingReset = true;
            lv_obj_invalidate(ui_Screen2);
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
        if (motionAvailable && now - motionSampleMs < 100 &&
            now - lastPairedSample >= 100 && pairedSamples < 300)
        {
            lastPairedSample = now;
            const float magnitude = sqrtf(dot(latestRawAccel, latestRawAccel));
            if (fabsf(magnitude - gravityReference) < 0.75f)
            {
                CompassSample &sample = compassSamples[pairedSamples++];
                memcpy(sample.magnetic, raw, sizeof(raw));
                sample.gravity = unit(latestRawAccel);
            }
        }
        return;
    }

    const ImuVector field = correctedMagnetic(raw, calibration);
    float heading;
    if (compassAligned)
    {
        const float roll = rollDeg * DEG_TO_RAD, pitch = pitchDeg * DEG_TO_RAD;
        const ImuVector up{-sinf(pitch), sinf(roll) * cosf(pitch), cosf(roll) * cosf(pitch)};
        const ImuVector horizontalLeft = cross(up, {1, 0, 0});
        const ImuVector mapped = mapMagnetic(field, compassAxes);
        const ImuVector bodyField{dot(mapped, forwardAxis), dot(mapped, leftAxis), dot(mapped, upAxis)};
        const float northForward = dot(bodyField, cross(horizontalLeft, up));
        const float northLeft = dot(bodyField, horizontalLeft);
        if (!motionAvailable || now - motionSampleMs > 250 || dot(horizontalLeft, horizontalLeft) < 0.03f ||
            northForward * northForward + northLeft * northLeft < 1.0f)
        {
            if (lastHeadingDeg != -1)
            {
                lv_label_set_text_static(ui_Label1, "---");
                lv_obj_invalidate(ui_Screen2);
            }
            lastHeadingDeg = -1;
            headingReset = true;
            return;
        }
        heading = atan2f(northLeft, northForward) * RAD_TO_DEG;
    }
    else
    {
        // The legacy two-axis reading is only suitable with the boards flat.
        if (sensorOk && fabsf(upAxis.z) < 0.7071f) return;
        heading = atan2f(-field.y, field.x) * RAD_TO_DEG;
    }
    if (heading < 0) heading += 360.0f;

    const uint32_t elapsed = now - headingFilterMs;
    headingFilterMs = now;
    if (headingReset || elapsed > 500)
    {
        filteredHeading = heading;
        headingReset = false;
    }
    else
    {
        const float dt = elapsed * 0.001f;
        const float weight = dt / (HEADING_FILTER_SECONDS + dt);
        filteredHeading += weight * angleDifference(filteredHeading, heading);
    }
    if (filteredHeading < 0) filteredHeading += 360;
    if (filteredHeading >= 360) filteredHeading -= 360;

    // Keep the dial and the readout steady when noise straddles a rounding boundary.
    if (lastHeadingDeg >= 0 &&
        fabsf(angleDifference(lastHeadingDeg, filteredHeading)) < HEADING_DISPLAY_THRESHOLD) return;

    int deg = (int)(filteredHeading + 0.5f);
    if (deg >= 360) deg = 0;
    if (deg == lastHeadingDeg) return; // redraw only when the degree changes
    lastHeadingDeg = deg;

    lv_obj_invalidate(ui_Screen2);

    char buf[8];
    snprintf(buf, sizeof(buf), "%03d", deg);
    lv_label_set_text(ui_Label1, buf);
}

// ---------------- Altitude (BMP280) ----------------
// 0 ft at the top, 36 deg per 1000 ft, clipped to 0..9000 ft
static const float ALT_MAX_FT = 9000.0f;
static const float ALT_FILTER = 0.2f;

Adafruit_BMP280 bmp;
static bool barometerConfigured;
static bool altOk = false;
static constexpr float STANDARD_PRESSURE_HPA = 1013.25f;
static float pressureZero = STANDARD_PRESSURE_HPA;
static int32_t latestPressurePa;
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
static float fusedSpeed;
static bool fusionReady;

static constexpr float AUDIO_CLIMB_START = 0.2f;
static constexpr float AUDIO_SINK_START = -2.5f;
static bool buzzerReady;
static bool startupChimePlaying;
static uint32_t startupChimeStarted;
static constexpr uint8_t BUZZER_CHANNEL = 0; // Arduino-ESP32 2.x

static void initBuzzer()
{
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    buzzerReady = ledcAttach(PIN_BUZZER, 1000, 10);
#else
    buzzerReady = ledcSetup(BUZZER_CHANNEL, 1000, 10) > 0;
    if (buzzerReady) ledcAttachPin(PIN_BUZZER, BUZZER_CHANNEL);
#endif
}

static const char *updateSoundVario(uint32_t now, bool available, float speed)
{
    static uint32_t pulseStart;
    static bool climbing;
    static unsigned lastHz;
    unsigned hz = 0;
    const char *status = "";
    const bool listening = currentScreen == SoundVario && available && buzzerReady;
    const bool climb = listening && speed >= AUDIO_CLIMB_START;
    if (climb)
    {
        // Faster and higher-pitched pulses for stronger climb.
        const float rate = constrain(speed, AUDIO_CLIMB_START, 5.0f);
        const uint32_t period = (uint32_t)(680.0f - 104.0f * rate);
        if (!climbing || now - pulseStart >= period) pulseStart = now;
        if (now - pulseStart < period / 3) hz = (unsigned)(850.0f + rate * 230.0f);
        status = "Climb tone";
    }
    else if (listening && speed <= AUDIO_SINK_START)
    {
        // Keep the tone continuous and lower its pitch as sink increases.
        const float sink = constrain(-speed, -AUDIO_SINK_START, 8.0f);
        hz = (unsigned)lroundf(1300.0f / sink);
        status = "Sink tone";
    }
    else if (currentScreen == SoundVario)
    {
        status = !available ? "Data unavailable" : !buzzerReady ? "Buzzer unavailable" : "Quiet";
    }
    climbing = climb;

    if (startupChimePlaying)
    {
        struct ChimeStep { unsigned hz; uint16_t durationMs; };
        static constexpr ChimeStep chime[] = {
            {0, 100}, {784, 85}, {0, 45}, {1047, 85}, {0, 105},
            {880, 85}, {0, 35}, {1319, 235}, {0, 180}
        };
        uint32_t elapsed = now - startupChimeStarted;
        startupChimePlaying = false;
        for (const ChimeStep &step : chime)
        {
            if (elapsed < step.durationMs)
            {
                hz = step.hz;
                startupChimePlaying = true;
                break;
            }
            elapsed -= step.durationMs;
        }
    }

    if (hz != lastHz)
    {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
        ledcWriteTone(PIN_BUZZER, hz);
#else
        ledcWriteTone(BUZZER_CHANNEL, hz);
#endif
        lastHz = hz;
    }
    return status;
}

static void updateVarioFusion(uint32_t now)
{
    static uint32_t lastMs = 0;
    const uint32_t elapsed = now - lastMs;
    if (elapsed < 10) return;
    lastMs = now;

    if (!sensorOk || !accelerationValid || !varioReady || now - altitudeSample > 500)
    {
        fusionReady = false;
        return;
    }
    if (!fusionReady || elapsed > 100)
    {
        fusedSpeed = verticalSpeed;
        fusionReady = true;
        return;
    }

    const float dt = elapsed * 0.001f;
    // Predict with the IMU between pressure samples. Anchor the estimate to
    // the barometer and limit the effect of sustained acceleration errors.
    const float predicted = fusedSpeed + verticalAcceleration * dt;
    const float correction = constrain(predicted - verticalSpeed, -1.5f, 1.5f);
    fusedSpeed = verticalSpeed + correction * 0.7f / (0.7f + dt);
}

static void updateAltitude(uint32_t now)
{
    static uint32_t lastMs = 0;
    if (now - lastMs < 50) return;
    lastMs = now;

    float p = bmp.readPressure() / 100.0f;
    if (!isfinite(p) || p < 300 || p > 1100) return;
    if (rezero == Rezero::Altimeter)
    {
        rezeroPressureSum += p;
        ++rezeroSamples;
    }
    if (!altOk) return;

    latestPressurePa = lroundf(p * 100.0f);
    const float pressureAltitude = 44330.0f * (1.0f - powf(p / STANDARD_PRESSURE_HPA, 0.1903f));
    uint32_t elapsed = now - altitudeSample;
    if (!altitudeReady || elapsed > 500)
    {
        varioAltitude = pressureAltitude;
        verticalSpeed = 0;
        altitudeReady = true;
        varioReady = false;
    }
    else
    {
        float dt = elapsed * 0.001f;
        float change = (pressureAltitude - varioAltitude) * dt / (0.35f + dt);
        varioAltitude += change;
        verticalSpeed += (change / dt - verticalSpeed) * dt / (0.65f + dt);
        varioReady = true;
    }
    altitudeSample = now;
    if (currentScreen != Altimeter) return;

    const float altitude = 44330.0f * (1.0f - powf(p / pressureZero, 0.1903f));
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
        lv_image_set_rotation(ui_needle, needle);
    }

    int altInt = (int)lroundf(ft);
    if (altInt != lastAltFt)
    {
        lastAltFt = altInt;
        char buf[12];
        snprintf(buf, sizeof(buf), "%d ft", altInt);
        lv_label_set_text(altitudeFeet, buf);
    }
    const int meters = (int)lroundf(ft * 0.3048f);
    if (meters != lastAltMeters)
    {
        lastAltMeters = meters;
        char buf[12];
        snprintf(buf, sizeof(buf), "%d m", meters);
        lv_label_set_text(ui_labelfeet, buf); // SquareLine's primary readout
    }
}

static lv_obj_t *instrumentLabel(lv_obj_t *screen, const char *text, int x, int y,
                                 uint32_t color)
{
    lv_obj_t *label = lv_label_create(screen);
    lv_label_set_text_static(label, text);
    lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
    lv_obj_align(label, LV_ALIGN_CENTER, x, y);
    return label;
}

static lv_obj_t *horizonNotice, *altitudeNotice, *activeNotice;
static uint32_t noticeShown;
static bool noticeTemporary;

static lv_obj_t *createCalibrationNotice(lv_obj_t *screen)
{
    lv_obj_t *label = instrumentLabel(screen, "", 0, -58, 0xffffff);
    lv_obj_set_style_bg_color(label, lv_color_hex(0x090e14), 0);
    lv_obj_set_style_bg_opa(label, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_left(label, 8, 0);
    lv_obj_set_style_pad_right(label, 8, 0);
    lv_obj_set_style_pad_top(label, 4, 0);
    lv_obj_set_style_pad_bottom(label, 4, 0);
    lv_obj_set_style_radius(label, 5, 0);
    lv_obj_set_hidden(label, true);
    return label;
}

static void showCalibrationNotice(lv_obj_t *label, const char *text, uint32_t now, bool temporary)
{
    if (activeNotice && activeNotice != label) lv_obj_set_hidden(activeNotice, true);
    activeNotice = label;
    noticeShown = now;
    noticeTemporary = temporary;
    lv_label_set_text_static(label, text);
    lv_obj_set_hidden(label, false);
}

static void startRezero(uint32_t now)
{
    const bool horizon = currentScreen == Horizon;
    lv_obj_t *label = horizon ? horizonNotice : altitudeNotice;
    if (!(horizon ? imuConfigured : barometerConfigured))
    {
        showCalibrationNotice(label, "Sensor no disponible", now, true);
        return;
    }

    rezero = horizon ? Rezero::HorizonWaitRelease : Rezero::Altimeter;
    rezeroStarted = now;
    rezeroSamples = 0;
    rezeroFilterReady = false;
    rezeroAccelSum = {};
    rezeroGyroSum = {};
    rezeroPressureSum = 0;
    showCalibrationNotice(label, horizon ? "Suelta el pulsador" : "Ajustando altitud...", now, false);
}

static void releaseRezero(uint32_t now)
{
    rezero = Rezero::Horizon;
    rezeroStarted = now;
    showCalibrationNotice(horizonNotice, "Calibrando...", now, false);
}

static void updateRezero(uint32_t now)
{
    if (rezero == Rezero::Horizon)
    {
        const bool steady = rezeroSamples >= 60 && now - rezeroLastSample <= 50 &&
                            now - rezeroStableSince >= HORIZON_STEADY_MS;
        if (steady || now - rezeroStarted >= HORIZON_REZERO_TIMEOUT_MS)
        {
            const bool success = steady &&
                applyAttitudeCalibration(rezeroAccelSum, rezeroGyroSum, rezeroSamples, !sensorOk);
            if (success)
            {
                sensorOk = true;
                accelerationValid = false;
                fusionReady = false;
            }
            const char *message = success ? "Horizonte calibrado" :
                                  steady ? "Ajuste fuera de rango" : "Reintenta sin moverlo";
            showCalibrationNotice(horizonNotice, message, now, true);
            rezero = Rezero::None;
        }
    }
    else if (rezero == Rezero::Altimeter && now - rezeroStarted >= 1250)
    {
        const bool success = rezeroSamples >= 12;
        if (success)
        {
            pressureZero = rezeroPressureSum / rezeroSamples;
            altOk = true;
            altReset = true;
        }
        showCalibrationNotice(altitudeNotice, success ? "Altitud en cero" : "No se pudo calibrar",
                              now, true);
        rezero = Rezero::None;
    }
    if (activeNotice && noticeTemporary && now - noticeShown >= 2000)
    {
        lv_obj_set_hidden(activeNotice, true);
        activeNotice = nullptr;
    }
}

static void addBezel(lv_obj_t *screen)
{
    const uint32_t colors[] = {0x202326, 0x777b7c, 0x3b3e40};
    for (int ring = 0; ring < 3; ++ring)
    {
        lv_obj_t *rim = lv_obj_create(screen);
        lv_obj_remove_style_all(rim);
        lv_obj_set_clickable(rim, false);
        lv_obj_set_scrollable(rim, false);
        const int diameter = 240 - ring * 4;
        lv_obj_set_size(rim, diameter, diameter);
        lv_obj_center(rim);
        lv_obj_set_style_radius(rim, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_border_color(rim, lv_color_hex(colors[ring]), 0);
        lv_obj_set_style_border_width(rim, 2, 0);
        lv_obj_set_style_border_opa(rim, LV_OPA_COVER, 0);
    }
}

static void drawInstrumentTriangle(lv_layer_t *layer, const lv_point_t *points, lv_color_t color)
{
    lv_draw_triangle_dsc_t triangle;
    lv_draw_triangle_dsc_init(&triangle);
    triangle.color = color;
    for (int i = 0; i < 3; ++i)
        triangle.p[i] = {points[i].x, points[i].y};
    lv_draw_triangle(layer, &triangle);
}

static void drawVarioFace(lv_event_t *event)
{
    lv_layer_t *layer = lv_event_get_layer(event);
    lv_draw_rect_dsc_t fill;
    lv_draw_rect_dsc_init(&fill);
    lv_draw_line_dsc_t stroke;
    lv_draw_line_dsc_init(&stroke);
    stroke.width = 1;
    stroke.color = lv_color_hex(0xdfe6eb);
    constexpr uint32_t climbColor = 0x72f233;
    constexpr uint32_t sinkColor = 0xff815d;
    const int speed = varioFaceValid ? varioFaceTenths : 0;
    // Each segment represents 0.5 m/s and the scale saturates at +/-5 m/s.
    const int segments = (abs(speed) + 2) / 5;
    for (int half = -10; half <= 10; ++half)
    {
        const int y = 120 - half * 6;
        const bool active = half != 0 && (half > 0) == (speed > 0) &&
                            abs(half) <= segments;
        fill.bg_color = lv_color_hex(half == 0 ? 0xa3adb5 :
                                     active ? (speed > 0 ? climbColor : sinkColor) : 0x454d56);
        const lv_area_t segment = {63, static_cast<int32_t>(y - 1),
                                   77, static_cast<int32_t>(y + 2)};
        lv_draw_rect(layer, &fill, &segment);
        if (half % 2 == 0)
        {
            const lv_point_t tickStart = {56, static_cast<int32_t>(y)};
            const lv_point_t tickEnd = {61, static_cast<int32_t>(y)};
            stroke.p1 = {tickStart.x, tickStart.y};
            stroke.p2 = {tickEnd.x, tickEnd.y};
            lv_draw_line(layer, &stroke);
        }
    }

    if (speed != 0)
    {
        const int32_t tip = speed > 0 ? 133 : 146;
        const int32_t base = speed > 0 ? 146 : 133;
        const lv_point_t arrow[] = {{151, tip}, {143, base}, {159, base}};
        fill.bg_color = lv_color_hex(speed > 0 ? climbColor : sinkColor);
        drawInstrumentTriangle(layer, arrow, fill.bg_color);
    }

    const lv_point_t wings[] = {{105, 157}, {151, 164}, {197, 157}};
    fill.bg_color = lv_color_hex(0xdfe6eb);
    drawInstrumentTriangle(layer, wings, fill.bg_color);
    const lv_area_t fuselage = {149, 159, 153, 170};
    fill.radius = LV_RADIUS_CIRCLE;
    lv_draw_rect(layer, &fill, &fuselage);
}

static lv_point_t compassPoint(int angle, int radius)
{
    return {static_cast<int32_t>(120 + radius * lv_trigo_sin(angle) / LV_TRIGO_SIN_MAX),
            static_cast<int32_t>(120 - radius * lv_trigo_cos(angle) / LV_TRIGO_SIN_MAX)};
}

static void drawCompassDial(lv_event_t *event)
{
    lv_layer_t *layer = lv_event_get_layer(event);
    lv_draw_rect_dsc_t fill;
    lv_draw_rect_dsc_init(&fill);
    fill.bg_opa = LV_OPA_TRANSP;
    fill.radius = LV_RADIUS_CIRCLE;
    fill.border_color = lv_color_hex(0x748897);
    fill.border_opa = LV_OPA_COVER;
    fill.border_width = 1;
    const lv_area_t rim = {12, 12, 228, 228};
    lv_draw_rect(layer, &fill, &rim);

    const int heading = lastHeadingDeg < 0 ? 0 : lastHeadingDeg;
    static const char *const marks[] = {"N", "3", "6", "E", "12", "15", "S", "21", "24", "O", "30", "33"};
    lv_draw_label_dsc_t label;
    lv_draw_label_dsc_init(&label);
    label.color = lv_color_hex(0xdfe6eb);
    label.align = LV_TEXT_ALIGN_CENTER;
    lv_draw_line_dsc_t tick;
    lv_draw_line_dsc_init(&tick);
    tick.color = label.color;
    tick.width = 1;

    for (int degrees = 0; degrees < 360; degrees += 5)
    {
        const int angle = degrees - heading;
        const bool major = degrees % 30 == 0;
        const lv_point_t outer = compassPoint(angle, 81);
        const lv_point_t inner = compassPoint(angle, major ? 71 : 76);
        tick.p1 = {outer.x, outer.y};
        tick.p2 = {inner.x, inner.y};
        lv_draw_line(layer, &tick);
        if (major)
        {
            const lv_point_t center = compassPoint(angle, 94);
            const int32_t top = center.y - lv_font_get_line_height(label.font) / 2;
            const lv_area_t textArea = {static_cast<int32_t>(center.x - 12), top,
                                        static_cast<int32_t>(center.x + 12),
                                        static_cast<int32_t>(top + lv_font_get_line_height(label.font) - 1)};
            label.text = marks[degrees / 30];
            lv_draw_label(layer, &label, &textArea);
        }
    }

    lv_draw_rect_dsc_init(&fill);
    fill.bg_color = lv_color_hex(0x72f233);
    const lv_point_t pointer[] = {{113, 33}, {127, 33}, {120, 42}};
    drawInstrumentTriangle(layer, pointer, fill.bg_color);
}

static lv_obj_t *createVarioScreen(Screen index, const char *name, uint32_t accent)
{
    lv_obj_t *screen = lv_obj_create(nullptr);
    screens[index] = screen;
    lv_obj_set_style_bg_color(screen, lv_color_hex(0x090e14), 0);
    lv_obj_add_event_cb(screen, drawVarioFace, LV_EVENT_DRAW_MAIN_END, nullptr);
    instrumentLabel(screen, name, 29, -63, accent);
    static const char *const scale[] = {
        "-5", "-4", "-3", "-2", "-1", "0", "+1", "+2", "+3", "+4", "+5"
    };
    for (int i = 0; i < 11; ++i)
        instrumentLabel(screen, scale[i], -75, (5 - i) * 12, 0xdfe6eb);

    lv_obj_t *value = instrumentLabel(screen, "--.-", 30, -32, 0xffffff);
#if LV_FONT_MONTSERRAT_32
    lv_obj_set_style_text_font(value, &lv_font_montserrat_32, 0);
#else
    lv_obj_set_style_text_font(value, &ui_font_Font2, 0);
#endif
    instrumentLabel(screen, "m/s", 30, -7, 0xffffff);
    return value;
}

void setup()
{
    Serial.begin(115200);
    delay(500);

    display.init();
    display.setRotation(0);
    display.setSwapBytes(true);

    lv_init();
    lv_tick_set_cb([]() -> uint32_t { return millis(); });
    lv_display_t *lvDisplay = lv_display_create(screenWidth, screenHeight);
    if (!lvDisplay)
    {
        Serial.println("LVGL display creation failed");
        return;
    }
    lv_display_set_color_format(lvDisplay, LV_COLOR_FORMAT_RGB565);
    lv_display_set_buffers(lvDisplay, buf1, buf2, sizeof(buf1), LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(lvDisplay, flushDisplay);
    lv_timer_set_period(lv_display_get_refr_timer(lvDisplay), DISPLAY_REFRESH_MS);

    ui_init();
    screens[Horizon] = ui_Screen1;
    screens[Compass] = ui_Screen2;
    screens[Altimeter] = ui_Screen3;
    attitudeReadout = instrumentLabel(ui_Screen1, "Attitude unavailable", 0, 81, 0x75d9ff);
    lv_obj_set_style_bg_color(attitudeReadout, lv_color_hex(0x090e14), 0);
    lv_obj_set_style_bg_opa(attitudeReadout, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_left(attitudeReadout, 5, 0);
    lv_obj_set_style_pad_right(attitudeReadout, 5, 0);
    instrumentLabel(ui_Screen3, "ALT", 0, -43, 0x75d9ff);
    altitudeFeet = instrumentLabel(ui_Screen3, "---", 0, 57, 0x75d9ff);
    horizonNotice = createCalibrationNotice(ui_Screen1);
    altitudeNotice = createCalibrationNotice(ui_Screen3);
    lv_obj_set_hidden(ui_Image1, true);
    lv_obj_set_hidden(ui_Image2, true);
    lv_obj_set_style_bg_color(ui_Screen2, lv_color_hex(0x090e14), 0);
    lv_obj_set_style_bg_opa(ui_Screen2, LV_OPA_COVER, 0);
    lv_obj_align(ui_Label1, LV_ALIGN_CENTER, 0, 0);
#if LV_FONT_MONTSERRAT_32
    lv_obj_set_style_text_font(ui_Label1, &lv_font_montserrat_32, 0);
#else
    lv_obj_set_style_text_font(ui_Label1, &ui_font_Font2, 0);
#endif
    lv_obj_add_event_cb(ui_Screen2, drawCompassDial, LV_EVENT_DRAW_MAIN_END, nullptr);
    compassStatus = lv_label_create(ui_Screen2);
    lv_obj_set_width(compassStatus, 124);
    lv_obj_set_style_text_color(compassStatus, lv_color_hex(0xffffff), 0);
    lv_obj_set_style_text_align(compassStatus, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text_static(compassStatus, "Deja presionado\npara calibrar");
    lv_obj_align(compassStatus, LV_ALIGN_CENTER, 0, 37);
    compassProgress = lv_bar_create(ui_Screen2);
    lv_bar_set_range(compassProgress, 0, 100);
    lv_obj_set_size(compassProgress, 64, 5);
    lv_obj_align(compassProgress, LV_ALIGN_CENTER, 0, 59);
    lv_obj_set_style_bg_color(compassProgress, lv_color_hex(0x454d56), LV_PART_MAIN);
    lv_obj_set_style_bg_color(compassProgress, lv_color_hex(0x72f233), LV_PART_INDICATOR);
    lv_obj_set_hidden(compassProgress, true);
    lv_label_set_text(ui_Label1, "---");

    baroValue = createVarioScreen(BaroVario, "BARO VARIO", 0x75d9ff);
    fusedValue = createVarioScreen(FusedVario, "FUSED VARIO", 0xffc266);
    fusionStatus = instrumentLabel(screens[FusedVario], "", 0, 73, 0xffffff);
    soundValue = createVarioScreen(SoundVario, "SOUND VARIO", 0x9be66f);
    soundStatus = instrumentLabel(screens[SoundVario], "", 0, 73, 0xffffff);
    for (lv_obj_t *screen : screens) addBezel(screen);
    setAttitude(0, 0);
    lv_image_set_rotation(ui_needle, 0);

    pinMode(PIN_BTN, INPUT_PULLUP);
    initBuzzer();

    const bool i2cReady = Wire.begin(PIN_SDA, PIN_SCL, 100000);
    Wire.setTimeOut(20);
    if (!i2cReady) Serial.println("I2C initialization failed");
    uint8_t imuId = 0;
    const bool imuIdentified = i2cReady && readImuRegisters(MPU6050_WHO_AM_I, &imuId, 1);
    if (imuIdentified && imuId == MPU6050_DEVICE_ID && mpu.begin())
    {
        mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
        mpu.setGyroRange(MPU6050_RANGE_500_DEG);
        mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);
        imuConfigured = true;
    }
    else if (imuIdentified && imuId == 0x72 && ALLOW_IMU_0X72_BENCH)
    {
        benchImu = imuConfigured = configureBenchImu();
        if (benchImu) Serial.println("IMU 0x72: experimental bench mode");
    }
    if (imuConfigured)
    {
        delay(100);
        sensorOk = calibrateSensor(); // Keep the board level and still at startup.
        if (!sensorOk) Serial.println("IMU startup calibration failed");
    }
    else if (imuIdentified)
    {
        Serial.printf("IMU initialization failed, WHO_AM_I: 0x%02X\n", static_cast<unsigned>(imuId));
    }
    else Serial.println("MPU6050 WHO_AM_I: read failed");

    if (i2cReady && qmc.begin())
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
        lv_label_set_text_static(compassStatus, "Sin datos de rumbo");
    }

    if (i2cReady && (bmp.begin(0x76) || bmp.begin(0x77)))
    {
        barometerConfigured = true;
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
    initXcsoarBle();
    startupChimeStarted = millis();
    startupChimePlaying = buzzerReady;
}

void loop()
{
    if (!screens[Horizon]) { delay(100); return; }
    static uint32_t lastUpdate = 0;

    uint32_t now = millis();

    handleButton(now);

    if (sensorOk || (imuConfigured && rezero == Rezero::Horizon)) updateSensor();
    if (altOk || (barometerConfigured && rezero == Rezero::Altimeter)) updateAltitude(now);
    updateRezero(millis());
    updateVarioFusion(now);
    const bool baroAvailable = varioReady && now - altitudeSample <= 500;
    const float assistedSpeed = fusionReady ? fusedSpeed : verticalSpeed;
    updateXcsoarBle(now, altitudeReady && now - altitudeSample <= 500 ? latestPressurePa : 0,
                    baroAvailable, assistedSpeed);
    const char *audioStatus = updateSoundVario(now, baroAvailable, assistedSpeed);
    if (headingOk && currentScreen == Compass) updateHeading(millis());
    if (compassSavedNotice && millis() - compassSavedAt >= COMPASS_SAVED_NOTICE_MS)
    {
        compassSavedNotice = false;
        lv_label_set_text_static(compassStatus, "");
    }

    if (currentScreen == Horizon && now - lastUpdate >= DISPLAY_REFRESH_MS)
    {
        lastUpdate = now;
        if (sensorOk)
        {
            const float pitch = pitchDeg * PITCH_SIGN;
            const float roll = rollDeg * ROLL_SIGN;
            setAttitude(pitch, roll);
            char attitude[40];
            snprintf(attitude, sizeof(attitude), "P %+.1f   R %+.1f", pitch, roll);
            if (strcmp(lv_label_get_text(attitudeReadout), attitude) != 0)
                lv_label_set_text(attitudeReadout, attitude);
        }
    }
    else if (currentScreen == Altimeter && (!altitudeReady || now - altitudeSample > 500))
    {
        if (!altReset)
        {
            lv_label_set_text_static(ui_labelfeet, "---");
            lv_label_set_text_static(altitudeFeet, "---");
        }
        altReset = true;
        lastAltFt = lastAltMeters = -1;
    }
    else if ((currentScreen == BaroVario || currentScreen == FusedVario || currentScreen == SoundVario) &&
             now - lastUpdate >= VARIO_REDRAW_MS)
    {
        lastUpdate = now;
        const bool baroOnly = currentScreen == BaroVario;
        lv_obj_t *valueLabel = baroOnly ? baroValue : currentScreen == FusedVario ? fusedValue : soundValue;
        const float speed = baroOnly ? verticalSpeed : assistedSpeed;
        const int tenths = baroAvailable ? lroundf(speed * 10.0f) : 0;
        if (varioFaceValid != baroAvailable || varioFaceTenths != tenths)
        {
            varioFaceValid = baroAvailable;
            varioFaceTenths = tenths;
            // The scale bars and direction arrow are the only custom graphics that change.
            const lv_area_t segments = {63, 59, 77, 182};
            const lv_area_t arrow = {142, 132, 160, 147};
            lv_obj_invalidate_area(screens[currentScreen], &segments);
            lv_obj_invalidate_area(screens[currentScreen], &arrow);
        }
        if (currentScreen == FusedVario)
        {
            const char *status = !baroAvailable ? "Data unavailable" :
                                 fusionReady ? "Corregida" : "Baro";
            if (strcmp(lv_label_get_text(fusionStatus), status) != 0)
                lv_label_set_text_static(fusionStatus, status);
        }
        if (currentScreen == SoundVario && strcmp(lv_label_get_text(soundStatus), audioStatus) != 0)
            lv_label_set_text_static(soundStatus, audioStatus);
        if (baroAvailable)
        {
            char value[16];
            snprintf(value, sizeof(value), "%c%d.%d", tenths < 0 ? '-' : '+',
                     abs(tenths / 10), abs(tenths % 10));
            if (strcmp(lv_label_get_text(valueLabel), value) != 0)
                lv_label_set_text(valueLabel, value);
        }
        else if (strcmp(lv_label_get_text(valueLabel), "--.-") != 0)
            lv_label_set_text_static(valueLabel, "--.-");
    }
    static uint32_t lastPrint = 0;
    if (sensorOk && now - lastPrint >= 500)
    {
        lastPrint = now;
        Serial.printf("pitch: %.1f  roll: %.1f\n", pitchDeg, rollDeg);
    }
    lv_timer_handler();
}
