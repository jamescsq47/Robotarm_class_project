#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <DFRobot_BMM150.h>
#if WAND_MISSION
#include "mission_mount.h"
#include "mount_beam.h"
#include "mount_fit.h"
static WandMount onboardMount;
static bool onboardReady;
#endif

// The magnetic field must be expressed in the MPU frame before fusion.
// Apply the measured wand-tip mounting direction to the fused frame below.
constexpr uint8_t imuAddress = 0x68;
constexpr uint8_t magnetAddress = 0x13;
#if WAND_BENCH_MAG_OFFSET && WAND_TIP_NEG_X
// 2026-12-13: four horizontal headings, raw BMM axes (uT). Z still from Dec 6.
constexpr float magOffset[3] = {2.025f, 12.850f, 10.849f};
#elif WAND_BENCH_MAG_OFFSET
// Bench mounting, BMM raw axes in uT, measured 2026-12-06. Refit after assembly.
constexpr float magOffset[3] = {5.036f, 0.369f, 10.849f};
#else
constexpr float magOffset[3] = {0, 0, 0};
#endif
#if WAND_SEPARATE_IMU_BUS
TwoWire imuWire(PB11, PB10); // SDA, SCL on I2C2.
TwoWire &magnetWire = Wire;
#else
TwoWire &imuWire = Wire;
#if WAND_SEPARATE_MAG_BUS
TwoWire magnetWire(PB11, PB10); // SDA, SCL on the second hardware I2C bus.
#else
TwoWire &magnetWire = Wire;
#endif
#endif
DFRobot_BMM150_I2C magnet(&magnetWire, magnetAddress);
struct Vector { float x, y, z; };
inline float norm(Vector a) { return sqrtf(a.x*a.x + a.y*a.y + a.z*a.z); }
inline float dot(Vector a, Vector b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
inline Vector scale(Vector a, float k) { return {a.x*k, a.y*k, a.z*k}; }
inline Vector cross(Vector a, Vector b) {
    return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}
inline bool imuRead(uint8_t reg, uint8_t *out, uint8_t n) {
    imuWire.beginTransmission(imuAddress);
    imuWire.write(reg);
    if (imuWire.endTransmission(false) || imuWire.requestFrom(imuAddress, n) != n) return false;
    for (unsigned i=0; i<n; ++i) out[i] = imuWire.read();
    return true;
}
inline bool beginImu(HardwareSerial *log) {
    uint8_t id = 0;
    if (!imuRead(0x75, &id, 1)) {
        if (log) log->println("MPU_ID_READ_FAILED");
        return false;
    }
    if (log) { log->print("MPU_ID=0x"); log->println(id, HEX); }
    // MPU-6050 and MPU-6500 share the acceleration and power registers used here.
    if (id != 0x68 && id != 0x70) return false;
    imuWire.beginTransmission(imuAddress);
    imuWire.write(0x6b); imuWire.write(0);
    bool awake = imuWire.endTransmission() == 0;
    if (log) log->println(awake ? "MPU_WAKE_OK" : "MPU_WAKE_FAILED");
    if (!awake) return false;
    delay(100);
    imuWire.beginTransmission(imuAddress);
    imuWire.write(0x1c); imuWire.write(0); // +/-2 g: 16384 counts per g.
    if (imuWire.endTransmission() != 0) return false;
    uint8_t config;
    return imuRead(0x1c, &config, 1) && (config & 0x18) == 0;
}
inline bool beginPose(HardwareSerial *log = nullptr) {
    bool imuOk = beginImu(log);
    uint8_t status = magnet.begin();
    if (log) {
        log->print("BMM_BEGIN="); log->println(status);
        magnetWire.beginTransmission(magnetAddress);
        magnetWire.write(BMM150_REG_CHIP_ID);
        if (magnetWire.endTransmission() == 0 && magnetWire.requestFrom(magnetAddress, uint8_t(1)) == 1) {
            log->print("BMM_ID=0x"); log->println(magnetWire.read(), HEX);
        }
    }
    if (status != 0) return false;
    magnet.setOperationMode(BMM150_POWERMODE_NORMAL);
    magnet.setPresetMode(BMM150_PRESETMODE_REGULAR);
    magnet.setRate(BMM150_DATA_RATE_10HZ);
    magnet.setMeasurementXYZ();
    return imuOk;
}
struct MapAxes { Vector north, west, up; };  // Rows of the body-to-map rotation.
inline Vector inWandFrame(Vector sensorRow) {
#if WAND_TIP_NEG_X
    return {-sensorRow.x, -sensorRow.y, sensorRow.z};
#elif WAND_TIP_POS_Y
    // Wand forward, left, up are MPU +Y, -X, +Z for this mounting.
    return {sensorRow.y, -sensorRow.x, sensorRow.z};
#else
    return sensorRow;
#endif
}
inline bool readSensors(Vector &up, Vector &rawMag) {
    uint8_t data[6];
    if (!imuRead(0x3b, data, 6)) return false;
    const auto accel = [&](int i) { return int16_t(data[i]*256u + data[i+1])/16384.f; };
    up={accel(0), accel(2), accel(4)};
    magnetWire.beginTransmission(magnetAddress);
    if (magnetWire.endTransmission()) return false;
    const auto field = magnet.getGeomagneticData();
    rawMag={float(field.x),float(field.y),float(field.z)};
    return true;
}
inline bool readBeam(Vector &beam, bool report, HardwareSerial &out, MapAxes *axes=nullptr) {
    Vector up, field;
    if (!readSensors(up,field)) return false;
    if (report) {
        out.print("ACC_G "); out.print(up.x); out.print(' '); out.print(up.y);
        out.print(' '); out.print(up.z); out.print(" MAG_UT ");
        out.print(field.x); out.print(' '); out.print(field.y); out.print(' '); out.println(field.z);
    }
#if WAND_MISSION && MISSION_MOUNT_TAG
    static const WandMount fit = MISSION_MOUNT_VALUES;
    const float acc[] = {up.x, up.y, up.z};
    const float raw[] = {float(field.x), float(field.y), float(field.z)};
    float direction[3];
    if (axes || !mountBeam(fit, acc, raw, direction)) return false;
    beam = {direction[0], direction[1], direction[2]};
    return true;
#else
#if WAND_MISSION
    if (onboardReady) {
        const float acc[]={up.x,up.y,up.z}, raw[]={field.x,field.y,field.z};
        float d[3];
        if (axes || !mountBeam(onboardMount,acc,raw,d)) return false;
        beam={d[0],d[1],d[2]};
        return true;
    }
#endif
    // Offsets and the serial MAG_UT values use the original BMM axes.
    Vector m{field.x-magOffset[0], field.y-magOffset[1], field.z-magOffset[2]};
#if WAND_TIP_NEG_X
    // Only the MPU rotated. Keep BMM in the same wand frame (-Y,-X,-Z).
    m = {m.y, m.x, -m.z};
#elif WAND_MAG_X_HALF_TURN
    // The MPU was turned around on the board; the BMM kept its orientation.
    m.y = -m.y;
    m.z = -m.z;
#endif
    float g = norm(up);
    if (!(g > 0.90f && g < 1.10f && norm(m) > 10 && norm(m) < 100)) return false;
    up = scale(up, 1/g);
    Vector west = cross(up, m);
    float h = norm(west);
    if (h < 5) return false;
    west = scale(west, 1/h);
    Vector north = cross(west, up);
    const MapAxes wandAxes{inWandFrame(north), inWandFrame(west), inWandFrame(up)};
    if (axes) *axes = wandAxes;
    beam = {wandAxes.north.x, wandAxes.west.x, wandAxes.up.x};
    return true;
#endif
}
