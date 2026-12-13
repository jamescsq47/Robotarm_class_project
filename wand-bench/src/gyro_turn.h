#pragma once
#include "wand_pose.h"
#include <Fusion.h>

// Independent of the magnetometer. Only differences within one uninterrupted
// tracking interval are comparable. The optical axis is MPU +Y on this fixture.
struct GyroMark { float heading; unsigned interval; uint32_t ms; };
struct GyroTurn {
    FusionAhrs filter{};
    FusionVector bias{};
    unsigned stillSamples=0, interval=1;
    uint32_t previousUs=0, lastValidMs=0;
    bool enabled=false, tracking=false;
    float heading=NAN;

    void begin() {
        imuWire.beginTransmission(imuAddress);
        imuWire.write(0x1b); imuWire.write(0x08);  // +/-500 deg/s, 65.5 counts per deg/s
        if (imuWire.endTransmission()!=0) return;
        uint8_t cfg;
        if (!imuRead(0x1b,&cfg,1) || cfg!=0x08) return;
        FusionAhrsInitialise(&filter);
        auto settings=fusionAhrsDefaultSettings;
        settings.sampleRate=100; settings.gyroscopeRange=500;
        settings.accelerationRejection=10; settings.rejectionTimeout=5;
        FusionAhrsSetSettings(&filter,&settings);
        enabled=true; previousUs=micros();
    }
    void update(HardwareSerial &log) {
        if (!enabled) return;
        uint32_t now=micros(), dt=now-previousUs;
        if (dt<10000) return;
        previousUs=now;
        uint8_t raw[14];
        if (dt>60000 || !imuRead(0x3b,raw,14)) {
            if (tracking) ++interval;
            tracking=false; heading=NAN;
            if (stillSamples<150) { stillSamples=0; bias={}; }
            FusionAhrsRestart(&filter);
            return;
        }
        auto word=[&](int i){return int16_t(uint16_t(raw[i])<<8 | raw[i+1]);};
        FusionVector accel{},gyro{};
        for (int axis=0;axis<3;++axis) {
            accel.array[axis]=word(2*axis)/16384.f;
            gyro.array[axis]=word(8+2*axis)/65.5f;
        }
        if (stillSamples<150) {
            if (FusionVectorNorm(gyro)>5 || fabsf(FusionVectorNorm(accel)-1)>0.07f) {
                stillSamples=0; bias={}; return;
            }
            bias=FusionVectorAdd(bias,gyro);
            if (++stillSamples==150) bias=FusionVectorScale(bias,1.f/150);
            return;
        }
        FusionAhrsSetSamplePeriod(&filter,dt*1e-6f);
        FusionAhrsUpdateNoMagnetometer(&filter,FusionVectorSubtract(gyro,bias),accel);
        auto flags=FusionAhrsGetFlags(&filter);
        if(flags.startup || flags.overrangeRecovery) {
            if(tracking) ++interval;
            tracking=false; heading=NAN; return;
        }
        if(!tracking) log.println("GYRO_READY");
        tracking=true;
        const auto r=FusionQuaternionToMatrix(FusionAhrsGetQuaternion(&filter)).element;
        heading=(r.xy*r.xy+r.yy*r.yy>0.03f) ? atan2f(r.yy,r.xy)*57.29578f : NAN;
        lastValidMs=millis();
    }
    GyroMark mark() const {
        return {tracking && millis()-lastValidMs<60 ? heading : NAN,interval,millis()};
    }
};
