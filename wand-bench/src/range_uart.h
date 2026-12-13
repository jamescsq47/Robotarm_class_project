#pragma once
#include <Arduino.h>
#include <math.h>

struct Packet {
    uint8_t bytes[24];
    unsigned size=0;
    void reset() { size=0; }
    // Both possible distance precisions are framed by header, payload and checksum.
    bool feed(uint8_t b) {
        if (size==0 && b!=0x80) return false;
        if (size==sizeof(bytes)) reset();
        if (size==0 && b!=0x80) return false;
        bytes[size++]=b;
        if (size==2 && b!=6) { size=b==0x80 ? 1 : 0; return false; }
        if (size<5) return false;
        uint8_t sum=0;
        for (unsigned i=0;i<size;++i) sum+=bytes[i];
        if (sum==0 && ((bytes[2]==0x85 && size==5) ||
            ((bytes[2]==0x83 || bytes[2]==0x82) && (size==11 || size==12)))) return true;
        if (b==0x80) { bytes[0]=b; size=1; } // resync after a corrupted or truncated reply
        return false;
    }
    float distance() const {
        float value=0, factor=0.1f;
        for (unsigned i=3;i+1<size;++i) {
            if (i==6) { if (bytes[i]!='.') return NAN; continue; }
            if (bytes[i]<'0' || bytes[i]>'9') return NAN;
            int d=bytes[i]-'0';
            if (i<6) value=value*10+d;
            else { value+=factor*d; factor*=0.1f; }
        }
        return value;
    }
};

inline void sendRangeCommand(HardwareSerial &port, uint8_t cmd, int arg=-1) {
    uint8_t msg[]={0x80,6,cmd,0,0}; unsigned n=3;
    if(arg>=0) msg[n++]=arg;
    uint8_t sum=0; for(unsigned i=0;i<n;++i) sum+=msg[i];
    msg[n]=uint8_t(-sum); port.write(msg,n+1);
}
