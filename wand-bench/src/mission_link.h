#pragma once
#include "mission_wire.h"
#include "mission_mount.h"

// Included by single_keys.cpp after the rangefinder and lamp state machine.
namespace Mission {
static uint32_t id, sent, received, lastId;
static bool hasB, active, gotA, gotB, cancel;
static char initial[72];
static bool releasePress;
static uint32_t releaseStart;
static char payload[100], lastStage[24], input[96];
static unsigned used;
static bool overflow;

static void send(const char *kind) {
    char line[112];
    snprintf(line,sizeof line,"W1 %lu %s",(unsigned long)id,kind);
    if (WireSeal(line,sizeof line)) pairPort.print(line);
    sent=millis();
}
static void reset() {
    if (active) {
        send("X");
        cancel=true;
        wantLight(false);
    }
}
static void begin(Vector p) {
    snprintf(initial,sizeof initial,"A %ld %ld %ld %ld",(long)MISSION_MOUNT_TAG,
             lroundf(p.x*1000),lroundf(p.y*1000),lroundf(p.z*1000));
    id=(micros() % 999999998UL)+1;
    if (id==lastId) id++;
    lastId=id;
    received=millis();
    lastStage[0]=0;
    active=true;
    releasePress=false;
    hasB=gotA=gotB=cancel=false;
    send(initial);
}
static void points(Vector p, Vector b) {
    // Shared reference / left / up (legacy NWU for tag 0). Encode signed mm to
    // avoid floating point printf on the Blue Pill and keep a short radio frame.
    snprintf(payload,sizeof payload,"B %ld %ld %ld %ld %ld %ld",
        lroundf(p.x*1000),lroundf(p.y*1000),lroundf(p.z*1000),
        lroundf(b.x*1000),lroundf(b.y*1000),lroundf(b.z*1000));
    hasB=true;
    wantLight(false);
    if (gotA) send(payload);
}
static void button() {
    releasePress=!active && count==2 && !strcmp(lastStage,"done");
    releaseStart=millis();
    if (active && hasB) reset();
    else if (!hasB || count==0) wantLight(!desired); // only during A/B setup
}
static void buttonUp() {
    if (releasePress && !active && count==2 && !strcmp(lastStage,"done") &&
        millis()-releaseStart>=2000U) send("U");
    releasePress=false;
}
static void status() {
    char *v[5];
    int32_t remote;
    if (!active || WireOpen(input,v,5)!=4 || strcmp(v[0],"C1") ||
        !WireInt(v[1],1,999999999,&remote) || uint32_t(remote)!=id) return;
    const char *stage=v[2];
    if (strlen(stage)>=sizeof lastStage) return;
    received=millis();
    gotA=true;
    if (strcmp(stage,"ready")) gotB=true;
    if (strcmp(stage,lastStage)) {
        strcpy(lastStage,stage);
        terminal.print("CAR "); terminal.print(stage); terminal.print(" "); terminal.println(v[3]);
        if (!strcmp(stage,"dock")) cue(2);
        else if (!strcmp(stage,"back")) cue(1);
        else if (!strcmp(stage,"fault") || !strcmp(stage,"done")) {
            active=false;
            wantLight(false);
            cue(!strcmp(stage,"done")?1:3);
        }
    }
}
static void poll() {
    while (pairPort.available()) {
        char c=(char)pairPort.read();
        if (c=='\r' || c=='\n') {
            if (used && !overflow) { input[used]=0; status(); }
            used=0; overflow=false;
        } else if (c<32 || c>126 || used+1>=sizeof input) overflow=true;
        else input[used++]=c;
    }
    if (!active) return;
    if (millis()-received>3500U) {
        terminal.println("CAR_LINK_LOST");
        reset(); active=false; cue(3); return;
    }
    if (millis()-sent<300U) return;
    if (cancel) send("X");
    else if (!gotA) send(initial);
    else if (hasB && !gotB) send(payload);
    else send("H");
}
}
