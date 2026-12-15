#undef NDEBUG
#include <cassert>
#include <cstdint>
#include <cmath>
#include <string>

static unsigned count, beeps, tick;
static bool desired;
static uint32_t micros() { return 41; }
static uint32_t millis() { return tick; }
static void cue(unsigned n) { beeps=n; }
static void wantLight(bool d) { desired=d; }
struct Vector {float x,y,z;};
struct MockSerial {
    std::string tx, rx;
    void print(const char *s) { tx=s; }
    void println(const char *s) { print(s); }
    int available() { return !rx.empty(); }
    char read() { char c=rx.front(); rx.erase(0,1); return c; }
} pairPort, terminal;
#include "../src/mission_link.h"

static void ack(const char *state) {
    char s[96];
    snprintf(s,sizeof s,"C1 42 %s test",state);
    assert(WireSeal(s,sizeof s));
    pairPort.rx=s;
    Mission::poll();
}
int main() {
    char first[64];
    snprintf(first,sizeof first,"W1 42 A %ld 0 0 1000",(long)MISSION_MOUNT_TAG);
    assert(WireSeal(first,sizeof first));
    count=1;
    Mission::begin({0,0,1});
    assert(pairPort.tx==first);
    pairPort.rx="C1 42 ready test 0000\r\n"; Mission::poll();
    assert(!Mission::gotA);
    tick=301; Mission::poll();
    assert(pairPort.tx==first);
    ack("ready"); assert(Mission::gotA);
    count=2;
    Mission::points({0,0,1},{2.85f,0,0});
    assert(pairPort.tx=="W1 42 B 0 0 1000 2850 0 0 F26F\r\n");
    tick+=301; Mission::poll();
    assert(pairPort.tx=="W1 42 B 0 0 1000 2850 0 0 F26F\r\n");
    ack("out");
    tick+=301; Mission::poll(); assert(pairPort.tx.find("W1 42 H ")==0);
    ack("dock"); assert(beeps==2 && !desired);
    ack("back"); assert(beeps==1);
    ack("done"); assert(!Mission::active);
    Mission::button(); assert(!desired);
    tick+=500; Mission::buttonUp(); assert(pairPort.tx.find("W1 42 U ")!=0);
    Mission::button(); tick+=2100; Mission::buttonUp();
    assert(pairPort.tx.find("W1 42 U ")==0);
    Mission::begin({-1,0,1}); Mission::points({-1,0,1},{2,0,0});
    assert(!strcmp(Mission::payload,"B -1000 0 1000 2000 0 0"));
    Mission::button(); assert(pairPort.tx.find("W1 43 X ")==0);
    tick+=3600; Mission::poll(); assert(!Mission::active && beeps==3);
}
