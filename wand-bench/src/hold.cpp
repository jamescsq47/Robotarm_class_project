#include <Arduino.h>
#include <Wire.h>
#include "range_uart.h"
#include <math.h>
#include <string.h>
#if WAND_POSE
#include "wand_pose.h"
#else
struct Vector { float x, y, z; };
#endif

HardwareSerial terminal(PA10, PA9), laser(PA3, PA2);
constexpr unsigned stableCount = 3;
constexpr float rangeSpreadM = 0.03f;
constexpr uint32_t maxAgeMs = 1350; // assumes a return interval of 1 s or faster
constexpr float maxAngleCos = 0.99863f; // cos(3 degrees)
enum class Step { Car, Target, EnRoute, AtTarget };
Step step = Step::Car;
enum class Action { Idle, Measuring, Pointing };
Action action = Action::Idle;
struct Key {
    uint32_t pin;
    bool raw=false, down=false;
    uint32_t changed=0;
    int poll(uint32_t now) {
#if WAND_BUTTON_ACTIVE_HIGH
        bool val = digitalRead(pin) == HIGH;
#else
        bool val = digitalRead(pin) == LOW;
#endif
        if (val != raw) { raw = val; changed = now; }
        if (val == down || now-changed < 25) return 0;
        down = val;
        return down ? 1 : -1;
    }
};
Key keys[]={{PB0},{PB1},{PB12}};
bool locked=false, ready=false, forceError=false, poseHardware=false;
bool measureOnRelease=false;
int held=-1;
uint32_t lastSample=0, lastMock=0, lastPoseCheck=0, blinkStart=0;
bool blinking=false, successPulse=false;
struct Sample { float distance; Vector beam; };
Sample samples[stableCount];
unsigned count=0;

Packet rx;
void transmit(uint8_t cmd, int arg=-1) { sendRangeCommand(laser,cmd,arg); }
bool light(bool on) {
#if WAND_REAL_RANGE
    while(laser.available()) laser.read();
    rx.reset(); transmit(5,on);
    uint32_t start=millis();
    while(millis()-start<350) {
        if (!laser.available() || !rx.feed(laser.read())) continue;
        bool ack=rx.bytes[2]==0x85, ok=rx.bytes[3]==1;
        rx.reset(); if(ack) return ok;
    }
    return false;
#else
    return true;
#endif
}
void clearSamples() { count=0; ready=false; }
void stopOutput() {
    action=Action::Idle; held=-1; clearSamples();
    locked=!light(false) && !light(false);
    terminal.println(locked ? "FAULT OFF_NO_ACK: check power/wires then r" : "RED_OFF");
}
void soundCue(unsigned pulses) {
#if WAND_BUZZER_ACTIVE_LOW
    for (unsigned i=0;i<pulses;++i) {
        digitalWrite(PB5,LOW); delay(70); digitalWrite(PB5,HIGH);
        if (i+1<pulses) delay(100);
    }
    delay(120); // Read the compass only with the nearby buzzer off and settled.
#else
    (void)pulses;
#endif
}
void failShot() { successPulse=false; blinking=true; blinkStart=millis(); terminal.println("RETRY_SAME_KEY"); soundCue(3); }
bool aligned(Vector a, Vector b) {
    return a.x*b.x+a.y*b.y+a.z*b.z >= maxAngleCos;
}
bool aim(Vector &beam) {
#if WAND_POSE
    return poseHardware && readBeam(beam,false,terminal) && beam.z < -0.05f;
#else
    beam={1,0,0}; return true;
#endif
}
void newDistance(float metres) {
    uint32_t now=millis();
    Vector beam;
    if(millis()-lastSample>maxAgeMs) clearSamples();
    if (!(metres>=0.05f && metres<=80.f) || !aim(beam)) {
        clearSamples(); terminal.println("INVALID_SAMPLE"); return;
    }
    lastSample=now;
    if (count==stableCount) {
        for(unsigned i=1;i<count;++i) samples[i-1]=samples[i];
        --count;
    }
    samples[count++]={metres,beam};
    bool wasReady=ready;
    ready=count==stableCount;
    for(unsigned i=0;i<count;++i)
        for(unsigned j=0;j<i;++j)
            if(fabsf(samples[i].distance-samples[j].distance)>rangeSpreadM ||
               !aligned(samples[i].beam,samples[j].beam)) ready=false;
    terminal.print("RANGE_M="); terminal.print(metres,4);
    terminal.println(ready ? " HOLD_OK" : " AIMING");
    if (ready && !wasReady) soundCue(1);
}
void down(int key) {
    if(locked || action!=Action::Idle) return;
    if((key==0 && step!=Step::Car) || (key==1 && step!=Step::Target) ||
       (key==2 && step!=Step::AtTarget)) { terminal.println("KEY_OUT_OF_ORDER"); return; }
    if(!light(true)) { stopOutput(); failShot(); return; }
    held=key; blinking=false; successPulse=false; clearSamples(); lastMock=millis();
    if(key==2) { action=Action::Pointing; terminal.println("RED_ON"); return; }
    action=Action::Measuring;
#if WAND_REAL_RANGE
    if (!measureOnRelease) transmit(3);
#endif
    terminal.println("AIMING");
}
bool singleShot(Sample &shot) {
    Vector before, after;
    if (!aim(before)) return false;
#if WAND_REAL_RANGE
    transmit(2);
    uint32_t start=millis();
    while (millis()-start<1800) {
        if (!laser.available() || !rx.feed(laser.read())) continue;
        float distance=rx.distance();
        bool valid=rx.bytes[2]==0x82 && distance>=0.05f && distance<=80.f;
        rx.reset();
        if (!valid || !aim(after) || !aligned(before,after)) return false;
        shot={distance,after}; return true;
    }
    return false;
#else
    if (forceError) { forceError=false; return false; }
    shot={held==0 ? 1.2f : 2.4f,before}; return true;
#endif
}
void up(int key) {
    if(held!=key) return;
    if(action==Action::Pointing) { stopOutput(); return; }
    Vector current;
    Sample shot{};
    bool accept;
    if (measureOnRelease) {
        accept=singleShot(shot);
    } else {
        accept=ready && millis()-lastSample<=maxAgeMs && aim(current) &&
               aligned(current,samples[count-1].beam);
        if(accept) shot=samples[count-1];
    }
    stopOutput();
    if(!accept || locked) { failShot(); return; }
    if(measureOnRelease) { successPulse=true; blinkStart=millis(); soundCue(1); }
    terminal.print(key==0?"CAR_M=":"TARGET_M="); terminal.println(shot.distance,4);
#if WAND_POSE
    terminal.print("V_NW "); terminal.print(shot.distance*shot.beam.x,4);
    terminal.print(' '); terminal.println(shot.distance*shot.beam.y,4);
#endif
    step=key==0 ? Step::Target : Step::EnRoute;
    terminal.println(key==0 ? "NEXT=TARGET" : "PAIR_READY WAIT_ARRIVAL");
}
void command(char c) {
    if((c=='s' || c=='c') && action==Action::Idle && step==Step::Car) {
        measureOnRelease=c=='s';
        terminal.println(measureOnRelease ? "MODE=AIM_RELEASE_SINGLE" : "MODE=HOLD_STREAM");
    }
    if(c=='r') { stopOutput(); step=Step::Car; blinking=false; successPulse=false; forceError=false;
                 terminal.println("NEXT=CAR"); }
    if(c=='a' && step==Step::EnRoute && !locked) { step=Step::AtTarget; terminal.println("AT_TARGET_BENCH"); }
    if(c=='i' && action==Action::Idle) {
        terminal.print("I2C");
        for(uint8_t addr : {0x10,0x11,0x12,0x13,0x68,0x69}) {
            Wire.beginTransmission(addr);
            if(!Wire.endTransmission()) { terminal.print(" 0x");terminal.print(addr,HEX); }
        }
        terminal.println(" END");
    }
#if WAND_POSE
    if(c=='p' && action==Action::Idle) {
        Vector b;
        if(poseHardware && readBeam(b,true,terminal)) {
            terminal.print("BEAM_NWU ");terminal.print(b.x,4);terminal.print(' ');
            terminal.print(b.y,4);terminal.print(' ');terminal.println(b.z,4);
        } else terminal.println("POSE_INVALID");
    }
#endif
#if !WAND_REAL_RANGE
    if(c>='1' && c<='3') down(c-'1');
    if(c=='0' && held>=0) up(held);
    if(c=='f') { forceError=true; clearSamples(); }
#endif
}
void setup() {
    terminal.begin(115200);
#if WAND_BUZZER_ACTIVE_LOW
    digitalWrite(PB5,HIGH); pinMode(PB5,OUTPUT); digitalWrite(PB5,HIGH);
#endif
    for(auto &key:keys) {
#if WAND_BUTTON_ACTIVE_HIGH
        pinMode(key.pin,INPUT_PULLDOWN);
#else
        pinMode(key.pin,INPUT_PULLUP);
#endif
    }
    pinMode(PB8,OUTPUT); pinMode(PC13,OUTPUT);
    digitalWrite(PB8,LOW); digitalWrite(PC13,HIGH);
    Wire.setSDA(PB7); Wire.setSCL(PB6); Wire.begin(); Wire.setClock(100000);
#if WAND_REAL_RANGE
    laser.begin(9600); delay(300);
    terminal.println("LASER=REAL");
#else
    terminal.println("LASER=MOCK");
#endif
#if WAND_POSE
    poseHardware=beginPose(&terminal);
    terminal.println(poseHardware?"POSE=ENABLED":"POSE=INIT_FAILED");
#endif
    stopOutput(); terminal.println("NEXT=CAR");
}
void loop() {
    if(action==Action::Measuring && !measureOnRelease) {
#if WAND_REAL_RANGE
        while(laser.available()) {
            if(rx.feed(laser.read())) {
                if(rx.bytes[2]==0x83) newDistance(rx.distance());
                rx.reset();
            }
        }
#else
        if(millis()-lastMock>=220) {
            lastMock=millis();
            newDistance(forceError? NAN : (held==0 ? 1.2f : 2.4f)); forceError=false;
        }
#endif
        if(millis()-lastSample>maxAgeMs) clearSamples();
#if WAND_POSE
        if(count && millis()-lastPoseCheck>=80) {
            Vector b; lastPoseCheck=millis();
            if(!aim(b) || !aligned(b,samples[count-1].beam)) clearSamples();
        }
#endif
    }
    for(int i=0;i<3;++i) {
        int edge=keys[i].poll(millis());
        if(edge) {
            terminal.print('K'); terminal.print(i+1); terminal.println(edge==1?" DOWN":" UP");
        }
        if(edge==1) down(i);
        if(edge==-1) up(i);
    }
    if(terminal.available()) command(terminal.read());
    const uint32_t elapsed=millis()-blinkStart;
    if(elapsed>=600) blinking=false;
    if(elapsed>=250) successPulse=false;
    bool led=ready || successPulse || (blinking && elapsed%200<100);
    digitalWrite(PB8,led?HIGH:LOW); digitalWrite(PC13,led?LOW:HIGH);
}
