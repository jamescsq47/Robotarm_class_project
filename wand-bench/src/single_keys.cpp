#include "range_uart.h"
#include "wand_pose.h"
#if WAND_GYRO_COMPARE
#include "gyro_turn.h"
GyroTurn gyroTurn;
GyroMark gyroMarks[2]{}, candidateMark{};
#endif

// HardwareSerial takes the controller's RX pin first, then its TX pin.
HardwareSerial terminal(PA3, PA2);
HardwareSerial laser(PA10, PA9);
#if WAND_PAIR_UART
HardwareSerial pairPort(PB11, PB10);
#endif
constexpr uint32_t longPressMs = 5000;
constexpr uint32_t debounceMs = 25;
constexpr uint32_t beepOnMs = 180;
constexpr uint32_t beepGapMs = 260;
constexpr uint32_t poseIntervalMs = 100;  // BMM150 updates at 10 Hz.
constexpr uint32_t rangeTimeoutMs = 4000;
constexpr uint32_t lightTimeoutMs = 1200;
constexpr uint32_t lightRetryMs = 1000;

struct Button {
    uint32_t pin;
    uint8_t pressedLevel;
    bool raw=false, down=false;
    uint32_t changed=0;
    bool waitRelease=false;
    int poll(uint32_t now) {
        bool level = digitalRead(pin)==pressedLevel;
        if (level!=raw) { raw=level; changed=now; }
        if (waitRelease) {
            if (!raw && now-changed>=debounceMs) waitRelease=false;
            return 0;
        }
        if (down==raw || now-changed<debounceMs) return 0;
        down=raw;
        return down ? 1 : -1;
    }
};
// These pushbuttons ground the pulled-up input at rest and open when pressed.
#if WAND_ROCKER
Button keys[]={{PA4,HIGH},{PA5,HIGH},{PA6,LOW}};
#else
Button keys[]={{PA4,HIGH},{PA5,HIGH},{PA6,HIGH}};
#endif
constexpr uint32_t buzzerPin = PA7;
struct Shot { float metres; Vector beam; };
Shot shots[2]{}, candidate{};
unsigned count=0;
uint32_t firstShotTime=0;
void showProgress(uint32_t now) {
    bool lit = count==2 || (count==1 && (now-firstShotTime)%1000 < 500);
    digitalWrite(PC13,lit ? LOW : HIGH);
}
enum class Phase { Idle, WaitLight, WaitRange, WaitPose };
Phase phase=Phase::Idle;
Packet rx;
bool poseOK=false, desired=false, lightCommand=false, confirmed=false, lightKnown=false;
const char *shotError=nullptr;
bool rangeNeedsSync=false; // A light ACK fences off any late range reply after a timeout.
bool lightBackoff=false;
struct Hold { uint32_t started=0; bool handled=false; };
Hold holds[2];
int queued=-1;
uint32_t commandTime=0, soundStart=0;
unsigned pulses=0;
struct ShotDirections {
    static constexpr unsigned frameCount=5;
    Vector sum{};
    unsigned valid=0, attempts=0;
    uint32_t last=0;
    void sample() {
        last=millis();
        ++attempts;
        Vector v;
        if (!pulses && readBeam(v,false,terminal)) {
            sum.x+=v.x; sum.y+=v.y; sum.z+=v.z;
            ++valid;
        }
        if (attempts==frameCount) {
            terminal.print("POSE_SAMPLES valid="); terminal.print(valid);
            terminal.print(" total="); terminal.println(attempts);
        }
    }
    const char *estimate(Vector &result) const {
        if (!valid) return "NO_POSE_DATA";
        float length=norm(sum);
#if WAND_MISSION
        if (valid<4 || length < 0.997f*valid) return "HOLD_STILL";
#endif
        if (!(length>0.00001f)) return "NO_MEAN_DIRECTION";
        result=scale(sum,1.0f/length);
        return nullptr;
    }
} directions;

void cue(unsigned n) {
    showProgress(millis());
    pulses=n; soundStart=millis();
    digitalWrite(buzzerPin,LOW);
    terminal.print("FEEDBACK POINTS="); terminal.print(count);
    terminal.print(" BEEPS="); terminal.println(n);
}
void tickSound(uint32_t now) {
    if (!pulses) return;
    uint32_t elapsed=now-soundStart;
    constexpr uint32_t period = beepOnMs + beepGapMs;
    const uint32_t lastBeepEnd = (pulses - 1) * period + beepOnMs;
    digitalWrite(buzzerPin, elapsed < lastBeepEnd && elapsed % period < beepOnMs ? LOW : HIGH);
    if (elapsed >= lastBeepEnd + 100) pulses=0;
}
void setLight(bool on) {
    lightBackoff=false;
    lightCommand=on; phase=Phase::WaitLight; commandTime=millis();
    sendRangeCommand(laser,5,on);
}
void reject(const char *why) {
    terminal.print("FAIL "); terminal.println(why); cue(3);
}
void resetPoints(int key) {
    if (key==1 && count==0) { reject("NEED_FIRST_POINT"); return; }
    count=key;
    shots[1]={};
    if (key==0) {
        shots[0]={};
#if WAND_ROCKER
        desired=keys[2].down;
#else
        desired=false;
#endif
    } else {
        firstShotTime=millis();
    }
    queued=-1; shotError=nullptr;
    if (phase==Phase::WaitRange) rangeNeedsSync=true;
    // An outstanding light ACK carries no on/off bit. Consume it before
    // issuing another light command, including when resetting mid-command.
    if (phase!=Phase::WaitLight && (key==0 || rangeNeedsSync || phase==Phase::WaitPose)) setLight(desired);
    terminal.println(key==0 ? "NEW_ROUND NEXT=K1" : "FIRST_KEPT NEXT=K2"); cue(2);
}
void wantLight(bool on) {
    desired=on;
    lightBackoff=false;
}
void requestShot(int key) {
    if (static_cast<unsigned>(key)!=count) { reject("KEY_ORDER"); return; }
    if (queued>=0 || phase==Phase::WaitRange || phase==Phase::WaitPose) { reject("BUSY"); return; }
    queued=key;
}
#if WAND_MISSION
#include "mission_link.h"
#endif
void writeCoordinates(Print &out, Vector point, char separator) {
    out.print(point.x,4);
    out.print(separator); out.print(point.y,4);
    out.print(separator); out.print(point.z,4);
}
void printPoint(const char *label, Vector p) {
    terminal.print(label);
    writeCoordinates(terminal,p,' ');
    terminal.println();
}
void finishShot() {
    if (shotError) { reject(shotError); return; }
    shots[count++]=candidate;
#if WAND_GYRO_COMPARE
    gyroMarks[count-1]=candidateMark;
    if (count==2) {
        const auto &a=gyroMarks[0], &b=gyroMarks[1];
        auto u=shots[0].beam, v=shots[1].beam;
        terminal.print("TURN_MAG_RIGHT_DEG=");
        terminal.println(atan2f(u.y*v.x-u.x*v.y,u.x*v.x+u.y*v.y)*57.29578f,2);
        terminal.print("TURN_GYRO_RIGHT_DEG=");
        if (a.interval==b.interval && isfinite(a.heading) && isfinite(b.heading))
            terminal.println(remainderf(a.heading-b.heading,360.f),2);
        else terminal.println("UNAVAILABLE");
        terminal.print("TURN_INTERVAL_MS="); terminal.println(b.ms-a.ms);
    }
#endif
    if (count==1) firstShotTime=millis();
#if WAND_MISSION
    if (count==1) Mission::begin(scale(shots[0].beam,-shots[0].metres));
#endif
    terminal.print(count==1 ? "CAR_M=" : "TARGET_M="); terminal.println(candidate.metres,4);
#if WAND_MISSION && MISSION_MOUNT_TAG
    terminal.print("V_XY ");
#else
    terminal.print("V_NW ");
#endif
    terminal.print(candidate.metres*candidate.beam.x,4);
    terminal.print(' '); terminal.println(candidate.metres*candidate.beam.y,4);
    terminal.print("V_UP "); terminal.println(candidate.metres*candidate.beam.z,4);
    if (count==2) {
        // First laser spot is the origin. Components in the shared frame, metres.
        Vector wand=scale(shots[0].beam,-shots[0].metres);
        Vector second=scale(shots[1].beam,shots[1].metres);
        Vector target={wand.x+second.x,wand.y+second.y,wand.z+second.z};
#if WAND_MISSION
        Mission::points(wand,target);
#elif WAND_PAIR_UART
        pairPort.print("POINTS_A_NWU_M,");
        writeCoordinates(pairPort,wand,',');
        pairPort.print(',');
        writeCoordinates(pairPort,target,',');
        pairPort.println();
#endif
#if WAND_MISSION && MISSION_MOUNT_TAG
        printPoint("WAND_FROM_A_MAP ",wand);
        printPoint("TARGET_FROM_A_MAP ",target);
#else
        printPoint("WAND_FROM_A_NWU ",wand);
        printPoint("TARGET_FROM_A_NWU ",target);
#endif
    }
    terminal.println(count==1 ? "NEXT=K2" : "PAIR_READY");
    cue(1);
}
void serviceIdle() {
    if (phase!=Phase::Idle) return;
    if (queued<0 || pulses || rangeNeedsSync) {
        if ((!lightKnown || desired!=confirmed || rangeNeedsSync) &&
            (!lightBackoff || millis()-commandTime>=lightRetryMs)) setLight(desired);
        return;
    }
    queued=-1;
    if (!poseOK) { reject("POSE"); return; }
    directions=ShotDirections{};
    directions.sample();
    phase=Phase::WaitRange; commandTime=millis(); shotError=nullptr;
    sendRangeCommand(laser,2);
    terminal.println("SINGLE_SHOT");
}
void rangeDone(float metres, bool timedOut=false) {
    if (timedOut) { shotError="RANGE_TIMEOUT"; rangeNeedsSync=true; }
    else if (!(metres>=0.05f && metres<=80.0f)) shotError="RANGE_INVALID";
    else {
        candidate.metres=metres;
        if (directions.attempts<ShotDirections::frameCount) {
            phase=Phase::WaitPose;
            return;
        }
        shotError=directions.estimate(candidate.beam);
#if WAND_GYRO_COMPARE
        if (!shotError) candidateMark=gyroTurn.mark();
#endif
    }
    finishShot(); // Report and commit the measurement independently of the pointer ACK.
    setLight(desired); // Single measurement can change the visible beam state.
}
void lightFault() {
    phase=Phase::Idle; lightKnown=false; lightBackoff=true; commandTime=millis();
    terminal.println(desired ? "RED_ON_UNCONFIRMED RETRY" : "RED_OFF_UNCONFIRMED RETRY");
    if (rangeNeedsSync && queued>=0) { queued=-1; reject("LASER_NO_REPLY_RETRY"); }
}
void receiveLaser() {
    while (laser.available()) {
        if (!rx.feed(laser.read())) continue;
        if (phase==Phase::WaitLight && rx.bytes[2]==0x85) {
            if (rx.bytes[3]==1) {
                lightKnown=true; confirmed=lightCommand; phase=Phase::Idle; rangeNeedsSync=false;
                terminal.println(confirmed?"RED_ON_ACK":"RED_OFF_ACK");
            } else lightFault();
        } else if (phase==Phase::WaitRange && rx.bytes[2]==0x82) {
            terminal.print("RANGE_REPLY_MS="); terminal.println(millis()-commandTime);
            rangeDone(rx.distance());
        }
        rx.reset();
    }
    if (phase==Phase::WaitLight && millis()-commandTime>lightTimeoutMs) lightFault();
    if (phase==Phase::WaitRange && millis()-commandTime>rangeTimeoutMs) {
        rx.reset(); rangeDone(NAN,true);
    }
}
#if WAND_MISSION && !MISSION_MOUNT_TAG
#include "mount_setup.h"
#endif
void setup() {
    terminal.begin(115200); laser.begin(9600);
#if WAND_MISSION
    terminal.print("MOUNT="); terminal.println(MISSION_MOUNT_TAG);
#endif
#if WAND_PAIR_UART
    pairPort.begin(9600);
#endif
    digitalWrite(buzzerPin,HIGH); pinMode(buzzerPin,OUTPUT); digitalWrite(buzzerPin,HIGH);
    for (auto &k:keys) pinMode(k.pin,INPUT_PULLUP);
    digitalWrite(PC13,HIGH); pinMode(PC13,OUTPUT);
    Wire.setSDA(PB7); Wire.setSCL(PB6); Wire.begin(); Wire.setClock(100000);
    delay(300); poseOK=beginPose(&terminal);
    terminal.println(poseOK?"POSE_INIT_OK":"POSE_INIT_FAILED");
#if WAND_MISSION && !MISSION_MOUNT_TAG
    MountSetup::begin();
#endif
#if WAND_GYRO_COMPARE
    gyroTurn.begin();
    terminal.println(gyroTurn.enabled?"GYRO_CAL HOLD_STILL":"GYRO_INIT_FAILED");
#endif
    for (int i=0;i<3;++i) {
#if WAND_ROCKER
        if (i==2) continue;
#endif
        if (digitalRead(keys[i].pin)==keys[i].pressedLevel) {
            keys[i].waitRelease=true;
            keys[i].raw=true;
            terminal.print("RELEASE_K"); terminal.println(i+1);
        }
    }
    terminal.println("NEXT=K1"); setLight(false);
}
void handleLong(int key) {
#if WAND_MISSION
    // A completed pair cannot be edited while the vehicle is navigating.
    if (!key || count==2 || !Mission::active) {
        Mission::reset();
        key=0;
    }
#endif
    resetPoints(key);
}
void loop() {
#if WAND_MISSION
    Mission::poll();
#endif
#if WAND_GYRO_COMPARE
    gyroTurn.update(terminal);
#endif
    uint32_t now=millis(); tickSound(now);
    for (int i=0;i<3;++i) {
        int edge=keys[i].poll(now);
        if (!edge) continue;
        terminal.print('K'); terminal.print(i+1); terminal.println(edge==1?" DOWN":" UP");
        if (i==2) {
#if WAND_MISSION
            if (edge==1) Mission::button();
            else if (edge==-1) Mission::buttonUp();
#elif WAND_ROCKER
            wantLight(edge==1);
#else
            if (edge==1) wantLight(!desired);
#endif
        } else if (edge==1) {
            holds[i].started=now; holds[i].handled=false;
        } else if (edge==-1) {
            uint32_t held=now-holds[i].started;
            terminal.print(i==0 ? "K1_HELD_MS=" : "K2_HELD_MS="); terminal.println(held);
            if (holds[i].handled) continue;
            if (held>=longPressMs) handleLong(i);
#if WAND_MISSION
            else if (i==1 && (!Mission::active || !Mission::gotA || Mission::cancel))
                reject("WAIT_CAR_READY_OR_RESET");
#endif
            else requestShot(i);
        }
    }
    for (int i=0;i<2;++i) {
        if (keys[i].down && !holds[i].handled && now-holds[i].started>=longPressMs) {
            holds[i].handled=true; handleLong(i);
        }
    }
    receiveLaser(); serviceIdle();
    if ((phase==Phase::WaitRange || phase==Phase::WaitPose) &&
        directions.attempts<ShotDirections::frameCount && millis()-directions.last>=poseIntervalMs) {
        directions.sample();
        if (phase==Phase::WaitPose && directions.attempts==ShotDirections::frameCount)
            rangeDone(candidate.metres);
    }
    showProgress(millis());
    const bool poseReadAllowed = phase == Phase::Idle || phase == Phase::WaitLight;
    const int request = terminal.available() ? terminal.read() : -1;
    if ((request=='p' || request=='v') && poseReadAllowed && !pulses && poseOK) {
        Vector beam;
        if (readBeam(beam,true,terminal) && request=='v') {
#if WAND_MISSION && MISSION_MOUNT_TAG
            terminal.print("BEAM_MAP ");
#else
            terminal.print("BEAM_NWU ");
#endif
            writeCoordinates(terminal,beam,' ');
            terminal.println();
        }
    }
}
