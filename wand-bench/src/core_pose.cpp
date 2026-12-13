// No rangefinder, radio or car required. Never synthesizes a distance.
#include "wand_pose.h"

HardwareSerial logPort(PA10, PA9);
constexpr uint32_t keyPins[] = {PB0, PB1, PB12};
constexpr uint32_t buzzerPin = PB5; // logic input of a driven, active buzzer module
constexpr unsigned sampleMs = 100;
constexpr float stableCosine = 0.99863f; // 3 degrees between pointing directions
struct Button {
    bool raw=false;
    bool pressed=false;
    uint32_t changed=0;
    int edge(bool value, uint32_t now) {
        if (value!=raw) { raw=value; changed=now; }
        if (value==pressed || now-changed<25) return 0;
        pressed=value;
        return pressed ? 1 : -1;
    }
};
Button keys[3];
enum class Phase { First, Second, Waiting, Arrived };
Phase phase=Phase::First;
int held=-1;
bool initialized=false, stream=true, ready=false;
Vector history[3], latest{};
unsigned count=0, beeps=0;
uint32_t lastTick=0, lastValid=0, soundStart=0;
void buzzer(bool on) {
#if WAND_BUZZER_ACTIVE_LOW
    digitalWrite(buzzerPin,on ? LOW : HIGH);
#else
    digitalWrite(buzzerPin,on ? HIGH : LOW);
#endif
}
void feedback(unsigned pulses) {
    beeps=pulses; soundStart=millis(); buzzer(true);
}
void clearWindow() { count=0; ready=false; }
void printVector(Vector v) {
    logPort.print(v.x,4); logPort.print(' '); logPort.print(v.y,4);
    logPort.print(' '); logPort.print(v.z,4);
}
bool sample(MapAxes &axes, Vector &beam, bool raw=false) {
    return initialized && readBeam(beam,raw,logPort,&axes);
}
void updatePose(uint32_t now) {
    if (now-lastTick<sampleMs) return;
    if (now-lastTick>2*sampleMs) clearWindow();
    lastTick=now;
    MapAxes axes;
    if (!sample(axes,latest)) {
        clearWindow();
        if(stream) logPort.println("POSE_INVALID");
        return;
    }
    lastValid=now;
    if(stream) {
        logPort.print("FRAME ");printVector(axes.north);logPort.print(' ');
        printVector(axes.west);logPort.print(' ');printVector(axes.up);
        float horizon=hypotf(latest.x,latest.y);
        logPort.print(" AZ_W=");
        if(horizon<0.05f) logPort.print("NA");
        else logPort.print(atan2f(latest.y,latest.x)*RAD_TO_DEG,1);
        logPort.print(" ELEV="); logPort.println(atan2f(latest.z,horizon)*RAD_TO_DEG,1);
    }
    if(held<0 || held>1) return;
    if(count==3) { history[0]=history[1];history[1]=history[2];count=2; }
    history[count++]=latest;
    bool wasReady=ready;
    ready=count==3;
    for(unsigned i=0;i<count;++i)
        for(unsigned j=0;j<i;++j)
            if(dot(history[i],history[j])<stableCosine) ready=false;
    if(ready!=wasReady) logPort.println(ready?"READY_RELEASE":"AIM_AGAIN");
}
void handleEdge(int k,int edge) {
    logPort.print("K");logPort.print(k+1);logPort.println(edge>0?" DOWN":" UP");
    if(edge>0) {
        if(held!=-1 || (k==0 && phase!=Phase::First) || (k==1 && phase!=Phase::Second) ||
           (k==2 && phase!=Phase::Arrived)) {
            logPort.println("KEY_OUT_OF_ORDER"); feedback(3); clearWindow(); return;
        }
        held=k;clearWindow();
        if(k==2) logPort.println("POINT_ON_SIM");
        return;
    }
    if(held!=k) return;
    held=-1;
    if(k==2) { logPort.println("POINT_OFF_SIM"); return; }
    MapAxes axes;
    Vector current;
    bool accepted=ready && millis()-lastValid<=2*sampleMs && !beeps && sample(axes,current);
    if(accepted) {
        for(unsigned i=0;i<count;++i)
            if(dot(current,history[i])<stableCosine) accepted=false;
    }
    clearWindow();
    if(!accepted) { logPort.println("RETRY_SAME_KEY");feedback(3);return; }
    logPort.print(k==0?"CAR_DIR_NWU ":"TARGET_DIR_NWU "); printVector(current);logPort.println();
    phase=k==0?Phase::Second:Phase::Waiting;
    logPort.println(k==0?"NEXT=K2":"PAIR_DIRECTIONS_ONLY WAIT_ARRIVAL");
    feedback(1);
}
void setup() {
    logPort.begin(115200);
    for(uint32_t pin:keyPins) {
#if WAND_BUTTON_ACTIVE_HIGH
        pinMode(pin,INPUT_PULLDOWN);
#else
        pinMode(pin,INPUT_PULLUP);
#endif
    }
    pinMode(PC13,OUTPUT); digitalWrite(PC13,HIGH);
    pinMode(buzzerPin,OUTPUT); buzzer(false);
    Wire.setSDA(PB7);Wire.setSCL(PB6);Wire.begin();Wire.setClock(100000);delay(150);
#if WAND_SEPARATE_IMU_BUS
    imuWire.begin();
    logPort.println("MPU B10/B11 | MAG B6/B7 (SCL/SDA)");
#elif WAND_SEPARATE_MAG_BUS
    magnetWire.begin();
    logPort.println("MPU B6/B7 | MAG B10/B11 (SCL/SDA)");
#endif
    initialized=beginPose(&logPort);
    logPort.println("CORE_POSE NO_LASER");
    logPort.println(initialized?"POSE_INIT_OK":"POSE_INIT_FAILED");
}
void loop() {
    uint32_t now=millis();
    if(beeps) {
        uint32_t elapsed=now-soundStart;
        buzzer(elapsed<beeps*200 && elapsed%200<90);
        if(elapsed>=beeps*200+150) beeps=0; // let the buzzer field subside
    }
    if(!beeps) updatePose(now);
    for(int k=0;k<3;++k) {
#if WAND_BUTTON_ACTIVE_HIGH
        bool pressed=digitalRead(keyPins[k])==HIGH;
#else
        bool pressed=digitalRead(keyPins[k])==LOW;
#endif
        int edge=keys[k].edge(pressed,now);
        if(edge) handleEdge(k,edge);
    }
    digitalWrite(PC13,(ready || held==2)?LOW:HIGH);
    if(!logPort.available()) return;
    char c=logPort.read();
    if(c=='a' && phase==Phase::Waiting) { phase=Phase::Arrived;logPort.println("ARRIVED_SIM"); }
    if(c=='r') {
        if(held==2) logPort.println("POINT_OFF_SIM");
        phase=Phase::First;held=-1;clearWindow();beeps=0;buzzer(false);logPort.println("NEXT=K1");
    }
    if(c=='v') { stream=!stream;logPort.println(stream?"STREAM_ON":"STREAM_OFF"); }
    if(c=='p' && !beeps) { MapAxes axes;Vector b;if(!sample(axes,b,true)) logPort.println("POSE_INVALID"); }
    if(c=='i') {
        for(uint8_t addr : {0x10,0x11,0x12,0x13,0x68,0x69}) {
            TwoWire &bus = addr < 0x68 ? magnetWire : imuWire;
            bus.beginTransmission(addr);
            if(!bus.endTransmission()) { logPort.print("I2C 0x");logPort.println(addr,HEX); }
        }
        logPort.println("SCAN_END");
    }
    if((c=='1'||c=='3') && held==-1) feedback(c=='1'?1:3);
}
