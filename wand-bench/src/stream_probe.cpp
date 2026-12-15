#include "range_uart.h"
HardwareSerial pc(PA3, PA2), sensor(PA10, PA9);
Packet packet;
enum State { STOPPING, OFF, STREAM, LIGHT };
State mode=STOPPING;
uint32_t started, lastCmd, lastRx, lastGood, lastReport, pressed;
bool good=false, pending=false, ack=false;
float metres;
struct Key {
    uint32_t pin;
    bool raw,stable;
    uint32_t changed;
    bool rise(uint32_t now) {
        bool level=digitalRead(pin)==HIGH;
        if(raw!=level){raw=level;changed=now;}
        if(stable!=raw && now-changed>=30){stable=raw;return stable;}
        return false;
    }
} keys[]={{PA4},{PA5},{PA6}};
void command(State next) {
    mode=next; started=lastCmd=lastReport=lastRx=millis();
    pending=good=ack=false;
    packet.reset();
    digitalWrite(PC13,HIGH);
    if(next==STREAM) {sendRangeCommand(sensor,3); pc.println("STREAM_START");}
    else {sendRangeCommand(sensor,5,next==LIGHT);pc.println(next==LIGHT?"POINTER_REQUEST":"OFF_REQUEST");}
}
void capture(uint32_t now) {
    pending=false;
    pc.print("CAPTURE_M=");pc.print(metres,4);
    pc.print(" RX_AGE_MS=");pc.print(now-lastGood);
    pc.print(" WAIT_MS=");pc.println(now-pressed);
}
void setup(){
    pc.begin(115200);sensor.begin(9600);
    digitalWrite(PA7,HIGH);pinMode(PA7,OUTPUT);
    pinMode(PC13,OUTPUT);digitalWrite(PC13,HIGH);
    delay(350);
    for(auto &k:keys){pinMode(k.pin,INPUT_PULLUP);k.stable=k.raw=digitalRead(k.pin)==HIGH;}
    pc.println("STREAM_PROBE_V1 DEFAULT_INTERVAL AUTO_OFF_MS=30000");
    command(STOPPING);
}
void loop(){
    uint32_t now=millis();
    if(pending && now-pressed>=1000){pending=false;pc.println("CAPTURE_TIMEOUT");}
    while(sensor.available()){
        if(!packet.feed(sensor.read()))continue;
        now=millis();
        if(packet.bytes[2]==0x85){
            if(packet.bytes[3]==1 && (mode==STOPPING || mode==LIGHT)){
                ack=true;
                if(mode==STOPPING)mode=OFF;
                pc.println(mode==OFF?"RED_OFF_ACK":"POINTER_ACK");
            }else pc.println("LIGHT_ACK_UNEXPECTED");
        }else{
            pc.print("RX_CMD=");pc.print(packet.bytes[2],HEX);
            pc.print(" T_MS=");pc.print(now-started);
            pc.print(" DT_MS=");pc.print(now-lastRx);
            pc.print(" DATA=");pc.write(packet.bytes+3,packet.size-4);pc.println();
            lastRx=now;
            if(mode==STREAM && packet.bytes[2]==0x83){
                metres=packet.distance();good=metres>=0.05f && metres<=80;
                if(good){
                    lastGood=now;
                    if(pending && now-pressed<1000)capture(now);
                }
            }else if(mode==OFF || mode==LIGHT)command(STOPPING);
        }
        packet.reset();
    }
    now=millis();
    bool sample=keys[0].rise(now), pointer=keys[1].rise(now), toggle=keys[2].rise(now);
    if(toggle)command(mode==OFF?STREAM:STOPPING);
    else if(pointer && mode==STREAM)command(LIGHT);
    else if(sample && mode==STREAM){
        pressed=now;pending=true;
        if(good && now-lastGood<=300)capture(now);
    }
    now=millis();
    if((mode==STREAM || mode==LIGHT) && now-started>=30000)command(STOPPING);
    else if(mode==LIGHT && !ack && now-started>=2000)command(STOPPING);
    else if(mode==STOPPING && now-lastCmd>=1500){
        lastCmd=now;sendRangeCommand(sensor,5,0);pc.println("OFF_UNCONFIRMED_RETRY");
    }else if(mode==STREAM && now-lastReport>=1000){
        lastReport=now;pc.print("STREAM_SILENCE_MS=");pc.println(now-lastRx);
    }
    digitalWrite(PC13,mode==STREAM && good && now-lastGood<=300?LOW:HIGH);
}
