#pragma once
// Included by single_keys.cpp after the shared shot and UART output routines.
enum class Mode { Stopping, Off, Stream, Pointer };
Mode mode=Mode::Stopping;

constexpr uint32_t averageMs=550, waitMs=15000, autoOffMs=60000;
uint32_t modeAt,lastPose;
bool aim=false,ack=false;
bool preparing=false;
uint32_t requestedAt=0, quietAt=0;
constexpr uint32_t quietMs=100, prepareLimitMs=3000;
unsigned failures=0,nRange=0,nPose=0;
float total=0;
Vector sum{};
void showProgress(uint32_t now){
    bool lit=(preparing || mode==Mode::Stream) ? (now-modeAt)%200<100 :
        count==2 || (count==1 && (now-firstShotTime)%1000<500);
    digitalWrite(PC13,lit?LOW:HIGH);
}
void switchMode(Mode next){
    mode=next;modeAt=commandTime=millis();ack=false;rx.reset();
    if(next==Mode::Stream){
        lastPose=modeAt-100;nRange=nPose=0;total=0;sum={};
        sendRangeCommand(laser,3);terminal.println("STREAM_START");
    }else{
        sendRangeCommand(laser,5,next==Mode::Pointer);
        terminal.println(next==Mode::Pointer?"POINTER_REQUEST":"OFF_REQUEST");
    }
}
void collectPose(){
    lastPose=millis();
    Vector v;
    if(readBeam(v,false,terminal,nullptr,true)){
        failures=0;
        sum.x+=v.x;sum.y+=v.y;sum.z+=v.z;++nPose;
    }else if(++failures>=5){poseOK=false;failures=0;}
}
void finishBurst(){
    terminal.print("SHOT_TOTAL_MS=");terminal.println(millis()-requestedAt);
    terminal.print("BURST_MS=");terminal.print(millis()-modeAt);
    terminal.print(" RANGES=");terminal.print(nRange);
    terminal.print(" POSES=");terminal.println(nPose);
    float len=norm(sum);
    if(!nRange)reject("RANGE_TIMEOUT");
    else if(!nPose || !(len>0.00001f))reject("NO_POSE_DATA");
    else{
        candidate={total/nRange,scale(sum,1.0f/len)};
        shotError=nullptr;finishShot();
    }
    switchMode(aim?Mode::Pointer:Mode::Stopping);
}
void receiveStream(){
    while(laser.available()){
        if(!rx.feed(laser.read()))continue;
        if(rx.bytes[2]==0x85 && rx.bytes[3]==1){
            if(mode==Mode::Stopping || mode==Mode::Off){
                mode=Mode::Off;quietAt=millis();terminal.println("RED_OFF_ACK");
            }
            else if(mode==Mode::Pointer){ack=true;terminal.println("POINTER_ACK");}
        }else if(rx.bytes[2]==0x83){
            terminal.print(mode==Mode::Stream?"STREAM_DATA ":"STREAM_LATE ");
            terminal.write(rx.bytes+3,rx.size-4);terminal.println();
            if(mode==Mode::Stream){
                float m=rx.distance();
                if(m>=0.05f && m<=80){total+=m;++nRange;}
            }else if(mode==Mode::Off)switchMode(Mode::Stopping);
        }
        rx.reset();
    }
}
void resetPoints(int key){
    if(key && !count){reject("NEED_FIRST_POINT");return;}
    count=key;shots[1]={};if(!key)shots[0]={};
    preparing=false;aim=false;firstShotTime=millis();
    if(mode!=Mode::Off && mode!=Mode::Stopping)switchMode(Mode::Stopping);
    terminal.println(key?"FIRST_KEPT NEXT=K2":"NEW_ROUND NEXT=K1");cue(2);
}
void buttons(){
    uint32_t now=millis();
    for(int i=0;i<3;i++){
        int edge=keys[i].poll(now);
        if(i==2){
            if(edge==1){
                if(preparing){
                    preparing=aim=false;terminal.println("CANCEL");
                    if(mode==Mode::Pointer)switchMode(Mode::Stopping);
                    continue;
                }
                aim=!aim;
                if(mode==Mode::Stream && !aim){terminal.println("CANCEL");switchMode(Mode::Stopping);}
                else if(mode!=Mode::Stream && mode!=Mode::Stopping)switchMode(aim?Mode::Pointer:Mode::Stopping);
            }
            continue;
        }
        auto &hold=holds[i];
        if(edge==1){hold.started=now;hold.handled=false;}
        if((keys[i].down || edge==-1) && !hold.handled && now-hold.started>=longPressMs){
            hold.handled=true;resetPoints(i);
        }else if(edge==-1 && !hold.handled){
            terminal.println(i?"K2 UP":"K1 UP");
            if(unsigned(i)!=count)reject("KEY_ORDER");

            else if(mode==Mode::Stopping)reject("WAIT_OFF_ACK");
            else if(preparing || mode==Mode::Stream)terminal.println("BUSY");
            else {
                requestedAt=millis();
                if(mode==Mode::Off && requestedAt-quietAt>=quietMs)switchMode(Mode::Stream);
                else {
                    preparing=true;
                    terminal.println("PREPARE_RANGE");
                }
            }
        }
    }
}
void setup(){
    terminal.begin(115200);laser.begin(9600);pairPort.begin(9600);
    digitalWrite(buzzerPin,HIGH);pinMode(buzzerPin,OUTPUT);digitalWrite(buzzerPin,HIGH);
    pinMode(PC13,OUTPUT);digitalWrite(PC13,HIGH);
    for(auto &k:keys)pinMode(k.pin,INPUT_PULLUP);
    Wire.setSDA(PB7);Wire.setSCL(PB6);Wire.begin();Wire.setClock(100000);
    delay(350);
    terminal.println("STREAM_PAIR_V4 OFF_ACK_GAP_MS=100 AVG_MS=550 WAIT_MS=15000 AUTO_OFF_MS=60000");
    switchMode(Mode::Stopping);
    poseOK=beginPose(&terminal);poseRetryAt=millis();
    terminal.println(poseOK?"POSE_INIT_OK":"POSE_INIT_FAILED");
    for(auto &k:keys)if(digitalRead(k.pin)==HIGH)k.waitRelease=k.raw=true;
    terminal.println("NEXT=K1");
}

void loop(){
    tickSound(millis());receiveStream();buttons();
    uint32_t now=millis();
    // ON and OFF use indistinguishable ACKs. Wait for ON before requesting OFF.
    if(preparing){
        if(now-requestedAt>=prepareLimitMs){
            preparing=false;reject("PREPARE_TIMEOUT");
        }else if(mode==Mode::Pointer && ack){
            switchMode(Mode::Stopping);
        }else if(mode==Mode::Off && now-quietAt>=quietMs){
            preparing=false;
            terminal.print("OFF_GAP_MS=");terminal.println(now-quietAt);
            switchMode(Mode::Stream);
        }
    }else if(mode==Mode::Off && aim)switchMode(Mode::Pointer);
    now=millis();
    if(mode==Mode::Stream){
        if(poseOK && now-lastPose>=100)collectPose();
        now=millis();
        if((nRange && nPose && now-modeAt>=averageMs) || now-modeAt>=waitMs)finishBurst();
    }
    now=millis();
    if(mode==Mode::Stopping && now-commandTime>=1500){
        commandTime=now;sendRangeCommand(laser,5,0);terminal.println("OFF_UNCONFIRMED_RETRY");
    }
    if(mode==Mode::Pointer){
        if(now-modeAt>=autoOffMs){aim=false;switchMode(Mode::Stopping);}
        else if(!ack && now-commandTime>=1500){
            commandTime=now;sendRangeCommand(laser,5,1);terminal.println("POINTER_RETRY");
        }
    }
    if(!poseOK && millis()-poseRetryAt>=3000){
        poseOK=beginPose(&terminal);poseRetryAt=millis();
        terminal.println(poseOK?"POSE_RECOVERED":"POSE_RETRY_FAILED");
    }
    showProgress(millis());
}
