#pragma once
// F103C8 mission build reserves the last 1 KiB of its 64 KiB flash.
namespace MountSetup {
constexpr uint32_t base=0x0800fc00UL;
struct Record { WandMount fit; uint16_t crc, magic; };
constexpr unsigned limit=1024/sizeof(Record);
static_assert(sizeof(Record)==72,"unexpected calibration format");
static int nextSlot;
static uint16_t checksum(const WandMount &fit) {
    uint16_t crc=0xffff;
    const auto *p=reinterpret_cast<const uint8_t *>(&fit);
    for (unsigned i=0;i<sizeof fit;i++) {
        crc^=uint16_t(p[i])<<8;
        for(int j=0;j<8;j++) crc=uint16_t((crc<<1)^((crc&0x8000)?0x1021:0));
    }
    return crc;
}
static void load() {
    for(unsigned i=0;i<limit;i++){
        Record r;
        memcpy(&r,reinterpret_cast<const void *>(base+i*sizeof r),sizeof r);
        const auto *p=reinterpret_cast<const uint8_t *>(&r);
        bool empty=true;
        for (unsigned j=0;j<sizeof r;j++) if(p[j]!=0xff) empty=false;
        if (empty) continue;
        if (r.magic==0x574d && r.crc==checksum(r.fit)) {
            onboardMount=r.fit;
            onboardReady=true;
        } else if(r.magic!=0xffff) nextSlot=-1;
        if (nextSlot>=0) nextSlot=int(i+1);
    }
}
static bool save(const WandMount &fit){
    if (nextSlot<0 || unsigned(nextSlot)>=limit) return false;
    Record r={fit,checksum(fit),0x574d};
    uint32_t address=base+nextSlot*sizeof r;
    const auto *bytes=reinterpret_cast<const uint8_t *>(&r);
    for(unsigned i=0;i<sizeof r;i+=2)
        if (*reinterpret_cast<volatile const uint16_t *>(address+i)!=0xffff) return false;
    if (HAL_FLASH_Unlock()!=HAL_OK) return false;
    bool ok=true;
    for(unsigned i=0;i<sizeof r;i+=2){
        uint16_t word=bytes[i] | (uint16_t(bytes[i+1])<<8);
        if(HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,address+i,word)!=HAL_OK) {ok=false; break;}
    }
    HAL_FLASH_Lock();
    return ok && !memcmp(&r,reinterpret_cast<const void *>(address),sizeof r);
}
static void beep(unsigned n){
    while(n--) {
        digitalWrite(buzzerPin,LOW); delay(140);
        digitalWrite(buzzerPin,HIGH); delay(180);
    }
}
static bool pressed(int key){ return digitalRead(keys[key].pin)==keys[key].pressedLevel; }

static bool measure(WandFit::Reading &avg){
    avg={};
    delay(400);
    for(int i=0;i<10;i++) {
        delay(120);
        Vector a,m;
        if (!readSensors(a,m) || !(norm(a)>.9f && norm(a)<1.1f && norm(m)>5 && norm(m)<150)) return false;
        WandFit::V g{a.x,a.y,a.z}, b{m.x,m.y,m.z};
        if (i && (WandFit::length(WandFit::sub(avg.a,g))>.055f ||
                  WandFit::length(WandFit::sub(avg.m,b))>3.5f)) return false;
        avg.a=WandFit::add(avg.a,WandFit::mul(WandFit::sub(g,avg.a),1.f/(i+1)));
        avg.m=WandFit::add(avg.m,WandFit::mul(WandFit::sub(b,avg.m),1.f/(i+1)));
    }
    return true;
}

// Boot-only, opt-in service. No range requests and no Zigbee transmission.
static void begin(){
    load();
    terminal.println(onboardReady?"WAND_MOUNT_SAVED":"WAND_MOUNT_FACTORY");
    if(!poseOK || !pressed(2)) return;
    uint32_t since=millis();
    while(millis()-since<3000U) {
        if(!pressed(2)) return;
        delay(10);
    }
    beep(2);
    while(pressed(2)) delay(10);
    WandFit::Reading samples[8];
    for(unsigned i=0;i<8;){
        terminal.print("WAND_SETUP "); terminal.println(i+1);
        digitalWrite(PC13,LOW);
        while(!pressed(0)){
            if (pressed(2)) {beep(3); return;}
            delay(10);
        }
        delay(35);
        if(!pressed(0)) continue;
        while(pressed(0)) delay(10);
        digitalWrite(PC13,HIGH);
        if (!measure(samples[i])) {beep(3); continue;}
        ++i;
        if(i<8) beep(i==4?2:1);
    }
    WandMount candidate;
    if (!WandFit::solve(samples,candidate) || !save(candidate)) {
        terminal.println("WAND_SETUP_FAILED"); beep(3); return;
    }
    onboardMount=candidate;
    onboardReady=true;
    terminal.println("WAND_SETUP_OK"); beep(4);
}
}
