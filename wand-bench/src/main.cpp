#include <Arduino.h>
#include <Wire.h>
#include <cstring>

#ifndef WAND_REAL_RANGE
#define WAND_REAL_RANGE 0
#endif

#ifndef WAND_BUTTON_ACTIVE_HIGH
#define WAND_BUTTON_ACTIVE_HIGH 0
#endif

namespace {

HardwareSerial console(PA10, PA9);
HardwareSerial rangefinder(PA3, PA2);

constexpr bool realRange = WAND_REAL_RANGE != 0;
constexpr bool buttonActiveHigh = WAND_BUTTON_ACTIVE_HIGH != 0;
constexpr uint8_t rangefinderAddress = 0x80;
constexpr uint32_t debounceMs = 25;
constexpr uint32_t redPointLimitMs = 5000;
constexpr uint32_t statusLedPin = PB8;

enum class Edge { None, Press, Release };
enum class Step { Car, Target, RedPoint };

struct Button {
    uint32_t pin;
    bool raw = false;
    bool stable = false;
    uint32_t changedAt = 0;

    void begin() const {
        pinMode(pin, buttonActiveHigh ? INPUT_PULLDOWN : INPUT_PULLUP);
    }

    Edge read(uint32_t now) {
        const bool down = digitalRead(pin) == (buttonActiveHigh ? HIGH : LOW);
        if (down != raw) {
            raw = down;
            changedAt = now;
        }
        if (raw == stable || now - changedAt < debounceMs) {
            return Edge::None;
        }
        stable = raw;
        return stable ? Edge::Press : Edge::Release;
    }
};

Button carKey{PB0};
Button targetKey{PB1};
Button redKey{PB12};
Step step = Step::Car;
bool failNextMock = false;
bool redPointOn = false;
bool redPointUncertain = false;
uint32_t redPointSince = 0;
uint32_t feedbackSince = 0;
uint8_t feedbackPulses = 0;

void feedback(bool success) {
    feedbackPulses = success ? 1 : 3;
    feedbackSince = millis();
}

void updateLed(uint32_t now) {
    const uint32_t elapsed = now - feedbackSince;
    const uint32_t period = feedbackPulses == 1 ? 400 : 200;
    const bool on = elapsed < feedbackPulses * period && elapsed % period < period / 2;
    digitalWrite(statusLedPin, on ? HIGH : LOW);
    digitalWrite(PC13, on ? LOW : HIGH);
}

uint8_t checksum(const uint8_t *bytes, size_t count) {
    uint8_t sum = 0;
    for (size_t i = 0; i < count; ++i) {
        sum += bytes[i];
    }
    return static_cast<uint8_t>(0 - sum);
}

void sendRangeCommand(uint8_t command, int parameter = -1) {
    while (rangefinder.available()) {
        rangefinder.read();
    }
    uint8_t frame[] = {rangefinderAddress, 0x06, command, 0, 0};
    size_t size = 3;
    if (parameter >= 0) {
        frame[size++] = static_cast<uint8_t>(parameter);
    }
    frame[size] = checksum(frame, size);
    rangefinder.write(frame, size + 1);
}

size_t readRangeReply(uint8_t *frame, size_t capacity, uint32_t timeoutMs) {
    const uint32_t start = millis();
    uint32_t lastByte = start;
    size_t size = 0;
    bool overflow = false;
    while (millis() - start < timeoutMs) {
        if (rangefinder.available()) {
            const uint8_t byte = rangefinder.read();
            if (size < capacity) {
                frame[size++] = byte;
            } else {
                overflow = true;
            }
            lastByte = millis();
        } else if (size && millis() - lastByte >= 15) {
            break;
        }
    }
    if (overflow || size < 4 || frame[0] != rangefinderAddress || checksum(frame, size) != 0) {
        return 0;
    }
    return size;
}

bool writeLaser(bool on) {
    if (!realRange) {
        return true;
    }
    sendRangeCommand(0x05, on ? 1 : 0);
    uint8_t reply[8];
    const size_t size = readRangeReply(reply, sizeof(reply), 150);
    return size == 5 && reply[1] == 0x06 && reply[2] == 0x85 && reply[3] == 0x01;
}

bool readDistance(char (&distance)[9], Step shot) {
    if (!realRange) {
        if (failNextMock) {
            failNextMock = false;
            console.println("ERROR MOCK_INJECTED");
            return false;
        }
        strcpy(distance, shot == Step::Car ? "001.200" : "002.400");
        return true;
    }
    sendRangeCommand(0x02);
    uint8_t reply[16];
    const size_t size = readRangeReply(reply, sizeof(reply), 1600);
    if ((size != 11 && size != 12) || reply[1] != 0x06 || reply[2] != 0x82) {
        console.println("ERROR RANGE_TIMEOUT_OR_BAD_FRAME");
        return false;
    }
    const size_t digits = size - 4;
    for (size_t i = 0; i < digits; ++i) {
        const char value = reply[3 + i];
        const bool valid = i == 3 ? value == '.' : value >= '0' && value <= '9';
        if (!valid) {
            console.print("ERROR RANGE_PAYLOAD ");
            console.write(reply + 3, digits);
            console.println();
            return false;
        }
        distance[i] = value;
    }
    distance[digits] = '\0';
    return true;
}

void scanI2c() {
    console.print("I2C");
    for (uint8_t address : {0x10, 0x11, 0x12, 0x13, 0x68, 0x69}) {
        Wire.beginTransmission(address);
        if (Wire.endTransmission() == 0) {
            console.print(" 0x");
            console.print(address, HEX);
        }
    }
    console.println(" END");
}

void stopRedPoint() {
    redPointOn = false;
    redPointUncertain = !writeLaser(false) && !writeLaser(false);
    console.println(redPointUncertain ? "ERROR LASER_OFF_UNCONFIRMED: turn off power" : "RED_OFF");
    if (redPointUncertain) {
        feedback(false);
    }
}

void startRedPoint() {
    if (step != Step::RedPoint || redPointOn || redPointUncertain) {
        return;
    }
    if (!writeLaser(true)) {
        console.println("ERROR LASER_ON_NO_ACK");
        stopRedPoint();
        feedback(false);
        return;
    }
    redPointOn = true;
    redPointSince = millis();
    console.println("RED_ON");
}

void measure(Step shot) {
    if (redPointOn || redPointUncertain || (shot == Step::Target && step != Step::Target)) {
        return;
    }
    step = shot;
    char distance[9];
    const bool ok = readDistance(distance, shot);
    feedback(ok);
    if (!ok) {
        console.println("RETRY_SAME_KEY");
        return;
    }
    console.print(shot == Step::Car ? "CAR_M=" : "TARGET_M=");
    console.println(distance);
    step = shot == Step::Car ? Step::Target : Step::RedPoint;
    console.println(step == Step::Target ? "NEXT=TARGET" : "READY_RED_BENCH");
}

void handleConsole(char command) {
    if (command == 'r') {
        if (redPointOn || redPointUncertain) {
            stopRedPoint();
        }
        step = Step::Car;
        failNextMock = false;
        console.println("NEXT=CAR");
    } else if (command == 'i' && !redPointOn) {
        scanI2c();
    } else if (!realRange) {
        switch (command) {
        case '1': measure(Step::Car); break;
        case '2': measure(Step::Target); break;
        case '3': startRedPoint(); break;
        case '0':
            if (redPointOn) {
                stopRedPoint();
            }
            break;
        case 'f': failNextMock = true; break;
        }
    }
}

}  // namespace

void setup() {
    console.begin(115200);
    for (Button *button : {&carKey, &targetKey, &redKey}) {
        button->begin();
    }
    pinMode(statusLedPin, OUTPUT);
    pinMode(PC13, OUTPUT);
    updateLed(millis());
    if (realRange) {
        rangefinder.begin(9600, SERIAL_8N1);
    }
    Wire.setSDA(PB7);
    Wire.setSCL(PB6);
    Wire.begin();
    Wire.setClock(100000);
    console.println(realRange ? "MODE=SEN0366" : "MODE=MOCK");
    if (realRange) {
        delay(250);
        stopRedPoint();
    }
    console.println("NEXT=CAR");
}

void loop() {
    const uint32_t now = millis();
    const Edge car = carKey.read(now);
    const Edge target = targetKey.read(now);
    const Edge red = redKey.read(now);
    updateLed(now);

    if (redPointOn && (red == Edge::Release || now - redPointSince >= redPointLimitMs)) {
        stopRedPoint();
    }
    if (red == Edge::Press) {
        startRedPoint();
    }
    if (car == Edge::Press) {
        measure(Step::Car);
    } else if (target == Edge::Press) {
        measure(Step::Target);
    }
    if (console.available()) {
        handleConsole(console.read());
    }
}
