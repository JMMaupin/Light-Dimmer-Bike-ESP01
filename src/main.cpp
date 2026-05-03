#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <ESP8266mDNS.h>
#include <FS.h>
#include <ArduinoOTA.h>
#include <ArduinoJson.h>

#define sp Serial.print
#define spln Serial.println
#define DgW  digitalWrite
#define DgR  digitalRead
#define OutPV(Pin,Var) if(Var){digitalWrite(Pin, HIGH);}else{digitalWrite(Pin, LOW);}

#define NumLeds      1
#define InputN       1
#define AnalogIndexMax 8
#define SetEventTimer  15
#define OTAPass "OTAPass"

static const char ESPHostName[] = "PWMLight-01-4.1";

u8_t Input[InputN]  = { 0 };   // GPIO0
u8_t LedN[NumLeds]  = { 2 };   // GPIO2
bool AnalogOut[NumLeds] = { 1 };
bool LedDgVal[NumLeds];

s8_t AnalogTarget[NumLeds];
s8_t AnalogOutVal[NumLeds];
s8_t AnalogSw[AnalogIndexMax] = { 0, 10, 25, 45, 80, 100, -30, -100 };
u8_t AnalogSwIndex;
bool ChangeLongMode;
u8_t LongModeIndex;
u8_t LongMode[2];
bool PWMEndPulse;
u8_t PWMPulsesCnt;
u8_t OutAng   = 0;
u8_t MaxVal   = 100;
u8_t AnalogStepInc = 1;

u16_t InputUp[InputN];
u16_t ChModeTimer;

int   EventTimer;
u8_t  PWMTimer;
u8_t  Div10Timer;
float TMPF;
int   rssi[6];

bool APOn = false;

struct Typ_Timer {
    volatile bool Ev1ms   = false;
    volatile int  Ev10_1ms = 0, Ev10_1msT = 0;
    volatile int  Ev100_1ms = 0, Ev100_1msT = 0;
    int  Div10Event1ms = 0;
    volatile bool Ev10ms  = false;
    volatile int  Ev100_10ms = 0, Ev100_10msT = 0;
} Tmr;

#define MIntTimer \
if (++Tmr.Ev10_1msT  > 10)  { Tmr.Ev10_1msT  = 1; } \
if (++Tmr.Ev100_1msT > 100) { Tmr.Ev100_1msT = 1; } \
Tmr.Ev1ms = true; \
if (++Tmr.Div10Event1ms > 10) { \
    Tmr.Div10Event1ms = 1; Tmr.Ev10ms = true; \
    if (++Tmr.Ev100_10msT > 100) { Tmr.Ev100_10msT = 1; } \
}

void IRAM_ATTR Timer1_ISR() {
    noInterrupts();
    if (++Div10Timer > 9) { Div10Timer = 0; MIntTimer; }
    for (size_t i = 0; i < NumLeds; i++) {
        if (AnalogOut[i]) { OutPV(LedN[i], PWMTimer < AnalogOutVal[i]); }
    }
    if (++PWMTimer > 99) { PWMTimer = 0; PWMEndPulse = true; }
    interrupts();
}

ESP8266WebServer server(80);

void getLEDStateJSON();

void ServeIndexFile() {
    File f = SPIFFS.open("/index.html", "r");
    if (f) { server.streamFile(f, "text/html"); f.close(); }
    else   { server.send(200, "text/plain", "No index.html"); }
}

void ToggleLED(int Ledt) {
    if (AnalogOut[Ledt]) {
        if (LedDgVal[Ledt]) { AnalogTarget[Ledt] = 0;   LedDgVal[Ledt] = 0; }
        else                { AnalogTarget[Ledt] = 100; LedDgVal[Ledt] = 1; }
    } else {
        LedDgVal[Ledt] = !LedDgVal[Ledt];
    }
    EventTimer = SetEventTimer;
    getLEDStateJSON();
}

void getLEDStateJSON() {
    StaticJsonDocument<200> doc;
    JsonObject objLeds = doc.createNestedObject("Leds");
    for (int i = 0; i < NumLeds; i++) {
        if (!AnalogOut[i]) { objLeds[(String)i] = (LedDgVal[i] ? "On" : "Off"); }
        else               { objLeds[(String)i] = (String)AnalogTarget[i]; }
    }
    doc["RSSI"] = String(rssi[5]);
    String jsonStr;
    serializeJson(doc, jsonStr);
    server.send(200, "text/json", jsonStr);
}

void WifiApStart() {
    static const char APName[] = "AP_PWMLight-01-4.1";
    bool ok = WiFi.softAP(APName, "1234ABCD");
    sp("softAP: "); spln(ok ? "OK" : "FAIL");
    delay(300);
    sp("AP IP: "); spln(WiFi.softAPIP());
    APOn = ok;
}

void HeadLoop() {
    Tmr.Ev10_1ms = 0; Tmr.Ev100_1ms = 0; Tmr.Ev100_10ms = 0;
    if (Tmr.Ev1ms) {
        Tmr.Ev1ms = 0;
        Tmr.Ev10_1ms  = Tmr.Ev10_1msT;
        Tmr.Ev100_1ms = Tmr.Ev100_1msT;
    }
    if (Tmr.Ev10ms) {
        Tmr.Ev10ms = 0;
        Tmr.Ev100_10ms = Tmr.Ev100_10msT;
    }
    if (Tmr.Ev100_1ms == 1) {
        TMPF = 0;
        for (uint8_t i = 0; i < 4; i++) { rssi[i] = rssi[i+1]; TMPF += rssi[i]; }
        rssi[4] = WiFi.RSSI(); TMPF += rssi[4]; TMPF /= 5;
        rssi[5] = (int)TMPF;
    }
    if (Tmr.Ev100_10ms == 1) { if (EventTimer > 0) { EventTimer--; } }
}

void setup() {
    Serial.begin(115200);
    delay(300);
    spln("\nBoot...");

    WiFi.persistent(false);
    for (int i = 0; i < NumLeds; i++) { pinMode(LedN[i], OUTPUT); }
    for (int i = 0; i < InputN;  i++) { pinMode(Input[i], INPUT_PULLUP); }

    WiFi.mode(WIFI_AP);
    delay(200);
    WiFi.hostname(ESPHostName);
    WifiApStart();

    if (!SPIFFS.begin()) { spln("SPIFFS FAILED"); } else { spln("SPIFFS OK"); }

    server.on("/", ServeIndexFile);
    server.on("/ledstate",  []() { getLEDStateJSON(); });
    server.on("/ledtoggle", []() { ToggleLED(server.arg(0).toInt()); });
    server.on("/ledAnalog", []() {
        if (server.args() == 2) {
            AnalogTarget[server.arg(0).toInt()] = server.arg(1).toInt();
            server.send(200, "text/plain", "OK");
        } else { server.send(200, "text/plain", "Invalid args"); }
    });
    server.on("/restart", []() { ESP.restart(); });
    server.begin();
    spln("Server started");

    ArduinoOTA.setHostname(ESPHostName);
    ArduinoOTA.setPassword(OTAPass);
    ArduinoOTA.begin();
    spln("OTA ready");

    PWMTimer = 0; PWMEndPulse = false; Div10Timer = 0;
    for (int i = 0; i < NumLeds; i++) { AnalogOutVal[i] = 0; AnalogTarget[i] = 0; }
    LongMode[0] = 2; LongMode[1] = 4;

    timer1_attachInterrupt(Timer1_ISR);
    timer1_enable(TIM_DIV1, TIM_EDGE, TIM_LOOP);
    timer1_write(80 * 100); // 0.1ms - 100Hz PWM
    spln("Setup done");
}

void loop() {
    HeadLoop();

    if (Tmr.Ev10_1ms == 5) {
        u8_t i = 0;
        if (DgR(Input[i]) == LOW) {
            if (InputUp[i] < 500) { ++InputUp[i]; }
            if (InputUp[i] == 200) { AnalogSwIndex = 0; AnalogTarget[OutAng] = AnalogSw[AnalogSwIndex]; spln(AnalogTarget[OutAng]); }
            if (InputUp[i] == 400) {
                if (APOn) { WiFi.softAPdisconnect(true); APOn = false; AnalogTarget[OutAng] = AnalogSw[1]; spln(AnalogTarget[OutAng]); }
                else      { WifiApStart(); AnalogTarget[OutAng] = AnalogSw[3]; spln(AnalogTarget[OutAng]); }
            }
        } else {
            if (InputUp[i] > 0 && InputUp[i] < 200) {
                if      (InputUp[i] > 120) { if (++AnalogSwIndex >= AnalogIndexMax || AnalogSwIndex < 6) { AnalogSwIndex = 6; } AnalogTarget[OutAng] = AnalogSw[AnalogSwIndex]; spln(AnalogTarget[OutAng]); ChModeTimer = 300; }
                else if (InputUp[i] > 40)  { if (++AnalogSwIndex > 5) { AnalogSwIndex = 1; } AnalogTarget[OutAng] = AnalogSw[AnalogSwIndex]; spln(AnalogTarget[OutAng]); ChModeTimer = 300; }
                else                       { ChangeLongMode = true; ChModeTimer = 0; }
            }
            InputUp[i] = 0;
            if (ChangeLongMode && (AnalogSwIndex < 6 || AnalogOutVal[OutAng] == 0)) {
                ChangeLongMode = false;
                if (++LongModeIndex > 1) { LongModeIndex = 0; }
                AnalogSwIndex = LongMode[LongModeIndex];
                AnalogTarget[OutAng] = AnalogSw[AnalogSwIndex];
                spln(AnalogTarget[OutAng]);
            }
            if (ChModeTimer > 0) { ChModeTimer--; if (ChModeTimer == 1) { LongMode[LongModeIndex] = AnalogSwIndex; } }
        }
    }

    server.handleClient();
    ArduinoOTA.handle();

    if (Tmr.Ev10_1ms == 6) {
        if      (AnalogTarget[OutAng] == 0) { if (AnalogOutVal[OutAng] >= AnalogStepInc)             { AnalogOutVal[OutAng] -= AnalogStepInc; } }
        else if (AnalogTarget[OutAng] > 0)  {
            if (abs(AnalogOutVal[OutAng] - AnalogTarget[OutAng]) >= AnalogStepInc) {
                if (AnalogOutVal[OutAng] + AnalogStepInc <= AnalogTarget[OutAng]) { AnalogOutVal[OutAng] += AnalogStepInc; }
                if (AnalogOutVal[OutAng] - AnalogStepInc >= AnalogTarget[OutAng]) { AnalogOutVal[OutAng] -= AnalogStepInc; }
            }
        }
    }

    if (PWMEndPulse && (AnalogTarget[OutAng] < 0)) {
        PWMEndPulse = false;
        if (++PWMPulsesCnt > 5) { PWMPulsesCnt = 0; }
        AnalogOutVal[OutAng] = (PWMPulsesCnt > 1) ? (-AnalogTarget[OutAng]) : 0;
    }

    for (size_t i = 0; i < NumLeds; i++) {
        if (!AnalogOut[i]) { OutPV(LedN[i], LedDgVal[i]); }
    }
}
