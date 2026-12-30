#include <Arduino.h>
#include <ESP32Servo.h>
#include "pins.h"

#define PEN_DIS_ANGLE 40
#define PEN_UP_ANGLE 70
#define PEN_DOWN_ANGLE 90

#define XCHAN 10
#define YCHAN 9

#define YSENOFF 1100

#define XMINPWM 5
#define YMINPWM 5

#define KPXV 0.03   // X Velocity Proportional constant
#define KIXV 0.015   // X Velocity Integral constant
#define KPX 13
#define KIX 0.0
#define KDX 0.1


#define KPYV 0.06   // Y Velocity Proportional constant
#define KIYV 0.003   // Y Velocity Integral constant
#define KPY 20
#define KIY 0
#define KDY 0.1

const int pwmFreq = 60;
const int pwmResolution = 10;

Servo ps;

volatile int x;
volatile int y;

unsigned long lastVTime = 0;       // Last time X velocity was updated in us

int tx;
float xv = 0.0;                     // X elocity counts/s
float txv = 000.0;                    // X target velocity counts/s
float txvo = 000.0;
float xvei = 0.0;                   // X velcoity error integral
unsigned long lastXVEIntTime = 0;   // Last time X velcoity error was integrated in us
int ox;
unsigned long lastXEIntTIme = 0;
float xei = 0.0;
int txo = 0;
int xel = 0;


int ty;
float yv = 0.0;
float tyv = 0.0;
float tyvo = 0.0;
float yvei = 0.0;
unsigned long lastYVEIntTime = 0;
int oy;
unsigned long lastYEIntTime = 0;
float yei = 0.0;
int tyo = 0;
int yel = 0;


const int XN = 15;

float velTable[XN] = {
    0, 60, 90, 115, 150, 188, 242, 283,
    320, 400, 480, 600, 700, 850, 1000
};

float pwmTable[XN] = {
    0, 80, 90, 100, 110, 120, 130, 140,
    141, 146, 150, 155, 157, 158, 160
};

const int YN = 17;

float yVelTable[YN] = {
    0, 118, 166, 216, 268, 324, 385, 463,
    530, 620, 718, 878, 1132, 1584, 2777,
    3992, 5053
};

float yPwmTable[YN] = {
    0, 100, 110, 120, 130, 140, 150, 160,
    170, 180, 190, 200, 210, 220, 230,
    240, 250
};


long samples = 0;
float esum = 0.0;

void IRAM_ATTR xEncIsr() {
    bool val1, val2;
    val1 = (bool)(GPIO.in1.val & ((long)1 << (XEA-32)));
    val2 = (bool)(GPIO.in1.val & ((long)1 << (XEB-32)));

    if (val1 == val2)   x++;
    else if (val1 != val2) x--;
}

void IRAM_ATTR yEncIsr() {
    bool val1, val2;
    val1 = (bool)(GPIO.in1.val & ((long)1 << (YEA-32)));
    val2 = (bool)(GPIO.in1.val & ((long)1 << (YEB-32)));

    if (val1 == val2)   y--;
    else if (val1 != val2) y++;

}

void IRAM_ATTR xLimIsr() {
    x = 0;
}

void IRAM_ATTR ySenIsr() {
    y = YSENOFF;
}


void pinSetup() {
    pinMode(XDA, OUTPUT);
    pinMode(XDB, OUTPUT);
    pinMode(YDA, OUTPUT);
    pinMode(YDB, OUTPUT);

    ledcSetup(XCHAN, pwmFreq, pwmResolution);
    ledcAttachPin(XSP, XCHAN);

    ledcSetup(YCHAN, pwmFreq, pwmResolution);
    ledcAttachPin(YSP, YCHAN);

    ps.attach(SRVO);

    pinMode(XEA, INPUT_PULLDOWN);
    pinMode(XEB, INPUT_PULLDOWN);
    pinMode(YEA, INPUT);
    pinMode(YEB, INPUT);
    pinMode(XLIM, INPUT_PULLUP);
    pinMode(YSEN, INPUT);
}

void interruptSetup() {
    attachInterrupt(digitalPinToInterrupt(XEA), xEncIsr, RISING);
    attachInterrupt(digitalPinToInterrupt(XLIM), xLimIsr, FALLING);

    attachInterrupt(digitalPinToInterrupt(YEA), yEncIsr, RISING);
    attachInterrupt(digitalPinToInterrupt(YSEN), ySenIsr, RISING);
}

// true = forward
// false = backwards
void setXDir(bool dir) {
    digitalWrite(XDA, dir);
    digitalWrite(XDB, !dir);
}

// true = forward
// false = backwards
void setYDir(bool dir) {
    digitalWrite(YDA, dir);
    digitalWrite(YDB, !dir);
}

void homeX() {
    while (digitalRead(XLIM)) {
        setXDir(0);
        ledcWrite(XCHAN, 200);
        Serial.println(digitalRead(XLIM));
    }

    setXDir(1);
    ledcWrite(XCHAN, XMINPWM + 100);
    delay(300);
    ledcWrite(XCHAN, 0);
}

void homeY() {
    while (digitalRead(YSEN)) {
        Serial.printf("A Y: %d, sen: %d\n\r", y, digitalRead(YSEN));
        setYDir(0);
        ledcWrite(YCHAN, 240);
    }
    while (!digitalRead(YSEN)) {
        Serial.printf("B Y: %d, sen: %d\n\r", y, digitalRead(YSEN));
        setYDir(1);
        ledcWrite(YCHAN, 240);
    }
    y = YSENOFF;

    while (y > 200) {
        Serial.printf("C Y: %d, sen: %d\n\r", y, digitalRead(YSEN));
        setYDir(0);
        ledcWrite(YCHAN, 240); 
    }

    ledcWrite(YCHAN, 0);
}

void penDis() {
    ps.write(PEN_DIS_ANGLE);
}

void penUp() {
    ps.write(PEN_UP_ANGLE);
}

void penDown() {
    ps.write(PEN_DOWN_ANGLE);
}



struct Point {
    int x;
    int y;
};

Point shape[] = {
    {750, 2460},  // top
    {900, 2730},  // upper right
    {900, 3270},  // lower right
    {750, 3540},  // bottom
    {600, 3270},  // lower left
    {600, 2730},  // upper left
    {750, 2460}
};

const int numPoints = 7;

int idx = -1;
bool end = false;

float velocity = 300.0;   // Points per second
long startTim = 0;
float segDur = 0.0;
float progress = 0.0;
bool hold = false;

void incPoint() {

    idx++;
    int startX = shape[idx % numPoints].x;
    int startY = shape[idx % numPoints].y;
    int endX = shape[(idx+1) % numPoints].x;
    int endY = shape[(idx+1) % numPoints].y;

    int dx = abs(endX - startX);
    int dy = abs(endY - startY);

    float dist = sqrt(dx*dx + dy*dy);


    segDur = (dist/velocity) * 1000.0;
    startTim = millis();
    progress = 0.0;

    if (idx == numPoints-1) {
        end = true;
    }
}

float XvelocityToPWM(float targetV) {
    targetV = abs(targetV);

    if (targetV <= velTable[0]) return pwmTable[0];
    if (targetV >= velTable[XN-1]) return pwmTable[XN-1];

    for (int i = 0; i < XN - 1; i++) {
        float v0 = velTable[i];
        float v1 = velTable[i + 1];

        if (targetV >= v0 && targetV <= v1) {
            float ratio = (targetV - v0) / (v1 - v0);
            return pwmTable[i] + ratio * (pwmTable[i + 1] - pwmTable[i]);
        }
    }

    return pwmTable[XN-1];
}

float YvelocityToPWM(float targetV) {
    targetV = abs(targetV);

    if (targetV <= yVelTable[0]) return yPwmTable[0];
    if (targetV >= yVelTable[YN-1]) return yPwmTable[YN-1];

    for (int i = 0; i < YN - 1; i++) {
        float v0 = yVelTable[i];
        float v1 = yVelTable[i + 1];

        if (targetV >= v0 && targetV <= v1) {
            float ratio = (targetV - v0) / (v1 - v0);

            return yPwmTable[i] +
                   ratio * (yPwmTable[i + 1] - yPwmTable[i]);
        }
    }

    return yPwmTable[YN-1];
}

void updateVel() {
    long dt = micros() - lastVTime;

    if (dt < 5000) return;

    int currX = x;
    float rawxV = (1000000.0 * (currX - ox)) / dt;

    xv = 0.7 * xv + 0.3 * rawxV;
    ox = currX;

    int currY = y;
    float rawyV = (1000000.0 * (currY - oy)) / dt;

    yv = 0.7 * yv + 0.3 * rawyV;
    oy = currY;


    lastVTime = micros();

    // Serial.printf("x: %d, xv: %f\n\r", x, xv);
}

void xVelPWM() {
    float error = txv - xv;
    samples++;
    esum += abs(error);
    long dt = micros() - lastXVEIntTime;
    lastXVEIntTime = micros();

   if ((txvo > 0 && txv < 0) || (txvo < 0 && txv > 0)) {
        xvei = 0;
        txvo = txv;
    }
    xvei += (error * dt)/1000000.0;

    xvei = constrain(xvei, -2000, 2000);

    float ff = XvelocityToPWM(abs(txv));
    float pid = KPXV * error + KIXV * xvei;

    float u = (txv > 0 ? ff : -ff) + pid;

    setXDir(u > 0);
    int pwm = constrain((int)abs(u), 0, 1023);
    ledcWrite(XCHAN, pwm);

    // Serial.printf("avg: %.1f, x: %d, xv: %.1f, txv: %.1f, error: %.1f xvei: %.1f, pid: %.1f \n\r", esum/((float)samples), x, xv, txv, error, xvei, pid);
}

void yVelPWM() {
    float error = tyv - yv;
    samples++;
    esum += abs(error);

    long dt = micros() - lastYVEIntTime;
    lastYVEIntTime = micros();

    if ((tyvo > 0 && tyv < 0) || (tyvo < 0 && tyv > 0)) {
        yvei = 0;
        tyvo = tyv;
    }

    yvei += (error * dt) / 1000000.0;
    yvei = constrain(yvei, -2000, 2000);

    float ff = YvelocityToPWM(abs(tyv));
    float pid = KPYV * error + KIYV * yvei;

    float u = (tyv > 0 ? ff : -ff) + pid;

    setYDir(u > 0);
    int pwm = constrain((int)abs(u), 0, 1023);

    ledcWrite(YCHAN, pwm);

    // Serial.printf(
    //     "avg: %.1f, y: %d, yv: %.1f, tyv: %.1f, error: %.1f, yvei: %.1f, pid: %.1f, pwm: %d\n\r",
    //     esum / ((float)samples),
    //     y,
    //     yv,
    //     tyv,
    //     error,
    //     yvei,
    //     pid,
    //     pwm
    // );
}

void xPosP() {
    if (tx >= 0 && tx < 1700) {
        int error = tx - x;

        long dt = micros() - lastXEIntTIme;
        lastXEIntTIme = micros();

        if ((txo > 0 && tx < 0) || (txo < 0 && tx > 0)) {
            xei = 0;
            txo = tx;
        }

        xei += (error * dt) / 1000000.0;

        float dedt = 0.0;
        if (dt > 0) {
            dedt = 1000000.0f * (error - xel) / dt;
        }

        xel = error;

        txv = error * KPX
            + xei * KIX
            + dedt * KDX;
    }
    else {
        Serial.println("Bad X");
        txv = 0;
    }
}

void yPosP() {
    if (ty >= 0 && ty < 10000) {
        int error = ty - y;

        long dt = micros() - lastYEIntTime;
        lastYEIntTime = micros();

        if ((tyo > 0 && ty < 0) || (tyo < 0 && ty > 0)) {
            yei = 0;
            tyo = ty;
        }

        yei += (error * dt) / 1000000.0;

        float dedt = 0.0;
        if (dt > 0) {
            dedt = 1000000.0f * (error - yel) / dt;
        }

        yel = error;

        tyv = error * KPY
            + yei * KIY
            + dedt * KDY;
    }
    else {
        Serial.println("Bad Y");
        tyv = 0;
    }
}

long lastLoop;
void setup() {
    Serial.begin(115200);
    pinSetup();
    interruptSetup();
    delay(10);

    penDis();

    homeX();
    homeY();

    tx = shape[0].x;
    ty = shape[0].y;

    while (abs(tx-x) > 5 || abs(ty - y) > 20) {
        if (micros() - lastLoop > 1000) {
            updateVel();

            yPosP();
            yVelPWM();
            xPosP();
            xVelPWM();
            
            lastLoop = micros();

            // Serial.printf(
            //     "x: %d, tx: %d, xe: %d, xei: %.1f y: %d, ty: %d, ye: %d yei: %.1f idx: %d hold: %d, startTim: %ld\n\r",
            //     x, tx, tx-x, xei,
            //     y, ty, ty-y, yei,
            //     idx, hold, startTim
            // );        
        }
    }
    delay(100);
    penDown();
    delay(100);

    ox = x;
    oy = y;
    lastXVEIntTime = micros();
    lastYVEIntTime = micros();
    lastXEIntTIme = micros();
    lastYVEIntTime = micros();
    lastVTime = micros();
    lastLoop = micros();
    tx = shape[0].x;
    ty = shape[0].y;

    xei = 0.0;
    yei = 0.0;

    incPoint();
}

void loop() {
    if (!end) {
        if (micros() - lastLoop > 1000) {
            progress = ((float)(millis() - startTim))/segDur;

            

            int startX = shape[idx % numPoints].x;
            int startY = shape[idx % numPoints].y;
            int endX = shape[(idx+1) % numPoints].x;
            int endY = shape[(idx+1) % numPoints].y;

            int errorx = tx - x;
            int errory = ty - y;

            if (abs(errorx) < 20 && abs(errory) < 40) {
                tx = startX + (int)(progress * (float)(endX - startX));
                ty = startY + (int)(progress * (float)(endY - startY));
                hold = false;
            }
            else {
                hold = true;
                startTim += (micros() - lastLoop)/1000;
            }

            if (progress >= 1.0 && !hold) {
                incPoint();
            }
            updateVel();

            yPosP();
            yVelPWM();
            xPosP();
            xVelPWM();
            
            lastLoop = micros();

            Serial.printf(
                "x: %d, tx: %d, xe: %d, xei: %.1f y: %d, ty: %d, ye: %d yei: %.1f idx: %d hold: %d, startTim: %ld\n\r",
                x, tx, tx-x, xei,
                y, ty, ty-y, yei,
                idx, hold, startTim
            );
        }
        penDown();
    } 
    else {
        penDis();
        delay(1000);
        setYDir(1);
        ledcWrite(YCHAN, 250);
    }
}



