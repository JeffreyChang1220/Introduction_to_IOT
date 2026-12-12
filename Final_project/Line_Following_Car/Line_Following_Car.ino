
#include "motor.h"
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ========================================
// 1. LCD1602 液晶顯示器
// ========================================

LiquidCrystal_I2C lcd(0x27, 16, 2);

// ========================================
// 2. 馬達接腳及方向設定
// ========================================

Motor motor(6, 5, 10, 9, 7, 8);

const bool REVERSE_LEFT  = true;
const bool REVERSE_RIGHT = true;


const int BASE_SPEED = 140;
const int MAX_SPEED = 200;

const int LEFT_TRIM  = 0;
const int RIGHT_TRIM = 0;




// ========================================
// 3. 五路循跡感測器
// ========================================

// 由最左側排列至最右側
const byte IR_PINS[5] = {
    A0, 13, 12, 11, A1
};

// 感測器的位置權重
const int WEIGHTS[5] = {
    -2, -1, 0, 1, 2
};

// 黑色輸出 LOW
const bool BLACK_IS_LOW = true;

bool black[5];

int blackCount = 0;

float error = 0.0;
float lastError = 0.0;

// 記錄最後一次偵測到黑線的時間
unsigned long lastLineTime = 0;

bool hasSeenLine = false;

// 允許短暫失去黑線的時間
const unsigned long LOST_TIMEOUT = 600;

// 失去黑線時的修正速度
const int RECOVERY_SPEED = 170;

// ========================================
// 4. 超音波感測器
// ========================================

const byte TRIG_PIN = 2;
const byte ECHO_PIN = 3;

const float STOP_DISTANCE = 15.0;
const float RESUME_DISTANCE = 20.0;

float distance = -1.0;

bool obstacleDetected = true;

byte clearCount = 0;

const byte CLEAR_REQUIRED = 3;

// ========================================
// 5. 時間及狀態變數
// ========================================

unsigned long lastMeasureTime = 0;
unsigned long lastDisplayTime = 0;

const unsigned long MEASURE_INTERVAL = 60;
const unsigned long DISPLAY_INTERVAL = 250;

const char* carStatus = "STARTING";

int leftPWM = 0;
int rightPWM = 0;

// ========================================
// 6. 讀取五路循跡感測器
// ========================================

void readSensors() {

    blackCount = 0;

    int weightedSum = 0;

    for (byte i = 0; i < 5; i++) {

        int value = digitalRead(IR_PINS[i]);

        if (BLACK_IS_LOW) {

            black[i] = (value == LOW);

        } else {

            black[i] = (value == HIGH);
        }

        if (black[i]) {

            weightedSum += WEIGHTS[i];

            blackCount++;
        }
    }

    // 計算黑線的平均位置
    if (blackCount > 0) {

        error = (float)weightedSum / blackCount;
    }
}

// ========================================
// 7. 超音波距離量測
// ========================================

float getDistance() {

    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);

    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);

    digitalWrite(TRIG_PIN, LOW);

    unsigned long duration =
        pulseIn(ECHO_PIN, HIGH, 15000UL);

    if (duration == 0) {

        return -1.0;
    }

    return duration * 0.0343 / 2.0;
}

// ========================================
// 8. 障礙物判斷
// ========================================

void updateObstacle() {

    distance = getDistance();

    // 前方有障礙物
    if (distance >= 0 &&
        distance <= STOP_DISTANCE) {

        obstacleDetected = true;
        clearCount = 0;

    }

    // 前方距離足夠或沒有回波
    else if (distance >= RESUME_DISTANCE ||
             distance < 0) {

        if (clearCount < CLEAR_REQUIRED) {

            clearCount++;
        }

        if (clearCount >= CLEAR_REQUIRED) {

            obstacleDetected = false;
        }

    } else {

        clearCount = 0;
    }
}

// ========================================
// 9. 馬達控制
// ========================================


void moveCar(int left, int right, const char* status) {

    static unsigned long leftStart = 0;
    static unsigned long rightStart = 0;
    static bool leftRunning = false;
    static bool rightRunning = false;

    unsigned long now = millis();

    if (left > 0) left += LEFT_TRIM;
    if (right > 0) right += RIGHT_TRIM;

    left = constrain(left, 0, MAX_SPEED);
    right = constrain(right, 0, MAX_SPEED);

    // 左輪啟動增強
    if (left > 0) {
        if (!leftRunning) {
            leftStart = now;
            leftRunning = true;
        }

        if (now - leftStart < 80) {
            left = max(left, 200);
        }
    } else {
        leftRunning = false;
    }

    // 右輪啟動增強
    if (right > 0) {
        if (!rightRunning) {
            rightStart = now;
            rightRunning = true;
        }

        if (now - rightStart < 80) {
            right = max(right, 200);
        }
    } else {
        rightRunning = false;
    }

    leftPWM = left;
    rightPWM = right;

    motor.drive(leftPWM, rightPWM);

    carStatus = status;
}

// ========================================
// 10. 五路循跡比例控制
// ========================================


void lineFollowing() {

    unsigned long now = millis();

    if (blackCount > 0) {

        hasSeenLine = true;
        lastLineTime = now;

        if (abs(error) > 0.1) {
            lastError = error;
        }

        float e = abs(error);

        int base;
        float kp;

        // 直線：避免左右晃動
        if (e <= 0.5) {
            base = 140;
            kp = 20.0;
        }

        // 小幅偏移：平穩修正
        else if (e <= 1.0) {
            base = 130;
            kp = 35.0;
        }

        // 大幅偏移：加強轉向
        else {
            base = 110;
            kp = 65.0;
        }

        int correction = round(kp * error);

        int pwmL = base + correction;
        int pwmR = base - correction;

        if (error < -0.1) {
            moveCar(pwmL, pwmR, "TURN LEFT");
        }
        else if (error > 0.1) {
            moveCar(pwmL, pwmR, "TURN RIGHT");
        }
        else {
            moveCar(pwmL, pwmR, "FORWARD");
        }

        return;
    }

    // 失去黑線時，朝最後的偏移方向搜尋
    if (hasSeenLine &&
        now - lastLineTime < LOST_TIMEOUT) {

        if (lastError < -0.1) {
            moveCar(0, RECOVERY_SPEED, "RECOVER LEFT");
        }
        else if (lastError > 0.1) {
            moveCar(RECOVERY_SPEED, 0, "RECOVER RIGHT");
        }
        else {
            moveCar(0, 0, "LINE LOST");
        }
    }
    else {
        moveCar(0, 0, "LINE LOST");

        hasSeenLine = false;
        lastError = 0.0;
    }
}


// ========================================
// 11. LCD 顯示
// ========================================

void updateLCD() {

    lcd.setCursor(0, 0);

    lcd.print("                ");

    lcd.setCursor(0, 0);

    lcd.print("Dist: ");

    if (distance < 0) {

        lcd.print("No echo");

    } else {

        lcd.print(distance, 1);
        lcd.print(" cm");
    }

    lcd.setCursor(0, 1);

    lcd.print("                ");

    lcd.setCursor(0, 1);

    lcd.print(carStatus);
}

// ========================================
// 12. 序列埠監控
// ========================================

void updateSerial() {

    Serial.print("Distance: ");

    if (distance < 0) {

        Serial.print("No echo");

    } else {

        Serial.print(distance, 1);
        Serial.print(" cm");
    }

    // 1 代表偵測到黑線
    // 0 代表沒有偵測到黑線
    Serial.print(" | Sensors: ");

    for (byte i = 0; i < 5; i++) {

        Serial.print(black[i] ? 1 : 0);
    }

    Serial.print(" | Count: ");
    Serial.print(blackCount);

    Serial.print(" | Error: ");

    if (blackCount > 0) {

        Serial.print(error, 2);

    } else {

        Serial.print("N/A");
    }

    Serial.print(" | L PWM: ");
    Serial.print(leftPWM);

    Serial.print(" | R PWM: ");
    Serial.print(rightPWM);

    Serial.print(" | Status: ");
    Serial.println(carStatus);
}

// ========================================
// 13. 初始化
// ========================================

void setup() {

    Serial.begin(115200);

    // 初始化馬達
    motor.begin();

    motor.setDirection(REVERSE_LEFT,
                       REVERSE_RIGHT);

    motor.stop();

    // 初始化五路循跡感測器
    for (byte i = 0; i < 5; i++) {

        pinMode(IR_PINS[i], INPUT);
    }

    // 初始化超音波感測器
    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);

    digitalWrite(TRIG_PIN, LOW);

    // 初始化 LCD
    lcd.init();
    lcd.backlight();

    lcd.setCursor(0, 0);
    lcd.print("Smart Line Car");

    lcd.setCursor(0, 1);
    lcd.print("Starting...");

    delay(1000);

    lcd.clear();

    // 啟動前確認障礙物
    for (byte i = 0; i < CLEAR_REQUIRED; i++) {

        updateObstacle();

        delay(60);
    }

    lastMeasureTime = millis();

    Serial.println("System Ready");
}

// ========================================
// 14. 主程式
// ========================================

void loop() {

    unsigned long now = millis();

    // 定期量測超音波距離
    if (now - lastMeasureTime
        >= MEASURE_INTERVAL) {

        lastMeasureTime = now;

        updateObstacle();
    }

    // 持續讀取五路循跡感測器
    readSensors();

    // 障礙物偵測優先
    if (obstacleDetected) {

        moveCar(0, 0, "OBSTACLE STOP");

        // 避免障礙物移除後使用過期的循跡資訊
        hasSeenLine = false;

    } else {

        lineFollowing();
    }

    // 定期更新 LCD 與序列埠
    if (now - lastDisplayTime
        >= DISPLAY_INTERVAL) {

        lastDisplayTime = now;

        updateLCD();
        updateSerial();
    }
}
