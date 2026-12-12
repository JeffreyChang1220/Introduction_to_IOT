
#include "motor.h"

Motor::Motor(byte ENA, byte ENB,
             byte IN1, byte IN2,
             byte IN3, byte IN4) {

    this->ENA = ENA;
    this->ENB = ENB;

    this->IN1 = IN1;
    this->IN2 = IN2;
    this->IN3 = IN3;
    this->IN4 = IN4;

    reverseLeft = false;
    reverseRight = false;
}

// 初始化馬達接腳
void Motor::begin() {

    pinMode(ENA, OUTPUT);
    pinMode(ENB, OUTPUT);

    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);

    stop();
}

// 設定馬達前進方向
void Motor::setDirection(bool left, bool right) {

    reverseLeft = left;
    reverseRight = right;
}

// 控制左右馬達速度
void Motor::drive(int leftPWM, int rightPWM) {

    leftPWM = constrain(leftPWM, 0, 255);
    rightPWM = constrain(rightPWM, 0, 255);

    // 左馬達
    if (leftPWM == 0) {

        analogWrite(ENA, 0);

        digitalWrite(IN1, LOW);
        digitalWrite(IN2, LOW);

    } else {

        digitalWrite(IN1, reverseLeft ? LOW : HIGH);
        digitalWrite(IN2, reverseLeft ? HIGH : LOW);

        analogWrite(ENA, leftPWM);
    }

    // 右馬達
    if (rightPWM == 0) {

        analogWrite(ENB, 0);

        digitalWrite(IN3, LOW);
        digitalWrite(IN4, LOW);

    } else {

        digitalWrite(IN3, reverseRight ? LOW : HIGH);
        digitalWrite(IN4, reverseRight ? HIGH : LOW);

        analogWrite(ENB, rightPWM);
    }
}

// 停止馬達
void Motor::stop() {

    drive(0, 0);
}
