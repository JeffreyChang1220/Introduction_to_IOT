
#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>

class Motor {

private:

    byte ENA, ENB;
    byte IN1, IN2, IN3, IN4;

    bool reverseLeft;
    bool reverseRight;

public:

    Motor(byte ENA, byte ENB,
          byte IN1, byte IN2,
          byte IN3, byte IN4);

    void begin();

    void setDirection(bool left, bool right);

    void drive(int leftPWM, int rightPWM);

    void stop();
};

#endif
