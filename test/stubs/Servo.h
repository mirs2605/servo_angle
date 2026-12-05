#pragma once
class Servo {
public:
    int angle = 0;
    void attach(int, int, int) {}
    void write(int value) { angle = value; }
};
