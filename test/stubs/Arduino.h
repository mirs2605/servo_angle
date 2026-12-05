#pragma once
#include <cstdint>
#include <string>
#include <deque>
constexpr int A0 = 14, OUTPUT = 1, LOW = 0;
constexpr float PI = 3.14159265358979323846f;
inline unsigned long fake_now = 0;
inline int fake_adc = 1023, fake_pwm = 0;
template<typename T> inline T constrain(T value, T low, T high) { return value < low ? low : (value > high ? high : value); }
inline unsigned long millis() { return fake_now; }
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int analogRead(int) { return fake_adc; }
inline void analogWrite(int pin, int value) { if (pin == 5) fake_pwm = value; }
struct FakeSerial {
    std::deque<char> input;
    int space = 63, lines = 0;
    int motor_lines = 0;
    std::string pending, last_motor_line;
    void begin(int) {}
    int available() { return input.size(); }
    int read() { char c = input.front(); input.pop_front(); return c; }
    int availableForWrite() { return space; }
    void print(const char *value) { pending += value; }
    template<typename T> void print(T value) { pending += std::to_string(value); }
    void print(float, int) {}
    void println(float, int) { ++lines; pending.clear(); }
    void println(int value) {
        pending += std::to_string(value);
        if (pending.rfind("P,", 0) == 0) {
            last_motor_line = pending;
            ++motor_lines;
        } else if (pending.rfind("S,", 0) != 0) {
            ++lines;
        }
        pending.clear();
    }
};
inline FakeSerial Serial;
