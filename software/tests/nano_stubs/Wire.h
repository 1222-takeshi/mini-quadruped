#pragma once

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <string>

using std::isinf;
using std::isnan;
#define F(text) text
constexpr double PI = 3.14159265358979323846;

inline uint32_t clockMs = 0;
inline unsigned long millis() { return clockMs; }
inline void delay(unsigned long ms) { clockMs += ms; }

inline struct {
    std::string input, output;
    void begin(int) {}
    int available() { return input.size(); }
    int read() {
        const char byte = input.front();
        input.erase(0, 1);
        return byte;
    }
    void print(const char* text) { output += text; }
    template<class T> void print(T value) { output += std::to_string(value); }
    template<class T> void println(T value) { print(value); output += "\r\n"; }
} Serial;

inline struct {
    void begin() {}
    void beginTransmission(int) {}
    void write(int) {}
    int endTransmission(bool = true) { return 0; }
    int requestFrom(int, int) { return 0; }
    int read() { return 0; }
} Wire;
