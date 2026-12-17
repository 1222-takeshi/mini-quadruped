#pragma once

#include <utility>
#include <vector>

inline std::vector<std::pair<int, int>> pwmWrites;
struct Adafruit_PWMServoDriver {
    explicit Adafruit_PWMServoDriver(int) {}
    bool begin() { return true; }
    void setPWMFreq(int) {}
    int setPWM(int channel, int, int counts) {
        pwmWrites.emplace_back(channel, counts);
        return 0;
    }
};
