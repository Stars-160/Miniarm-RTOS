#pragma once

#include <array>
#include <string>
#include <nlohmann/json.hpp>
#include <vector>
#include <utility>

struct ServoTargets {
    // Commands in physical servo order: S1, S2, S3, S4, S5
    std::array<int, 5> values{};
};

class Calibration {
    private:
    nlohmann::json data;
    double interpolate(
        const std::vector<std::pair<double, double>>& points,
        double angle
    ) const;
    std::array<std::vector<std::pair<double, double>>, 4> points;
    std::array<std::pair<double, double>, 4> servoLimits;
    int clawOpen;
    int clawClosed;
    std::pair<double, double> clawLimits;

    public:
    static Calibration load(const std::string& filepath);
    int angleToServo(const std::string& joint, double angle) const;
    std::array<int, 4> jointsToServos(
        const std::array<double, 4>& jointAngles
    ) const;
    int clawToServo(bool open) const;
};