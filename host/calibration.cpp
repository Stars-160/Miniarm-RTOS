#include "calibration.hpp"
#include <fstream>
#include <stdexcept>
#include <algorithm>
#include <cmath>

Calibration Calibration::load(const std::string& filepath) {
    std::ifstream file(filepath);

    if (!file.is_open()) {
        throw std::runtime_error("Failed to open calibration file!");
    }

    nlohmann::json jsonData;

    try {
        file >> jsonData;
    }

    catch (const nlohmann::json::parse_error& e) {
        throw std::runtime_error (
            std::string("Failed to parse calibration file: ") + e.what()
        );
    }

    Calibration calibration;
    calibration.data = jsonData;

    const std::array<std::string, 4> jointNames = {
        "base", "arm", "forearm", "wrist"
    };

    for (int i = 0; i < 4; i++) {
        auto jointPoints = jsonData["joints"][jointNames[i]]["points"];
        calibration.servoLimits[i] = {
            jsonData["joints"][jointNames[i]]["min"].get<double>(),
            jsonData["joints"][jointNames[i]]["max"].get<double>()
        };
        for (int j = 0; j < 5; j++) {
            double servo = jointPoints[j][0];
            double angle = jointPoints[j][1];
            calibration.points[i].push_back(std::pair<double,double>(angle, servo));
        }
        std::sort(calibration.points[i].begin(), calibration.points[i].end());
    }

    calibration.clawOpen = jsonData["claw"]["open"].get<int>();
    calibration.clawClosed = jsonData["claw"]["closed"].get<int>();

    calibration.clawLimits = {
        jsonData["claw"]["min"].get<double>(),
        jsonData["claw"]["max"].get<double>()
    };

    return calibration;
};

double Calibration::interpolate(
    const std::vector<std::pair<double, double>>& points,
    double angle
) const {
    if (points.size() < 2) {
        throw std::runtime_error("Insufficient calibration points!");
    }

    if (angle < points.front().first || angle > points.back().first) {
        throw std::out_of_range("Angle outside calibration range!");
    }

    for (size_t i = 1; i < points.size(); i++) {
        if (angle <= points[i].first) {
            double x1 = points[i - 1].first;
            double y1 = points[i - 1].second;
            double x2 = points[i].first;
            double y2 = points[i].second;

            double m = (y2 - y1) / (x2 - x1);

            return y1 + m * (angle - x1);
        }
    }

    return points.back().second;
}

int Calibration::angleToServo(const std::string& joint, double angle) const{
    const std::array<std::string, 4> jointNames = {
        "base", "arm", "forearm", "wrist"
    };

    int place = -1;
    for (int i = 0; i < 4; i++) {
        if(joint == jointNames[i]) {
            place = i;
            break;
        }
    }

    if (place == -1) {
        throw std::invalid_argument("Unknown joint: " + joint);
    }

    double servoAngle = interpolate(points[place], angle);

    if (servoLimits[place].first <= servoAngle && servoAngle <= servoLimits[place].second) {
        return static_cast<int>(std::round(servoAngle));
    } else {
        throw std::runtime_error("Servo angle outside of permitted limits");
    }
};

std::array<int, 4> Calibration::jointsToServos(
    const std::array<double, 4>& jointAngles
) const {
    return {
        angleToServo("base", jointAngles[0]),
        angleToServo("arm", jointAngles[1]),
        angleToServo("forearm", jointAngles[2]),
        angleToServo("wrist", jointAngles[3])
    };
};

int Calibration::clawToServo(bool open) const {
    int target = open ? clawOpen : clawClosed;

    if (target < clawLimits.first || target > clawLimits.second) {
        throw std::runtime_error(
            "Claw target outside permitted limits"
        );
    }

    return target;
};