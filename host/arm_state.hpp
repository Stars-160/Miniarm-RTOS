
#pragma once

#include <array>

class ArmState {
public:
    // Order: base, arm, forearm, wrist, claw
    using ServoPositions = std::array<int, 5>;

    // Order: base, arm, forearm, wrist
    using JointAngles = std::array<double, 4>;

    ArmState() = default;

    // Record a newly accepted movement command.
    void setTarget(
        const ServoPositions& servos,
        const JointAngles& joints
    ) {
        servoPositions = servos;
        jointAngles = joints;
        positionKnown = true;
        moving = true;
    }

    // Mark the commanded movement as complete.
    void markMovementComplete() {
        moving = false;
    }

    // Invalidate our estimate if communication is interrupted.
    void invalidate() {
        positionKnown = false;
        moving = false;
    }

    bool isPositionKnown() const {
        return positionKnown;
    }

    bool isMoving() const {
        return moving;
    }

    const ServoPositions& getServoPositions() const {
        return servoPositions;
    }

    const JointAngles& getJointAngles() const {
        return jointAngles;
    }

private:
    ServoPositions servoPositions{};
    JointAngles jointAngles{};

    bool positionKnown = false;
    bool moving = false;
};
