
#include "kinematics.hpp"
#include "scheduler.hpp"
#include "message_queue.hpp"
#include "calibration.hpp"
#include "arm_state.hpp"

#include <iostream>
#include <string>
#include <vector>
#include <chrono>

int main() {
    int passed = 0;
    int failed = 0;

    auto check = [&](const std::string& name, bool result) {
        if (result) {
            std::cout << "[PASS] " << name << '\n';
            passed++;
        } else {
            std::cout << "[FAIL] " << name << '\n';
            failed++;
        }
    };

    // Test 1: Kinematics and inverse kinematics
    Kinematics kin;

    auto seed = kin.defaultSeed();
    auto target = kin.position(seed);
    auto result = kin.solveIK(target, seed);

    check("IK solves a reachable target", result.success);
    check("IK residual is within tolerance",
          result.res_err <= Kinematics::TOL_MM);

    // Test 2: Scheduler priority
    Scheduler scheduler;
    std::vector<int> executionOrder;

    scheduler.addTask("Low", 3, std::chrono::milliseconds(100),
                      [&]() { executionOrder.push_back(3); });

    scheduler.addTask("High", 1, std::chrono::milliseconds(100),
                      [&]() { executionOrder.push_back(1); });

    scheduler.addTask("Medium", 2, std::chrono::milliseconds(100),
                      [&]() { executionOrder.push_back(2); });

    scheduler.run();
    scheduler.run();
    scheduler.run();

    check("Scheduler executes highest priority first",
          executionOrder.size() == 3 &&
          executionOrder[0] == 1 &&
          executionOrder[1] == 2 &&
          executionOrder[2] == 3);

    // Test 3: Message queue
    MessageQueue<std::string> queue;

    queue.push("READY");
    queue.push("OK");

    std::string message1;
    std::string message2;

    bool received1 = queue.tryPop(message1);
    bool received2 = queue.tryPop(message2);

    check("Message queue preserves message order",
          received1 && received2 &&
          message1 == "READY" &&
          message2 == "OK");

    // Test 4: Calibration
    Calibration calibration = Calibration::load("host/calibration.json");

    auto servoCommands = calibration.jointsToServos({
        90.0, 90.0, 0.0, 0.0
    });

    check("Calibration converts all four joint angles",
        servoCommands[0] == 90 &&
        servoCommands[1] == 100 &&
        servoCommands[2] == 90 &&
        servoCommands[3] == 85
    );

    ArmState state;

check("Arm starts with unknown position",
    !state.isPositionKnown());

check("Arm starts stationary",
    !state.isMoving());

state.setTarget(
    {90, 100, 90, 85, 40},
    {90.0, 90.0, 0.0, 0.0}
);

    check("Arm position becomes known after command",
        state.isPositionKnown());

    check("Arm is moving after command",
        state.isMoving());

    check("Servo targets are stored correctly",
        state.getServoPositions()[1] == 100);

    check("Joint angles are stored correctly",
        state.getJointAngles()[1] == 90.0);

    state.markMovementComplete();

    check("Arm stops moving after completion",
        !state.isMoving());

    state.invalidate();

    check("Arm position becomes unknown after interruption",
        !state.isPositionKnown());

    std::cout << "\nResults: " << passed << " passed, "
              << failed << " failed.\n";

    check("Claw open calibration",
        calibration.clawToServo(true) == 40);

    check("Claw closed calibration",
        calibration.clawToServo(false) == 82);

    return failed == 0 ? 0 : 1;
}
 