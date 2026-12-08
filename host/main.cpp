
#include "message_queue.hpp"
#include "robot_comm.hpp"
#include "scheduler.hpp"
#include "serial_worker.hpp"
#include "arm_state.hpp"
#include "kinematics.hpp"
#include "calibration.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

namespace {
    volatile std::sig_atomic_t keepRunning = 1;

    constexpr unsigned int BAUD_RATE = 115200;
    constexpr int SERVO_TOLERANCE = 2;

    constexpr Kinematics::Vec3 PICKUP_TARGET = {{0.0, 100.0, 30.0}};
    constexpr Kinematics::Vec3 DROPOFF_TARGET = {{100.0, 100.0, 30.0}};

    using ServoPositions = ArmState::ServoPositions;

    enum class SequenceState {
        Monitor,
        WaitingForBlock,
        Moving,
        WaitingForFeedback,
        Complete,
        Failed
    };

    struct MoveStep {
        std::string name;
        ServoPositions servos;
        Kinematics::JointVec joints;
    };

    void handleSignal(int) {
        keepRunning = 0;
    }

    bool checkTarget(
        const char* name,
        const Kinematics::Vec3& target,
        const Kinematics::JointVec& seed,
        const Kinematics& kinematics,
        const Calibration& calibration
    ) {
        auto start = std::chrono::steady_clock::now();
        IKResult result = kinematics.solveIK(target, seed);
        auto end = std::chrono::steady_clock::now();

        double elapsed =
            std::chrono::duration<double, std::milli>(end - start).count();

        std::cout << "\n[" << name << "]\n";

        if (!result.success) {
            std::cout << "IK failed: " << result.status
                      << ", residual: " << result.res_err << " mm\n";
            return false;
        }

        auto servos = calibration.jointsToServos(result.q_deg);

        std::cout << "IK successful\n"
                  << "Iterations: " << result.iterations << '\n'
                  << "Execution time: " << std::fixed
                  << std::setprecision(3) << elapsed << " ms\n"
                  << "Residual: " << result.res_err << " mm\n";

        std::cout << "Joint angles: ";
        for (double angle : result.q_deg) {
            std::cout << angle << ' ';
        }

        std::cout << "\nServo commands: ";
        for (int servo : servos) {
            std::cout << servo << ' ';
        }

        std::cout << '\n';
        return true;
    }

    bool atTarget(
        const ServoPositions& actual,
        const ServoPositions& target
    ) {
        for (std::size_t i = 0; i < actual.size(); ++i) {
            if (std::abs(actual[i] - target[i]) > SERVO_TOLERANCE) {
                return false;
            }
        }
        return true;
    }

    bool parseAngles(const std::string& message, ServoPositions& angles) {
        if (message.rfind("ANGLES,", 0) != 0) {
            return false;
        }

        std::string values = message.substr(7);
        std::size_t start = 0;

        for (std::size_t i = 0; i < angles.size(); ++i) {
            std::size_t comma = values.find(',', start);
            std::string token = values.substr(
                start,
                comma == std::string::npos ? comma : comma - start
            );

            try {
                std::size_t used = 0;
                int value = std::stoi(token, &used);

                if (used != token.size() || value < 0 || value > 180) {
                    return false;
                }

                angles[i] = value;
            }
            catch (...) {
                return false;
            }

            if (i < angles.size() - 1 && comma == std::string::npos) {
                return false;
            }

            if (i == angles.size() - 1 && comma != std::string::npos) {
                return false;
            }

            start = comma == std::string::npos ? values.size() : comma + 1;
        }

        return true;
    }

    bool sendMove(
        RobotComm& comm,
        const MoveStep& step
    ) {
        std::string command = "MOVE";

        for (int angle : step.servos) {
            command += "," + std::to_string(angle);
        }

        std::cout << "[Host] Sending " << step.name << '\n';
        return comm.sendCommand(command);
    }

    bool makeStep(
        const std::string& name,
        const Kinematics::Vec3& target,
        const Kinematics::JointVec& seed,
        bool clawOpen,
        const Kinematics& kinematics,
        const Calibration& calibration,
        MoveStep& step
    ) {
        IKResult result = kinematics.solveIK(target, seed);

        if (!result.success) {
            std::cerr << "[Host] " << name << " IK failed: "
                      << result.status << '\n';
            return false;
        }

        auto joints = calibration.jointsToServos(result.q_deg);

        step.name = name;
        step.joints = result.q_deg;
        step.servos = {{
            joints[0],
            joints[1],
            joints[2],
            joints[3],
            calibration.clawToServo(clawOpen)
        }};

        for (int servo : step.servos) {
            if (servo < 0 || servo > 180) {
                std::cerr << "[Host] Invalid servo command.\n";
                return false;
            }
        }

        std::cout << "[Host] " << name
                  << " IK residual: " << result.res_err << " mm\n";

        return true;
    }
}

int main(int argc, char* argv[]) {
    if (argc < 2) {
        std::cerr
            << "Usage:\n"
            << "  MiniarmRTOS --check-targets\n"
            << "  MiniarmRTOS --monitor COM4\n"
            << "  MiniarmRTOS --run-sequence COM4 THRESHOLD_MM\n";
        return 1;
    }

    const std::string mode = argv[1];

    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    std::cout << "Miniarm RTOS starting...\n";

    Kinematics kinematics;
    Calibration calibration;

    try {
        calibration = Calibration::load("host/calibration.json");
        std::cout << "Calibration loaded.\n";
    }
    catch (const std::exception& e) {
        std::cerr << "Calibration error: " << e.what() << '\n';
        return 1;
    }

    if (mode == "--check-targets") {
        if (!checkTarget(
            "Pickup",
            PICKUP_TARGET,
            kinematics.defaultSeed(),
            kinematics,
            calibration
        )) {
            return 1;
        }

        IKResult pickup = kinematics.solveIK(PICKUP_TARGET);

        return checkTarget(
            "Drop-off",
            DROPOFF_TARGET,
            pickup.q_deg,
            kinematics,
            calibration
        ) ? 0 : 1;
    }

    if (mode != "--monitor" && mode != "--run-sequence") {
        std::cerr << "Unknown mode: " << mode << '\n';
        return 1;
    }

    if ((mode == "--monitor" && argc != 3) ||
        (mode == "--run-sequence" && argc != 4)) {
        std::cerr << "Invalid arguments. Check usage.\n";
        return 1;
    }

    const std::string port = argv[2];

    int threshold = 0;

    if (mode == "--run-sequence") {
        try {
            threshold = std::stoi(argv[3]);
        }
        catch (...) {
            std::cerr << "Invalid distance threshold.\n";
            return 1;
        }

        if (threshold <= 0) {
            std::cerr << "Threshold must be greater than zero.\n";
            return 1;
        }

        std::cout
            << "\nWARNING: Automatic movement is enabled.\n"
            << "Only use a threshold measured on the actual sensor.\n";
    }

    // Prepare the sequence before connecting to the hardware.
    std::array<MoveStep, 3> steps;

    if (mode == "--run-sequence") {
        IKResult pickup = kinematics.solveIK(PICKUP_TARGET);

        if (!pickup.success) {
            std::cerr << "Pickup IK failed.\n";
            return 1;
        }

        if (!makeStep(
            "Pickup position (claw open)",
            PICKUP_TARGET,
            kinematics.defaultSeed(),
            true,
            kinematics,
            calibration,
            steps[0]
        ) ||
        !makeStep(
            "Pickup position (claw closed)",
            PICKUP_TARGET,
            pickup.q_deg,
            false,
            kinematics,
            calibration,
            steps[1]
        ) ||
        !makeStep(
            "Drop-off position (claw open)",
            DROPOFF_TARGET,
            pickup.q_deg,
            true,
            kinematics,
            calibration,
            steps[2]
        )) {
            return 1;
        }

        std::cout
            << "\nNOTE: Drop-off shoulder command is near its servo limit.\n"
            << "Verify the arm's physical clearance before running.\n";
    }

    RobotComm comm;

    if (!comm.connect(port, BAUD_RATE)) {
        std::cerr << "Failed to connect to " << port << '\n';
        return 1;
    }

    std::cout << "Connected to Arduino on " << port << '\n';

    MessageQueue<std::string> incomingMessages;
    SerialWorker serialWorker(comm, incomingMessages);
    serialWorker.start();

    ArmState armState;
    Scheduler scheduler;

    SequenceState state = mode == "--monitor"
        ? SequenceState::Monitor
        : SequenceState::WaitingForBlock;

    std::size_t stepIndex = 0;
    bool ready = false;
    bool awaitingFeedback = false;
    bool readRequested = false;

    int latestDistance = -1;
    auto lastRead = std::chrono::steady_clock::now();
    auto moveStarted = lastRead;

    scheduler.addTask(
        "Process serial messages",
        1,
        std::chrono::milliseconds(10),
        [&]() {
            std::string message;

            while (incomingMessages.tryPop(message)) {
                if (message == "READY") {
                    ready = true;
                    std::cout << "[Arduino] Ready.\n";
                }
                else if (message == "ACCEPTED") {
                    std::cout << "[Arduino] Movement command accepted.\n";

                    if (state == SequenceState::Moving) {
                        state = SequenceState::WaitingForFeedback;
                        awaitingFeedback = true;
                        readRequested = false;
                        lastRead = std::chrono::steady_clock::now();
                    }
                }
                else if (message.rfind("DIST,", 0) == 0) {
                    try {
                        latestDistance = std::stoi(message.substr(5));
                    }
                    catch (...) {
                        latestDistance = -1;
                    }
                }
                else if (message.rfind("ANGLES,", 0) == 0) {
                    ServoPositions actual{};

                    if (!parseAngles(message, actual)) {
                        std::cerr << "[Arduino] Invalid ANGLES response.\n";
                        return;
                    }

                    std::cout << "[Arduino] Servo positions: ";
                    for (int angle : actual) {
                        std::cout << angle << ' ';
                    }
                    std::cout << '\n';

                    if (state == SequenceState::WaitingForFeedback &&
                        stepIndex < steps.size()) {

                        readRequested = false;

                        if (atTarget(actual, steps[stepIndex].servos)) {
                            armState.markMovementComplete();
                            std::cout << "[Host] " << steps[stepIndex].name
                                      << " reached.\n";

                            ++stepIndex;
                            awaitingFeedback = false;

                            state = stepIndex >= steps.size()
                                ? SequenceState::Complete
                                : SequenceState::Moving;
                        }
                    }
                }
                else if (message.rfind("ERR,", 0) == 0) {
                    std::cerr << "[Arduino] " << message << '\n';
                    state = SequenceState::Failed;
                    armState.invalidate();
                }
                else {
                    std::cout << "[Arduino] " << message << '\n';
                }
            }
        }
    );

    scheduler.addTask(
        "Sequence controller",
        2,
        std::chrono::milliseconds(20),
        [&]() {
            if (!ready || state == SequenceState::Monitor ||
                state == SequenceState::Complete ||
                state == SequenceState::Failed) {
                return;
            }

            auto now = std::chrono::steady_clock::now();

            if (state == SequenceState::WaitingForBlock) {
                if (latestDistance > 0 && latestDistance <= threshold) {
                    std::cout << "[Host] Block detected at "
                              << latestDistance << " mm.\n";
                    state = SequenceState::Moving;
                }
                return;
            }

            if (state == SequenceState::Moving) {
                if (stepIndex >= steps.size()) {
                    state = SequenceState::Complete;
                    return;
                }

                if (!sendMove(comm, steps[stepIndex])) {
                    std::cerr << "[Host] Failed to send movement command.\n";
                    state = SequenceState::Failed;
                    armState.invalidate();
                    return;
                }

                armState.setTarget(
                    steps[stepIndex].servos,
                    steps[stepIndex].joints
                );

                moveStarted = now;
                awaitingFeedback = true;
                state = SequenceState::WaitingForFeedback;
                return;
            }

            if (state == SequenceState::WaitingForFeedback) {
                if (now - moveStarted > std::chrono::seconds(10)) {
                    std::cerr << "[Host] Movement feedback timed out.\n";
                    state = SequenceState::Failed;
                    armState.invalidate();
                    return;
                }

                if (!readRequested &&
                    now - lastRead >= std::chrono::milliseconds(100)) {

                    if (!comm.sendCommand("READ")) {
                        std::cerr << "[Host] Failed to request servo feedback.\n";
                        state = SequenceState::Failed;
                        armState.invalidate();
                        return;
                    }

                    readRequested = true;
                    lastRead = now;
                }
            }
        }
    );

    scheduler.addTask(
        "System status",
        3,
        std::chrono::milliseconds(1000),
        [&]() {
            if (mode == "--monitor") {
                if (latestDistance > 0) {
                    std::cout << "[Sensor] Distance: "
                              << latestDistance << " mm\n";
                }
            }
            else {
                std::cout << "[Host] Sequence state: ";

                switch (state) {
                    case SequenceState::WaitingForBlock:
                        std::cout << "waiting for block";
                        break;
                    case SequenceState::Moving:
                        std::cout << "sending movement";
                        break;
                    case SequenceState::WaitingForFeedback:
                        std::cout << "checking servo feedback";
                        break;
                    case SequenceState::Complete:
                        std::cout << "complete";
                        break;
                    case SequenceState::Failed:
                        std::cout << "failed";
                        break;
                    default:
                        std::cout << "monitoring";
                        break;
                }

                std::cout << '\n';
            }
        }
    );

    std::cout << "Waiting for Arduino READY...\n";

    auto startupDeadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(5);

    while (keepRunning && !ready &&
           std::chrono::steady_clock::now() < startupDeadline) {
        scheduler.run();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    if (!ready) {
        std::cerr << "Arduino READY message not received.\n";
        serialWorker.stop();
        comm.disconnect();
        return 1;
    }

    std::cout << "Application running. Press Ctrl+C to stop.\n";

    while (keepRunning &&
           state != SequenceState::Complete &&
           state != SequenceState::Failed) {
        scheduler.run();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    if (state == SequenceState::Complete) {
        std::cout << "\n[Host] Pick-and-place sequence complete!\n";
    }
    else if (state == SequenceState::Failed) {
        std::cerr << "\n[Host] Sequence stopped due to an error.\n";
    }

    std::cout << "\nShutting down...\n";

    serialWorker.stop();
    comm.disconnect();

    std::cout << "Shutdown complete.\n";
    return state == SequenceState::Failed ? 1 : 0;
}
