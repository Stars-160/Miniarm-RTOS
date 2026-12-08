
#include "message_queue.hpp"
#include "robot_comm.hpp"
#include "scheduler.hpp"
#include "serial_worker.hpp"
#include "arm_state.hpp"
#include "kinematics.hpp"
#include "calibration.hpp"

#include <iomanip>
#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <string>
#include <thread>

namespace {
    volatile std::sig_atomic_t keepRunning = 1;

    void handleSignal(int) {
        keepRunning = 0;
    }

    constexpr Kinematics::Vec3 PICKUP_TARGET = {{0.0, 100.0, 30.0}};
    constexpr Kinematics::Vec3 DROPOFF_TARGET = {{100.0, 100.0, 30.0}};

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

        double elapsed_ms =
        std::chrono::duration<double, std::milli>(end - start).count();

        std::cout << "\n[" << name << "]\n";

        if (!result.success) {
            std::cout << "IK failed: " << result.status
                      << ", residual: " << result.res_err << " mm\n";
            return false;
        }

        auto servos = calibration.jointsToServos(result.q_deg);

        std::cout << "IK successful\n";
        std::cout << "Iterations: " << result.iterations << '\n';
        std::cout << "Execution time: "
          << std::fixed << std::setprecision(3)
          << elapsed_ms << " ms\n";
        std::cout << "Residual: " << result.res_err << " mm\n";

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
}

int main(int argc, char* argv[]) {
    if (argc < 2) {
        std::cerr << "Usage: MiniarmRTOS <COM port>\n";
        std::cerr << "       MiniarmRTOS --check-targets\n";
        return 1;
    }

    const std::string port = argv[1];
    constexpr unsigned int BAUD_RATE = 115200;

    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    std::cout << "Miniarm RTOS starting...\n";

    RobotComm comm;
    ArmState armState;
    Kinematics kinematics;

    Calibration calibration;

    try {
        calibration = Calibration::load("host/calibration.json");
        std::cout << "Calibration loaded.\n";
    }
    catch (const std::exception& e) {
        std::cerr << "Failed to load calibration: " << e.what() << '\n';
        return 1;
    }

    // Offline IK and calibration test. Does not connect to or move the arm.
    if (std::string(argv[1]) == "--check-targets") {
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

        if (!checkTarget(
            "Drop-off",
            DROPOFF_TARGET,
            pickup.q_deg,
            kinematics,
            calibration
        )) {
            return 1;
        }

        return 0;
    }

    if (!comm.connect(port, BAUD_RATE)) {
        std::cerr << "Failed to connect to " << port << '\n';
        return 1;
    }

    std::cout << "Connected to Arduino on " << port << '\n';

    MessageQueue<std::string> incomingMessages;
    SerialWorker serialWorker(comm, incomingMessages);

    serialWorker.start();

    // Cooperative task scheduler.
    Scheduler scheduler;

    // Highest priority: process messages received by the worker thread.
    scheduler.addTask(
        "Process serial messages",
        1,
        std::chrono::milliseconds(10),
        [&incomingMessages]() {
            std::string message;

            while (incomingMessages.tryPop(message)) {
                std::cout << "[Arduino] " << message << '\n';
            }
        }
    );

    // Lower priority: periodic application status.
    scheduler.addTask(
        "System status",
        3,
        std::chrono::milliseconds(1000),
        []() {
            std::cout << "[Host] System running\n";
        }
    );

    std::cout << "Application running. Press Ctrl+C to stop.\n";

    // Main scheduler loop.
    while (keepRunning) {
        scheduler.run();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    // Stop the reader before closing the serial connection.
    std::cout << "\nShutting down...\n";

    serialWorker.stop();
    comm.disconnect();

    std::cout << "Shutdown complete.\n";
    return 0;
}