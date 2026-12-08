
#include "message_queue.hpp"
#include "robot_comm.hpp"
#include "scheduler.hpp"
#include "serial_worker.hpp"
#include "arm_state.hpp"
#include "kinematics.hpp"
#include "calibration.hpp"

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
}

int main(int argc, char* argv[]) {
    // Require the Arduino's serial port as an argument.
    if (argc < 2) {
        std::cerr << "Usage: MiniarmRTOS <COM port>\n";
        std::cerr << "Example: MiniarmRTOS COM3\n";
        return 1;
    }

    const std::string port = argv[1];
    constexpr unsigned int BAUD_RATE = 115200;

    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    std::cout << "Miniarm RTOS starting...\n";

    // Communication and message handling.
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

    if (!comm.connect(port, BAUD_RATE)) {
        std::cerr << "Failed to connect to " << port << '\n';
        return 1;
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
