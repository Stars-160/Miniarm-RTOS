
#include "serial_worker.hpp"

#include <chrono>

SerialWorker::SerialWorker(
    RobotComm& comm,
    MessageQueue<std::string>& messages
) : comm(comm), messages(messages) {
}

SerialWorker::~SerialWorker() {
    stop();
}

void SerialWorker::start() {
    if (running.exchange(true)) {
        return;
    }

    workerThread = std::thread(&SerialWorker::run, this);
}

void SerialWorker::stop() {
    running = false;

    if (workerThread.joinable()) {
        workerThread.join();
    }
}

void SerialWorker::run() {
    while (running) {
        std::string response;

        if (comm.receiveMessage(response)) {
            messages.push(response);
        } else {
            std::this_thread::sleep_for(
                std::chrono::milliseconds(1)
            );
        }
    }
}
