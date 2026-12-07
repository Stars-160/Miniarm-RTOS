
#pragma once

#include "robot_comm.hpp"
#include "message_queue.hpp"

#include <atomic>
#include <string>
#include <thread>

class SerialWorker {
private:
    RobotComm& comm;
    MessageQueue<std::string>& messages;

    std::atomic<bool> running{false};
    std::thread workerThread;

    void run();

public:
    SerialWorker(
        RobotComm& comm,
        MessageQueue<std::string>& messages
    );

    ~SerialWorker();

    void start();
    void stop();
};
