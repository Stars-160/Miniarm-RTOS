#include "kinematics.hpp"
#include "scheduler.hpp"
#include <chrono>
#include <iostream>
#include <thread>

void heartbeat() {
    std::cout << "Beat!\n";
};

void heartbeatb() {
    std::cout << "Bam!\n";
};

void heartbeatc() {
    std::cout << "Boom!\n";
};


int main() {
    Scheduler schedule;
    
    schedule.addTask("Heartbeat", 3, std::chrono::milliseconds(1000), heartbeat);
    schedule.addTask("Heartbeat", 2, std::chrono::milliseconds(1000), heartbeatb);
    schedule.addTask("Heartbeat", 1, std::chrono::milliseconds(1000), heartbeatc);

    while (true) {
        schedule.run();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}
