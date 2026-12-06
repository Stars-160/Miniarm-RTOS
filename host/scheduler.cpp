#include "scheduler.hpp"
#include <stdexcept>

void Scheduler::addTask(std::string name, int prio, std::chrono::milliseconds per, std::function<void()> call) {
    if (prio < 1) {
        throw std::runtime_error("Priority must be greater than 0!");
    }
    if (per <= std::chrono::milliseconds(0)) {
        throw std::runtime_error("Task period must be greater than 0");
    }
    if (!call.operator bool()) {
        throw std::runtime_error("Task lacks a function to call!");
    }
    if (name == "") {
        throw std::runtime_error("Task lacks a name!");
    }

    Task tempTask;

    tempTask.name = name;
    tempTask.prio = prio;
    tempTask.per = per;
    tempTask.next_run = std::chrono::steady_clock::now();
    tempTask.call = call;

    tasks.push_back(tempTask);
};

std::chrono::microseconds Scheduler::run() {
    auto now = std::chrono::steady_clock::now();
    int place = -1;
    for (int i = 0; i < tasks.size(); i++) {
        if (now >= tasks[i].next_run) {
            if (place == -1) {
                place = i;
            } else {
                if (tasks[place].prio > tasks[i].prio) {
                    place = i;
                }
            }
        }
    }
    if (place != -1) {
        Task& tempTask = tasks[place];
        auto start = std::chrono::steady_clock::now();
        tempTask.call();
        auto end = std::chrono::steady_clock::now();
        auto executionTime = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
        tempTask.next_run = end + tempTask.per;
        return executionTime;
    }
    return std::chrono::microseconds(0);
};