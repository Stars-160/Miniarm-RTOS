#pragma once

#include <chrono>
#include <functional>
#include <string>
#include <vector>
#include <stdexcept>


struct Task {
    std::string name;                               //Task name
    int prio;                                       //Task Priority
    std::chrono::milliseconds per;                  //Task Period (Runs evey x ms)
    std::chrono::steady_clock::time_point next_run; //How long to wait until next execution
    std::function<void()> call;                     //Function to be called by the task
};

class Scheduler {
    private:
        std::vector<Task> tasks;

    public:
        void addTask(std::string name, int prio, std::chrono::milliseconds per, std::function<void()> call);
        std::chrono::microseconds run();
};