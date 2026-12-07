
#pragma once

#include <queue>
#include <mutex>
#include <condition_variable>

template <typename T>
class MessageQueue {
private:
    std::queue<T> messages;
    std::mutex mutex;
    std::condition_variable condition;
    bool closed = false;

public:
    void push(const T& message) {
        {
            std::lock_guard<std::mutex> lock(mutex);

            if (closed) {
                return;
            }

            messages.push(message);
        }

        condition.notify_one();
    }

    bool tryPop(T& message) {
        std::lock_guard<std::mutex> lock(mutex);

        if (messages.empty()) {
            return false;
        }

        message = messages.front();
        messages.pop();
        return true;
    }

    bool waitPop(T& message) {
        std::unique_lock<std::mutex> lock(mutex);

        condition.wait(lock, [this] {
            return !messages.empty() || closed;
        });

        if (messages.empty()) {
            return false;
        }

        message = messages.front();
        messages.pop();
        return true;
    }

    void close() {
        {
            std::lock_guard<std::mutex> lock(mutex);
            closed = true;
        }

        condition.notify_all();
    }
};
