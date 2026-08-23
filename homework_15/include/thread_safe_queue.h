#pragma once

#include <mutex>
#include <queue>

template <typename T>
class ThreadSafeQueue {
public:
    void push(const T& value)
    {
        std::lock_guard<std::mutex> lock(mutex);
        queue.push(value);
    }

    bool try_pop(T& out)
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (queue.empty()) {
            return false;
        }

        out = queue.front();
        queue.pop();
        return true;
    }

    void clear()
    {
        std::lock_guard<std::mutex> lock(mutex);
        while (!queue.empty()) {
            queue.pop();
        }
    }

private:
    std::mutex mutex;
    std::queue<T> queue;
};
