#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <mutex>
#include <variant>
#include <vector>

#include "Logger.hpp"

namespace debug {
    struct LogEvent {
        LogLevel level;
        std::string source;
        std::string message;
    };

    struct AudioEvent {
        enum class Action { PLAY, FINISHED, STOPPED, PREEMPTED, RESET, SHUTDOWN };
        Action action;
        int64_t speaker;
        int channel;
        float x, y, z;
        float volume;
    };

    using Payload = std::variant<LogEvent, AudioEvent>;

    struct Event {
        uint64_t id;
        int64_t timeUs;
        Payload data;
    };

    struct EventBatch {
        std::vector<Event> events;
        uint64_t cursor;
        uint64_t lost;
    };

    class EventBus {
        std::atomic<bool> enabled {false};
        std::mutex mutex;
        std::deque<Event> history;
        uint64_t sequence = 0;
        const std::chrono::steady_clock::time_point start =
            std::chrono::steady_clock::now();
    public:
        enum class Filter { ALL, LOG, AUDIO };
        static constexpr size_t CAPACITY = 1024;

        static EventBus& instance() {
            static EventBus bus;
            return bus;
        }

        void enable() {
            enabled.store(true, std::memory_order_relaxed);
        }

        bool isEnabled() const {
            return enabled.load(std::memory_order_relaxed);
        }

        void push(Payload data) {
            if (!isEnabled()) return;
            using namespace std::chrono;
            std::lock_guard<std::mutex> lock(mutex);
            auto elapsed = steady_clock::now() - start;
            history.push_back({
                ++sequence, duration_cast<microseconds>(elapsed).count(),
                std::move(data)
            });
            if (history.size() > CAPACITY) history.pop_front();
        }

        // Each reader owns its cursor. Skipped records advance it too.
        EventBatch read(uint64_t after, size_t limit, Filter filter = Filter::ALL) {
            std::lock_guard<std::mutex> lock(mutex);
            uint64_t oldest = sequence - history.size();
            EventBatch result {{}, std::min(after, sequence), 0};
            if (after < oldest) {
                result.lost = oldest - after;
                result.cursor = oldest;
            }
            while (result.cursor < sequence && result.events.size() < limit) {
                const auto& event = history[result.cursor++ - oldest];
                if (filter == Filter::ALL ||
                    (filter == Filter::LOG && std::holds_alternative<LogEvent>(event.data)) ||
                    (filter == Filter::AUDIO && std::holds_alternative<AudioEvent>(event.data))) {
                    result.events.push_back(event);
                }
            }
            return result;
        }
    };
}
