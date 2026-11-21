#include "RaidZeroLib/api/Runtime/Runtime.hpp"

#include <cassert>

namespace rz {

void TickAwaiter::await_suspend(std::coroutine_handle<> waiting) {
    handle = waiting;
    Runtime::current().enqueue(*this);
}

void SleepAwaiter::await_suspend(std::coroutine_handle<> waiting) {
    handle = waiting;
    Runtime::current().addTimer(*this);
}

Runtime::Runtime(Platform& platform, Config config)
    : platform(platform), config(config), dt_(config.period), previous(current_) {
    current_ = this;
}

Runtime::~Runtime() {
    if (current_ == this) {
        current_ = previous;
    }
}

Runtime& Runtime::current() {
    assert(current_ != nullptr && "no rz::Runtime exists");
    return *current_;
}

void Runtime::enqueue(TickAwaiter& awaiter) noexcept {
    stages[static_cast<std::size_t>(awaiter.stage)].push_back(awaiter);
}

void Runtime::addTimer(SleepAwaiter& awaiter) noexcept {
    awaiter.deadline = now_ + awaiter.duration;
    timers.push_back(awaiter);
}

void Runtime::run() {
    running = true;
    stopRequested = false;

    Duration next = platform.now();
    while (!stopRequested) {
        tick();
        if (stopRequested) {
            break;
        }

        next += config.period;
        const Duration currentTime = platform.now();
        if (currentTime > next + config.period) {
            next = currentTime;  // fell more than a period behind: skip ahead instead of bursting ticks
        }
        platform.sleepUntil(next);
    }

    running = false;
}

void Runtime::tick() {
    const Duration tickStart = platform.now();
    if (tickIndex_ > 0) {
        dt_ = tickStart - now_;
    }
    now_ = tickStart;
    ++tickIndex_;

    resumeStage(TickStage::Sensors);
    resumeExpiredTimers();
    resumeStage(TickStage::Estimates);
    resumeStage(TickStage::Commands);
}

void Runtime::resumeStage(TickStage stage) {
    auto& waiting = stages[static_cast<std::size_t>(stage)];

    // Take every current waiter; anything that waits again while they run lands in `waiting`
    // and so resumes next tick.
    corral::detail::IntrusiveList<TickAwaiter> ready(std::move(waiting));

    while (!ready.empty() && !stopRequested) {
        // Unlink before resuming: the resumed coroutine may cancel other waiters still in `ready`.
        TickAwaiter& awaiter = ready.front();
        ready.pop_front();
        lastResumed_ = awaiter.location;
        awaiter.handle.resume();
    }

    // If stopping mid-stage, the rest keep waiting.
    while (!ready.empty()) {
        TickAwaiter& awaiter = ready.front();
        waiting.push_back(awaiter);  // push_back unlinks from `ready` first
    }
}

void Runtime::resumeExpiredTimers() {
    corral::detail::IntrusiveList<SleepAwaiter> expired;
    for (auto it = timers.begin(); it != timers.end();) {
        SleepAwaiter& awaiter = *it++;  // advance first: push_back moves it out of `timers`
        if (awaiter.deadline <= now_) {
            expired.push_back(awaiter);
        }
    }

    while (!expired.empty() && !stopRequested) {
        SleepAwaiter& awaiter = expired.front();
        expired.pop_front();
        awaiter.handle.resume();
    }

    while (!expired.empty()) {
        SleepAwaiter& awaiter = expired.front();
        timers.push_back(awaiter);
    }
}

}  // namespace rz
