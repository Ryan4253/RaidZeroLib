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
    ++tickId_;
}

Runtime::~Runtime() {
    // Unlink from the chain of live runtimes wherever this one is, so destruction order doesn't matter.
    for (Runtime** link = &current_; *link != nullptr; link = &(*link)->previous) {
        if (*link == this) {
            *link = previous;
            break;
        }
    }
}

void Runtime::prepareToRun() noexcept {
    now_ = platform.now();
    dt_ = config.period;
    firstTickOfRun = true;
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
    firstTickOfRun = true;

    Time next = platform.now();
    while (!stopRequested) {
        tick();
        if (stopRequested) {
            break;
        }

        next += config.period;
        const Time currentTime = platform.now();
        if (currentTime > next + config.period) {
            next = currentTime;  // fell more than a period behind: skip ahead instead of bursting ticks
        }
        platform.sleepUntil(next);
    }

    running = false;
}

void Runtime::tick() {
    const Time tickStart = platform.now();
    dt_ = firstTickOfRun ? config.period : tickStart - now_;
    firstTickOfRun = false;
    now_ = tickStart;
    ++tickCount_;
    ++tickId_;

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
        // Tick times accumulate floating-point error; without a tolerance a deadline that lands exactly
        // on a tick could fire one tick late.
        if (awaiter.deadline <= now_ + au::micro(au::seconds)(1.0)) {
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
