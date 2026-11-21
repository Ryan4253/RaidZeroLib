#include "RaidZeroLib/api/Logging/Log.hpp"

#include <cstdio>
#include <string>

#include "RaidZeroLib/api/Runtime/Runtime.hpp"

namespace rz {

namespace {

Log::Output& output() {
    static Log::Output current = Log::toStdout;
    return current;
}

Log::Level& minimum() {
    static Log::Level current = Log::Level::Info;
    return current;
}

const char* levelName(Log::Level level) {
    switch (level) {
        case Log::Level::Debug:
            return "debug";
        case Log::Level::Info:
            return "info";
        case Log::Level::Warn:
            return "warn";
        case Log::Level::Error:
            return "error";
    }
    return "";
}

}  // namespace

void Log::write(Level level, std::string_view message) {
    const Runtime* runtime = Runtime::tryCurrent();
    const Record record{
        .level = level,
        .time = runtime ? runtime->now() : Time{},
        .tick = runtime ? runtime->tickCount() : 0,
        .message = message,
    };

    if (output()) {
        output()(record);
    }
}

void Log::setMinimumLevel(Level level) noexcept { minimum() = level; }

Log::Level Log::minimumLevel() noexcept { return minimum(); }

void Log::setOutput(Output newOutput) {
    output() = std::move(newOutput);  // an empty function discards, like an empty lambda
}

void Log::toStdout(const Record& record) {
    const std::string line = format(record);
    std::printf("%s\n", line.c_str());
}

std::string Log::format(const Record& record) {
    return std::format("[{:.3f}s #{}] {}: {}", record.time.in(au::Seconds{}), record.tick, levelName(record.level),
                       record.message);
}

}  // namespace rz
