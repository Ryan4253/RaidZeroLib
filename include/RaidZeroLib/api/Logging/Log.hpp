#pragma once
#include <cstdint>
#include <format>
#include <functional>
#include <string>
#include <string_view>
#include <utility>

#include "RaidZeroLib/ThirdParty/au/au.hpp"
#include "RaidZeroLib/api/Units/Units.hpp"

/// Lets `std::format` (and so `rz::Log`) print au quantities, e.g. `Log::info("x = {}", au::meters(1.5))` → "x = 1.5
/// m".
template <typename Unit, typename Rep>
struct std::formatter<::au::Quantity<Unit, Rep>> : ::au::QuantityFormatter<Unit, Rep, ::std::formatter> {};

namespace rz {

/**
 * @brief Logging. Messages are stamped with the runtime time and tick number they were logged in.
 */
class Log {
  public:
    Log() = delete;

    enum class Level { Debug, Info, Warn, Error };

    struct Record {
        Level level;
        Time time;           ///< start of the tick it was logged in (0 before the runtime exists)
        std::uint64_t tick;  ///< `Runtime::tickCount()` when it was logged (0 before the first tick)
        std::string_view message;
    };

    using Output = std::function<void(const Record&)>;

    template <class... Args>
    static void debug(std::format_string<Args...> format, Args&&... args) {
        log(Level::Debug, format, std::forward<Args>(args)...);
    }

    template <class... Args>
    static void info(std::format_string<Args...> format, Args&&... args) {
        log(Level::Info, format, std::forward<Args>(args)...);
    }

    template <class... Args>
    static void warn(std::format_string<Args...> format, Args&&... args) {
        log(Level::Warn, format, std::forward<Args>(args)...);
    }

    template <class... Args>
    static void error(std::format_string<Args...> format, Args&&... args) {
        log(Level::Error, format, std::forward<Args>(args)...);
    }

    /// @brief Messages below this level are dropped before they are formatted. Defaults to `Info`.
    static void setMinimumLevel(Level level) noexcept;
    [[nodiscard]] static Level minimumLevel() noexcept;

    /// @brief Where records go. Defaults to `toStdout`; pass `[](const Log::Record&) {}` to discard.
    static void setOutput(Output output);

    /// @brief The default output: prints `format(record)` to stdout.
    static void toStdout(const Record& record);

    /// @brief The standard line for a record, e.g. "[12.340s #1234] warn: message".
    [[nodiscard]] static std::string format(const Record& record);

  private:
    template <class... Args>
    static void log(Level level, std::format_string<Args...> format, Args&&... args) {
        if (level < minimumLevel()) {
            return;
        }
        write(level, std::format(format, std::forward<Args>(args)...));
    }

    /// @brief Stamps and delivers one already-formatted message.
    static void write(Level level, std::string_view message);
};

}  // namespace rz
