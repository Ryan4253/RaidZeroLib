#pragma once
#include <algorithm>
#include <optional>

#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/**
 * @brief A PID controller from an error to an output, e.g. `Pid<Angle, Voltage>` for a turn.
 *
 * The gains carry units, so `au::volts(12.0) / au::degrees(90.0)` is a valid proportional gain for
 * `Pid<Angle, Voltage>` and a gain with the wrong units does not compile. The derivative acts on the error, and
 * the first update after construction or `reset()` has no derivative term.
 */
template <class Error, class Output>
class Pid {
  public:
    using ProportionalGain = decltype(Output{} / Error{});
    using IntegralGain = decltype(Output{} / (Error{} * Duration{}));
    using DerivativeGain = decltype(Output{} * Duration{} / Error{});

    struct Gains {
        ProportionalGain proportional{};
        IntegralGain integral{};
        DerivativeGain derivative{};
    };

    struct Config {
        Gains gains;
        /// The integral term is kept within ±this, so it cannot wind up while the output is saturated.
        /// Zero (the default) disables the integral term.
        Output integralLimit{};
    };

    explicit Pid(Config config) : config(config) {}

    /// @brief The output for `error`, `dt` after the previous update.
    [[nodiscard]] Output update(Error error, Duration dt) {
        Output derivativeTerm{};
        if (dt > Duration{}) {
            integralTerm = std::clamp(integralTerm + config.gains.integral * error * dt, -config.integralLimit,
                                      config.integralLimit);
            if (previousError) {
                derivativeTerm = config.gains.derivative * (error - *previousError) / dt;
            }
        }
        previousError = error;
        return config.gains.proportional * error + integralTerm + derivativeTerm;
    }

    /// @brief Forgets the accumulated integral and the previous error, e.g. before a new motion.
    void reset() {
        integralTerm = Output{};
        previousError.reset();
    }

  private:
    Config config;
    Output integralTerm{};
    std::optional<Error> previousError;
};

}  // namespace rz
