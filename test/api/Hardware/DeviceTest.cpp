#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <vector>

#include "RaidZeroLib/api/Hardware/Device.hpp"
#include "RaidZeroLib/api/Hardware/Sensor.hpp"
#include "RaidZeroLib/api/Logging/Log.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Simulation/Runtime/SimulationPlatform.hpp"

namespace {

/// A device whose hardware read result is controlled by the test.
class FakeDevice final : public rz::Device, public rz::Sensor<double> {
  public:
    explicit FakeDevice(std::uint8_t port) : Device(port, "FakeDevice") {}

    bool hardwarePresent = true;
    double hardwareValue = 0;
    int polls = 0;
    int configurations = 0;

    [[nodiscard]] bool connected() const override { return deviceConnected(); }

  protected:
    [[nodiscard]] double raw() const override { return cached; }
    [[nodiscard]] std::uint32_t epoch() const override { return deviceEpoch(); }

  private:
    bool poll() override {
        ++polls;
        if (!hardwarePresent) {
            return false;
        }
        cached = hardwareValue;
        return true;
    }
    void onConnect() override { ++configurations; }

    double cached = 0;
};

class DeviceTest : public ::testing::Test {
  protected:
    void SetUp() override {
        rz::Log::setOutput([this](const rz::Log::Record& record) { messages.emplace_back(record.message); });
    }
    void TearDown() override { rz::Log::setOutput(rz::Log::toStdout); }

    /// Runs every device alongside `script` until the script finishes.
    template <class Script>
    void runWith(Script script) {
        auto both = [&]() -> rz::Task<> { co_await rz::anyOf(rz::Component::runAll(), script()); };
        runtime.run(both());
    }

    rz::SimulationPlatform platform;
    rz::Runtime runtime{platform};
    std::vector<std::string> messages;
};

}  // namespace

TEST_F(DeviceTest, PollsOncePerTickWhetherOrNotAnythingReads) {
    FakeDevice device{1};
    runWith([&]() -> rz::Task<> {
        co_await rz::estimatorsUpdated();
        (void)device.get();
        (void)device.get();
        (void)device.connected();
        const int pollsAfterFirstTick = device.polls;
        co_await rz::estimatorsUpdated();
        co_await rz::estimatorsUpdated();  // nothing reads in these two ticks
        EXPECT_EQ(device.polls, pollsAfterFirstTick + 2);
    });
}

TEST_F(DeviceTest, ConfiguresOnConnectAndAfterEveryReconnect) {
    FakeDevice device{1};
    runWith([&]() -> rz::Task<> {
        co_await rz::estimatorsUpdated();
        EXPECT_TRUE(device.connected());
        EXPECT_EQ(device.configurations, 1);
        EXPECT_EQ(device.deviceEpoch(), 1u);

        device.hardwarePresent = false;
        co_await rz::estimatorsUpdated();
        EXPECT_FALSE(device.connected());

        device.hardwarePresent = true;
        co_await rz::estimatorsUpdated();
        EXPECT_TRUE(device.connected());
        EXPECT_EQ(device.configurations, 2);
        EXPECT_EQ(device.deviceEpoch(), 2u);
    });
    EXPECT_EQ(messages,
              (std::vector<std::string>{"FakeDevice on port 1 disconnected", "FakeDevice on port 1 reconnected"}));
}

TEST_F(DeviceTest, KeepsLastGoodValueWhileDisconnected) {
    FakeDevice device{1};
    runWith([&]() -> rz::Task<> {
        device.hardwareValue = 7;
        co_await rz::estimatorsUpdated();
        EXPECT_EQ(device.get(), 7);

        device.hardwarePresent = false;
        device.hardwareValue = 1000;
        co_await rz::estimatorsUpdated();
        EXPECT_EQ(device.get(), 7);
    });
}

TEST_F(DeviceTest, MissingAtStartupIsReportedOnce) {
    FakeDevice device{3};
    device.hardwarePresent = false;
    runWith([&]() -> rz::Task<> {
        for (int i = 0; i < 3; ++i) {
            co_await rz::estimatorsUpdated();
            (void)device.connected();
        }
    });
    EXPECT_EQ(messages, (std::vector<std::string>{"FakeDevice on port 3 not detected"}));
}

TEST_F(DeviceTest, ValidatePortsRejectsDuplicates) {
    FakeDevice a{1};
    FakeDevice b{2};
    EXPECT_NO_THROW(rz::Device::validatePorts());
    {
        FakeDevice duplicate{1};
        EXPECT_THROW(rz::Device::validatePorts(), std::runtime_error);
    }
    EXPECT_NO_THROW(rz::Device::validatePorts());  // destroyed devices unregister
}

TEST(DeviceLifetimeTest, NoStaleReadingsAcrossRuntimes) {
    FakeDevice device{4};  // outlives both runtimes, like a global
    {
        rz::SimulationPlatform platform;
        rz::Runtime runtime{platform};
        device.hardwareValue = 1;
        auto task = [&]() -> rz::Task<> {
            co_await rz::estimatorsUpdated();
            EXPECT_EQ(device.get(), 1);
        };
        runtime.run(rz::anyOf(rz::Component::runAll(), task()));
    }
    rz::SimulationPlatform platform;
    rz::Runtime runtime{platform};
    device.hardwareValue = 2;
    auto task = [&]() -> rz::Task<> {
        co_await rz::estimatorsUpdated();  // tick 1 again, but a different runtime
        EXPECT_EQ(device.get(), 2);
    };
    runtime.run(rz::anyOf(rz::Component::runAll(), task()));
}
