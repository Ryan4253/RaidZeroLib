#include "RaidZeroLib/api/Hardware/Device.hpp"

#include <format>
#include <stdexcept>

#include "RaidZeroLib/api/Logging/Log.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"

namespace rz {

namespace {

// constinit: safe to link into from constructors of globals in any translation unit.
constinit Device* allDevices = nullptr;

}  // namespace

Device::Device(std::uint8_t port, std::string_view kind) : port_(port), kind_(kind), nextDevice(allDevices) {
    allDevices = this;
}

Device::~Device() {
    for (Device** link = &allDevices; *link != nullptr; link = &(*link)->nextDevice) {
        if (*link == this) {
            *link = nextDevice;
            break;
        }
    }
}

bool Device::deviceConnected() const {
    refresh();
    return connected_;
}

std::uint32_t Device::deviceEpoch() const {
    refresh();
    return epoch_;
}

void Device::refresh() const {
    const std::uint64_t tick = Runtime::globalTickId();
    if (tick == polledTick) {
        return;
    }
    polledTick = tick;

    // Polling updates cached readings; that is not an observable change to the device, hence const_cast.
    auto& self = const_cast<Device&>(*this);
    const bool ok = self.poll();

    if (ok && !connected_) {
        const bool reconnect = epoch_ > 0;
        connected_ = true;
        ++epoch_;
        self.onConnect();
        self.poll();  // re-read with the configuration applied
        if (reconnect) {
            Log::info("{} on port {} reconnected", kind_, port_);
        }
    } else if (!ok && connected_) {
        connected_ = false;
        Log::warn("{} on port {} disconnected", kind_, port_);
    } else if (!ok && epoch_ == 0 && !reportedMissing) {
        reportedMissing = true;
        Log::warn("{} on port {} not detected", kind_, port_);
    }
}

void Device::validatePorts() {
    for (const Device* a = allDevices; a != nullptr; a = a->nextDevice) {
        for (const Device* b = a->nextDevice; b != nullptr; b = b->nextDevice) {
            if (a->port_ == b->port_) {
                throw std::runtime_error(
                    std::format("port {} is used by both a {} and a {}", a->port_, a->kind_, b->kind_));
            }
        }
    }
}

}  // namespace rz
