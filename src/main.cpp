// Example program: a skid-steer chassis with arcade driver control and a turn for autonomous. It is excluded from
// the library build. CI also builds it in a new PROS project after applying the RaidZeroLib template, as a team
// would, which checks that the template's headers and prebuilt library work with PROS's current kernel and
// toolchain.
#include "main.h"

#include "RaidZeroLib/api/Chassis/DriverControl.hpp"
#include "RaidZeroLib/api/Chassis/SkidSteerChassis.hpp"
#include "RaidZeroLib/api/Hardware/MotorGroup.hpp"
#include "RaidZeroLib/api/Motion/TurnController.hpp"
#include "RaidZeroLib/impl/Pros/Hardware/InertialSensor.hpp"
#include "RaidZeroLib/impl/Pros/Hardware/MotorDevice.hpp"
#include "RaidZeroLib/impl/Pros/Hardware/ProsController.hpp"
#include "RaidZeroLib/impl/Pros/Runtime/Start.hpp"

namespace {

rz::MotorDevice leftFront(1, {.cartridge = rz::MotorDevice::Cartridge::Blue});
rz::MotorDevice leftBack(2, {.cartridge = rz::MotorDevice::Cartridge::Blue});
rz::MotorDevice rightFront(3, {.cartridge = rz::MotorDevice::Cartridge::Blue, .positive = rz::Direction::Clockwise});
rz::MotorDevice rightBack(4, {.cartridge = rz::MotorDevice::Cartridge::Blue, .positive = rz::Direction::Clockwise});
rz::MotorGroup leftSide{leftFront, leftBack};
rz::MotorGroup rightSide{rightFront, rightBack};
rz::SkidSteerChassis chassis(leftSide, rightSide);

rz::InertialSensor imu(5);
rz::ProsController master(rz::ProsController::Id::Master);

rz::TurnController turn(imu, {
                                 .pid = {.gains = {.proportional = au::volts(12.0) / au::degrees(90.0)}},
                                 .settle = {.tolerance = au::degrees(1.0), .time = au::milli(au::seconds)(100.0)},
                             });

rz::Task<> autonomousRoutine() { co_await turn.to(chassis, rz::Rotation(au::degrees(90.0))); }

rz::Task<> driverControl() { co_await rz::arcade(chassis, master); }

}  // namespace

void initialize() { rz::start({.autonomous = autonomousRoutine, .driver = driverControl}); }
