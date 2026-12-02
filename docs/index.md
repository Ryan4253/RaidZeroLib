# RaidZeroLib

A framework for VEX V5 robots built on C++ coroutines: robot code is written as straight-line `co_await` code instead
of state machines, on one cooperative 10 ms tick loop.

Start with the namespace `rz`: hardware (`Motor`, `Sensor`, `Controller`), the runtime (`rz::start`, `Component`), the
chassis (`SkidSteerChassis`) and motions (`TurnController`, `DriveController`).
