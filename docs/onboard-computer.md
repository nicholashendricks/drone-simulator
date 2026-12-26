# Onboard Computer

## Design boundary

The drone is a self-contained computer. Its program can read installed sensor
samples, retain its own program state, and issue actuator commands. It cannot
read simulator position, velocity, collision state, world objects, renderer
data, mission score, browser storage, or network services. Mission targets and
behavior are part of the installed program, not hidden world-state inputs.

The simulator is the hardware test bench: it produces sensor samples from the
physical model, gives those samples to the onboard computer, then applies the
computer's actuator command to the physical model. UI controls can select a
program or take manual control, but are not an input channel to an executing
program.

## Code layout and interface

The initial firmware API is in the isolated `firmware/` Rust crate:

- `SensorSample<T>` carries a timestamp, a status, and one sensor reading.
- `SensorReadings` is the only observation passed to a flight program. The
  initial supported set is IMU attitude/angular rate, navigation position and
  velocity, and barometric altitude.
- `FlightProgram` is the replaceable program interface. Each fixed-step update
  consumes readings and returns a `FlightCommand`.
- `OnboardComputer<P>` owns one installed program and its persistent state.
- `WaypointProgram` is the in-tree reference firmware. Its waypoint list and
  progress are stored in the program; it computes outputs from sensor samples.

Programs return normalized throttle, roll, pitch, and yaw requests. The
simulator's motor and rigid-body model translates those requests into forces.
Program implementations must check sample status and numeric validity before
using measurements. The reference program disarms when any required sample is
invalid.

```rust
use drone_firmware::{FlightCommand, FlightProgram, SensorReadings};

struct MyProgram {
    // Persistent firmware state belongs here.
}

impl FlightProgram for MyProgram {
    fn reset(&mut self) {
        // Reset program-owned state.
    }

    fn update(&mut self, sensors: &SensorReadings, dt_seconds: f32) -> FlightCommand {
        if !sensors.imu.is_valid() || !sensors.navigation.is_valid() {
            return FlightCommand::default();
        }
        let _ = dt_seconds;
        FlightCommand::default()
    }
}
```

Programs are currently Rust code compiled into a separate firmware crate and
linked into the simulator's WebAssembly build. The firmware crate has no
dependency on the simulator crate, so a program cannot import simulator
internals through its dependency graph. The app does not yet provide a source
editor, runtime compiler, or dynamic firmware loader.

## Runtime and isolation

- Physics advances at a fixed 120 Hz. When onboard mode is active, the program
  receives one update per physics step, independent of render-frame timing.
- Program state is owned by the onboard computer and resets with the vehicle
  or when a new program is installed.
- Sensor timestamps and validity status are explicit. `Unavailable`, `Stale`,
  and `Faulted` are distinct from valid zero-valued readings.
- The current simulator adapter feeds ideal valid readings. Realistic noise,
  sample rates, latency, power use, and environmental failures are separate
  follow-on work in the sensor simulation.
- A program must not perform file, network, browser, or operating-system I/O.
  Future user-authored firmware must run with bounded memory and instruction
  budget, deterministic inputs, and a defined fault/timeout response.
- Manual pilot input bypasses the installed program and enters through the
  simulator's control interface. It does not grant the onboard program access
  to UI or pilot-control state.

## Program lifecycle

1. A vehicle design declares its installed sensors, actuators, and firmware
   identifier.
2. The simulator instantiates the selected firmware and resets its private
   state.
3. Each physics step, sensor models emit timestamped readings with status.
4. Firmware evaluates its own policy and returns bounded actuator requests.
5. The simulator applies the requests and records sensor/program state for
   inspection and repeatable runs.

The first vertical slice uses a waypoint program and idealized IMU, GNSS-like
navigation, and barometer readings. Subsequent work should add sensor
configuration, deterministic noise and latency, dropouts, program selection,
debuggable logs, and a safe user-program build/load workflow without widening
the program's observation boundary.

The waypoint course is currently wired through this onboard loop. The wind
tunnel is still a fixed-position diagnostic fixture whose hold behavior is
applied by the simulation; it is not yet controlled by an onboard program.
