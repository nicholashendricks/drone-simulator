# Drone Simulator

A cross-platform construction and physics simulation kit for drones that fly,
drive, or float. Players assemble vehicles from motors, rotors, propellers,
wheels, treads, structural materials, and buoyant components, then test them
in air and water environments.

The first playable prototype is a browser PWA: a Rust/WebAssembly quadcopter
simulation with an in-house WebGPU line renderer and no third-party runtime
libraries. The prototype includes a hilly three-waypoint course, wind and
weather controls, rain/snow effects, and visualized wind and rotor wake.
Prototype component values are generic estimates, not verified real-product
specifications.

## Documentation

- [App Design](docs/app-design.md)
- [Simulation Environment](docs/simulation-environment.md)
- [Flying Drone](docs/vehicle-flying.md)
- [Driving Drone](docs/vehicle-driving.md)
- [Floating Drone](docs/vehicle-floating.md)
- [Material Guidelines](docs/material-guidelines.md)
- [Machinery Guidelines](docs/machinery-guidelines.md)
- [Sensor Guidelines](docs/sensor-guidelines.md)

## Run the prototype

Requirements: Rust toolchain and a WebGPU-enabled browser. The web build uses
the `wasm32-unknown-unknown` Rust target and has no third-party crate
dependencies.

```sh
cargo test
./scripts/build-web.sh
./scripts/serve-web.sh
```

Open `http://localhost:8000`. The browser needs WebGPU enabled. Connect a
gamepad and turn autonomy off for manual flight; keyboard controls are
available as an alternative. On phones, select **Take control** and use the
two on-screen sticks; manual flight uses the onboard forward camera. Runs are
saved in local browser storage. When online, the installed app refreshes its
files and applies updates automatically; cached files are used offline.

## Development priorities

1. Build the sensor-driven desktop waypoint-flight vertical slice.
2. Replace prototype parameters with sourced, product-backed assets.
3. Build the versioned glTF extension and in-house asset loader.
4. Expand the physics core and add land and water vehicle types.
5. Add Android and iOS support after the desktop prototype.
