# App Design

## Product vision

Drone Simulator is a cross-platform 3D construction and simulation app for
designing autonomous drones and evaluating them in realistic environments.
Users assemble flying, driving, and floating vehicles, configure autonomy,
then run missions or repeatable engineering tests. The app serves both
hands-on builders and people evaluating autonomous behavior.

The first release prioritizes realistic, inspectable physics over arcade
handling. It minimizes automatic assists while making important forces,
vehicle states, and mission outcomes understandable.

## Product principles

- **Build, test, learn:** every mission or test should help users understand
  how a design performs and why.
- **Physics are inspectable:** show the forces, telemetry, and constraints
  behind vehicle behavior instead of hiding failures.
- **One simulation across platforms:** desktop and phone share the same
  scenarios, physics rules, and saved designs.
- **Autonomy is onboard:** each vehicle runs its own program using only its
  installed sensors and actuators; simulation internals and external services
  are not part of its decision loop.
- **Realism first:** provide minimal assists and avoid changing physics to
  make a design appear successful.

## Technical direction

- Deliver an installable, offline-capable browser app (PWA) using browser-
  provided WebGPU, plus an Android APK that bundles the same app assets for
  standalone offline use.
- Implement physics and simulation in Rust compiled to WebAssembly. Build the
  UI from hand-authored HTML/CSS and the WebGPU renderer and browser host in
  plain JavaScript. Keep all code in-house; do not use TypeScript or
  third-party runtime libraries.
- Use browser and operating-system APIs as hardware/platform interfaces; do
  not write GPU drivers or browser implementations.
- Build and validate desktop support on Windows and Linux first. Android uses
  a native WebView shell with bundled assets and no network permission; target
  Android 12+ devices with WebGPU support. Add iOS after the desktop vertical
  slice.
- Store vehicle designs and run results locally. Cloud accounts and sync are
  outside the first release.
- Runs should be repeatable on the same device and build. Small numerical
  differences between devices are acceptable.

## Users

### Drone builder

Assembles vehicles from structural materials and machinery, tunes their
configuration, and learns through test environments and missions.

### Autonomy evaluator

Configures a drone's built-in behavior, runs it against objectives, observes
its choices, and evaluates performance using reproducible scenarios and
telemetry.

## Core experience

1. **Choose an activity:** start a curated mission, open a test environment,
   or enter the free-build sandbox.
2. **Prepare a drone:** select or build a vehicle, inspect its mass and
   capability warnings, configure its sensors, and install an onboard program.
3. **Run the simulation:** launch the vehicle in the chosen environment.
4. **Observe and inspect:** follow the drone in 3D, pause or resume, inspect
   telemetry and forces, and intervene when needed.
5. **Review the outcome:** see objective completion and performance metrics,
   then adjust the design or configuration and try again.

Saved vehicle designs and scenario settings should be reusable across
activities. Test and mission runs should be repeatable on the same device
and build with the same scenario and simulation settings.

See [Onboard Computer](onboard-computer.md) for the firmware boundary, sensor
contract, and program lifecycle.

## Activity modes

### Missions

Curated built-in levels define an environment, objectives, constraints, and
evaluation criteria. Initial objectives include:

- Move to one or more positions.
- Scout an area for signs of life and report detections.
- Search for and rescue a target.
- Navigate around hazards and return to a destination.

The first release is designed around one active drone per mission. Objectives
may have ordered steps, time limits, restricted areas, or payload requirements.
Mission state must clearly communicate which objectives are complete, active,
or failed.

### Test environments

Repeatable test levels isolate vehicle capabilities. Initial test fixtures
include:

- **Hill waypoint course:** six ordered waypoints on uneven hilly terrain,
  forming a continuous loop around column obstacles with adjustable wind and
  weather.
- **Wind tunnel:** a selectable, bundled tunnel level where the drone holds a
  fixed hover against adjustable airflow. Dense, staggered waves of air
  particles advect through the test section and curve around the drone,
  including rotor wash.
- **Lift test:** measure payload capacity, hover margin, and energy use.
- **Tow test:** measure towing force, load, speed, and stability.
- **Carry test:** evaluate payload mass, balance, range, and control.
- **Mobility course:** test driving traction, suspension, and obstacle
  traversal.
- **Water test:** measure flotation, draft, stability, and propulsion.

Each test defines measurement points, test conditions, and a result summary
so runs can be compared after design changes.

### World settings

Every world provides an environment panel for available conditions and
sensor interference. Users can change supported settings during a run, with
changes applied by the next physics update. Initial controls include a
GNSS/GPS-blocking toggle; wind speed and direction; rain, fog, and snow;
directional sunlight enabled state, azimuth, elevation, intensity, and color
temperature; and a drone-mounted spotlight with enabled state, intensity,
and beam angle; ground material selection, including concrete and mud; water
murkiness; and water-current speed and direction. Conditions affect physics
and sensors as appropriate: wind and currents alter fluid-relative forces,
surface materials change traction, and weather or water murkiness reduces
relevant sensor visibility. Directional light and spotlight controls affect
scene rendering. World changes are time-stamped in run records; resetting
simulation state preserves current world settings. Mission rules may lock a
setting but must show that it is locked.

The 3D viewport can show wind vectors and rotor wake so users can inspect
airflow around a drone. Airflow, rain, and snow particles retain world-space
positions and are advanced by the simulation; emitters only assign world-space
positions to newly spawned particles. Fog has a visibility overlay. The sky
uses a procedural cloud texture; directional sunlight and the drone spotlight
visibly shade textured meshes. The initial prototype visualizes a simplified
airflow field; it is not a full computational-fluid-dynamics solver.

The bundled wind-tunnel level keeps the test drone at a fixed position while
balancing modeled wind drag and gravity. Six staggered waves of wind-tunnel
particles are emitted in world space with the freestream velocity, while
additional particles are emitted from each rotor disk using its local flow
velocity. Both sources are advected through the shared field using midpoint
integration. The actuator-disk velocity field also draws incoming particles
into the rotor disks and accelerates them into downwash, so wakes from both
inlet flow and rotor emissions appear in particle trajectories rather than as
separate synthetic rotor trails. The fuselage collision volume leaves the rotor
disks exposed to incoming flow. Select particle traces, a Bernoulli
pressure-coefficient estimate, or local velocity vectors to inspect that same
field. Pressure and velocity are sampled on a three-dimensional 7×7×7 grid
around the drone rather than a single plane; this is a visualized prototype
flow model, not a full CFD solver.

### Free-build sandbox

An open-ended area lets users construct and test designs without mission
constraints. Users can configure the environment and restart or reset a
simulation. The sandbox is for experimentation, not user-authored level
creation; the first release uses built-in scenarios only.

## Vehicle construction

The construction workflow lets users place and connect parts, inspect the
assembled vehicle, and save named designs. The part catalog includes:

- Structural materials such as metal, wood, plastic, and composite.
- Motors, rotors, and air or water propellers.
- Wheels and tread assemblies.
- Hulls, floats, and buoyant components.
- Power sources and payloads.

The builder must communicate part compatibility, attachment state, mass,
center of mass, power requirements, and basic capability warnings. Physics
properties and construction rules follow the existing material, machinery,
and vehicle specifications. Parts snap to compatible mounts and connectors;
users may make fine placement adjustments when needed.

## Drone and component assets

Drones, components, and level geometry are first-class, versioned glTF 2.0
assets. The in-house loader reads standard nodes, triangle meshes, vertex
attributes, PBR base-color materials, and textures. A versioned custom glTF
extension for simulator-specific data is planned but is not yet implemented.
It will describe assemblies and components such as motors, engines, rotors,
batteries, wheels, and propellers, including physical configuration,
transforms, attachment points, and product provenance.

Assets may reference reusable component files or embed component definitions
in a complete drone asset. Both forms must resolve to the same validated
simulation model. The initial catalog is curated and built in; user asset
imports are deferred.

Sensors are first-class components with real-world or generic product
definitions. The catalog includes navigation, imaging, thermal/IR, ranging,
environmental, vehicle-feedback, and water-operation sensors. Refer to
[Sensor Guidelines](sensor-guidelines.md) for modeled measurements, sensor
limits, noise, latency, and failure behavior.

Catalog entries may represent either a specific real-world product or a
generic simulated component. A product-backed entry must identify its
manufacturer and model and retain source URLs for its specifications. Store
physical values in SI units, including dimensions, mass, and relevant
mechanical values such as torque, RPM, voltage, power, and capacity. Record
the source and whether each value is manufacturer-published, measured, or
estimated; do not present missing or estimated data as verified product
specifications. Keep generic entries clearly distinguishable from exact
product entries.

Mesh data must load at the correct scale and orientation. Track mesh source
and usage rights. If an exact product mesh is unavailable or cannot be used,
a clearly labeled approximate mesh may represent the product while
preserving its verified specifications. Unclear mesh licensing is not a
basis for including the mesh.

Assets must be validated for required fields, units, references, and
compatible attachment interfaces. Asset versions are immutable once used in
a saved design or run; updates create a new version so simulation results
remain reproducible.

## Autonomy and control

Programs implement the onboard `FlightProgram` interface and receive only
sensor samples and fixed-step timing. The initial firmware is written in Rust
and compiled into the simulator. There is no in-app source editor, runtime
compiler, or dynamic firmware loader yet. Built-in programs cover behaviors
such as:

- Navigate to position or waypoint.
- Search a defined area.
- Detect and report a target.
- Approach, carry, tow, or deliver a payload.
- Return to a designated location.

Autonomy consumes timestamped sensor samples with explicit validity and does
not receive direct access to hidden simulation state. The current simulator
adapter supplies idealized IMU, GNSS-like navigation, and barometer readings;
noise, latency, failures, and a forward range sensor remain planned work.

The simulation distinguishes autonomy commands from manual user intervention.
Users can pause, inspect, resume, or take control where the vehicle supports
it. An intervention should be visible in the run record and included in
mission evaluation.

## Mission evaluation and results

Each run reports:

- Objective completion and failure reasons.
- Elapsed time.
- Energy or fuel used.
- Payload carried or towing load, when applicable.
- Damage and component failures.
- Safety violations or collisions.
- Relevant vehicle telemetry, such as position, speed, altitude or depth,
  thrust, drag, traction, and buoyancy.

Provide an overall performance score alongside the underlying measurements.
The score must not hide the criteria used to calculate it. Users should be
able to compare runs of the same scenario and inspect metric changes.

## Simulation and environments

The app uses a shared 3D physics simulation for air, land, and water, including
realistic drag, lift, thrust, buoyancy, wheel friction, and component limits.
Refer to [Simulation Environment](simulation-environment.md) and the
vehicle-specific specifications for physics requirements.

Environments define terrain materials, weather, fluid visibility and flow,
gravity, wind, sensor interference, obstacles, targets, and test fixtures.
Missions and tests reference named environments and scenario parameters
rather than embedding rules in the user interface. Rendering quality may
adapt to device capability, but should not silently change physics behavior.

## Cross-platform experience

Desktop and phone users receive the full construction, mission, test, and
sandbox experience. The interface adapts input and layout to each device:

- Desktop prioritizes gamepad controls, with keyboard and mouse alternatives
  for camera, construction, menus, and simulation controls.
- Phones use touch-friendly part placement, camera gestures, and controls.
- Manual phone flight uses two virtual sticks: the left controls forward/back
  and lateral movement; the right controls altitude and drone yaw. Manual
  flight switches to the drone's forward-mounted camera view; an orbit view
  is available for observing autonomous runs.
- Telemetry and result views must remain legible on narrow screens.
- Simulation controls include pause, resume, restart, camera selection, and
  available manual intervention.

The PWA must support full offline use after its initial download, including
building and simulation with the built-in catalog and scenarios. Saved
designs and run records remain in local browser storage. Visual detail may
adapt to device capability, but it must not silently change physics behavior.
When online, app assets refresh from the network and update the offline cache.
An installed app automatically activates service-worker updates and reloads
open app windows to the new version; offline launches use the most recently
cached shell and assets.

The Android APK includes the generated WebAssembly module and bundled levels
inside the package. Its local HTTPS asset origin lets the WebView run the same
WebGPU app and service worker without requesting network access; reinstalling
a newer signed APK updates the native shell and bundled assets.

## High-level system boundaries

- **Construction:** part catalog, assembly editing, compatibility checks,
  saved vehicle designs, and derived assembly properties.
- **Asset catalog:** versioned drone and component glTF assets, product
  provenance, custom extension data, and validation.
- **Simulation:** deterministic physics, environment interaction, vehicle
  machinery, simulated sensors, and telemetry.
- **Autonomy:** configurable behaviors that consume scenario objectives and
  sensor samples, then issue control targets.
- **Scenario runtime:** level loading, objective state, test fixtures,
  simulation lifecycle, and run records.
- **Presentation:** desktop and touch interfaces, 3D visualization, gauges,
  telemetry, and results.

Scenario definitions should be data-driven and versioned. A run record
references the vehicle design, scenario version, autonomy configuration,
simulation settings, asset versions, and time-stamped world-option changes
used.

## First playable milestone

- Run on Windows and Linux desktop browsers.
- Build a quadcopter from compatible components.
- Navigate a six-waypoint hill course that loops continuously around column
  obstacles.
- Select the bundled wind tunnel and observe a stationary hover with simulated
  airflow particles passing around the drone.
- Adjust wind speed/direction and toggle rain, fog, snow, airflow, and rotor
  wake visualizations during the run.
- Use phone flight mode with two touch sticks and an onboard forward view.
- Run the simulation, pause it, inspect telemetry, and intervene.
- Use a repeatable scenario and save the design and run locally.

## First-release scope

### Included

- Full desktop and high-end phone workflows, with desktop delivered first.
- Single-drone missions.
- Curated built-in missions and test levels.
- Free-build sandbox with configurable environment.
- Flying, driving, and floating drone construction.
- Configurable built-in autonomous behaviors.
- Pause, telemetry inspection, and user intervention.
- Objective results and transparent performance scoring.

### Not included initially

- User-created or shared levels.
- In-app firmware editor, runtime compiler, or dynamic program loading.
- Coordinated multi-drone missions.
- Online multiplayer or shared live simulations.
- A requirement for cloud simulation; local operation is the baseline.

## Initial acceptance criteria

- The desktop milestone can build a quadcopter, run an autonomous waypoint
  mission using simulated sensor readings, and inspect telemetry.
- Sensor assets model real-world limitations such as field of view, range,
  update rate, accuracy, noise, latency, occlusion, and failure states.
- Autonomy does not consume hidden ground-truth simulation state.
- Drone and component assets use versioned glTF/GLB files, the custom
  simulator extension, and traceable real-product specifications where
  available.
- A mission can run an autonomous behavior to complete or fail a set of
  objectives and explain the outcome.
- A user can pause a run, inspect relevant telemetry, resume, or intervene.
- Test environments produce repeatable, comparable measurements for their
  stated capability.
- Users can adjust wind speed and direction and toggle GPS blocking during a
  run; the changes affect physics or sensor outputs and appear in the run
  record.
- Users can adjust directional light azimuth, elevation, intensity, color
  temperature, and enabled state; resetting the simulation preserves these
  settings and the current weather.
- The drone-mounted spotlight follows the drone's forward direction, lights
  nearby surfaces within its beam, and exposes intensity and beam-angle
  controls.
- Users can adjust rain, fog, snow, ground material, water murkiness, and
  water current during a run; applicable physics or sensor effects are
  reflected and recorded.
- The initial air course shows hilly ground, columns, three sequential
  waypoints, configurable wind/weather, and airflow/rotor-wake visualization.
- On phones, manual flight provides touch sticks and switches to the
  simulated onboard forward camera view.
- The full core workflow is available offline on Windows, Linux, Android, and
  iOS, with device-appropriate controls and layouts.
- Rendering quality changes do not silently alter physics results.
