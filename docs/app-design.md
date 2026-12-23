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
- **Autonomy is configurable:** initial behaviors are provided by the app and
  adjusted through parameters rather than user-authored code.
- **Realism first:** provide minimal assists and avoid changing physics to
  make a design appear successful.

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
   capability warnings, and configure its autonomy and controls.
3. **Run the simulation:** launch the vehicle in the chosen environment.
4. **Observe and inspect:** follow the drone in 3D, pause or resume, inspect
   telemetry and forces, and intervene when needed.
5. **Review the outcome:** see objective completion and performance metrics,
   then adjust the design or configuration and try again.

Saved vehicle designs and scenario settings should be reusable across
activities. Test and mission runs should be repeatable with the same scenario
and simulation settings.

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

- **Wind tunnel:** controlled air speed and direction for measuring drag,
  stability, and lift.
- **Lift test:** measure payload capacity, hover margin, and energy use.
- **Tow test:** measure towing force, load, speed, and stability.
- **Carry test:** evaluate payload mass, balance, range, and control.
- **Mobility course:** test driving traction, suspension, and obstacle
  traversal.
- **Water test:** measure flotation, draft, stability, and propulsion.

Each test defines measurement points, test conditions, and a result summary
so runs can be compared after design changes.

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
and vehicle specifications.

## Drone and component assets

Drones and reusable components are first-class assets, stored as editable,
versioned data manifests. A complete drone asset describes its assembly and
references its component assets; component assets describe parts such as
motors, engines, rotors, batteries, wheels, and propellers. Manifests link to
reusable mesh files rather than embedding geometry, and include transforms,
attachment points, and physical configuration needed to assemble and simulate
the asset.

Catalog entries may represent either a specific real-world product or a
generic simulated component. A product-backed entry must identify its
manufacturer and model and retain source URLs for its specifications. Store
physical values in SI units, including dimensions, mass, and relevant
mechanical values such as torque, RPM, voltage, power, and capacity. Record
the source and whether each value is manufacturer-published, measured, or
estimated; do not present missing or estimated data as verified product
specifications. Keep generic entries clearly distinguishable from exact
product entries.

Mesh references must include the asset location and enough metadata to load
the mesh at the correct scale and orientation. Track mesh source and usage
rights. If an exact product mesh is unavailable or cannot be used, a clearly
labeled approximate mesh may represent the product while preserving its
verified specifications. Unclear mesh licensing is not a basis for including
the mesh.

Manifests must be validated for required fields, units, references, and
compatible attachment interfaces. Asset versions are immutable once used in
a saved design or run; updates create a new version so simulation results
remain reproducible.

## Autonomy and control

The first release uses built-in configurable behaviors, not a code editor or
visual programming system. Users choose an applicable behavior and tune its
objective parameters, for example:

- Navigate to position or waypoint.
- Search a defined area.
- Detect and report a target.
- Approach, carry, tow, or deliver a payload.
- Return to a designated location.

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

Environments define terrain, fluid, gravity, wind, current, obstacles,
targets, and test fixtures. Missions and tests reference named environments
and scenario parameters rather than embedding rules in the user interface.
Rendering quality may adapt to device capability, but should not silently
change physics behavior.

## Cross-platform experience

Desktop and phone users receive the full construction, mission, test, and
sandbox experience. The interface adapts input and layout to each device:

- Desktop supports mouse and keyboard for camera, construction, menus, and
  simulation controls.
- Phones use touch-friendly part placement, camera gestures, and controls.
- Telemetry and result views must remain legible on narrow screens.
- Simulation controls include pause, resume, restart, camera selection, and
  available manual intervention.

On constrained devices, the app may reduce visual detail and simulation
fidelity only through an explicit, understandable setting. Scenario outcomes
must identify the selected fidelity mode so results are not misleading.

## High-level system boundaries

- **Construction:** part catalog, assembly editing, compatibility checks,
  saved vehicle designs, and derived assembly properties.
- **Asset catalog:** versioned drone and component manifests, product
  provenance, mesh references, and validation.
- **Simulation:** deterministic physics, environment interaction, vehicle
  machinery, and telemetry.
- **Autonomy:** configurable behaviors that consume scenario objectives and
  vehicle state, then issue control targets.
- **Scenario runtime:** level loading, objective state, test fixtures,
  simulation lifecycle, and run records.
- **Presentation:** desktop and touch interfaces, 3D visualization, gauges,
  telemetry, and results.

Scenario definitions should be data-driven and versioned. A run record
references the vehicle design, scenario version, autonomy configuration,
simulation settings, and fidelity mode used.

## First-release scope

### Included

- Full desktop and phone workflows.
- Single-drone missions.
- Curated built-in missions and test levels.
- Free-build sandbox with configurable environment.
- Flying, driving, and floating drone construction.
- Configurable built-in autonomous behaviors.
- Pause, telemetry inspection, and user intervention.
- Objective results and transparent performance scoring.

### Not included initially

- User-created or shared levels.
- User-authored autonomy code or visual programming.
- Coordinated multi-drone missions.
- Online multiplayer or shared live simulations.
- A requirement for cloud simulation; local operation is the baseline.

## Initial acceptance criteria

- A user can build or select a drone, save its design, and load it into a
  mission, test, or sandbox.
- Drone and component assets use versioned editable manifests with reusable
  mesh references and traceable real-product specifications where available.
- A mission can run an autonomous behavior to complete or fail a set of
  objectives and explain the outcome.
- A user can pause a run, inspect relevant telemetry, resume, or intervene.
- Test environments produce repeatable, comparable measurements for their
  stated capability.
- The full core workflow is available on desktop and phone, with device-
  appropriate controls and layouts.
- Rendering quality changes do not silently alter physics results.
