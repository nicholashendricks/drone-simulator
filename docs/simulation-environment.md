# Simulation Environment

## Purpose

The simulation environment models a vehicle assembled from rigid body parts
and powered by virtual machinery. It must support one vehicle or several
vehicles in air, freshwater, seawater, and mixed air-water regions.

## Coordinate system and units

- Use right-handed coordinates with **X forward**, **Y right**, and **Z up**.
- Store physics values in SI units: meters, kilograms, seconds, radians,
  newtons, and pascals.
- Render and expose converted units in the interface; do not use converted
  units in physics calculations.
- Use fixed-step integration at 120 Hz for gameplay physics. A smaller
  240 Hz step is acceptable for a high-fidelity mode.
- Use substeps for fast mechanisms and collision events, with a maximum of
  8 substeps per frame.

## Rigid-body model

Each assembly part contributes mass, center of mass, moments of inertia,
collision shape, buoyancy behavior, and aerodynamic or hydrodynamic
properties. The construction system aggregates these properties into a
single rigid body or a constrained rigid-body graph.

Required representations:

- Part transform relative to the vehicle frame.
- World transform for integrated position and rotation.
- Linear velocity and angular velocity.
- Inverse mass and inverse inertia tensor.
- Forces and torques accumulated during each physics step.
- Joint or mount constraints for wheels, treads, rotors, propellers,
  hinges, and other moving assemblies.

The center of buoyancy and center of pressure may differ from the center of
mass. The final combined force must be applied at the correct world location,
not merely as a force at the assembly center.

## Aerodynamics

For each submerged aerodynamic surface or rotor disk:

`F_drag = -0.5 * rho * Cd * A * |v| * v`

Where:

- `rho` is air density.
- `Cd` is the drag coefficient.
- `A` is the effective projected area relative to the velocity direction.
- `v` is relative fluid velocity.

Support at least:

- Constant drag coefficients.
- Reynolds-number-dependent drag for rotating components.
- Lift from simplified airfoil surfaces.
- Prop-wash and rotor downwash.
- Compressible-density approximation for altitude up to normal ground-use
  ranges.

Do not assume the major vehicle area is perpendicular to every movement
direction. Resolve drag by local surfaces and surface normals.

## Hydrodynamics

Use an approximation suitable for real-time gameplay:

1. Locate submerged volume with triangle or convex-slice sampling.
2. Calculate submerged area and volume.
3. Calculate buoyancy as `rho * g * submergedVolume`.
4. Apply buoyancy opposite gravity through the submerged centroid.
5. Calculate quadratic drag on submerged surfaces.
6. Calculate added-mass resistance for rapid acceleration through water.
7. Apply thrust in the local propeller or thruster direction.

Fresh water defaults to 1000 kg/m^3. Seawater defaults to 1025 kg/m^3.
Environment settings may adjust density and temperature.

## Water-air boundary

A part partly above and partly below the fluid surface must receive separate
air and water forces. Surface crossing must generate stable buoyancy and
localized damping rather than an abrupt force or discontinuous simulation
step.

The initial implementation may use convex volume slicing. Later versions may
add surface waves and fluid flow fields.

## Gravity and environment

Define a global gravity vector, defaulting to Earth gravity
`(0, 0, -9.81) m/s^2`. Allow gravity, fluid density, fluid velocity,
temperature, wind, and current to vary by named environment.

## World options

Each world exposes a settings panel for environment conditions and sensor
interference. Users can change supported settings at any time while a
simulation is running; changes take effect in the next physics update.
Mission-defined limits may disable individual controls, but the UI must
identify them as locked rather than silently ignoring changes.

Initial world controls include:

- **Wind:** enable or disable wind and adjust speed and direction. Display
  direction as a compass heading and as a world-space vector. The configured
  wind is the air velocity relative to the world and affects vehicle forces
  and air-relative sensor readings.
- **GNSS/GPS blocking:** enable or disable satellite-signal denial for the
  world. When enabled, GNSS receivers lose or degrade fixes according to
  receiver settings and scenario occlusion; this does not disable unrelated
  sensors or directly move the vehicle.
- **Sensor interference:** enable supported environmental interference
  effects, such as magnetic disturbance or radar/acoustic clutter, when the
  selected world defines them.
- **Weather:** set rain and snowfall intensity and fog density. Weather
  affects the visible scene and relevant sensor measurements; precipitation
  may also change exposed ground-surface conditions. Rain and snow particles
  are emitted and advected in world space rather than repositioned relative
  to the camera or vehicle.
- **Airflow visualization:** display ambient wind vectors and rotor wake
  around the vehicle. Visualized airflow must use the same wind setting and
  rotor operating state as the simulation. A simplified real-time field is
  acceptable for the prototype and must not be presented as full CFD.
- **Ground surface:** select available terrain materials by area, including
  concrete and mud. Surface definitions control wheel/tread friction,
  rolling resistance, and soft-ground sink behavior.
- **Water visibility:** adjust murkiness/turbidity. It affects underwater
  visibility and optical sensors, not water density.
- **Water current:** enable or disable flow and set its speed and direction.
  Current is a local fluid velocity that affects hydrodynamic forces and
  water-relative sensor readings.

World changes are scenario events. Record the setting, old and new values,
and simulation time in the run record. Resetting a run restores its initial
world configuration. Fixed-step physics consumes the latest world settings
without using render-frame timing. Terrain materials and currents may be
configured per region where the environment supports regions.

## Fluid visualization

The viewport may visualize fluid velocity independently from camera and
terrain rendering. Air views show configured ambient wind and rotor-induced
wake around operating rotors. Water views show current and wakes from
submerged propellers or thrusters. Visualizations must use the active fluid
settings and vehicle machinery state, include a velocity legend, and
distinguish simulated or derived flow from an approximate visualization.

The waypoint-course prototype uses a lightweight derived airflow field for
wind vectors and rotor wake; it is not a full computational-fluid-dynamics
solver. Water-flow visualization is part of the shared simulation design and
will be enabled in water environments.

## Terrain and collisions

Support:

- Convex rigid-body collision shapes.
- Static terrain and moving platforms.
- Ground, water, and air classification.
- Continuous or swept collision checks for high-speed propellers and vehicles.
- Wheel, tread, skid, and landing-gear contact materials.
- Terrain surface presets and per-surface friction/rolling-resistance
  properties.
- Separate coefficients of static and rolling friction.
- Torque limits and slip for propulsion devices.

## Determinism and stability

- Fixed-point or deterministic per-assembly simulation options are required
  for reproducible tests.
- The active scene seed, environment, parts, controls, and physics settings
  must be stored in a scenario definition.
- Time must not be advanced directly by variable frame rendering time.
- Clamp extreme forces and velocities only when explicitly configured.
- Expose measured force, torque, thrust, drag, buoyancy, and velocity values
  for debugging.

## Platform target

Desktop and mobile use the same simulation API. Mobile devices may reduce:

- Shadow and water-rendering quality.
- Particle and trail density.
- Physics substep count.
- Terrain mesh complexity.

They must not change physical results unless the user selected a lower
fidelity physics mode.
