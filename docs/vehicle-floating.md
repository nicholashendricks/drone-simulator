# Floating Drone

## Scope

Floating drones operate on or under water using buoyancy, propellers,
thrusters, pontoons, hulls, or ballast systems.

## Supported configurations

- Surface catamaran and monohull vessels.
- Pontoon and air-cushion vehicles.
- Fully submerged ROV-style vehicles.
- Amphibious vehicles that transition between air and water.
- Surface vehicles with stabilizers or submerged foils.

## Buoyancy

Each sealed and nonsealed hull part contributes to effective volume.
Required properties:

- Outer volume or sampleable collision volume.
- Water-permeable and sealed volume.
- Density and ballast mass.
- Center of buoyancy.
- Center of mass.
- Added-mass coefficients.
- Pitch and roll righting characteristics.

The buoyancy force must equal displaced fluid weight while the part is
submerged. It must be applied through the submerged centroid.

## Hydrodynamic forces

Initial force models include:

- Quadratic linear drag.
- Quadratic angular drag.
- Side drag for hull motion.
- Added-mass resistance.
- Surface-wave resistance where a wave model is available.
- Lift or drag from foils and rudders.

For partially submerged parts, combine forces independently across air and
water regions.

## Propulsion

Propellers and thrusters specify:

- Medium: air or water.
- Thrust direction and mount position.
- Maximum thrust.
- Torque and wake orientation.
- RPM or motor response.
- Cavitation threshold.
- Inward or outward rotation.

At startup, model thruster force as a thrust coefficient multiplied by fluid
density and propeller RPM. A later inflow model may calculate actual advance
ratio and cavitation.

## Stability and controls

Provide configurable control for:

- Forward and reverse thrust.
- Left and right steering or differential thrust.
- Vertical thrust for submerged vehicles.
- Yaw, pitch, and roll stabilization.
- Ballast transfer.
- Surface altitude or depth control.

Prevent control systems from treating buoyant rest as a constant-upward
disturbance after the vehicle settles.

## Wave and current behavior

Environments may define uniform currents and simple analytic waves.
Water-relative velocity must include current and wave velocity at the local
part position.

## Required measurements

Display submerged volume, displaced mass, buoyancy force, center of
buoyancy, water velocity, thrust, hull drag, ballast state, depth, pitch,
and roll.
