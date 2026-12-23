# Flying Drone

## Scope

Flying drones use rotors or propellers to produce vertical and directional
thrust. They may operate in atmosphere or near a fluid surface.

## Supported configurations

- Quadcopter and higher-motor rotor layouts.
- Conventional helicopter with a main rotor and tail rotor.
- Fixed-wing aircraft with propellers or ducts.
- Hybrid hovercraft aircraft with independent lift and forward thrust.
- Multi-rotor assemblies with custom motor positions.

## Required flight physics

1. Convert motor RPM and control input to thrust and torque.
2. Apply thrust along the rotor axis.
3. Apply counter-torque and gyroscopic effects.
4. Calculate air drag on the body and each part.
5. Calculate lift and induced drag for fixed-wing surfaces.
6. Calculate propeller wash when the airflow intersects another component.
7. Integrate linear and angular motion.

## Rotor model

The initial model uses momentum theory:

`T = C_T * rho * n^2 * D^4`

Where `n` is revolutions per second and `D` is diameter.

The initial model must also provide:

- Thrust and torque coefficients per rotor.
- Maximum RPM.
- Moment of inertia.
- Spin direction.
- Motor response time and torque curve.
- Blade area, pitch, and optional stall behavior.
- Battery or power-source limits.

## Control targets

The flight controller receives user or AI targets for:

- Throttle.
- Roll.
- Pitch.
- Yaw.
- X, Y, Z velocity or position for assisted modes.

The controller must be configurable and replaceable. Raw motor output must
remain available for manual and experimental control modes.

## Stability requirements

- Stable hover at no wind within configuration limits.
- No exploding thrust or angular velocity at low frame rates.
- Correct force response to inverted or tilted rotors.
- Automatic detection of unavailable or stalled rotors.
- Mass and center-of-mass changes reflected in controller gains.

## Failure scenarios

Test and expose failure of:

- Individual motor or rotor.
- Propeller damage.
- Battery depletion.
- Overspeed or motor desync.
- Airframe part breakage.
- Motor mount loosening or separation.

## Required measurements

Display thrust per rotor, total thrust, induced velocity, RPM, pitch,
roll, yaw, altitude, airspeed, battery energy, and control saturation.
