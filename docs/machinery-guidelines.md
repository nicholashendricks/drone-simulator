# Machinery Guidelines

## Purpose

Machinery components convert stored energy into force and motion. Every
machinery part should expose a common interface and domain-specific physics
parameters. Components should be represented as reusable, versioned glTF/GLB
assets that can be referenced by a complete drone design. Simulator-specific
properties use the in-house versioned glTF extension.

## Product-backed component data

A component asset may describe a specific real-world product or a generic
simulated component. Product-backed assets identify the manufacturer and
model and include source URLs for published specifications. Store dimensions,
mass, torque, RPM, voltage, power, and capacity in SI units. Mark values as
manufacturer-published, measured, or estimated so estimated values are not
mistaken for verified specifications. Missing values must remain explicit
rather than being invented.

Component assets may reference reusable meshes or embed their mesh data, and
record mesh source, scale, orientation, and usage rights. If a product mesh
is unavailable or restricted, use a clearly labeled approximate mesh
without changing or misrepresenting the product specifications. Generic
components must remain distinguishable from entries for exact products.

## Common component properties

- Position and transform.
- Mass.
- Moment of inertia.
- Maximum power.
- Efficiency curve.
- Response time.
- Temperature behavior.
- Fixed or rotating mount type.
- Electrical or fuel energy source.
- Output force or torque.

## Motors

Initial motor presets require:

- Maximum torque.
- Maximum RPM.
- KV or torque constant.
- Voltage range.
- Electrical resistance.
- Idle and loaded current curves.
- Motor inertia.
- Thermal limit.
- Efficiency curve.
- Propeller or rotor attachment interface.

Motor torque should account for RPM, voltage, current, and load. Motor output
must be clamped by thermal, electrical, and mechanical limits rather than
applying unlimited torque.

## Rotors

Rotors are vertical-lift rotating surfaces. They require:

- Diameter.
- Blade count.
- Blade pitch.
- Solidity or blade area.
- Thrust coefficient.
- Torque coefficient.
- Maximum RPM.
- Direction.
- Rotor inertia.
- Stall or damage behavior.

Use air density and RPM for thrust in the initial model. Advanced modes may
use blade-element momentum theory.

## Propellers

Propellers may operate in air or water. Their definitions require:

- Diameter and pitch.
- Blade count.
- Hydrodynamic or aerodynamic coefficients.
- Medium fluid.
- Maximum RPM.
- Inflow direction.
- Cavitation or stall behavior.
- Rotation direction.

Propellers must apply thrust at their mount position and torque at the motor
shaft. Wake fields may affect nearby surfaces but are not required for the
MVP.

## Wheels

Wheels require radius, width, moment of inertia, tire coefficient, rolling
resistance, suspension mount, steering range, and motor interface.

Support powered, free-spinning, and braked wheels. Brakes must oppose wheel
rotation and terrain slip, with total braking limited by normal force and
friction.

## Treads

A tread assembly may be modeled with:

- Left and right track groups.
- Track length and road-wheel arrangement.
- Track mass.
- Ground-contact sample points.
- Belt speed and tension.
- Track slip coefficient.
- Motor and gear ratios.
- Sink and rolling resistance.

Initial implementations may use analytic forces distributed across tread
contact points instead of each tread plate being a separate rigid body.

## Gears and transmissions

Machinery may include gear ratios, differential limits, torque limits,
clutches, and continuously variable transmissions. The simulation must
preserve motor speed and wheel RPM relationships where a transmission is
installed.

## Power sources

Support at least:

- Battery capacity and voltage.
- Fuel tank capacity and consumption.
- Solar or external power as optional sources.
- Shared and isolated power buses.

Power usage must affect vehicle mass and runtime. Battery depletion must
produce a defined controller and motor failure mode.

## Control interfaces

Each device must support normalized control input from -1 to 1 or 0 to 1
when appropriate. The construction UI should expose advanced tuning while
keeping a safe default.

## Telemetry

Machinery should publish:

- RPM or linear speed.
- Torque and force.
- Power draw or fuel use.
- Temperature.
- Efficiency.
- Saturation and fault state.
- Remaining energy.
