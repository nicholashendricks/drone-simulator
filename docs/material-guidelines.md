# Material Guidelines

## Purpose

Construction materials determine mass, inertia, strength, drag, buoyancy,
cost, and visual appearance. Material values must be part of the part
definition and remain consistent through build and simulation.

## Core properties

Every material or material preset requires:

- Density in kg/m^3.
- Yield strength or material strength limit.
- Tensile and compressive strength where meaningful.
- Elastic modulus.
- Toughness or impact resistance.
- Surface drag multiplier.
- Friction coefficient.
- Corrosion or degradation behavior.
- Cost per kilogram.
- Visual color and texture category.

## Initial material presets

| Material | Density (kg/m^3) | Relative strength | Typical use |
|---|---:|---|---|
| Airframe plastic | 1100 | Low | Light shells, guards, fairings |
| Engineering plastic | 1400 | Medium | Mechanisms, housings |
| Balsa wood | 160 | Low | Lightweight experimental structures |
| Plywood | 550 | Medium | Flat frames and buoyant prototypes |
| Hardwood | 700 | Medium | Dense structural prototypes |
| Aluminum alloy | 2700 | High | Frames, mounts, heat-sensitive components |
| Steel | 7850 | Very high | Axles, gears, high-load mounts |
| Carbon composite | 1600 | Very high | Lightweight structural frames |
| Elastomer | 1100 | Low | Tires, seals, vibration isolation |
| Foam composite | 40-200 | Low | Floats and sealed buoyancy |

These presets are starting values. Detailed components may override density
and strength with manufacturer or experimental data.

## Hollow and sealed parts

Construction parts may be solid or hollow. Hollow parts require inner volume,
wall thickness, and sealing state. A sealed hollow part displaces water even
when the interior is air. An open or flooded part must not displace interior
water and must contribute its actual material volume and wet mass.

## Strength and damage

Initial damage behavior may use stress, force, and impact thresholds:

- If stress exceeds yield, mark a part as deformed.
- If stress exceeds a break threshold, create detached or fractured parts.
- Motor torque, rotor impact, collision, and overpressure may impose force.
- Water ingress changes mass and buoyancy after hull damage.

The MVP can treat strength as a breakable threshold; future versions may
support finite-element or fracture simulation.

## Combined assembly properties

After construction, the system calculates:

- Total mass.
- Dry volume.
- Inertia tensor.
- Center of mass.
- Center of buoyancy.
- Part-level strength warnings.
- Floating position and draft.
- Payload capacity.

## Guidelines for implementation

- Never derive mass from visual mesh alone.
- Use collision bounds or explicitly authored physical volumes.
- Keep density outside rigid-body integration code where possible.
- Mark estimated material values rather than presenting them as exact.
- Allow material presets and custom density overrides.
- Recalculate all derived assembly properties after a part changes.
