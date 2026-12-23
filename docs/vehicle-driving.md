# Driving Drone

## Scope

Driving drones move over terrain using wheels, treads, skids, legs, or a
combination of mechanisms. They may operate on land or in shallow water.

## Supported configurations

- Differential-drive wheeled vehicles.
- Ackermann-steering vehicles.
- Articulated and all-wheel-steering vehicles.
- Tracked vehicles with connected track elements or sampled belt forces.
- Six-, four-, and three-wheeled assemblies.
- Amphibious vehicles combining wheels or treads with propellers.

## Wheel physics

Each wheel must track:

- Axle and steering transforms.
- Radius, width, and moment of inertia.
- Suspension rest length and spring rate.
- Suspension damping.
- Static and rolling friction coefficients.
- Rolling resistance.
- Motor torque and brake torque.
- Wheel RPM and slip ratio.

The wheel-ground contact force is resolved as:

- Normal force from suspension and terrain.
- Longitudinal force from tire friction and motor torque.
- Lateral force from slip angle.
- Rolling resistance opposite linear wheel contact velocity.

## Grip and slip

Use a capped friction circle for combined longitudinal and lateral force.
Terrain and tire surfaces provide independent coefficients. The model must
support concrete, dry and wet pavement, icy surfaces, loose soil, gravel,
and mud presets.

When wheel torque exceeds available traction, wheel spin or lock must occur
without instantly saturating the entire vehicle velocity. Track wheel RPM,
contact slip, and grip loss for display and telemetry.

## Suspension

The default suspension uses a damped spring along the wheel mount axis.
Initial and rest states must keep vehicles from jittering. Support:

- Independent suspension.
- Solid axle and linked suspension.
- Ride-height limits.
- Compression and rebound damping.
- Terrain height and normal variation.

## Steering

Ackermann steering should set wheel toe angles from the steering input and
wheelbase geometry. Differential steering should vary wheel or track speed.
Artificial steering assists may be configurable but must not replace the
mechanical contact solution.

## Terrain interaction

Support wheel or tread contact with uneven terrain, stairs, rocks, ramps,
soft surfaces, puddles, and shallow water. Concrete provides a firm surface
with low sink depth and material-specific traction. Mud is a deformable soft
surface whose wetness and sink depth affect grip and rolling resistance.
Surface type and condition are world settings and may change during a run.

## Required measurements

Display wheel speed, slip ratio, steering angle, normal force, motor torque,
brake torque, rolling resistance, suspension travel, and ground coefficient.
