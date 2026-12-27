# Sensor Guidelines

## Purpose

Sensors are simulated vehicle components. They observe the environment and
vehicle state through bounded, delayed, imperfect measurements. Autonomous
behaviors must use sensor outputs and must not read hidden ground-truth
positions, velocities, or object identities.

## Asset and product data

Sensors are versioned component assets and may represent a specific
real-world product or a generic simulated device. Product-backed entries
identify manufacturer and model and provide source URLs for specifications.
Record published, measured, and estimated values separately. Do not invent
missing product specifications.

Sensor assets include physical dimensions, mass, mount transform, power
draw, data interface, field of view, operating range, sample rate, latency,
resolution, accuracy, and failure limits as applicable. Data is stored in SI
units and uses the in-house glTF simulator extension. Mesh sourcing and usage
rights follow the rules in the [App Design](app-design.md).

## Common sensor model

Every sensor instance defines:

- Stable sensor and asset identifiers.
- Mount location and orientation relative to the vehicle.
- Operating medium and environment restrictions.
- Update frequency and processing latency.
- Measurement units, range, resolution, and accuracy.
- Noise, bias, drift, and calibration state as applicable.
- Power consumption and thermal limits.
- Occlusion and interference behavior.
- Fault state and conditions that produce stale or invalid readings.

Sensor samples contain a timestamp, measurement values, units, uncertainty
or confidence, and a validity/status flag. Consumers must be able to
distinguish a valid zero reading from missing, stale, saturated, occluded, or
faulted data.

Sensor simulation uses the scenario seed and sensor asset version so a run
can be repeated. Noise may be deterministic for a given seed. Debug views may
show ground truth separately from measurements, but autonomy must not access
the debug channel.

## Sensor types

### Navigation and attitude

- **GNSS/GPS:** position, ground velocity, fix quality, and satellite
  availability. Model update rate, accuracy, latency, drift, signal loss,
  multipath, and obstruction from terrain or structures.
- **IMU:** three-axis accelerometer and gyroscope with sampling rate, noise,
  bias, bias drift, range, saturation, and calibration. Accelerometer and
  gyroscope may be separately configurable devices.
- **Magnetometer/compass:** magnetic heading with bias and disturbance from
  nearby motors, current-carrying wires, and environmental magnetic fields.
- **Barometer/pressure altimeter:** pressure and derived relative altitude,
  with noise, temperature sensitivity, pressure changes, and response delay.

### Imaging and heat detection

- **Visible-light camera:** field of view, resolution, frame rate, exposure,
  dynamic range, rolling/global shutter behavior, blur, and occlusion.
- **Thermal IR camera:** thermal image based on surface temperature,
  emissivity, range, resolution, field of view, frame rate, and thermal
  sensitivity. It detects heat signatures, not semantic identities.
- **IR proximity sensor:** active infrared reflection with a limited range,
  cone, surface reflectivity dependence, ambient-light interference, and
  invalid returns.
- **Optical-flow camera:** apparent image motion with texture, illumination,
  height, and motion limits. It does not directly provide world position.
- **Stereo/depth camera:** depth derived from paired images, with baseline,
  field of view, resolution, minimum/maximum range, and degraded readings on
  low-texture or poorly lit surfaces.

### Ranging and obstacle detection

- **LiDAR:** range samples or point clouds with scan pattern, beam
  divergence, field of view, angular and distance resolution, scan rate,
  maximum range, reflectivity limits, and occlusion.
- **Ultrasonic:** acoustic time-of-flight distance with cone, minimum and
  maximum range, surface-angle dependence, temperature effects, and
  interference from other acoustic sensors.
- **Radar:** range and relative radial velocity with beam pattern, range,
  update rate, angular resolution, material/geometry response, and clutter.
  Doppler measurements must represent motion relative to the sensor.

### Environmental and vehicle feedback

- **Airspeed/pitot:** air-relative speed with response time, density
  dependence, orientation error, and blockage behavior.
- **Environmental sensors:** ambient temperature, humidity, pressure, and
  optional gas/air-quality readings with response time, range, and
  calibration.
- **Wheel encoders:** wheel or tread rotation, resolution, update rate, and
  missed counts or slip. Encoder speed is not assumed to equal ground speed.
- **Motor and power telemetry:** RPM, current, voltage, temperature, and
  remaining capacity with device-specific update rate, accuracy, and failure
  behavior.

### Water operations

- **Sonar/depth sounder:** distance to the water bottom or nearby submerged
  surfaces with beam cone, range, acoustic interference, bottom-return
  validity, and update rate.
- **Water temperature:** local water temperature with response time, range,
  and calibration.

## Environmental interactions

Every sensor is affected only by the phenomena relevant to its modality.
Examples include rain, fog, and snow reducing camera visibility; surface
reflectivity for IR and LiDAR; clutter for radar; acoustic interference for
sonar and ultrasonic; magnetic interference for compasses; and sky
visibility for GNSS. Underwater murkiness attenuates optical visibility and
can limit camera range. Currents affect water-relative measurements. The
world options panel can toggle GNSS/GPS blocking. A blocked receiver reports
loss or degradation through its normal validity and fix quality fields; it
must not silently return ground-truth position.

Camera observations use scene geometry, materials, lighting, and exposure.
Thermal observations use simulated surface temperatures and emissivity.
Ranging sensors observe surfaces and return noisy measurements rather than
perfect object labels. A sensor's field of view and mount transform must be
respected.

## Autonomy, UI, and recording

- Autonomy consumes timestamped sensor samples, not simulation internals.
- Mission behaviors must define how they respond to unavailable or degraded
  sensor inputs.
- Users can inspect each sensor's live readings, status, and configuration.
- Optional debug overlays show field of view, range, point returns, and
  ground truth as separate visual layers.
- Run records include sensor asset versions, calibration, configuration,
  failure state, scenario seed, and time-stamped world-setting changes.
- Performance evaluation may include sensing latency, detection quality,
  sensor faults, or energy use where relevant; it must not silently score
  unavailable information.

The current waypoint-flight prototype implements the sensor sample contract
and an onboard program boundary in the isolated `firmware/` crate. Its
simulator adapter currently supplies ideal, valid IMU, navigation, and
barometer samples. Noise, latency, dropout, and environmental interference
are planned sensor-model work; the ideal adapter must not be mistaken for a
completed sensor simulation.

The selectable tracked-vehicle prototype exposes GPS world coordinates, a
forward 70-degree LiDAR scan against the course columns, a center-ray depth
estimate against the course terrain and columns, and a forward thermal
detection of a designated 45°C course target. These are deterministic
geometric estimates, not point clouds, depth images, camera frames, or a
material-temperature simulation. The readings are UI telemetry only and are
not currently supplied to the onboard firmware. No detection is reported
outside the thermal detector's field of view. Maximum LiDAR and depth ranges
mean no return; the wind-tunnel scene currently has no ground-vehicle
obstacle-return model.

## Implementation staging

The first waypoint-flight slice should use IMU, GNSS, barometer, and a
configurable forward range sensor. The full sensor component catalog and
interfaces cover all modalities above. Add camera, thermal/IR, radar,
optical-flow/depth, environmental, vehicle-feedback, and marine sensors in
stages without changing the autonomy-facing sample contract.
