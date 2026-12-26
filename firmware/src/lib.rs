#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorStatus {
    Valid,
    Unavailable,
    Stale,
    Faulted,
}

#[derive(Clone, Copy, Debug)]
pub struct SensorSample<T> {
    pub timestamp_seconds: f32,
    pub status: SensorStatus,
    pub value: T,
}

impl<T: Copy> SensorSample<T> {
    pub fn valid(timestamp_seconds: f32, value: T) -> Self {
        Self {
            timestamp_seconds,
            status: SensorStatus::Valid,
            value,
        }
    }

    pub fn is_valid(&self) -> bool {
        self.status == SensorStatus::Valid && self.timestamp_seconds.is_finite()
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ImuReading {
    pub attitude_radians: [f32; 3],
    pub angular_velocity_radians_per_second: [f32; 3],
}

#[derive(Clone, Copy, Debug, Default)]
pub struct NavigationReading {
    pub position_meters: [f32; 3],
    pub velocity_meters_per_second: [f32; 3],
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BarometerReading {
    pub altitude_meters: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct SensorReadings {
    pub imu: SensorSample<ImuReading>,
    pub navigation: SensorSample<NavigationReading>,
    pub barometer: SensorSample<BarometerReading>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FlightCommand {
    pub throttle: f32,
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct FlightProgramConfig {
    pub vehicle_mass_kg: f32,
    pub max_rotor_thrust_newtons: f32,
    pub gravity_meters_per_second_squared: f32,
}

pub const DEFAULT_WAYPOINTS: [[f32; 3]; 6] = [
    [3.0, 0.0, 2.0],
    [7.2, 3.2, 2.5],
    [11.5, 4.8, 2.7],
    [14.0, 3.5, 2.7],
    [11.0, 7.0, 3.0],
    [5.5, 6.0, 2.5],
];

pub trait FlightProgram {
    fn reset(&mut self);
    fn update(&mut self, sensors: &SensorReadings, dt_seconds: f32) -> FlightCommand;
}

#[derive(Clone, Copy, Debug)]
pub struct WaypointProgram {
    waypoint_index: usize,
    waypoints_completed: u64,
    config: FlightProgramConfig,
}

impl WaypointProgram {
    pub const fn new(config: FlightProgramConfig) -> Self {
        Self {
            waypoint_index: 0,
            waypoints_completed: 0,
            config,
        }
    }

    pub fn waypoint_index(&self) -> usize {
        self.waypoint_index
    }

    pub fn waypoints_completed(&self) -> u64 {
        self.waypoints_completed
    }

    pub fn active_waypoint(&self) -> [f32; 3] {
        DEFAULT_WAYPOINTS[self.waypoint_index]
    }
}

impl FlightProgram for WaypointProgram {
    fn reset(&mut self) {
        self.waypoint_index = 0;
        self.waypoints_completed = 0;
    }

    fn update(&mut self, sensors: &SensorReadings, dt_seconds: f32) -> FlightCommand {
        if !sensors.imu.is_valid()
            || !sensors.navigation.is_valid()
            || !sensors.barometer.is_valid()
        {
            return FlightCommand::default();
        }

        let navigation = sensors.navigation.value;
        let imu = sensors.imu.value;
        if !navigation
            .position_meters
            .iter()
            .chain(navigation.velocity_meters_per_second.iter())
            .chain(imu.attitude_radians.iter())
            .chain(imu.angular_velocity_radians_per_second.iter())
            .all(|value| value.is_finite())
            || !sensors.barometer.value.altitude_meters.is_finite()
            || !dt_seconds.is_finite()
            || dt_seconds <= 0.0
            || !self.config.vehicle_mass_kg.is_finite()
            || self.config.vehicle_mass_kg <= 0.0
            || !self.config.max_rotor_thrust_newtons.is_finite()
            || self.config.max_rotor_thrust_newtons <= 0.0
            || !self.config.gravity_meters_per_second_squared.is_finite()
            || self.config.gravity_meters_per_second_squared <= 0.0
        {
            return FlightCommand::default();
        }
        let target = self.active_waypoint();
        let error = [
            target[0] - navigation.position_meters[0],
            target[1] - navigation.position_meters[1],
            target[2] - sensors.barometer.value.altitude_meters,
        ];
        let speed = navigation.velocity_meters_per_second;
        let acceleration_x = (error[0] * 0.8 - speed[0] * 1.1).clamp(-3.0, 3.0);
        let acceleration_y = (error[1] * 0.8 - speed[1] * 1.1).clamp(-3.0, 3.0);
        let acceleration_z = (error[2] * 2.2 - speed[2] * 1.5).clamp(-5.0, 4.0);

        let (sin_yaw, cos_yaw) = imu.attitude_radians[2].sin_cos();
        let gravity = self.config.gravity_meters_per_second_squared;
        let target_pitch = ((acceleration_x * cos_yaw + acceleration_y * sin_yaw) / gravity)
            .atan()
            .clamp(-0.35, 0.35);
        let target_roll = ((acceleration_x * sin_yaw - acceleration_y * cos_yaw) / gravity)
            .atan()
            .clamp(-0.35, 0.35);
        let roll = ((target_roll - imu.attitude_radians[0]) * 1.8
            - imu.angular_velocity_radians_per_second[0] * 0.75)
            .clamp(-0.055, 0.055);
        let pitch = ((target_pitch - imu.attitude_radians[1]) * 1.8
            - imu.angular_velocity_radians_per_second[1] * 0.75)
            .clamp(-0.055, 0.055);
        let yaw = (-imu.attitude_radians[2] * 0.8
            - imu.angular_velocity_radians_per_second[2] * 0.5)
            .clamp(-0.025, 0.025);
        let vertical_alignment =
            (imu.attitude_radians[0].cos() * imu.attitude_radians[1].cos()).clamp(0.5, 1.0);
        let required_force =
            self.config.vehicle_mass_kg * (gravity + acceleration_z).max(0.0) / vertical_alignment;
        let throttle = (required_force / (4.0 * self.config.max_rotor_thrust_newtons))
            .sqrt()
            .clamp(0.0, 1.0);

        let distance_squared = error.iter().map(|axis| axis * axis).sum::<f32>();
        let speed_squared = speed.iter().map(|axis| axis * axis).sum::<f32>();
        if distance_squared < 0.45 * 0.45 && speed_squared < 0.55 * 0.55 {
            self.waypoints_completed = self.waypoints_completed.saturating_add(1);
            self.waypoint_index = (self.waypoint_index + 1) % DEFAULT_WAYPOINTS.len();
        }

        FlightCommand {
            throttle,
            roll: roll / 0.055,
            pitch: pitch / 0.055,
            yaw: yaw / 0.025,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct OnboardComputer<P> {
    program: P,
}

impl<P: FlightProgram> OnboardComputer<P> {
    pub const fn new(program: P) -> Self {
        Self { program }
    }

    pub fn reset(&mut self) {
        self.program.reset();
    }

    pub fn update(&mut self, sensors: &SensorReadings, dt_seconds: f32) -> FlightCommand {
        self.program.update(sensors, dt_seconds)
    }

    pub fn program(&self) -> &P {
        &self.program
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sensors_at(position: [f32; 3], velocity: [f32; 3]) -> SensorReadings {
        SensorReadings {
            imu: SensorSample::valid(
                1.0,
                ImuReading {
                    attitude_radians: [0.0; 3],
                    angular_velocity_radians_per_second: [0.0; 3],
                },
            ),
            navigation: SensorSample::valid(
                1.0,
                NavigationReading {
                    position_meters: position,
                    velocity_meters_per_second: velocity,
                },
            ),
            barometer: SensorSample::valid(
                1.0,
                BarometerReading {
                    altitude_meters: position[2],
                },
            ),
        }
    }

    #[test]
    fn waypoint_program_uses_sensor_values_to_advance_its_flight_plan() {
        let first = DEFAULT_WAYPOINTS[0];
        let sensors = sensors_at(first, [0.0; 3]);
        let mut program = WaypointProgram::new(FlightProgramConfig {
            vehicle_mass_kg: 1.2,
            max_rotor_thrust_newtons: 5.12,
            gravity_meters_per_second_squared: 9.81,
        });

        let command = program.update(&sensors, 1.0 / 120.0);

        assert_eq!(program.waypoint_index(), 1);
        assert_eq!(program.waypoints_completed(), 1);
        assert!(command.throttle.is_finite());
        assert!((0.0..=1.0).contains(&command.throttle));
        assert!((-1.0..=1.0).contains(&command.roll));
    }

    #[test]
    fn waypoint_program_disarms_on_invalid_or_non_finite_sensor_data() {
        let mut sensors = sensors_at([0.0; 3], [0.0; 3]);
        sensors.navigation.status = SensorStatus::Unavailable;
        let mut program = WaypointProgram::new(FlightProgramConfig {
            vehicle_mass_kg: 1.2,
            max_rotor_thrust_newtons: 5.12,
            gravity_meters_per_second_squared: 9.81,
        });
        assert_eq!(
            program.update(&sensors, 1.0 / 120.0),
            FlightCommand::default()
        );

        sensors = sensors_at([f32::NAN, 0.0, 0.0], [0.0; 3]);
        assert_eq!(
            program.update(&sensors, 1.0 / 120.0),
            FlightCommand::default()
        );
    }
}
