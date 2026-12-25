use core::ops::{Add, AddAssign, Mul, Sub};

const FIXED_DT: f32 = 1.0 / 120.0;
const MAX_SUBSTEPS: u32 = 8;
const AIR_DENSITY: f32 = 1.225;
const GRAVITY: f32 = 9.81;
const ROTOR_DIAMETER: f32 = 0.127;
const ROTOR_CT: f32 = 0.8;
const MAX_RPM: f32 = 8500.0;
const ARM_LENGTH: f32 = 0.18;
const VEHICLE_MASS: f32 = 1.2;
const BATTERY_CAPACITY_WH: f32 = 100.0;
const MAX_RENDER_VERTICES: usize = 8192;
const RENDER_FLOATS_PER_VERTEX: usize = 7;
const AIR_PARTICLE_COUNT: usize = 384;
const AIR_PARTICLE_WAVE_COUNT: usize = 6;
const AIR_PARTICLES_PER_WAVE: usize = AIR_PARTICLE_COUNT / AIR_PARTICLE_WAVE_COUNT;
const AIR_PARTICLE_SIDE_COUNT: usize = 8;
const AIR_PARTICLE_TRAIL_POINTS: usize = 8;
const AIR_PARTICLE_TRAIL_INTERVAL: f32 = 0.035;
const AIRFRAME_RADIUS: f32 = 0.29;
const TUNNEL_INLET_DISTANCE: f32 = 4.3;
const TUNNEL_AIRFLOW_SPEED: f32 = 6.0;
const FLOW_VOLUME_DIVISIONS: i32 = 6;
const FLOW_VOLUME_SPACING: f32 = 0.42;
const WAYPOINTS: [Vec3; 6] = [
    Vec3::new(3.0, 0.0, 2.0),
    Vec3::new(7.2, 3.2, 2.5),
    Vec3::new(11.5, 4.8, 2.7),
    Vec3::new(14.0, 3.5, 2.7),
    Vec3::new(11.0, 7.0, 3.0),
    Vec3::new(5.5, 6.0, 2.5),
];
const COLUMNS: [(f32, f32, f32, f32); 3] = [
    (4.8, -1.6, 0.35, 2.8),
    (8.8, 1.6, 0.35, 3.1),
    (11.0, -2.5, 0.4, 2.2),
];

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Vec3 {
    x: f32,
    y: f32,
    z: f32,
}

impl Vec3 {
    const ZERO: Self = Self::new(0.0, 0.0, 0.0);

    const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }

    fn length(self) -> f32 {
        (self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
    }

    fn dot(self, rhs: Self) -> f32 {
        self.x * rhs.x + self.y * rhs.y + self.z * rhs.z
    }

    fn normalized(self) -> Self {
        let length = self.length();
        if length > 0.00001 {
            self * (1.0 / length)
        } else {
            Self::ZERO
        }
    }

    fn cross(self, rhs: Self) -> Self {
        Self::new(
            self.y * rhs.z - self.z * rhs.y,
            self.z * rhs.x - self.x * rhs.z,
            self.x * rhs.y - self.y * rhs.x,
        )
    }
}

impl Add for Vec3 {
    type Output = Self;

    fn add(self, rhs: Self) -> Self::Output {
        Self::new(self.x + rhs.x, self.y + rhs.y, self.z + rhs.z)
    }
}

impl AddAssign for Vec3 {
    fn add_assign(&mut self, rhs: Self) {
        *self = *self + rhs;
    }
}

impl Sub for Vec3 {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self::Output {
        Self::new(self.x - rhs.x, self.y - rhs.y, self.z - rhs.z)
    }
}

impl Mul<f32> for Vec3 {
    type Output = Self;

    fn mul(self, rhs: f32) -> Self::Output {
        Self::new(self.x * rhs, self.y * rhs, self.z * rhs)
    }
}

#[derive(Clone, Copy, Debug)]
struct Controls {
    roll: f32,
    pitch: f32,
    yaw: f32,
    throttle: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Scenario {
    HillCourse,
    WindTunnel,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum FlowVisualization {
    #[default]
    Particles,
    Pressure,
    Velocity,
}

impl FlowVisualization {
    fn from_id(id: u32) -> Self {
        match id {
            1 => Self::Pressure,
            2 => Self::Velocity,
            _ => Self::Particles,
        }
    }
}

impl Scenario {
    fn from_id(id: u32) -> Self {
        if id == 1 {
            Self::WindTunnel
        } else {
            Self::HillCourse
        }
    }

    fn id(self) -> u32 {
        u32::from(self == Self::WindTunnel)
    }
}

#[derive(Clone, Copy, Debug)]
struct AirParticle {
    position: Vec3,
    trail: [Vec3; AIR_PARTICLE_TRAIL_POINTS],
    age: f32,
    trail_accumulator: f32,
    trail_sample_count: usize,
}

impl AirParticle {
    const EMPTY: Self = Self {
        position: Vec3::ZERO,
        trail: [Vec3::ZERO; AIR_PARTICLE_TRAIL_POINTS],
        age: 0.0,
        trail_accumulator: 0.0,
        trail_sample_count: 1,
    };
}

impl Default for Controls {
    fn default() -> Self {
        Self {
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
            throttle: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Simulation {
    scenario: Scenario,
    position: Vec3,
    velocity: Vec3,
    attitude: Vec3,
    angular_velocity: Vec3,
    waypoint_index: usize,
    waypoints_completed: u64,
    motor_rpm: [f32; 4],
    controls: Controls,
    wind_speed: f32,
    wind_direction_degrees: f32,
    rain_enabled: bool,
    fog_enabled: bool,
    snow_enabled: bool,
    airflow_visible: bool,
    rotor_wake_visible: bool,
    flow_visualization: FlowVisualization,
    battery_wh: f32,
    accumulator: f32,
    elapsed_seconds: f32,
    autonomy_enabled: bool,
    paused: bool,
    air_particles: [AirParticle; AIR_PARTICLE_COUNT],
}

impl Simulation {
    const fn new() -> Self {
        Self {
            scenario: Scenario::HillCourse,
            position: Vec3::new(0.0, 0.0, 0.23),
            velocity: Vec3::ZERO,
            attitude: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            waypoint_index: 0,
            waypoints_completed: 0,
            motor_rpm: [0.0; 4],
            controls: Controls {
                roll: 0.0,
                pitch: 0.0,
                yaw: 0.0,
                throttle: 0.0,
            },
            wind_speed: 0.0,
            wind_direction_degrees: 0.0,
            rain_enabled: false,
            fog_enabled: false,
            snow_enabled: false,
            airflow_visible: true,
            rotor_wake_visible: true,
            flow_visualization: FlowVisualization::Particles,
            battery_wh: BATTERY_CAPACITY_WH,
            accumulator: 0.0,
            elapsed_seconds: 0.0,
            autonomy_enabled: true,
            paused: false,
            air_particles: [AirParticle::EMPTY; AIR_PARTICLE_COUNT],
        }
    }

    fn select_scenario(&mut self, scenario: Scenario) {
        self.scenario = scenario;
        self.position = match scenario {
            Scenario::HillCourse => Vec3::new(0.0, 0.0, 0.23),
            Scenario::WindTunnel => Vec3::new(0.0, 0.0, 1.65),
        };
        self.velocity = Vec3::ZERO;
        self.attitude = Vec3::ZERO;
        self.angular_velocity = Vec3::ZERO;
        self.waypoint_index = 0;
        self.waypoints_completed = 0;
        self.motor_rpm = [0.0; 4];
        self.controls = Controls::default();
        self.battery_wh = BATTERY_CAPACITY_WH;
        self.accumulator = 0.0;
        self.elapsed_seconds = 0.0;
        self.paused = false;

        match scenario {
            Scenario::HillCourse => {
                self.wind_speed = 0.0;
                self.wind_direction_degrees = 0.0;
                self.autonomy_enabled = true;
            }
            Scenario::WindTunnel => {
                self.wind_speed = TUNNEL_AIRFLOW_SPEED;
                self.wind_direction_degrees = 180.0;
                self.airflow_visible = true;
                self.rotor_wake_visible = true;
                self.autonomy_enabled = true;
                let hover_rpm =
                    MAX_RPM * (VEHICLE_MASS * GRAVITY / (4.0 * maximum_rotor_thrust())).sqrt();
                self.motor_rpm = [hover_rpm; 4];
                self.initialize_air_particles();
            }
        }
    }

    fn initialize_air_particles(&mut self) {
        let direction = self.wind_velocity().normalized();
        let side = Vec3::new(-direction.y, direction.x, 0.0);
        for index in 0..AIR_PARTICLE_COUNT {
            let wave = index / AIR_PARTICLES_PER_WAVE;
            let local_index = index % AIR_PARTICLES_PER_WAVE;
            let side_index = local_index % AIR_PARTICLE_SIDE_COUNT;
            let height_index = local_index / AIR_PARTICLE_SIDE_COUNT;
            let side_offset =
                (side_index as f32 / (AIR_PARTICLE_SIDE_COUNT - 1) as f32 * 2.0 - 1.0) * 1.2;
            let height_offset =
                (height_index as f32 / (AIR_PARTICLE_SIDE_COUNT - 1) as f32 * 2.0 - 1.0) * 1.0;
            let wave_distance = TUNNEL_INLET_DISTANCE - wave as f32 * 0.68;
            let spawn = self.position - direction * wave_distance
                + side * (side_offset + (index as f32 * 1.7).sin() * 0.025)
                + Vec3::new(0.0, 0.0, height_offset);
            self.air_particles[index] = AirParticle {
                position: spawn,
                trail: [spawn; AIR_PARTICLE_TRAIL_POINTS],
                age: 0.0,
                trail_accumulator: 0.0,
                trail_sample_count: 1,
            };
        }
        for _ in 0..90 {
            self.update_air_particles(FIXED_DT);
        }
    }

    fn waypoint(&self) -> Vec3 {
        WAYPOINTS[self.waypoint_index]
    }

    fn all_waypoints_reached(&self) -> bool {
        self.waypoints_completed >= WAYPOINTS.len() as u64
    }

    fn wind_velocity(&self) -> Vec3 {
        let direction = self.wind_direction_degrees.to_radians();
        Vec3::new(
            self.wind_speed * direction.cos(),
            self.wind_speed * direction.sin(),
            0.0,
        )
    }

    fn tick(&mut self, frame_seconds: f32) {
        if self.paused || !frame_seconds.is_finite() || frame_seconds <= 0.0 {
            return;
        }

        self.accumulator += frame_seconds.min(0.1);
        let mut steps = 0;
        while self.accumulator >= FIXED_DT && steps < MAX_SUBSTEPS {
            self.step(FIXED_DT);
            self.accumulator -= FIXED_DT;
            steps += 1;
        }

        if steps == MAX_SUBSTEPS && self.accumulator >= FIXED_DT {
            self.accumulator %= FIXED_DT;
        }
    }

    fn step(&mut self, dt: f32) {
        if self.scenario == Scenario::WindTunnel {
            self.step_wind_tunnel(dt);
            return;
        }

        let max_thrust = maximum_rotor_thrust();
        let (collective, roll, pitch, yaw) = if self.battery_wh <= 0.0 {
            (0.0, 0.0, 0.0, 0.0)
        } else if self.autonomy_enabled {
            self.autopilot(max_thrust)
        } else {
            (
                self.controls.throttle.clamp(0.0, 1.0),
                self.controls.roll.clamp(-1.0, 1.0) * 0.055,
                self.controls.pitch.clamp(-1.0, 1.0) * 0.055,
                self.controls.yaw.clamp(-1.0, 1.0) * 0.025,
            )
        };

        let motor_mix = [
            (1.0, 1.0, 1.0),
            (-1.0, 1.0, -1.0),
            (1.0, -1.0, -1.0),
            (-1.0, -1.0, 1.0),
        ];
        let rotor_positions = [
            Vec3::new(ARM_LENGTH, ARM_LENGTH, 0.0),
            Vec3::new(ARM_LENGTH, -ARM_LENGTH, 0.0),
            Vec3::new(-ARM_LENGTH, ARM_LENGTH, 0.0),
            Vec3::new(-ARM_LENGTH, -ARM_LENGTH, 0.0),
        ];

        let up = rotate(Vec3::new(0.0, 0.0, 1.0), self.attitude).normalized();
        let mut total_force = Vec3::new(0.0, 0.0, -VEHICLE_MASS * GRAVITY);
        let mut total_torque = Vec3::ZERO;
        let mut power_watts = 0.0;

        for index in 0..4 {
            let (side, fore, spin) = motor_mix[index];
            let command = (collective + roll * side - pitch * fore - yaw * spin).clamp(0.0, 1.0);
            let target_rpm = command * MAX_RPM;
            let response = (dt / 0.12).clamp(0.0, 1.0);
            self.motor_rpm[index] += (target_rpm - self.motor_rpm[index]) * response;

            let revolutions_per_second = self.motor_rpm[index] / 60.0;
            let thrust = rotor_thrust(revolutions_per_second, ROTOR_DIAMETER, ROTOR_CT);
            let force = up * thrust;
            let arm = rotate(rotor_positions[index], self.attitude);
            total_force += force;
            total_torque += arm.cross(force);
            total_torque.z -= spin * thrust * 0.012;

            let disk_area = core::f32::consts::PI * (ROTOR_DIAMETER * 0.5).powi(2);
            if thrust > 0.0 {
                power_watts += thrust * (thrust / (2.0 * AIR_DENSITY * disk_area)).sqrt() / 0.72;
            }
        }

        let relative_air_velocity = self.velocity - self.wind_velocity();
        let drag =
            relative_air_velocity * (-0.5 * AIR_DENSITY * 0.09 * relative_air_velocity.length());
        total_force += drag;

        let linear_acceleration = total_force * (1.0 / VEHICLE_MASS);
        self.velocity += linear_acceleration * dt;
        self.position += self.velocity * dt;

        let inertia = Vec3::new(0.075, 0.075, 0.12);
        let angular_acceleration = Vec3::new(
            total_torque.x / inertia.x - self.angular_velocity.x * 0.8,
            total_torque.y / inertia.y - self.angular_velocity.y * 0.8,
            total_torque.z / inertia.z - self.angular_velocity.z * 0.65,
        );
        self.angular_velocity += angular_acceleration * dt;
        self.attitude += self.angular_velocity * dt;

        let ground_height = terrain_height(self.position.x, self.position.y) + 0.18;
        if self.position.z < ground_height {
            self.position.z = ground_height;
            if self.velocity.z < 0.0 {
                self.velocity.z = 0.0;
            }
            self.velocity.x *= (1.0 - 4.0 * dt).max(0.0);
            self.velocity.y *= (1.0 - 4.0 * dt).max(0.0);
        }

        self.resolve_column_collisions();
        self.battery_wh =
            (self.battery_wh - power_watts * dt / 3600.0).clamp(0.0, BATTERY_CAPACITY_WH);
        self.elapsed_seconds += dt;

        if (self.position - self.waypoint()).length() < 0.45 && self.velocity.length() < 0.55 {
            self.waypoints_completed = self.waypoints_completed.saturating_add(1);
            self.waypoint_index = (self.waypoint_index + 1) % WAYPOINTS.len();
        }
    }

    fn step_wind_tunnel(&mut self, dt: f32) {
        let relative_air_velocity = self.velocity - self.wind_velocity();
        let drag =
            relative_air_velocity * (-0.5 * AIR_DENSITY * 0.09 * relative_air_velocity.length());
        let required_horizontal = Vec3::new(-drag.x, -drag.y, 0.0);
        self.attitude = Vec3::new(
            (drag.y / (VEHICLE_MASS * GRAVITY)).atan(),
            (required_horizontal.x / (VEHICLE_MASS * GRAVITY)).atan(),
            0.0,
        );
        self.angular_velocity = Vec3::ZERO;
        self.velocity = Vec3::ZERO;

        let required_force = (VEHICLE_MASS * GRAVITY).hypot(required_horizontal.length());
        let max_thrust = maximum_rotor_thrust();
        let target_rpm = MAX_RPM * (required_force / (4.0 * max_thrust)).sqrt();
        let response = (dt / 0.12).clamp(0.0, 1.0);
        let mut power_watts = 0.0;
        let disk_area = core::f32::consts::PI * (ROTOR_DIAMETER * 0.5).powi(2);
        for rpm in &mut self.motor_rpm {
            *rpm += (target_rpm - *rpm) * response;
            let thrust = rotor_thrust(*rpm / 60.0, ROTOR_DIAMETER, ROTOR_CT);
            power_watts += thrust * (thrust / (2.0 * AIR_DENSITY * disk_area)).sqrt() / 0.72;
        }
        self.battery_wh =
            (self.battery_wh - power_watts * dt / 3600.0).clamp(0.0, BATTERY_CAPACITY_WH);
        self.elapsed_seconds += dt;
        self.update_air_particles(dt);
    }

    fn update_air_particles(&mut self, dt: f32) {
        let wind = self.wind_velocity();
        let speed = wind.length();
        if speed < 0.05 {
            return;
        }
        let direction = wind * (1.0 / speed);
        let side = Vec3::new(-direction.y, direction.x, 0.0);
        for index in 0..AIR_PARTICLE_COUNT {
            let mut particle = self.air_particles[index];
            let flow = wind_tunnel_airflow_at(self, particle.position);
            particle.position += flow * dt;

            let from_drone = particle.position - self.position;
            let distance = from_drone.length();
            if distance < AIRFRAME_RADIUS {
                if distance < 0.0001 {
                    particle.position += side
                        * if index % 2 == 0 {
                            AIRFRAME_RADIUS
                        } else {
                            -AIRFRAME_RADIUS
                        };
                } else {
                    particle.position = self.position + from_drone * (AIRFRAME_RADIUS / distance);
                }
            }
            if (particle.position - self.position).dot(direction) > 4.8 {
                let wave = index / AIR_PARTICLES_PER_WAVE;
                let local_index = index % AIR_PARTICLES_PER_WAVE;
                let side_index = local_index % AIR_PARTICLE_SIDE_COUNT;
                let height_index = local_index / AIR_PARTICLE_SIDE_COUNT;
                let side_offset =
                    (side_index as f32 / (AIR_PARTICLE_SIDE_COUNT - 1) as f32 * 2.0 - 1.0) * 1.2;
                let height_offset =
                    (height_index as f32 / (AIR_PARTICLE_SIDE_COUNT - 1) as f32 * 2.0 - 1.0) * 1.0;
                let wave_distance = TUNNEL_INLET_DISTANCE - wave as f32 * 0.68;
                let spawn = self.position - direction * wave_distance
                    + side * (side_offset + (index as f32 * 1.7).sin() * 0.025)
                    + Vec3::new(0.0, 0.0, height_offset);
                particle.position = spawn;
                particle.trail = [spawn; AIR_PARTICLE_TRAIL_POINTS];
                particle.age = 0.0;
                particle.trail_accumulator = 0.0;
                particle.trail_sample_count = 1;
            }
            particle.age += dt;
            particle.trail_accumulator += dt;
            if particle.trail_accumulator >= AIR_PARTICLE_TRAIL_INTERVAL {
                if particle.trail_sample_count < AIR_PARTICLE_TRAIL_POINTS {
                    particle.trail[particle.trail_sample_count] = particle.position;
                    particle.trail_sample_count += 1;
                } else {
                    particle.trail.rotate_left(1);
                    particle.trail[AIR_PARTICLE_TRAIL_POINTS - 1] = particle.position;
                }
                particle.trail_accumulator -= AIR_PARTICLE_TRAIL_INTERVAL;
            }
            self.air_particles[index] = particle;
        }
    }

    fn resolve_column_collisions(&mut self) {
        for (x, y, radius, height) in COLUMNS {
            let ground = terrain_height(x, y);
            if self.position.z < ground + height && self.position.z + 0.18 > ground {
                let offset = Vec3::new(self.position.x - x, self.position.y - y, 0.0);
                let minimum_distance = radius + 0.18;
                let distance = offset.length();
                if distance < minimum_distance {
                    let normal = if distance > 0.0001 {
                        offset * (1.0 / distance)
                    } else {
                        Vec3::new(1.0, 0.0, 0.0)
                    };
                    self.position.x = x + normal.x * minimum_distance;
                    self.position.y = y + normal.y * minimum_distance;
                    let inward_speed = self.velocity.x * normal.x + self.velocity.y * normal.y;
                    if inward_speed < 0.0 {
                        self.velocity.x -= normal.x * inward_speed * 1.3;
                        self.velocity.y -= normal.y * inward_speed * 1.3;
                    }
                }
            }
        }
    }

    fn autopilot(&self, max_thrust: f32) -> (f32, f32, f32, f32) {
        if self.battery_wh <= 0.0 {
            return (0.0, 0.0, 0.0, 0.0);
        }

        let error = self.waypoint() - self.position;
        let acceleration_x = (error.x * 0.8 - self.velocity.x * 1.1).clamp(-3.0, 3.0);
        let acceleration_y = (error.y * 0.8 - self.velocity.y * 1.1).clamp(-3.0, 3.0);
        let acceleration_z = (error.z * 2.2 - self.velocity.z * 1.5).clamp(-5.0, 4.0);

        let (sin_yaw, cos_yaw) = self.attitude.z.sin_cos();
        let target_pitch = ((acceleration_x * cos_yaw + acceleration_y * sin_yaw) / GRAVITY)
            .atan()
            .clamp(-0.35, 0.35);
        let target_roll = ((acceleration_x * sin_yaw - acceleration_y * cos_yaw) / GRAVITY)
            .atan()
            .clamp(-0.35, 0.35);
        let roll = ((target_roll - self.attitude.x) * 1.8 - self.angular_velocity.x * 0.75)
            .clamp(-0.055, 0.055);
        let pitch = ((target_pitch - self.attitude.y) * 1.8 - self.angular_velocity.y * 0.75)
            .clamp(-0.055, 0.055);
        let yaw = (-self.attitude.z * 0.8 - self.angular_velocity.z * 0.5).clamp(-0.025, 0.025);

        let vertical_alignment = (self.attitude.x.cos() * self.attitude.y.cos()).clamp(0.5, 1.0);
        let required_force =
            VEHICLE_MASS * (GRAVITY + acceleration_z).max(0.0) / vertical_alignment;
        let collective = (required_force / (4.0 * max_thrust)).sqrt().clamp(0.0, 1.0);
        (collective, roll, pitch, yaw)
    }
}

fn rotor_thrust(revolutions_per_second: f32, diameter: f32, thrust_coefficient: f32) -> f32 {
    AIR_DENSITY * thrust_coefficient * revolutions_per_second.powi(2) * diameter.powi(4)
}

fn maximum_rotor_thrust() -> f32 {
    rotor_thrust(MAX_RPM / 60.0, ROTOR_DIAMETER, ROTOR_CT)
}

fn rotor_induced_airflow_at(simulation: &Simulation, point: Vec3) -> Vec3 {
    if !simulation.rotor_wake_visible {
        return Vec3::ZERO;
    }

    let arm_ends = [
        Vec3::new(ARM_LENGTH, ARM_LENGTH, 0.0),
        Vec3::new(ARM_LENGTH, -ARM_LENGTH, 0.0),
        Vec3::new(-ARM_LENGTH, ARM_LENGTH, 0.0),
        Vec3::new(-ARM_LENGTH, -ARM_LENGTH, 0.0),
    ];
    let axis = rotate(Vec3::new(0.0, 0.0, 1.0), simulation.attitude).normalized();
    let disk_radius = ROTOR_DIAMETER * 0.5;
    let disk_area = core::f32::consts::PI * (ROTOR_DIAMETER * 0.5).powi(2);
    let mut flow = Vec3::ZERO;
    for (index, arm) in arm_ends.into_iter().enumerate() {
        let rotor = simulation.position + rotate(arm, simulation.attitude);
        let relative = point - rotor;
        let axial_distance = relative.dot(axis);
        let radial = relative - axis * axial_distance;
        let radial_distance = radial.length();
        let spread = disk_radius + axial_distance.abs() * 0.28;
        let radial_weight = (-0.5 * (radial_distance / spread).powi(2)).exp();
        let axial_extent = if axial_distance >= 0.0 {
            (-axial_distance / 0.9).exp()
        } else {
            (axial_distance / 2.5).exp()
        };
        let attenuation = radial_weight * axial_extent;
        let revolutions_per_second = simulation.motor_rpm[index] / 60.0;
        let thrust = rotor_thrust(revolutions_per_second, ROTOR_DIAMETER, ROTOR_CT);
        let induced_velocity = (thrust / (2.0 * AIR_DENSITY * disk_area)).sqrt();
        let disk_profile = 1.0 - (axial_distance / 0.8).tanh();
        flow += axis * (-induced_velocity * disk_profile * attenuation);

        if radial_distance > 0.0001 {
            let radial_direction = radial * (1.0 / radial_distance);
            let inward_or_outward = if axial_distance > 0.0 { -1.0 } else { 1.0 };
            let radial_speed = 0.55
                * induced_velocity
                * (radial_distance / spread).min(1.5)
                * attenuation
                * inward_or_outward;
            flow += radial_direction * radial_speed;

            let downstream_blend = (-axial_distance / 0.12).clamp(0.0, 1.0);
            let spin_direction = [1.0, -1.0, -1.0, 1.0][index];
            let swirl = 0.2 * induced_velocity * attenuation * downstream_blend * spin_direction;
            flow += axis.cross(radial_direction) * swirl;
        }
    }
    flow
}

fn wind_tunnel_airflow_at(simulation: &Simulation, point: Vec3) -> Vec3 {
    let wind = simulation.wind_velocity();
    let relative = point - simulation.position;
    let safe_distance = relative.length().max(AIRFRAME_RADIUS);
    let radius_cubed = AIRFRAME_RADIUS.powi(3);
    let distance_cubed = safe_distance.powi(3);
    let distance_fifth = safe_distance.powi(5);
    let around_drone = wind * (1.0 + 0.5 * radius_cubed / distance_cubed)
        - relative * (1.5 * radius_cubed * wind.dot(relative) / distance_fifth);
    around_drone + rotor_induced_airflow_at(simulation, point)
}

fn terrain_height(x: f32, y: f32) -> f32 {
    let hill = |center_x: f32, center_y: f32, height: f32, width: f32| {
        let dx = x - center_x;
        let dy = y - center_y;
        height * (-(dx * dx + dy * dy) / width).exp()
    };
    hill(1.8, 3.5, 1.5, 4.5) + hill(5.8, -2.8, 1.2, 5.0) + hill(10.0, 3.7, 1.7, 3.5)
}

fn rotate(vector: Vec3, attitude: Vec3) -> Vec3 {
    let (sin_x, cos_x) = attitude.x.sin_cos();
    let (sin_y, cos_y) = attitude.y.sin_cos();
    let (sin_z, cos_z) = attitude.z.sin_cos();

    let x_rotated = Vec3::new(
        vector.x,
        vector.y * cos_x - vector.z * sin_x,
        vector.y * sin_x + vector.z * cos_x,
    );
    let y_rotated = Vec3::new(
        x_rotated.x * cos_y + x_rotated.z * sin_y,
        x_rotated.y,
        -x_rotated.x * sin_y + x_rotated.z * cos_y,
    );
    Vec3::new(
        y_rotated.x * cos_z - y_rotated.y * sin_z,
        y_rotated.x * sin_z + y_rotated.y * cos_z,
        y_rotated.z,
    )
}

static mut SIMULATION: Simulation = Simulation::new();
static mut RENDER_BUFFER: [f32; MAX_RENDER_VERTICES * RENDER_FLOATS_PER_VERTEX] =
    [0.0; MAX_RENDER_VERTICES * RENDER_FLOATS_PER_VERTEX];

fn with_simulation<T>(f: impl FnOnce(&mut Simulation) -> T) -> T {
    unsafe {
        let simulation = &mut *core::ptr::addr_of_mut!(SIMULATION);
        f(simulation)
    }
}

#[no_mangle]
pub extern "C" fn sim_reset() {
    with_simulation(|simulation| {
        let scenario = simulation.scenario;
        *simulation = Simulation::new();
        simulation.select_scenario(scenario);
    });
}

#[no_mangle]
pub extern "C" fn sim_set_scenario(scenario_id: u32) {
    with_simulation(|simulation| simulation.select_scenario(Scenario::from_id(scenario_id)));
}

#[no_mangle]
pub extern "C" fn sim_scenario() -> u32 {
    with_simulation(|simulation| simulation.scenario.id())
}

#[no_mangle]
pub extern "C" fn sim_tick(frame_seconds: f32) {
    with_simulation(|simulation| simulation.tick(frame_seconds));
}

#[no_mangle]
pub extern "C" fn sim_set_paused(paused: u32) {
    with_simulation(|simulation| simulation.paused = paused != 0);
}

#[no_mangle]
pub extern "C" fn sim_set_autonomy_enabled(enabled: u32) {
    with_simulation(|simulation| simulation.autonomy_enabled = enabled != 0);
}

#[no_mangle]
pub extern "C" fn sim_set_controls(roll: f32, pitch: f32, yaw: f32, throttle: f32) {
    with_simulation(|simulation| {
        simulation.controls = Controls {
            roll,
            pitch,
            yaw,
            throttle,
        };
    });
}

#[no_mangle]
pub extern "C" fn sim_set_wind(speed: f32, direction_degrees: f32) {
    with_simulation(|simulation| {
        simulation.wind_speed = if speed.is_finite() {
            speed.clamp(0.0, 20.0)
        } else {
            0.0
        };
        simulation.wind_direction_degrees = if direction_degrees.is_finite() {
            direction_degrees.rem_euclid(360.0)
        } else {
            0.0
        };
    });
}

#[no_mangle]
pub extern "C" fn sim_set_weather(rain: u32, fog: u32, snow: u32) {
    with_simulation(|simulation| {
        simulation.rain_enabled = rain != 0;
        simulation.fog_enabled = fog != 0;
        simulation.snow_enabled = snow != 0;
    });
}

#[no_mangle]
pub extern "C" fn sim_set_visualizations(airflow: u32, rotor_wake: u32) {
    with_simulation(|simulation| {
        simulation.airflow_visible = airflow != 0;
        simulation.rotor_wake_visible = rotor_wake != 0;
    });
}

#[no_mangle]
pub extern "C" fn sim_set_flow_visualization(mode: u32) {
    with_simulation(|simulation| {
        simulation.flow_visualization = FlowVisualization::from_id(mode);
    });
}

#[no_mangle]
pub extern "C" fn sim_position_x() -> f32 {
    with_simulation(|simulation| simulation.position.x)
}

#[no_mangle]
pub extern "C" fn sim_position_y() -> f32 {
    with_simulation(|simulation| simulation.position.y)
}

#[no_mangle]
pub extern "C" fn sim_position_z() -> f32 {
    with_simulation(|simulation| simulation.position.z)
}

#[no_mangle]
pub extern "C" fn sim_attitude_x() -> f32 {
    with_simulation(|simulation| simulation.attitude.x)
}

#[no_mangle]
pub extern "C" fn sim_attitude_y() -> f32 {
    with_simulation(|simulation| simulation.attitude.y)
}

#[no_mangle]
pub extern "C" fn sim_attitude_z() -> f32 {
    with_simulation(|simulation| simulation.attitude.z)
}

#[no_mangle]
pub extern "C" fn sim_velocity() -> f32 {
    with_simulation(|simulation| simulation.velocity.length())
}

#[no_mangle]
pub extern "C" fn sim_battery_wh() -> f32 {
    with_simulation(|simulation| simulation.battery_wh)
}

#[no_mangle]
pub extern "C" fn sim_elapsed_seconds() -> f32 {
    with_simulation(|simulation| simulation.elapsed_seconds)
}

#[no_mangle]
pub extern "C" fn sim_motor_rpm(index: u32) -> f32 {
    with_simulation(|simulation| {
        simulation
            .motor_rpm
            .get(index as usize)
            .copied()
            .unwrap_or(0.0)
    })
}

#[no_mangle]
pub extern "C" fn sim_autonomy_enabled() -> u32 {
    with_simulation(|simulation| u32::from(simulation.autonomy_enabled))
}

#[no_mangle]
pub extern "C" fn sim_waypoint_index() -> u32 {
    with_simulation(|simulation| simulation.waypoint_index as u32)
}

#[no_mangle]
pub extern "C" fn sim_waypoint_count() -> u32 {
    WAYPOINTS.len() as u32
}

#[no_mangle]
pub extern "C" fn sim_waypoints_completed() -> u32 {
    with_simulation(|simulation| simulation.waypoints_completed.min(u32::MAX as u64) as u32)
}

#[no_mangle]
pub extern "C" fn sim_waypoint_lap_count() -> u32 {
    with_simulation(|simulation| {
        (simulation.waypoints_completed / WAYPOINTS.len() as u64).min(u32::MAX as u64) as u32
    })
}

#[no_mangle]
pub extern "C" fn sim_waypoint_x() -> f32 {
    with_simulation(|simulation| simulation.waypoint().x)
}

#[no_mangle]
pub extern "C" fn sim_waypoint_y() -> f32 {
    with_simulation(|simulation| simulation.waypoint().y)
}

#[no_mangle]
pub extern "C" fn sim_waypoint_z() -> f32 {
    with_simulation(|simulation| simulation.waypoint().z)
}

#[no_mangle]
pub extern "C" fn sim_waypoint_reached() -> u32 {
    with_simulation(|simulation| u32::from(simulation.all_waypoints_reached()))
}

#[no_mangle]
pub extern "C" fn sim_render_buffer_ptr() -> *const f32 {
    core::ptr::addr_of!(RENDER_BUFFER).cast::<f32>()
}

#[no_mangle]
pub extern "C" fn sim_render_vertices() -> u32 {
    let simulation = with_simulation(|simulation| *simulation);
    let buffer = core::ptr::addr_of_mut!(RENDER_BUFFER).cast::<f32>();
    let mut writer = VertexWriter {
        buffer,
        vertex_count: 0,
    };
    render_scene(&simulation, &mut writer);
    writer.vertex_count as u32
}

struct VertexWriter {
    buffer: *mut f32,
    vertex_count: usize,
}

impl VertexWriter {
    fn line(&mut self, start: Vec3, end: Vec3, color: [f32; 4]) {
        self.vertex(start, color);
        self.vertex(end, color);
    }

    fn vertex(&mut self, position: Vec3, color: [f32; 4]) {
        if self.vertex_count >= MAX_RENDER_VERTICES {
            return;
        }
        let values = [
            position.x, position.y, position.z, color[0], color[1], color[2], color[3],
        ];
        let offset = self.vertex_count * RENDER_FLOATS_PER_VERTEX;
        unsafe {
            for (index, value) in values.into_iter().enumerate() {
                self.buffer.add(offset + index).write(value);
            }
        }
        self.vertex_count += 1;
    }
}

fn flow_plane_point(
    origin: Vec3,
    right: Vec3,
    forward: Vec3,
    normal: Vec3,
    x: f32,
    y: f32,
    height: f32,
) -> Vec3 {
    origin + right * x + forward * y + normal * height
}

fn render_pressure_map(simulation: &Simulation, writer: &mut VertexWriter) {
    let wind_speed_squared = simulation.wind_velocity().length().powi(2).max(0.25);
    let right = rotate(Vec3::new(1.0, 0.0, 0.0), simulation.attitude).normalized();
    let forward = rotate(Vec3::new(0.0, 1.0, 0.0), simulation.attitude).normalized();
    let normal = rotate(Vec3::new(0.0, 0.0, 1.0), simulation.attitude).normalized();
    let mark_length = 0.035;
    for x in -FLOW_VOLUME_DIVISIONS / 2..=FLOW_VOLUME_DIVISIONS / 2 {
        for y in -FLOW_VOLUME_DIVISIONS / 2..=FLOW_VOLUME_DIVISIONS / 2 {
            for z in -FLOW_VOLUME_DIVISIONS / 2..=FLOW_VOLUME_DIVISIONS / 2 {
                let point = flow_plane_point(
                    simulation.position,
                    right,
                    forward,
                    normal,
                    x as f32 * FLOW_VOLUME_SPACING,
                    y as f32 * FLOW_VOLUME_SPACING,
                    z as f32 * FLOW_VOLUME_SPACING,
                );
                let velocity = wind_tunnel_airflow_at(simulation, point);
                let pressure_coefficient = 1.0 - velocity.dot(velocity) / wind_speed_squared;
                let color = pressure_color(pressure_coefficient);
                writer.line(
                    point - right * mark_length,
                    point + right * mark_length,
                    color,
                );
                writer.line(
                    point - forward * mark_length,
                    point + forward * mark_length,
                    color,
                );
                writer.line(
                    point - normal * mark_length,
                    point + normal * mark_length,
                    color,
                );
            }
        }
    }
}

fn pressure_color(coefficient: f32) -> [f32; 4] {
    if coefficient < 0.0 {
        let mix = (-coefficient / 1.5).clamp(0.0, 1.0);
        [0.16 - mix * 0.08, 0.82 - mix * 0.58, 0.92 + mix * 0.08, 1.0]
    } else {
        let mix = coefficient.clamp(0.0, 1.0);
        [0.9 + mix * 0.1, 0.88 - mix * 0.64, 0.68 - mix * 0.57, 1.0]
    }
}

fn render_velocity_vectors(simulation: &Simulation, writer: &mut VertexWriter) {
    let axis = rotate(Vec3::new(0.0, 0.0, 1.0), simulation.attitude).normalized();
    let right = rotate(Vec3::new(1.0, 0.0, 0.0), simulation.attitude).normalized();
    let forward = rotate(Vec3::new(0.0, 1.0, 0.0), simulation.attitude).normalized();
    for x in -FLOW_VOLUME_DIVISIONS / 2..=FLOW_VOLUME_DIVISIONS / 2 {
        for y in -FLOW_VOLUME_DIVISIONS / 2..=FLOW_VOLUME_DIVISIONS / 2 {
            for z in -FLOW_VOLUME_DIVISIONS / 2..=FLOW_VOLUME_DIVISIONS / 2 {
                let point = flow_plane_point(
                    simulation.position,
                    right,
                    forward,
                    axis,
                    x as f32 * FLOW_VOLUME_SPACING,
                    y as f32 * FLOW_VOLUME_SPACING,
                    z as f32 * FLOW_VOLUME_SPACING,
                );
                let velocity = wind_tunnel_airflow_at(simulation, point);
                draw_velocity_arrow(writer, point, velocity, axis);
            }
        }
    }
}

fn draw_velocity_arrow(writer: &mut VertexWriter, start: Vec3, velocity: Vec3, axis: Vec3) {
    let speed = velocity.length();
    if speed < 0.05 {
        return;
    }
    let direction = velocity * (1.0 / speed);
    let end = start + direction * (0.1 + (speed * 0.018).clamp(0.0, 0.2));
    let axial_speed = velocity.dot(axis);
    let color = if axial_speed < -0.5 {
        [1.0, 0.48, 0.2, 0.95]
    } else if axial_speed > 0.5 {
        [0.9, 0.78, 0.24, 0.95]
    } else {
        [0.24, 0.82, 1.0, 0.9]
    };
    writer.line(start, end, color);

    let reference = if direction.z.abs() < 0.9 {
        Vec3::new(0.0, 0.0, 1.0)
    } else {
        Vec3::new(1.0, 0.0, 0.0)
    };
    let side = direction.cross(reference).normalized();
    let tip = end - direction * 0.055;
    writer.line(end, tip + side * 0.025, color);
    writer.line(end, tip - side * 0.025, color);
}

fn render_scene(simulation: &Simulation, writer: &mut VertexWriter) {
    if simulation.airflow_visible || simulation.rotor_wake_visible {
        render_airflow(simulation, writer);
    }
    if simulation.rain_enabled {
        render_precipitation(simulation, writer, false);
    }
    if simulation.snow_enabled {
        render_precipitation(simulation, writer, true);
    }

    fn render_airflow(simulation: &Simulation, writer: &mut VertexWriter) {
        let wind = simulation.wind_velocity();
        if simulation.scenario == Scenario::WindTunnel {
            if !simulation.airflow_visible || wind.length() <= 0.05 {
                return;
            }
            match simulation.flow_visualization {
                FlowVisualization::Particles => {
                    for particle in &simulation.air_particles {
                        if particle.trail_sample_count < AIR_PARTICLE_TRAIL_POINTS {
                            continue;
                        }
                        for trail_step in 0..AIR_PARTICLE_TRAIL_POINTS - 1 {
                            let brightness =
                                (trail_step + 1) as f32 / (AIR_PARTICLE_TRAIL_POINTS - 1) as f32;
                            let color = [
                                0.18 + brightness * 0.18,
                                0.62 + brightness * 0.34,
                                0.88 + brightness * 0.12,
                                0.35 + brightness * 0.6,
                            ];
                            writer.line(
                                particle.trail[trail_step],
                                particle.trail[trail_step + 1],
                                color,
                            );
                        }
                        writer.line(
                            particle.trail[AIR_PARTICLE_TRAIL_POINTS - 1],
                            particle.position,
                            [0.36, 0.96, 1.0, 1.0],
                        );
                    }
                }
                FlowVisualization::Pressure => render_pressure_map(simulation, writer),
                FlowVisualization::Velocity => render_velocity_vectors(simulation, writer),
            }
            return;
        }

        if simulation.airflow_visible && wind.length() > 0.05 {
            let color = [0.27, 0.72, 0.86, 0.65];
            for x in -3i32..=3 {
                for y in -3i32..=3 {
                    let origin = simulation.position
                        + Vec3::new(x as f32, y as f32, 0.65 + (x.abs() % 2) as f32 * 0.45);
                    let flow = airflow_at(simulation, origin);
                    let end = origin + flow * 0.16;
                    writer.line(origin, end, color);
                    draw_arrow_head(writer, origin, end, color);
                }
            }
        }

        if simulation.scenario == Scenario::WindTunnel || !simulation.rotor_wake_visible {
            return;
        }

        let arm_ends = [
            Vec3::new(ARM_LENGTH, ARM_LENGTH, 0.0),
            Vec3::new(ARM_LENGTH, -ARM_LENGTH, 0.0),
            Vec3::new(-ARM_LENGTH, ARM_LENGTH, 0.0),
            Vec3::new(-ARM_LENGTH, -ARM_LENGTH, 0.0),
        ];
        for (index, arm) in arm_ends.into_iter().enumerate() {
            if simulation.motor_rpm[index] < 100.0 {
                continue;
            }
            let rotor = simulation.position + rotate(arm, simulation.attitude);
            let color = [0.2, 0.82, 1.0, 0.9];
            for stream in 0..6 {
                let phase =
                    core::f32::consts::TAU * stream as f32 / 6.0 + simulation.elapsed_seconds * 1.7;
                let mut previous = rotor + Vec3::new(0.045 * phase.cos(), 0.045 * phase.sin(), 0.0);
                for step in 1..=12 {
                    let depth = step as f32 * 0.16;
                    let angle = phase + depth * 1.6;
                    let radius = 0.045 + depth * 0.12;
                    let next = Vec3::new(
                        rotor.x + radius * angle.cos() + wind.x * depth * 0.05,
                        rotor.y + radius * angle.sin() + wind.y * depth * 0.05,
                        rotor.z - depth,
                    );
                    writer.line(previous, next, color);
                    previous = next;
                }
            }
        }
    }

    fn airflow_at(simulation: &Simulation, point: Vec3) -> Vec3 {
        simulation.wind_velocity() + rotor_induced_airflow_at(simulation, point)
    }

    fn draw_arrow_head(writer: &mut VertexWriter, start: Vec3, end: Vec3, color: [f32; 4]) {
        let direction = Vec3::new(end.x - start.x, end.y - start.y, 0.0).normalized();
        if direction.length() < 0.001 {
            return;
        }
        let side = Vec3::new(-direction.y, direction.x, 0.0);
        writer.line(end, end - direction * 0.06 + side * 0.035, color);
        writer.line(end, end - direction * 0.06 - side * 0.035, color);
    }

    fn render_precipitation(simulation: &Simulation, writer: &mut VertexWriter, snow: bool) {
        let count = if snow { 100 } else { 160 };
        let fall_speed = if snow { 1.3 } else { 8.0 };
        let wind = simulation.wind_velocity();
        let color = if snow {
            [0.85, 0.93, 1.0, 0.85]
        } else {
            [0.45, 0.72, 0.9, 0.68]
        };
        for index in 0..count {
            let seed = index as f32;
            let unit_x = (seed * 127.1).sin().abs().fract();
            let unit_y = (seed * 311.7 + 9.2).sin().abs().fract();
            let phase =
                (seed * 0.618 + simulation.elapsed_seconds * fall_speed / 8.0).rem_euclid(1.0);
            let x = simulation.position.x - 6.0 + unit_x * 12.0 + wind.x * phase * 0.4;
            let y = simulation.position.y - 5.0 + unit_y * 10.0 + wind.y * phase * 0.4;
            let z = terrain_height(x, y) + 0.5 + (1.0 - phase) * 6.0;
            let drift = if snow { 0.035 } else { 0.012 };
            let start = Vec3::new(x, y, z);
            let end = Vec3::new(
                x + wind.x * drift,
                y + wind.y * drift,
                z - if snow { 0.045 } else { 0.22 },
            );
            writer.line(start, end, color);
        }
    }

    if simulation.scenario == Scenario::WindTunnel {
        return;
    }

    for (index, target) in WAYPOINTS.iter().enumerate() {
        let color = if index < simulation.waypoint_index {
            [0.25, 0.95, 0.55, 1.0]
        } else if index == simulation.waypoint_index {
            [1.0, 0.72, 0.18, 1.0]
        } else {
            [0.43, 0.58, 0.69, 1.0]
        };
        writer.line(
            *target + Vec3::new(-0.45, 0.0, 0.0),
            *target + Vec3::new(0.45, 0.0, 0.0),
            color,
        );
        writer.line(
            *target + Vec3::new(0.0, -0.45, 0.0),
            *target + Vec3::new(0.0, 0.45, 0.0),
            color,
        );
        writer.line(
            Vec3::new(target.x, target.y, terrain_height(target.x, target.y)),
            *target,
            color,
        );
        let next = WAYPOINTS[(index + 1) % WAYPOINTS.len()];
        writer.line(*target, next, [0.35, 0.48, 0.57, 0.6]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fixed_step_is_independent_of_frame_partitioning() {
        let mut regular = Simulation::new();
        let mut partitioned = Simulation::new();
        for _ in 0..120 {
            regular.tick(1.0 / 120.0);
        }
        for _ in 0..60 {
            partitioned.tick(1.0 / 60.0);
        }
        assert!((regular.position.z - partitioned.position.z).abs() < 0.0001);
        assert!((regular.velocity.z - partitioned.velocity.z).abs() < 0.0001);
    }

    #[test]
    fn autonomous_quadcopter_reaches_waypoint() {
        let mut simulation = Simulation::new();
        for _ in 0..120 * 45 {
            simulation.tick(FIXED_DT);
            if simulation.waypoint_index > 0 {
                break;
            }
        }
        assert!(
            simulation.waypoint_index > 0,
            "drone did not reach first waypoint"
        );
        assert!((simulation.position - WAYPOINTS[0]).length() < 0.45);
    }

    #[test]
    fn paused_simulation_does_not_advance() {
        let mut simulation = Simulation::new();
        simulation.paused = true;
        simulation.tick(1.0);
        assert_eq!(simulation.position, Vec3::new(0.0, 0.0, 0.23));
        assert_eq!(simulation.elapsed_seconds, 0.0);
    }

    #[test]
    fn rotor_thrust_grows_with_rotational_speed() {
        let half_speed = rotor_thrust(MAX_RPM / 120.0, ROTOR_DIAMETER, ROTOR_CT);
        let full_speed = maximum_rotor_thrust();
        assert!(full_speed > half_speed * 3.9);
    }

    #[test]
    fn autonomous_quadcopter_loops_through_six_waypoints() {
        let mut simulation = Simulation::new();
        for _ in 0..120 * 180 {
            simulation.tick(FIXED_DT);
            if simulation.waypoints_completed > WAYPOINTS.len() as u64 {
                break;
            }
        }
        assert!(simulation.waypoints_completed > WAYPOINTS.len() as u64,
            "drone did not complete a lap and return to waypoint 1: completed {}, index {}, position {:?}, speed {}, battery {}",
            simulation.waypoints_completed,
            simulation.waypoint_index,
            simulation.position,
            simulation.velocity.length(),
            simulation.battery_wh);
        assert_eq!(simulation.waypoint_index, 1);
    }

    #[test]
    fn wind_tunnel_holds_drone_stationary_against_airflow() {
        let mut simulation = Simulation::new();
        simulation.select_scenario(Scenario::WindTunnel);
        let held_position = simulation.position;
        for _ in 0..120 * 10 {
            simulation.tick(FIXED_DT);
        }
        assert_eq!(simulation.position, held_position);
        assert_eq!(simulation.velocity, Vec3::ZERO);
        assert!(simulation.attitude.y > 0.0);
        assert!(simulation.motor_rpm.iter().all(|rpm| *rpm > 1000.0));
        assert!(simulation.elapsed_seconds >= 9.99);
    }

    #[test]
    fn wind_tunnel_particles_form_six_inlet_waves_and_respond_to_rotor_wake() {
        let mut with_wake = Simulation::new();
        with_wake.select_scenario(Scenario::WindTunnel);
        assert_eq!(with_wake.air_particles.len(), 384);
        for wave in 1..AIR_PARTICLE_WAVE_COUNT {
            let prior = with_wake.air_particles[(wave - 1) * AIR_PARTICLES_PER_WAVE]
                .position
                .x;
            let current = with_wake.air_particles[wave * AIR_PARTICLES_PER_WAVE]
                .position
                .x;
            assert!(prior > current, "particle wave {wave} is not staggered");
        }

        let mut without_wake = with_wake;
        without_wake.rotor_wake_visible = false;
        for _ in 0..120 {
            with_wake.step_wind_tunnel(FIXED_DT);
            without_wake.step_wind_tunnel(FIXED_DT);
        }
        assert!(with_wake
            .air_particles
            .iter()
            .zip(without_wake.air_particles.iter())
            .any(|(with, without)| with.position != without.position));
    }

    #[test]
    fn rotor_flow_draws_air_into_the_disk_and_accelerates_its_downwash() {
        let mut simulation = Simulation::new();
        simulation.select_scenario(Scenario::WindTunnel);
        let rotor = simulation.position
            + rotate(Vec3::new(ARM_LENGTH, ARM_LENGTH, 0.0), simulation.attitude);
        let axis = rotate(Vec3::new(0.0, 0.0, 1.0), simulation.attitude).normalized();
        let radial = rotate(Vec3::new(1.0, 0.0, 0.0), simulation.attitude).normalized();
        let above = rotor + axis * 0.2 + radial * 0.07;
        let below = rotor - axis * 0.2 + radial * 0.07;
        let inflow = rotor_induced_airflow_at(&simulation, above);
        let downwash = rotor_induced_airflow_at(&simulation, below);

        assert!(inflow.dot(axis) < 0.0);
        assert!(inflow.dot(radial) < 0.0);
        assert!(downwash.dot(axis) < inflow.dot(axis));
        assert!(downwash.dot(radial) > 0.0);
    }

    #[test]
    fn tunnel_particles_are_carried_from_rotor_inflow_into_downwash() {
        let mut with_rotors = Simulation::new();
        with_rotors.select_scenario(Scenario::WindTunnel);
        with_rotors.wind_speed = 0.1;
        let mut without_rotors = with_rotors;
        without_rotors.rotor_wake_visible = false;

        let rotor = with_rotors.position
            + rotate(Vec3::new(ARM_LENGTH, ARM_LENGTH, 0.0), with_rotors.attitude);
        let axis = rotate(Vec3::new(0.0, 0.0, 1.0), with_rotors.attitude).normalized();
        let radial = rotate(Vec3::new(1.0, 0.0, 0.0), with_rotors.attitude).normalized();
        let seed = rotor + axis * 0.2 + radial * 0.07;
        for particle in with_rotors.air_particles.iter_mut() {
            particle.position = seed;
        }
        without_rotors.air_particles = with_rotors.air_particles;

        for _ in 0..20 {
            with_rotors.update_air_particles(FIXED_DT);
            without_rotors.update_air_particles(FIXED_DT);
        }
        let rotor_displacement = (with_rotors.air_particles[0].position - seed).dot(axis);
        let ambient_displacement = (without_rotors.air_particles[0].position - seed).dot(axis);
        assert!(rotor_displacement < ambient_displacement - 0.3);
    }

    #[test]
    fn wind_tunnel_air_particles_move_and_render_as_trails() {
        let mut simulation = Simulation::new();
        simulation.select_scenario(Scenario::WindTunnel);
        simulation.rotor_wake_visible = false;
        let old_position = simulation.air_particles[0].position;
        simulation.step_wind_tunnel(FIXED_DT);
        assert_ne!(simulation.air_particles[0].position, old_position);

        let mut buffer = [0.0; MAX_RENDER_VERTICES * RENDER_FLOATS_PER_VERTEX];
        let mut writer = VertexWriter {
            buffer: buffer.as_mut_ptr(),
            vertex_count: 0,
        };
        simulation.rotor_wake_visible = true;
        render_scene(&simulation, &mut writer);
        assert!(writer.vertex_count > AIR_PARTICLE_COUNT * AIR_PARTICLE_TRAIL_POINTS);
        assert!(buffer[..writer.vertex_count * RENDER_FLOATS_PER_VERTEX]
            .iter()
            .all(|value| value.is_finite()));

        simulation.airflow_visible = false;
        writer.vertex_count = 0;
        render_scene(&simulation, &mut writer);
        assert_eq!(writer.vertex_count, 0);

        simulation.airflow_visible = true;
        simulation.rain_enabled = true;
        simulation.snow_enabled = true;
        writer.vertex_count = 0;
        render_scene(&simulation, &mut writer);
        assert!(writer.vertex_count <= MAX_RENDER_VERTICES);
    }

    #[test]
    fn wind_tunnel_pressure_and_velocity_modes_render_distinct_fields() {
        let mut simulation = Simulation::new();
        simulation.select_scenario(Scenario::WindTunnel);
        let mut pressure_buffer = [0.0; MAX_RENDER_VERTICES * RENDER_FLOATS_PER_VERTEX];
        let mut pressure_writer = VertexWriter {
            buffer: pressure_buffer.as_mut_ptr(),
            vertex_count: 0,
        };
        simulation.flow_visualization = FlowVisualization::Pressure;
        render_scene(&simulation, &mut pressure_writer);

        let mut velocity_buffer = [0.0; MAX_RENDER_VERTICES * RENDER_FLOATS_PER_VERTEX];
        let mut velocity_writer = VertexWriter {
            buffer: velocity_buffer.as_mut_ptr(),
            vertex_count: 0,
        };
        simulation.flow_visualization = FlowVisualization::Velocity;
        render_scene(&simulation, &mut velocity_writer);

        assert_eq!(pressure_writer.vertex_count, 7 * 7 * 7 * 3 * 2);
        assert!(velocity_writer.vertex_count > 0);
        assert!(velocity_writer.vertex_count <= 7 * 7 * 7 * 6);
        let pressure_data =
            &pressure_buffer[..pressure_writer.vertex_count * RENDER_FLOATS_PER_VERTEX];
        let velocity_data =
            &velocity_buffer[..velocity_writer.vertex_count * RENDER_FLOATS_PER_VERTEX];
        assert_ne!(pressure_data, velocity_data);
    }

    #[test]
    fn wind_changes_relative_air_drag() {
        let mut calm = Simulation::new();
        let mut windy = Simulation::new();
        calm.position.z = 5.0;
        windy.position.z = 5.0;
        windy.wind_speed = 8.0;
        windy.wind_direction_degrees = 0.0;
        calm.motor_rpm.fill(MAX_RPM);
        windy.motor_rpm.fill(MAX_RPM);
        calm.autonomy_enabled = false;
        windy.autonomy_enabled = false;
        calm.controls.throttle = 0.5;
        windy.controls.throttle = 0.5;
        for _ in 0..120 {
            calm.step(FIXED_DT);
            windy.step(FIXED_DT);
        }
        assert!(windy.velocity.x > calm.velocity.x);
    }

    #[test]
    fn drone_is_kept_above_hills_and_out_of_columns() {
        let mut simulation = Simulation::new();
        simulation.position = Vec3::new(1.8, 3.5, 0.2);
        simulation.velocity = Vec3::new(0.0, 0.0, -1.0);
        simulation.step(FIXED_DT);
        assert!(simulation.position.z >= terrain_height(1.8, 3.5) + 0.18);

        let (x, y, radius, height) = COLUMNS[0];
        simulation.position = Vec3::new(x, y, terrain_height(x, y) + height / 2.0);
        simulation.resolve_column_collisions();
        let distance =
            Vec3::new(simulation.position.x - x, simulation.position.y - y, 0.0).length();
        assert!(distance >= radius + 0.18 - 0.0001);
    }

    #[test]
    fn rotor_wake_draws_finite_flow_vertices() {
        let mut simulation = Simulation::new();
        simulation.motor_rpm = [MAX_RPM; 4];
        let mut buffer = [0.0; MAX_RENDER_VERTICES * RENDER_FLOATS_PER_VERTEX];
        let mut writer = VertexWriter {
            buffer: buffer.as_mut_ptr(),
            vertex_count: 0,
        };
        render_scene(&simulation, &mut writer);
        assert!(writer.vertex_count > 500);
        assert!(buffer[..writer.vertex_count * RENDER_FLOATS_PER_VERTEX]
            .iter()
            .all(|value| value.is_finite()));
    }

    #[test]
    fn rain_and_snow_add_animated_scene_particles() {
        let mut clear = Simulation::new();
        let clear_vertices = rendered_vertex_count(&clear);
        clear.rain_enabled = true;
        clear.snow_enabled = true;
        clear.elapsed_seconds = 1.25;
        let weather_vertices = rendered_vertex_count(&clear);
        assert!(weather_vertices >= clear_vertices + 260);
    }

    #[test]
    fn rotor_wake_can_be_visualized_without_ambient_flow_vectors() {
        let mut simulation = Simulation::new();
        simulation.motor_rpm = [MAX_RPM; 4];
        simulation.airflow_visible = false;
        simulation.rotor_wake_visible = true;
        let wake_vertices = rendered_vertex_count(&simulation);
        simulation.rotor_wake_visible = false;
        let no_flow_vertices = rendered_vertex_count(&simulation);
        assert!(wake_vertices > no_flow_vertices);
    }

    fn rendered_vertex_count(simulation: &Simulation) -> usize {
        let mut buffer = [0.0; MAX_RENDER_VERTICES * RENDER_FLOATS_PER_VERTEX];
        let mut writer = VertexWriter {
            buffer: buffer.as_mut_ptr(),
            vertex_count: 0,
        };
        render_scene(simulation, &mut writer);
        writer.vertex_count
    }
}
