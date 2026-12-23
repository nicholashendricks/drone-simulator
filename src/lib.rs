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
const MAX_RENDER_VERTICES: usize = 2048;
const RENDER_FLOATS_PER_VERTEX: usize = 7;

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
    position: Vec3,
    velocity: Vec3,
    attitude: Vec3,
    angular_velocity: Vec3,
    waypoint: Vec3,
    motor_rpm: [f32; 4],
    controls: Controls,
    battery_wh: f32,
    accumulator: f32,
    elapsed_seconds: f32,
    autonomy_enabled: bool,
    paused: bool,
    waypoint_reached: bool,
}

impl Simulation {
    const fn new() -> Self {
        Self {
            position: Vec3::new(0.0, 0.0, 0.18),
            velocity: Vec3::ZERO,
            attitude: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            waypoint: Vec3::new(8.0, 0.0, 2.0),
            motor_rpm: [0.0; 4],
            controls: Controls {
                roll: 0.0,
                pitch: 0.0,
                yaw: 0.0,
                throttle: 0.0,
            },
            battery_wh: BATTERY_CAPACITY_WH,
            accumulator: 0.0,
            elapsed_seconds: 0.0,
            autonomy_enabled: true,
            paused: false,
            waypoint_reached: false,
        }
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
            let command = (collective + roll * side - pitch * fore + yaw * spin).clamp(0.0, 1.0);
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

        let drag = self.velocity * (-0.5 * AIR_DENSITY * 0.09 * self.velocity.length());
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

        if self.position.z < 0.18 {
            self.position.z = 0.18;
            if self.velocity.z < 0.0 {
                self.velocity.z = 0.0;
            }
            self.velocity.x *= (1.0 - 4.0 * dt).max(0.0);
            self.velocity.y *= (1.0 - 4.0 * dt).max(0.0);
        }

        self.battery_wh =
            (self.battery_wh - power_watts * dt / 3600.0).clamp(0.0, BATTERY_CAPACITY_WH);
        self.elapsed_seconds += dt;

        if (self.position - self.waypoint).length() < 0.45 && self.velocity.length() < 0.55 {
            self.waypoint_reached = true;
        }
    }

    fn autopilot(&self, max_thrust: f32) -> (f32, f32, f32, f32) {
        if self.battery_wh <= 0.0 {
            return (0.0, 0.0, 0.0, 0.0);
        }

        let error = self.waypoint - self.position;
        let acceleration_x = (error.x * 0.8 - self.velocity.x * 1.1).clamp(-3.0, 3.0);
        let acceleration_y = (error.y * 0.8 - self.velocity.y * 1.1).clamp(-3.0, 3.0);
        let acceleration_z = (error.z * 2.2 - self.velocity.z * 1.5).clamp(-5.0, 4.0);

        let target_pitch = (acceleration_x / GRAVITY).atan().clamp(-0.35, 0.35);
        let target_roll = (-acceleration_y / GRAVITY).atan().clamp(-0.35, 0.35);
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
    with_simulation(|simulation| *simulation = Simulation::new());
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
pub extern "C" fn sim_set_waypoint(x: f32, y: f32, z: f32) {
    with_simulation(|simulation| {
        simulation.waypoint = Vec3::new(x, y, z);
        simulation.waypoint_reached = false;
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
pub extern "C" fn sim_waypoint_reached() -> u32 {
    with_simulation(|simulation| u32::from(simulation.waypoint_reached))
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

fn render_scene(simulation: &Simulation, writer: &mut VertexWriter) {
    let grid_color = [0.19, 0.24, 0.31, 1.0];
    for x in -5..=15 {
        writer.line(
            Vec3::new(x as f32, -10.0, 0.0),
            Vec3::new(x as f32, 10.0, 0.0),
            grid_color,
        );
    }
    for y in -10..=10 {
        writer.line(
            Vec3::new(-5.0, y as f32, 0.0),
            Vec3::new(15.0, y as f32, 0.0),
            grid_color,
        );
    }

    writer.line(
        Vec3::new(-5.0, 0.0, 0.015),
        Vec3::new(15.0, 0.0, 0.015),
        [0.85, 0.25, 0.2, 1.0],
    );
    writer.line(
        Vec3::new(0.0, -10.0, 0.015),
        Vec3::new(0.0, 10.0, 0.015),
        [0.25, 0.7, 0.35, 1.0],
    );

    let center = simulation.position;
    let arm_ends = [
        Vec3::new(ARM_LENGTH, ARM_LENGTH, 0.0),
        Vec3::new(ARM_LENGTH, -ARM_LENGTH, 0.0),
        Vec3::new(-ARM_LENGTH, ARM_LENGTH, 0.0),
        Vec3::new(-ARM_LENGTH, -ARM_LENGTH, 0.0),
    ];
    let arm_color = [0.78, 0.85, 0.96, 1.0];
    for arm in arm_ends {
        writer.line(center, center + rotate(arm, simulation.attitude), arm_color);
    }

    for index in 0..4 {
        let motor_center = center + rotate(arm_ends[index], simulation.attitude);
        let rotor_color = if simulation.motor_rpm[index] > 100.0 {
            [0.25, 0.78, 1.0, 1.0]
        } else {
            [0.68, 0.75, 0.84, 1.0]
        };
        let mut previous = Vec3::new(ROTOR_DIAMETER * 0.5, 0.0, 0.0);
        for segment in 1..=20 {
            let angle = core::f32::consts::TAU * segment as f32 / 20.0;
            let next = Vec3::new(
                ROTOR_DIAMETER * 0.5 * angle.cos(),
                ROTOR_DIAMETER * 0.5 * angle.sin(),
                0.0,
            );
            writer.line(
                motor_center + rotate(previous, simulation.attitude),
                motor_center + rotate(next, simulation.attitude),
                rotor_color,
            );
            previous = next;
        }
    }

    let target = simulation.waypoint;
    let target_color = if simulation.waypoint_reached {
        [0.25, 0.95, 0.55, 1.0]
    } else {
        [1.0, 0.72, 0.18, 1.0]
    };
    writer.line(
        target + Vec3::new(-0.45, 0.0, 0.0),
        target + Vec3::new(0.45, 0.0, 0.0),
        target_color,
    );
    writer.line(
        target + Vec3::new(0.0, -0.45, 0.0),
        target + Vec3::new(0.0, 0.45, 0.0),
        target_color,
    );
    writer.line(Vec3::new(target.x, target.y, 0.0), target, target_color);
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
            if simulation.waypoint_reached {
                break;
            }
        }
        assert!(simulation.waypoint_reached, "drone did not reach waypoint");
        assert!((simulation.position - simulation.waypoint).length() < 0.45);
    }

    #[test]
    fn paused_simulation_does_not_advance() {
        let mut simulation = Simulation::new();
        simulation.paused = true;
        simulation.tick(1.0);
        assert_eq!(simulation.position, Vec3::new(0.0, 0.0, 0.18));
        assert_eq!(simulation.elapsed_seconds, 0.0);
    }

    #[test]
    fn rotor_thrust_grows_with_rotational_speed() {
        let half_speed = rotor_thrust(MAX_RPM / 120.0, ROTOR_DIAMETER, ROTOR_CT);
        let full_speed = maximum_rotor_thrust();
        assert!(full_speed > half_speed * 3.9);
    }
}
