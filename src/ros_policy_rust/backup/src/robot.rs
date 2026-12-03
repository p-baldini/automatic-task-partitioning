//! Latest known robot readings, what they say about the surroundings, and the conversions between motion and wheel
//! speeds.
use std::f64::consts::PI;

pub const INTERWHEEL_DISTANCE: f64 = 0.08; // m, as in ros_thymio
pub const MAX_WHEEL_SPEED: f64 = 0.1; // m/s, ros_thymio's default max_wheel_speed
pub const ANGULAR_SPEED: f64 = 1.5; // rad/s
pub const STEP_DURATION: f64 = 0.1; // s, the control period
pub const THRESHOLD: f32 = 0.1; // proximity in [0,1] above which a sensor sees something

/// Left and right wheel speeds, in [-1,1].
pub type Motors = (f64, f64);

/// Latest known robot readings.
#[derive(Clone, Debug)]
pub struct Robot {
    pub step: u64,                     // steps since the start of the simulation
    pub proximity: Vec<f32>,           // 7 values in [0,1]: the 5 front sensors, left to right, then the 2 rear ones
    pub ground: Vec<f32>,              // left and right floor levels in [0,1]; empty until the first reading
    pub nest: Option<(f64, f64)>,      // vector [m] to the nest in the robot frame (x forward, y left); None if unknown
    pub neighbors: Vec<(f32, f32)>,    // (range [m], bearing [rad, positive left]) of the robots heard
}

impl Default for Robot {
    fn default() -> Self {
        Robot { step: 0, proximity: vec![0.0; 7], ground: Vec::new(), nest: None, neighbors: Vec::new() }
    }
}

/// Floor areas, as seen by the ground sensors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Zone {
    Nest,     // black disc on the left side (gray levels 0-1 out of 255)
    Gradient, // left side: darker and darker towards the nest (never exceeds 127/255 = 0.498)
    Source,   // uniform gray right side, where the preys are (128/255 = 0.502)
    Band,     // white vertical band in the middle of the arena
}

pub const ZONES: [Zone; 4] = [Zone::Nest, Zone::Gradient, Zone::Source, Zone::Band];

/// Whether `level` is in the [low, high) floor levels of `zone`.
pub fn contains(zone: Zone, level: f64) -> bool {
    let (low, high) = match zone {
        Zone::Nest => (f64::NEG_INFINITY, 0.005),
        Zone::Gradient => (0.005, 0.5),
        Zone::Source => (0.5, 0.75),
        Zone::Band => (0.75, f64::INFINITY),
    };
    low <= level && level < high
}

pub fn front(robot: &Robot) -> &[f32] {
    &robot.proximity[..5]
}

/// Highest reading among `sensors`.
pub fn peak(sensors: &[f32]) -> f32 {
    sensors.iter().copied().fold(f32::NEG_INFINITY, f32::max)
}

/// Whether the front sensors see anything.
pub fn sees(front: &[f32]) -> bool {
    peak(front) > THRESHOLD
}

/// Whether the front sensors see something wider than a prey (a prey excites at most 3 adjacent central ones).
pub fn is_wide(front: &[f32]) -> bool {
    let active = front.iter().filter(|&&f| f > THRESHOLD).count();
    active >= 4 || (active == 3 && (front[0] > THRESHOLD || front[4] > THRESHOLD))
}

/// Mean floor level under the ground sensors.
pub fn level(robot: &Robot) -> f64 {
    robot.ground.iter().map(|&g| g as f64).sum::<f64>() / robot.ground.len().max(1) as f64
}

/// Zone under the ground sensors, or None before the first reading.
pub fn zone(robot: &Robot) -> Option<Zone> {
    if robot.ground.iter().any(|&g| contains(Zone::Band, g as f64)) {
        return Some(Zone::Band); // straddling the band edges counts as band
    }
    // Mean level, i.e., the floor under the robot center (sensors straddling a zone edge split by the center)
    (!robot.ground.is_empty()).then(|| ZONES.into_iter().find(|&z| contains(z, level(robot)))).flatten()
}

/// (distance [m], bearing [rad wrt the robot facing, positive left]) of the nest; None if unknown.
pub fn nest_location(robot: &Robot) -> Option<(f64, f64)> {
    robot.nest.map(|(x, y)| (x.hypot(y), y.atan2(x)))
}

/// Wheel speeds that move with `magnitude` in [0,1] towards `angle` [rad, positive left].
pub fn heading(magnitude: f64, angle: f64) -> Motors {
    let angle = angle.sin().atan2(angle.cos()); // normalize to [-pi, pi]
    let linear = magnitude * angle.cos().max(0.0) * MAX_WHEEL_SPEED;
    let angular = angle.clamp(-ANGULAR_SPEED, ANGULAR_SPEED) * INTERWHEEL_DISTANCE / 2.0;
    speeds((linear - angular) / MAX_WHEEL_SPEED, (linear + angular) / MAX_WHEEL_SPEED)
}

/// Wheel speeds that move at `linear` [m/s] and `angular` [rad/s] (inverse of `direction`).
pub fn velocity(linear: f64, angular: f64) -> Motors {
    let half_turn = angular * INTERWHEEL_DISTANCE / 2.0;
    let wheel = |v: f64| (v / MAX_WHEEL_SPEED).clamp(-1.0, 1.0);
    speeds(wheel(linear - half_turn), wheel(linear + half_turn))
}

/// As `velocity`, but never forward while something wide is ahead: odometry would count pushing a wall as motion.
pub fn guarded(front: &[f32], linear: f64, angular: f64) -> Motors {
    velocity(if is_wide(front) { linear.min(0.0) } else { linear }, angular)
}

/// Linear [m/s] and angular [rad/s] speed the wheel speeds move the robot at.
pub fn direction((left, right): Motors) -> (f64, f64) {
    let (left, right) = (left * MAX_WHEEL_SPEED, right * MAX_WHEEL_SPEED);
    ((left + right) / 2.0, (right - left) / INTERWHEEL_DISTANCE)
}

fn speeds(left: f64, right: f64) -> Motors {
    let round = |v: f64| (v * 100.0).round() / 100.0;
    (round(left), round(right))
}

/// A full turn in place, in steps.
pub fn full_turn() -> u64 {
    (2.0 * PI / ANGULAR_SPEED / STEP_DURATION).ceil() as u64
}

#[cfg(test)]
#[path = "../tests/robot.rs"]
mod tests;
