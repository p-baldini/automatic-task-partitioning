//! Dead reckoning of the robot pose from the motor commands, and of the vectors to the positions registered on the way.

const INTERWHEEL_DISTANCE: f64 = 0.08; // m, as in ros_thymio

/// Pose of the robot estimated by integrating the commanded speeds, in the frame of its start-up pose (x forward, y
/// left, angles counterclockwise), plus a set of positions, each registered (and re-registered) along the way.
#[derive(Default)]
pub struct Odometry {
    max_wheel_speed: f64,              // m/s, the clamp ros_thymio applies to each wheel
    pub command: (f64, f64),           // linear [m/s] and angular [rad/s] speed last commanded
    pub pose: (f64, f64, f64),         // x [m], y [m] and heading [rad, in (-pi,pi]]
    positions: Vec<Option<(f64, f64)>>, // x and y [m] of each position; None until registered
}

impl Odometry {
    /// An odometry for a robot whose wheels move at most at `max_wheel_speed` [m/s], tracking `count` positions.
    pub fn new(max_wheel_speed: f64, count: usize) -> Self {
        Self { max_wheel_speed, positions: vec![None; count], ..Default::default() }
    }

    /// Linear [m/s] and angular [rad/s] speed the robot actually moves at: the command with the wheel speeds clamped
    /// as ros_thymio does.
    pub fn velocity(&self) -> (f64, f64) {
        let (linear, angular) = self.command;
        let wheel = |speed: f64| speed.clamp(-self.max_wheel_speed, self.max_wheel_speed);
        let left = wheel(linear - angular * INTERWHEEL_DISTANCE / 2.0);
        let right = wheel(linear + angular * INTERWHEEL_DISTANCE / 2.0);
        ((left + right) / 2.0, (right - left) / INTERWHEEL_DISTANCE)
    }

    /// Move the robot as the last command does in `dt` seconds. Returns whether the robot moved.
    pub fn step(&mut self, dt: f64) -> bool {
        let (linear, angular) = self.velocity();
        if linear == 0.0 && angular == 0.0 {
            return false;
        }
        // Constant speeds drive an arc: its chord points halfway through the turn
        let (x, y, theta) = self.pose;
        let turn = angular * dt;
        let chord = if turn.abs() < 1e-9 { linear * dt } else { 2.0 * linear / angular * (turn / 2.0).sin() };
        let (sin, cos) = (theta + turn / 2.0).sin_cos();
        let theta = theta + turn;
        self.pose = (x + chord * cos, y + chord * sin, theta.sin().atan2(theta.cos()));
        true
    }

    /// Set position `index` to the current position of the robot.
    pub fn register(&mut self, index: usize) {
        self.positions[index] = Some((self.pose.0, self.pose.1));
    }

    /// Vector [m] from the robot to position `index` in the robot frame (x forward, y left): its angle is the direction
    /// of the position wrt the robot facing (positive left), its norm the distance. None while not registered.
    pub fn vector(&self, index: usize) -> Option<(f64, f64)> {
        let (x, y, theta) = self.pose;
        let (sin, cos) = theta.sin_cos();
        self.positions[index].map(|(px, py)| (px - x, py - y)).map(|(dx, dy)| (dx * cos + dy * sin, dy * cos - dx * sin))
    }
}

#[cfg(test)]
#[path = "../tests/odometry.rs"]
mod tests;
