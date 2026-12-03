//! Dead reckoning of the robot pose from the velocity of its wheels, and of the vectors to the positions registered on
//! the way.

/// Pose of the robot estimated by integrating the velocity its wheels move at, in the frame of its start-up pose (x
/// forward, y left, angles counterclockwise), plus a set of positions, each registered (and re-registered) along the way.
#[derive(Default)]
pub struct Odometry {
    velocity: (f64, f64),               // linear [m/s] and angular [rad/s] speed since `since`
    since: Option<f64>,                 // time [s] the velocity holds from; None before the first one
    pub pose: (f64, f64, f64),          // x [m], y [m] and heading [rad, in (-pi,pi]]
    positions: Vec<Option<(f64, f64)>>, // x and y [m] of each position; None until registered
}

impl Odometry {
    /// An odometry tracking `count` positions.
    pub fn new(count: usize) -> Self {
        Self { positions: vec![None; count], ..Default::default() }
    }

    /// From `time` [s] on, the robot moves at `velocity` (linear [m/s], angular [rad/s]): first move it as the
    /// previous velocity did until then. Returns whether the robot moved.
    pub fn drive(&mut self, velocity: (f64, f64), time: f64) -> bool {
        let moved = match self.since {
            Some(since) => self.step(time - since),
            None => false,
        };
        (self.velocity, self.since) = (velocity, Some(time));
        moved
    }

    /// Move the robot as the current velocity does in `dt` seconds. Returns whether the robot moved.
    fn step(&mut self, dt: f64) -> bool {
        let (linear, angular) = self.velocity;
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
