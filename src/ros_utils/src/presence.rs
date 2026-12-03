/// Range [m] and half-angle [rad] (60°) within which a robot heard through range and bearing is ahead; as in
/// ros_policy's `State.robot_ahead`.
const AHEAD_RANGE: f32 = 0.2;
const AHEAD_BEARING: f32 = std::f32::consts::FRAC_PI_3;

/// Whether another robot is heard right ahead: one of `neighbors` ((range [m], bearing [rad, positive left]) of the
/// robots heard) is within `AHEAD_RANGE` and `AHEAD_BEARING`.
pub fn robot_ahead(neighbors: &[(f32, f32)]) -> bool {
    neighbors.iter().any(|&(range, bearing)| range <= AHEAD_RANGE && bearing.abs() <= AHEAD_BEARING)
}

/// Whether the front sensors (left to right) see a prey: something at most 2 sensors wide, with no robot heard ahead
/// (see `robot_ahead`).
pub fn is_prey(front: [f32; 5], threshold: f32, neighbors: &[(f32, f32)]) -> bool {
    let count = front.iter().filter(|&&f| f > threshold).count();
    (1..=2).contains(&count) && !robot_ahead(neighbors)
}

/// Whether the front sensors (left to right) see a wall: something wider than a prey (see `is_prey`), with no robot
/// heard ahead.
pub fn is_wall(front: [f32; 5], threshold: f32, neighbors: &[(f32, f32)]) -> bool {
    front.iter().filter(|&&f| f > threshold).count() > 2 && !robot_ahead(neighbors)
}
