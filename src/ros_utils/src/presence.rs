/// Whether the front sensors (left to right) see a robot: something is ahead and `messages` (those received in the
/// last steps) is not empty, as robots send messages and preys do not.
pub fn is_robot<M>(front: [f32; 5], threshold: f32, messages: &[M]) -> bool {
    !messages.is_empty() && front.iter().any(|&f| f > threshold)
}

/// Whether the front sensors (left to right) see a prey: something at most 2 sensors wide that is not a robot (see
/// `is_robot`).
pub fn is_prey<M>(front: [f32; 5], threshold: f32, messages: &[M]) -> bool {
    let count = front.iter().filter(|&&f| f > threshold).count();
    (1..=2).contains(&count) && !is_robot(front, threshold, messages)
}
