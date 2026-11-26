/// Whether the front sensors (left to right) see something wider than a prey (a prey excites at most 3 adjacent
/// central ones).
pub fn is_wide(front: [f32; 5], threshold: f32) -> bool {
    let active = front.map(|f| f > threshold);
    let count = active.iter().filter(|&&a| a).count();
    count >= 4 || (count == 3 && (active[0] || active[4]))
}
