/// Floor colors, as seen by the ground sensors.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Color {
    Black, // the nest disc (gray levels 0-1 out of 255)
    Gray,  // everything else but the band: the gradient around the nest and the uniform source side
    White, // the vertical band in the middle of the arena
}

impl Color {
    /// Whether a floor level is in the color's [low, high) range.
    pub fn contains(self, level: f32) -> bool {
        let (low, high) = match self {
            Color::Black => (f32::NEG_INFINITY, 0.005),
            Color::Gray => (0.005, 0.75),
            Color::White => (0.75, f32::INFINITY),
        };
        return low <= level && level < high
    }

    /// Color under the ground sensors, or None before the first reading.
    pub fn of(ground: &[f32]) -> Option<Color> {
        if ground.is_empty() {
            return None;
        }
        if ground.iter().any(|&g| Color::White.contains(g)) {
            return Some(Color::White); // straddling the band edges counts as white
        }
        // Mean level, i.e., the floor under the robot center (sensors straddling a color edge split by the center)
        let level = ground.iter().sum::<f32>() / ground.len() as f32;
        [Color::Black, Color::Gray].into_iter().find(|c| c.contains(level))
    }
}
