//! Score of the running behavior, updated step by step from the latest readings and command.
use ros_utils::{ground, presence};

const MOVE_REWARD: f64 = 100.0; // per meter driven forward in a straight line, with nothing touching the front
const STRAIGHT_TURN: f64 = 1.0; // rad/s: turning this fast or faster earns no move reward
const APPROACH_REWARD: f64 = 300.0; // per meter driven forward towards a prey seen ahead, before touching it
const WALL_PENALTY: f64 = 300.0; // per meter driven forward towards a wall seen ahead
const WALL_PUSH_PENALTY: f64 = 100.0; // once, as a carried prey is pushed against a wall seen ahead
const BLIND_PUSH_REWARD: f64 = 300.0; // per meter a carried prey is pushed forward while the nest is unknown
const GRADIENT_PUSH_REWARD: f64 = 10_000.0; // per floor level unit a carried prey is pushed darker, nest unknown
const PUSH_REWARD: f64 = 1_000.0; // per meter a carried prey gets closer to the nest
const DEPOSIT_REWARD: f64 = 10_000.0; // per prey moved into the nest (and penalty per prey moved out of it)
const CARRY_THRESHOLD: f32 = 0.8; // front proximity of a touched prey: closer than about 5 cm
const CARRY_STEPS: u32 = 10; // steps in a row pushing a prey before it counts as carried

/// Score of the robot behavior since start-up; higher is better. Each step:
/// - driving forward earns `MOVE_REWARD` per meter, scaled down linearly with the turning speed (nothing at
///   `STRAIGHT_TURN` or faster), so that exploring the arena pays; nothing while something touches the front (a front
///   reading above `CARRY_THRESHOLD`), so that pushing against obstacles does not;
/// - driving forward with a prey seen ahead, before touching it, earns `APPROACH_REWARD` per meter;
/// - driving forward with a wall seen ahead costs `WALL_PENALTY` per meter (more than the move reward);
/// - pushing a carried prey against a wall (a wall seen ahead, still touching, right after carrying) costs
///   `WALL_PUSH_PENALTY` once, so that the preys do not end up stuck along the walls; once, since the sensors cannot
///   tell whether the prey is still there afterwards (a robot pressed against a bare wall looks the same);
/// - carrying a prey while the nest is unknown earns `BLIND_PUSH_REWARD` per meter pushed forward, plus
///   `GRADIENT_PUSH_REWARD` per unit the floor gets darker (towards the nest, as the gradient around it leads: 0.5
///   spans it all, whatever the arena size), and costs as much per unit it gets lighter;
/// - carrying a prey `PUSH_REWARD` per meter it got closer to the nest (as ros_odometry tracks it from the last
///   visit to the nest, see `nest`; nothing while the nest is unknown), and costs as much per meter it got farther;
/// - carrying a prey into the nest earns `DEPOSIT_REWARD`, and out of it costs as much.
///
/// Carrying a prey means pushing it: moving forward with something narrow touching the front (a front reading above
/// `CARRY_THRESHOLD`) for at least `CARRY_STEPS` steps in a row. Things just seen ahead (e.g., another robot) do not
/// count, nor does backing away from a prey (e.g., out of the nest, after a deposit), nor pushing a robot heard ahead.
#[derive(Default)]
pub struct Evaluation {
    threshold: f32,                 // proximity above which a front sensor sees something, in [0,1]
    period: f64,                    // s between steps

    // Latest inputs
    pub proximity: Vec<f32>,        // 5 front sensors, left to right, then 2 rear ones; empty until the first reading
    pub ground: Vec<f32>,           // left and right floor levels; empty until the first reading
    pub command: (f64, f64),        // linear [m/s] and angular [rad/s] speed last commanded
    pub nest: Option<(f64, f64)>,   // vector [m] from the robot to the nest (ros_odometry); None while the nest is unknown
    pub neighbors: Vec<(f32, f32)>, // (range [m], bearing [rad, positive left]) of the robots heard (range and bearing)

    // Memory
    driven: (f64, f64),             // command during the last step (the current readings result from it)
    distance: Option<f64>,          // m from the nest at the last step; None while the nest is unknown
    pub in_nest: Option<bool>,      // whether the robot was in the nest at the last step; None before the first step
    pushed: u32,                    // steps in a row pushing something narrow
    carried: bool,                  // whether the robot was carrying a prey at the last step
    level: Option<f32>,             // mean floor level at the last step; None off the gray floor
    pub score: f64,
}

impl Evaluation {
    /// An evaluation that steps every `period` [s], and considers something seen by a front sensor reading above
    /// `threshold` (in [0,1]).
    pub fn new(threshold: f32, period: f64) -> Self {
        Self { threshold, period, ..Default::default() }
    }

    /// Update the score with the latest inputs.
    pub fn step(&mut self) {
        let in_nest = ground::Color::of(&self.ground) == Some(ground::Color::Black);

        // Check if a prey (a small, passive, entity) is touching the front of the robot
        let front = self.proximity.first_chunk().copied().unwrap_or_default(); // all zeros before the first reading
        let touching = front.iter().any(|&f| f > CARRY_THRESHOLD);
        let prey_ahead = touching && presence::is_prey(front, self.threshold, &self.neighbors);

        // Count the number of steps during which the robot pushed a prey while moving
        self.pushed = if self.driven.0 > 0.0 && prey_ahead { self.pushed + 1 } else { 0 };
        let carrying = self.pushed >= CARRY_STEPS;

        // Prize straight forward motion, if free, approaching preys, and pushing them before the nest is known; penalize
        // approaching walls
        let (linear, angular) = self.driven;
        let forward = linear.max(0.0) * self.period; // m
        if !touching {
            self.score += MOVE_REWARD * forward * (1.0 - angular.abs() / STRAIGHT_TURN).max(0.0);
        }
        if !touching && presence::is_prey(front, self.threshold, &self.neighbors) {
            self.score += APPROACH_REWARD * forward;
        }
        if presence::is_wall(front, self.threshold, &self.neighbors) {
            self.score -= WALL_PENALTY * forward;
        }
        if self.carried && touching && presence::is_wall(front, self.threshold, &self.neighbors) {
            self.score -= WALL_PUSH_PENALTY;
        }
        self.carried = carrying;
        if carrying && self.nest.is_none() {
            self.score += BLIND_PUSH_REWARD * forward;
        }
        self.driven = self.command;

        // If the robot is carrying a prey and does not know the nest, prize it for pushing down the floor gradient
        let gray = ground::Color::of(&self.ground) == Some(ground::Color::Gray);
        let level = gray.then(|| self.ground.iter().sum::<f32>() / self.ground.len() as f32);
        if let (true, None, Some(last), Some(now)) = (carrying, self.nest, self.level, level) {
            self.score += GRADIENT_PUSH_REWARD * (last - now) as f64;
        }
        self.level = level;

        // If the robot is carrying a prey and knows the location of the nest, prize it for movements towards it
        let distance = self.nest.map(|(x, y)| x.hypot(y));
        if let (true, false, Some(last), Some(now)) = (carrying, in_nest, self.distance, distance) {
            self.score += PUSH_REWARD * (last - now);
        }
        self.distance = distance;

        // Check prize for prey deposit (or removal)
        if carrying && self.in_nest.is_some_and(|was| was != in_nest) {
            self.score += if in_nest { DEPOSIT_REWARD } else { -DEPOSIT_REWARD };
        }
        self.in_nest = Some(in_nest);
    }
}

#[cfg(test)]
#[path = "../tests/evaluation.rs"]
mod tests;
