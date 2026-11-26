//! Score of the running behavior, updated step by step from the latest readings and command.
use ros_utils::{ground, presence};

const PUSH_REWARD: f64 = 1_000.0; // per meter a carried prey gets closer to the nest
const DEPOSIT_REWARD: f64 = 10_000.0; // per prey moved into the nest (and penalty per prey moved out of it)
const CARRY_THRESHOLD: f32 = 0.8; // front proximity of a touched prey: closer than about 5 cm
const CARRY_STEPS: u32 = 10; // steps in a row pushing a prey before it counts as carried
const HEARD_STEPS: u64 = 10; // steps a received message keeps counting (see `presence::is_robot`)

/// Score of the robot behavior since start-up; higher is better. Each step:
/// - carrying a prey earns `PUSH_REWARD` per meter it got closer to the nest (as ros_odometry tracks it from the last
///   visit to the nest, see `nest`; nothing while the nest is unknown), and costs as much per meter it got farther;
/// - carrying a prey into the nest earns `DEPOSIT_REWARD`, and out of it costs as much.
///
/// Carrying a prey means pushing it: moving forward with something narrow touching the front (a front reading above
/// `CARRY_THRESHOLD`) for at least `CARRY_STEPS` steps in a row. Things just seen ahead (e.g., another robot) do not
/// count, nor does backing away from a prey (e.g., out of the nest, after a deposit), nor pushing a robot heard ahead.
#[derive(Default)]
pub struct Evaluation {
    threshold: f32,                 // proximity above which a front sensor sees something, in [0,1]

    // Latest inputs
    pub proximity: Vec<f32>,        // 5 front sensors, left to right, then 2 rear ones; empty until the first reading
    pub ground: Vec<f32>,           // left and right floor levels; empty until the first reading
    pub command: (f64, f64),        // linear [m/s] and angular [rad/s] speed last commanded
    pub nest: Option<(f64, f64)>,   // vector [m] from the robot to the nest (ros_odometry); None while the nest is unknown
    pub inbox: Vec<Vec<u8>>,        // payloads of the messages received from other robots since the last step

    // Memory
    driven: (f64, f64),             // command during the last step (the current readings result from it)
    distance: Option<f64>,          // m from the nest at the last step; None while the nest is unknown
    pub in_nest: Option<bool>,      // whether the robot was in the nest at the last step; None before the first step
    pushed: u32,                    // steps in a row pushing something narrow
    steps: u64,                     // steps taken so far
    heard: Vec<(u64, Vec<u8>)>,     // messages received in the last `HEARD_STEPS` steps, with the step they came at
    pub score: f64,
}

impl Evaluation {
    /// An evaluation that considers something seen by a front sensor reading above `threshold` (in [0,1]).
    pub fn new(threshold: f32) -> Self {
        Self { threshold, ..Default::default() }
    }


    /// Update the score with the latest inputs.
    pub fn step(&mut self) {
        let in_nest = ground::Color::of(&self.ground) == Some(ground::Color::Black);

        // Keep the messages received in the last `HEARD_STEPS` steps
        self.steps += 1;
        self.heard.extend(self.inbox.drain(..).map(|m| (self.steps, m)));
        self.heard.retain(|&(at, _)| self.steps - at < HEARD_STEPS);

        // Check if a prey (a small, passive, entity) is touching the front of the robot
        let front = self.proximity.first_chunk().copied().unwrap_or_default(); // all zeros before the first reading
        let prey_ahead = front.iter().any(|&f| f > CARRY_THRESHOLD) && presence::is_prey(front, self.threshold, &self.heard);

        // Count the number of steps during which the robot pushed a prey while moving
        self.pushed = if self.driven.0 > 0.0 && prey_ahead { self.pushed + 1 } else { 0 };
        let carrying = self.pushed >= CARRY_STEPS;

        self.driven = self.command;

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
