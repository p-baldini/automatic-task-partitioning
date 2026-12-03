//! Random walk: straight runs and turns in place, both of random duration (in steps).
use std::f64::consts::PI;

use fastrand::Rng;

use crate::robot::{front, full_turn, heading, Motors, Robot, THRESHOLD};

const RUN_MEAN: f64 = 25.0; // steps (2.5 s), mean of the lognormal duration of the straight runs
const RUN_SIGMA: f64 = 0.5; // steps, its standard deviation

#[derive(Clone, Debug)]
pub struct Memory {
    duration: f64,  // steps left of the current run or turn
    motors: Motors, // wheel speeds of the current run or turn
}

pub fn reset(rng: &mut Rng) -> Memory {
    Memory { duration: run(rng), motors: heading(1.0, 0.0) }
}

pub fn step(m: &Memory, robot: &Robot, rng: &mut Rng) -> (Memory, Motors) {
    let front = front(robot);
    let turn = |angle: f64, rng: &mut Rng| {
        Memory { duration: rng.u64(0..=full_turn()) as f64, motors: heading(1.0, angle) }
    };
    let next = if front[..3].iter().any(|&f| f > THRESHOLD) {
        turn(-PI, rng) // obstacle on the left: turn right in place
    } else if front[3..].iter().any(|&f| f > THRESHOLD) {
        turn(PI, rng) // obstacle on the right: turn left in place
    } else if m.duration > 0.0 {
        m.clone() // go on until the end
    } else if m.motors.0 == m.motors.1 {
        turn(if rng.bool() { -PI } else { PI }, rng) // the run is over: turn
    } else {
        reset(rng) // the turn is over: run
    };
    let motors = next.motors;
    (Memory { duration: next.duration - 1.0, ..next }, motors)
}

/// Duration [steps] of a run: lognormal, with mean `RUN_MEAN` and standard deviation `RUN_SIGMA`.
fn run(rng: &mut Rng) -> f64 {
    let sigma2 = (1.0 + RUN_SIGMA.powi(2) / RUN_MEAN.powi(2)).ln();
    let mu = RUN_MEAN.ln() - sigma2 / 2.0;
    let normal = (-2.0 * (1.0 - rng.f64()).ln()).sqrt() * (2.0 * PI * rng.f64()).cos(); // Box-Muller
    (mu + sigma2.sqrt() * normal).exp()
}
