//! Drive around an object, towards the side of the darker ground sensor (the nest), then turn slowly back towards the
//! prey. Never drives forward while something wide (e.g., a wall) is ahead.
use std::f64::consts::PI;

use fastrand::Rng;

use super::{ORBIT_RADIUS, PREY_DISTANCE};
use crate::robot::{front, guarded, Motors, Robot, ANGULAR_SPEED, MAX_WHEEL_SPEED, STEP_DURATION};

const ANGLE: f64 = 75.0 * PI / 180.0; // rad, of the arc around the object
const ARC_SPEED: f64 = 0.08; // m/s

#[derive(Clone, Debug)]
pub struct Memory {
    side: f64,        // +1: go around the object keeping it on the left (counterclockwise), -1: on the right
    backoff_end: u64, // steps at which backing off, turning sideways, and arcing end
    turn_end: u64,
    arc_end: u64,
}

pub fn reset(robot: &Robot, rng: &mut Rng) -> Memory {
    let (left, right) = match robot.ground[..] {
        [left, right] => (left, right),
        _ => (0.0, 0.0),
    };
    let darker = (left < right) as i8 - (right < left) as i8;
    let side = if darker != 0 { darker as f64 } else if rng.bool() { 1.0 } else { -1.0 };
    let steps = |seconds: f64| (seconds / STEP_DURATION).round() as u64;
    let backoff_end = robot.step + steps((ORBIT_RADIUS - PREY_DISTANCE) / MAX_WHEEL_SPEED);
    let turn_end = backoff_end + steps(PI / 2.0 / ANGULAR_SPEED);
    Memory { side, backoff_end, turn_end, arc_end: turn_end + steps(ANGLE * ORBIT_RADIUS / ARC_SPEED) }
}

pub fn step(m: &Memory, robot: &Robot) -> (Memory, Motors) {
    let (linear, angular) = if robot.step < m.backoff_end {
        (-MAX_WHEEL_SPEED, 0.0) // back off
    } else if robot.step < m.turn_end {
        (0.0, -m.side * ANGULAR_SPEED) // turn sideways, away from the prey
    } else if robot.step < m.arc_end {
        (ARC_SPEED, m.side * ARC_SPEED / ORBIT_RADIUS) // arc around the prey
    } else {
        (0.0, m.side * ANGULAR_SPEED / 2.0) // turn slowly back towards the prey
    };
    (m.clone(), guarded(front(robot), linear, angular))
}
