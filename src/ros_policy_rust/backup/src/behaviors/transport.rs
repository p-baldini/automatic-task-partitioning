//! Pushes the object ahead to the nest.
//!
//! While the nest is unknown, stands still and is done. Else, approaches the object slowly (`APPROACH_SPEED`) until it
//! touches the front (a reading above `CONTACT`), then pushes it at `SPEED`, steering towards the nest along arcs of
//! radius at least `MIN_RADIUS` (turning in place would lose the object). Whenever the object touches the front with
//! the nest more than `TOLERANCE` off, goes round it (backs off, turns sideways, arcs around it, turns back until it
//! sees it with the nest within half `TOLERANCE`), and approaches it again.
//!
//! Done, standing still, once within `RADIUS` of the nest, or when it cannot go on: what lies ahead looks wider than a
//! prey for `WIDE_STEPS` steps in a row, or is a robot; or nothing is ahead for `LOST_STEPS`. Never drives forward
//! while something wide (a wall, see `is_wide`) is ahead.
use std::f64::consts::PI;

use ros_utils::presence::robot_ahead;

use super::{ORBIT_RADIUS, PREY_DISTANCE};
use crate::robot::{front, guarded, is_wide, nest_location, peak, sees, Motors, Robot};
use crate::robot::{ANGULAR_SPEED, MAX_WHEEL_SPEED, STEP_DURATION};

const SPEED: f64 = 0.05; // m/s
const APPROACH_SPEED: f64 = 0.03; // m/s
const ARC_SPEED: f64 = 0.08; // m/s
const MAX_HOMING: f64 = SPEED / 0.15; // rad/s, to steer along arcs of radius at least 15 cm
const RADIUS: f64 = 0.02; // m
const TOLERANCE: f64 = PI / 3.0; // rad
const CONTACT: f32 = 0.8; // proximity in [0,1]: about 5 cm
const CENTERING_GAIN: f64 = 0.5; // rad/s per unit of left-right proximity
const HOMING_GAIN: f64 = 1.0; // rad/s per rad off the nest
const WIDE_STEPS: u32 = 3;
const LOST_STEPS: u32 = 10; // 1 s

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    Push,    // slowly towards the object ahead until it touches the front, then push it to the nest
    Backoff, // go round the object: back off to the orbit radius,
    Turn,    // turn sideways, away from the object,
    Arc,     // arc around the object,
    Return,  // turn back until the object is seen ahead, with the nest beyond it
    Done,    // finished: stand still
}

const TIMED: [Phase; 4] = [Phase::Backoff, Phase::Turn, Phase::Arc, Phase::Return]; // each until its end step

#[derive(Clone, Debug)]
pub struct Memory {
    phase: Phase,    // the current execution phase
    side: f64,       // +1: go round keeping the object on the left
    ends: [u64; 4],  // end steps of the TIMED phases
    wide: u32,       // steps in a row looking wide
    unseen: u32,     // steps in a row with nothing ahead
}

pub fn reset() -> Memory {
    Memory { phase: Phase::Push, side: 1.0, ends: [0; 4], wide: 0, unseen: 0 }
}

pub fn done(m: &Memory) -> bool {
    m.phase == Phase::Done
}

pub fn step(m: &Memory, robot: &Robot) -> (Memory, Motors) {
    let (front, target) = (front(robot), nest_location(robot));
    let m = match target {
        None => Memory { phase: Phase::Done, ..m.clone() },
        Some((distance, bearing)) if m.phase == Phase::Push => check(m, robot, distance, bearing),
        Some((_, bearing)) if m.phase == Phase::Return && sees(front) && bearing.abs() <= TOLERANCE / 2.0 => reset(),
        _ => m.clone(),
    };
    let m = if TIMED.contains(&m.phase) {
        let phase = TIMED.into_iter().zip(m.ends).find(|&(_, end)| robot.step < end).map_or(Phase::Done, |(p, _)| p);
        Memory { phase, ..m }
    } else {
        m
    };
    let (linear, angular) = velocity(&m, front, target.map_or(0.0, |(_, bearing)| bearing));
    (m, guarded(front, linear, angular))
}

/// While pushing: finish, or start going round the object, as needed (see the module docs).
fn check(m: &Memory, robot: &Robot, distance: f64, bearing: f64) -> Memory {
    let front = front(robot);
    let wide = is_wide(front);
    let (wide_count, unseen) = (if wide { m.wide + 1 } else { 0 }, if sees(front) { 0 } else { m.unseen + 1 });
    let m = Memory { wide: wide_count, unseen, ..*m };
    let stuck = m.wide >= WIDE_STEPS || robot_ahead(&robot.neighbors) || m.unseen >= LOST_STEPS;
    if distance <= RADIUS || stuck {
        Memory { phase: Phase::Done, ..m }
    } else if peak(front) > CONTACT && !wide && bearing.abs() > TOLERANCE {
        orbit(m, front, robot.step, bearing)
    } else {
        m
    }
}

/// Start going round the object, to the side and by the angle that put it between the robot and the nest.
fn orbit(m: Memory, front: &[f32], now: u64, bearing: f64) -> Memory {
    let (left, right) = (front[0] + front[1], front[3] + front[4]);
    // nest about behind: either way works, so go round away from the object (side +1 first turns right)
    let away = if bearing.abs() > 2.0 * PI / 3.0 { (left > right) as i8 - (right > left) as i8 } else { 0 };
    let side = if away != 0 { away as f64 } else if bearing > 0.0 { 1.0 } else { -1.0 };
    let angle = if side * bearing > 0.0 { bearing.abs() } else { 2.0 * PI - bearing.abs() };
    let durations = [(ORBIT_RADIUS - PREY_DISTANCE) / MAX_WHEEL_SPEED, PI / 2.0 / ANGULAR_SPEED,
                     angle * ORBIT_RADIUS / ARC_SPEED, 2.0 * PI / (ANGULAR_SPEED / 2.0)]; // return: a turn at most
    let ends = durations.map(|d| (d / STEP_DURATION).round() as u64);
    let ends = [ends[0], ends[0] + ends[1], ends[0] + ends[1] + ends[2], ends.iter().sum()].map(|s| now + s);
    Memory { phase: Phase::Backoff, side, ends, ..m }
}

/// Linear [m/s] and angular [rad/s] speed of the current phase, with the nest at `bearing`.
fn velocity(m: &Memory, front: &[f32], bearing: f64) -> (f64, f64) {
    match m.phase {
        Phase::Push => {
            let touching = peak(front) > CONTACT; // before, steering would miss the object and speed would kick it away
            let homing = if touching { (HOMING_GAIN * bearing).clamp(-MAX_HOMING, MAX_HOMING) } else { 0.0 };
            let centering = CENTERING_GAIN * (front[0] + front[1] - front[3] - front[4]) as f64;
            (if touching { SPEED } else { APPROACH_SPEED }, homing + centering)
        }
        Phase::Done => (0.0, 0.0),
        Phase::Backoff => (-MAX_WHEEL_SPEED, 0.0),
        Phase::Turn => (0.0, -m.side * ANGULAR_SPEED),
        Phase::Arc => (ARC_SPEED, m.side * ARC_SPEED / ORBIT_RADIUS),
        Phase::Return => (0.0, m.side * ANGULAR_SPEED / 2.0), // turn slowly back towards the object
    }
}
