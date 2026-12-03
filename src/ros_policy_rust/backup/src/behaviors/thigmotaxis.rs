//! Klinotaxis on the floor gradient, too shallow to be sensed across the two ground sensors (run and tumble): goes
//! straight while the floor got lighter (climb) or darker (descend) by more than `PROGRESS` over the last `WINDOW`
//! steps, else turns in place by a random angle and tries again. On a uniform floor, goes straight. Something wide
//! ahead (e.g., a wall) makes it turn too, so that it never pushes against walls.
use std::f64::consts::PI;

use fastrand::Rng;

use crate::robot::{front, heading, is_wide, level, Motors, Robot, ANGULAR_SPEED, STEP_DURATION};

const WINDOW: usize = 15; // steps (1.5 s)
const PROGRESS: f64 = 0.006; // floor level change over the window below which it tumbles
const FLOOR_STEP: f64 = 1.0 / 255.0; // smallest change of the floor level (the sensors read 8-bit gray levels)

#[derive(Clone, Debug)]
pub struct Memory {
    sign: f64,         // +1: climb, -1: descend
    history: Vec<f64>, // floor levels of the last WINDOW + 1 steps of the current run, oldest first
    turn: f64,         // 0 while running; else the side it tumbles to (+1 left, -1 right)
    turn_end: u64,     // step at which the tumble ends
}

pub fn reset(climb: bool) -> Memory {
    Memory { sign: if climb { 1.0 } else { -1.0 }, history: Vec::new(), turn: 0.0, turn_end: 0 }
}

pub fn step(m: &Memory, robot: &Robot, rng: &mut Rng) -> (Memory, Motors) {
    let m = if m.turn != 0.0 && robot.step >= m.turn_end {
        Memory { turn: 0.0, history: Vec::new(), ..*m } // tumble over: run, and judge it on a whole new window
    } else {
        m.clone()
    };
    let next = if m.turn != 0.0 {
        m
    } else if is_wide(front(robot)) {
        tumble(m, robot, rng)
    } else {
        let history = [&m.history[m.history.len().saturating_sub(WINDOW)..], &[level(robot)]].concat();
        let m = Memory { history, ..m };
        if lost(&m) { tumble(m, robot, rng) } else { m }
    };
    let motors = heading(1.0, next.turn * PI);
    (next, motors)
}

/// Whether a full window shows too little progress on a floor that is not uniform.
fn lost(m: &Memory) -> bool {
    let (first, last) = (m.history[0], m.history[m.history.len() - 1]);
    let (low, high) = m.history.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), &v| (l.min(v), h.max(v)));
    m.history.len() == WINDOW + 1 && m.sign * (last - first) <= PROGRESS && high - low >= FLOOR_STEP / 2.0
}

/// Start turning in place by a random angle, to a random side.
fn tumble(m: Memory, robot: &Robot, rng: &mut Rng) -> Memory {
    let turn = if rng.bool() { 1.0 } else { -1.0 };
    let angle = PI / 4.0 + rng.f64() * (PI - PI / 4.0);
    let steps = ((angle / ANGULAR_SPEED / STEP_DURATION).round() as u64).max(1);
    Memory { turn, turn_end: robot.step + steps, ..m }
}
