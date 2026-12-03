//! Behaviors the FSM switches between (see fsm.rs). A `Behavior` is the immutable gene; its `Memory` is what it keeps
//! while active, built anew each time the behavior is entered (`reset`) and replaced at each `step`.
use fastrand::Rng;

use crate::robot::{Motors, Robot};

mod bypass;
mod exploration;
mod thigmotaxis;
mod transport;

pub const PREY_DISTANCE: f64 = 0.096; // m, robot center to the center of a pushed prey (front tip 5.6 cm + radius 4 cm)
pub const ORBIT_RADIUS: f64 = 0.14; // m, enough for the robot side (5.5 cm) to clear the prey (4 cm)

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Behavior {
    Exploration,
    Thigmotaxis { climb: bool },
    Transport,
    Bypass,
}

#[derive(Clone, Debug)]
pub enum Memory {
    Exploration(exploration::Memory),
    Thigmotaxis(thigmotaxis::Memory),
    Transport(transport::Memory),
    Bypass(bypass::Memory),
}

/// The memory of `behavior` as it becomes active.
pub fn reset(behavior: Behavior, robot: &Robot, rng: &mut Rng) -> Memory {
    match behavior {
        Behavior::Exploration => Memory::Exploration(exploration::reset(rng)),
        Behavior::Thigmotaxis { climb } => Memory::Thigmotaxis(thigmotaxis::reset(climb)),
        Behavior::Transport => Memory::Transport(transport::reset()),
        Behavior::Bypass => Memory::Bypass(bypass::reset(robot, rng)),
    }
}

/// Run the active behavior for a step: its next memory, and the wheel speeds to set.
pub fn step(memory: &Memory, robot: &Robot, rng: &mut Rng) -> (Memory, Motors) {
    match memory {
        Memory::Exploration(m) => wrap(Memory::Exploration, exploration::step(m, robot, rng)),
        Memory::Thigmotaxis(m) => wrap(Memory::Thigmotaxis, thigmotaxis::step(m, robot, rng)),
        Memory::Transport(m) => wrap(Memory::Transport, transport::step(m, robot)),
        Memory::Bypass(m) => wrap(Memory::Bypass, bypass::step(m, robot)),
    }
}

/// Whether the behavior has finished (see the Done condition); never, for the open-ended ones.
pub fn done(memory: &Memory) -> bool {
    matches!(memory, Memory::Transport(m) if transport::done(m))
}

fn wrap<T>(kind: fn(T) -> Memory, (memory, motors): (T, Motors)) -> (Memory, Motors) {
    (kind(memory), motors)
}
