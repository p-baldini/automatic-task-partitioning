//! Runs one behavior at a time, and switches to another only when a transition out of the active one is true.
//! Transitions are checked in their order; the first true one is taken (at most one per step). Entering a state resets
//! its behavior and all the transitions.
use fastrand::Rng;

use crate::behaviors::{self, Behavior, Memory};
use crate::transitions::{self, Condition, Context};
use crate::robot::{Motors, Robot};

#[derive(Clone, Debug, PartialEq)]
pub struct Transition {
    pub origin: usize, // indices in the FSM behaviors; never the same
    pub target: usize,
    pub condition: Condition,
}

#[derive(Clone, Debug)]
pub struct Fsm {
    pub behaviors: Vec<Behavior>, // at least one
    pub transitions: Vec<Transition>,
    pub state: usize,             // index of the active behavior
    pub memory: Memory,           // of the active behavior
    pub entered: u64,             // step at which the active behavior became active
}

/// An FSM in its initial state: the first behavior, just entered.
pub fn start(behaviors: Vec<Behavior>, transitions: &[Transition], robot: &Robot, rng: &mut Rng) -> Fsm {
    enter(behaviors, transitions, 0, robot, rng)
}

/// Take the first true transition out of the active behavior, if any, then run the active behavior.
pub fn step(fsm: &Fsm, robot: &Robot, rng: &mut Rng) -> (Fsm, Motors) {
    let ctx = Context { robot, done: behaviors::done(&fsm.memory), entered: fsm.entered };
    let checked: Vec<(bool, Transition)> = fsm.transitions.iter().scan(false, |found, t| {
        let (active, condition) = if *found || t.origin != fsm.state {
            (false, t.condition.clone()) // not checked: unchanged
        } else {
            transitions::check(&t.condition, &ctx)
        };
        *found |= active;
        Some((active, Transition { condition, ..*t }))
    }).collect();
    let target = checked.iter().find(|(active, _)| *active).map(|(_, t)| t.target);
    let transitions: Vec<Transition> = checked.into_iter().map(|(_, t)| t).collect();
    let fsm = match target {
        Some(target) => enter(fsm.behaviors.clone(), &transitions, target, robot, rng),
        None => Fsm { transitions, ..fsm.clone() },
    };
    let (memory, motors) = behaviors::step(&fsm.memory, robot, rng);
    (Fsm { memory, ..fsm }, motors)
}

/// An FSM with behavior `state` just entered.
fn enter(behaviors: Vec<Behavior>, transitions: &[Transition], state: usize, robot: &Robot, rng: &mut Rng) -> Fsm {
    let transitions = transitions.iter().map(|t| Transition { condition: transitions::reset(&t.condition), ..*t });
    let memory = behaviors::reset(behaviors[state], robot, rng);
    Fsm { transitions: transitions.collect(), state, memory, entered: robot.step, behaviors }
}
