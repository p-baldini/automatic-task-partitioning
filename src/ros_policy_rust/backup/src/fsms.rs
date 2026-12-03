//! An FSMs generator and mutator.
use fastrand::Rng;

use crate::behaviors::Behavior;
use crate::transitions::{and, not, Condition};
use crate::fsm::{start, Fsm, Transition};
use crate::robot::{Robot, ZONES};

fn behavior(rng: &mut Rng) -> Behavior {
    match rng.usize(..4) {
        0 => Behavior::Exploration,
        1 => Behavior::Thigmotaxis { climb: rng.bool() },
        2 => Behavior::Transport,
        _ => Behavior::Bypass,
    }
}

fn condition(rng: &mut Rng) -> Condition {
    match rng.usize(..10) {
        0 => Condition::Prey,
        1 => not(Condition::Prey),
        2 => Condition::Obstacle,
        3 => not(Condition::Obstacle),
        4 => Condition::Wall(0),
        5 => not(Condition::Wall(0)),
        6 => Condition::Ground(ZONES[rng.usize(..ZONES.len())]),
        7 => not(Condition::Ground(ZONES[rng.usize(..ZONES.len())])),
        8 => Condition::Timed,
        _ => Condition::Done,
    }
}

/// A conjunction of two conditions loses one of them; any other condition gets a random one in conjunction.
pub fn recombine(c: &Condition, rng: &mut Rng) -> Condition {
    match c {
        Condition::And(a, b) => if rng.bool() { (**a).clone() } else { (**b).clone() },
        _ => and(c.clone(), condition(rng)),
    }
}

/// `count` random transitions out of `origin`, each to another of `behaviors` behaviors (at least two).
fn links(origin: usize, behaviors: usize, count: usize, rng: &mut Rng) -> Vec<Transition> {
    let other = |rng: &mut Rng| (origin + 1 + rng.usize(..behaviors - 1)) % behaviors;
    (0..count).map(|_| Transition { origin, target: other(rng), condition: condition(rng) }).collect()
}

/// An FSM with 1 to `max_behaviors` random behaviors, each with 0 to `max_transitions` random transitions to another
/// behavior. The first behavior is the initial state.
pub fn random_fsm(robot: &Robot, max_behaviors: usize, max_transitions: usize, rng: &mut Rng) -> Fsm {
    let behaviors = (0..rng.usize(1..=max_behaviors)).map(|_| behavior(rng)).collect::<Vec<Behavior>>();
    let n = behaviors.len();
    let count = |rng: &mut Rng| if n > 1 { rng.usize(0..=max_transitions) } else { 0 };
    let transitions: Vec<Transition> = (0..n).flat_map(|origin| links(origin, n, count(rng), rng)).collect();
    start(behaviors, &transitions, robot, rng)
}

/// A changed copy of `fsm`.
///
/// With probability `p` each: a behavior is removed (with its transitions in and out) or substituted. A new behavior
/// can also be added, up to the maximum limit. Transitions can be removed, replaced, or recombined, and new ones added
/// up to the limit. Furthermore, two transitions out of a behavior can be swapped in order: this changes their
/// precedence.
pub fn mutate(fsm: &Fsm, robot: &Robot, max_behaviors: usize, max_transitions: usize, p: f64, rng: &mut Rng) -> Fsm {
    // each behavior is kept, removed (None) or substituted; at least one remains
    let fates: Vec<Option<Behavior>> = fsm.behaviors.iter()
        .map(|&b| if rng.f64() >= p { Some(b) } else if rng.bool() { None } else { Some(behavior(rng)) })
        .collect();
    let index: Vec<Option<usize>> = fates.iter() // new index of each old behavior
        .scan(0, |next, fate| Some(fate.map(|_| { *next += 1; *next - 1 })))
        .collect();
    let kept: Vec<Behavior> = fates.iter().flatten().copied().collect();
    let kept = if kept.is_empty() { vec![behavior(rng)] } else { kept };
    let added = (kept.len()..max_behaviors).take_while(|_| rng.f64() < p).count();
    let behaviors: Vec<Behavior> = kept.into_iter().chain((0..added).map(|_| behavior(rng))).collect();
    let n = behaviors.len();

    // transitions between surviving behaviors survive with probability 1 - p; their condition may change
    let survivors: Vec<Transition> = fsm.transitions.iter().filter_map(|t| match (index[t.origin], index[t.target]) {
        (Some(origin), Some(target)) if rng.f64() >= p => {
            Some(Transition { origin, target, condition: changed(&t.condition, p, rng) })
        }
        _ => None,
    }).collect();

    // new transitions out of each behavior, while under the limit
    let additions: Vec<Transition> = (0..n).flat_map(|origin| {
        let out = survivors.iter().filter(|t| t.origin == origin).count();
        let free = if n > 1 { max_transitions.saturating_sub(out) } else { 0 };
        let count = (0..free).take_while(|_| rng.f64() < p).count();
        links(origin, n, count, rng)
    }).collect();
    let transitions: Vec<Transition> = survivors.into_iter().chain(additions).collect();

    // swap the order of two transitions out of each behavior with probability p
    let swaps: Vec<(usize, usize)> = (0..n).filter_map(|origin| {
        let out: Vec<usize> = (0..transitions.len()).filter(|&i| transitions[i].origin == origin).collect();
        (out.len() >= 2 && rng.f64() < p).then(|| {
            let (i, j) = (rng.usize(..out.len()), rng.usize(..out.len() - 1));
            (out[i], out[if j >= i { j + 1 } else { j }])
        })
    }).collect();
    let source = |k: usize| swaps.iter().fold(k, |k, &(i, j)| if k == i { j } else if k == j { i } else { k });
    let transitions: Vec<Transition> = (0..transitions.len()).map(|k| transitions[source(k)].clone()).collect();

    start(behaviors, &transitions, robot, rng)
}

/// `condition` replaced with probability `p`, else recombined with probability `p`.
fn changed(condition: &Condition, p: f64, rng: &mut Rng) -> Condition {
    if rng.f64() < p {
        self::condition(rng)
    } else if rng.f64() < p {
        recombine(condition, rng)
    } else {
        condition.clone()
    }
}

#[cfg(test)]
#[path = "../tests/fsms.rs"]
mod tests;
