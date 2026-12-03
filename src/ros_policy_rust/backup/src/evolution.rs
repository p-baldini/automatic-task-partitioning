//! Online (1+1) evolution of the FSM: each one runs for a trial, then is scored against the best so far.
use fastrand::Rng;

use crate::fsm::{start, Fsm};
use crate::fsms::{mutate, random_fsm};
use crate::robot::Robot;

pub struct Params {
    pub max_behaviors: usize,
    pub max_transitions: usize, // per behavior
    pub mutation_rate: f64,     // probability of each change (see mutate)
    pub reevaluation: f64,      // chance to run the best again, not a mutant
    pub discount: f64,          // the best score shrinks by this at each evaluation
    pub bootstrap_score: f64,   // random FSMs are run until one scores this much
}

#[derive(Clone, Debug)]
pub struct Record {
    pub best: Fsm,
    pub score: f64,         // of the best
    pub evaluations: u32,   // averaged in the score
    pub reevaluating: bool, // whether the running FSM is the best one, run again
    pub bootstrapping: bool, // whether no FSM scored bootstrap_score yet
}

/// The record before any evaluation, with `fsm` the first one to run.
pub fn record(fsm: &Fsm) -> Record {
    Record { best: fsm.clone(), score: f64::NEG_INFINITY, evaluations: 0, reevaluating: false, bootstrapping: true }
}

/// Score `fsm`, the one that ran in the trial, and keep it if the best so far; then the next FSM to run: a mutant of
/// the best (or, rarely, the best again); until an FSM scores `bootstrap_score`, a new random FSM instead (mutants of
/// FSMs that never complete the task hardly ever lead to one that does). The best score is discounted at each
/// evaluation, so that an old lucky score does not last forever; a re-evaluation of the best is averaged into its
/// score, so that a single unlucky run does not discard it.
pub fn evaluate(rec: &Record, fsm: &Fsm, score: f64, params: &Params, robot: &Robot, rng: &mut Rng) -> (Record, Fsm) {
    let shrink = if rec.score.is_finite() { (1.0 - params.discount) * rec.score.abs() } else { 0.0 };
    let discounted = rec.score - shrink; // lower it, whatever its sign
    let (best, best_score, evaluations) = if rec.reevaluating {
        let evaluations = rec.evaluations + 1;
        (rec.best.clone(), discounted + (score - discounted) / evaluations as f64, evaluations) // running mean
    } else if score >= discounted {
        (fsm.clone(), score, 1)
    } else {
        (rec.best.clone(), discounted, rec.evaluations)
    };
    let bootstrapping = rec.bootstrapping && score < params.bootstrap_score;
    let reevaluating = !bootstrapping && rng.f64() < params.reevaluation;
    let (b, t) = (params.max_behaviors, params.max_transitions);
    let next = if reevaluating {
        start(best.behaviors.clone(), &best.transitions, robot, rng) // the best again, from its initial state
    } else if bootstrapping {
        random_fsm(robot, b, t, rng)
    } else {
        mutate(&best, robot, b, t, params.mutation_rate, rng)
    };
    (Record { best, score: best_score, evaluations, reevaluating, bootstrapping }, next)
}

#[cfg(test)]
#[path = "../tests/evolution.rs"]
mod tests;
