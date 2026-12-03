//! Conditions that enable the FSM to change behavior. Checking one returns its next value too: `Wall` counts the steps
//! it was checked in a row.
use crate::robot::{Robot, Zone};

mod and;
mod done;
mod ground;
mod not;
mod obstacle;
mod prey;
mod timed;
mod wall;

pub use and::and;
pub use not::not;

#[derive(Clone, Debug, PartialEq)]
pub enum Condition {
    Prey,              // the front sensors see something no wider than a prey, and no robot is heard ahead
    Obstacle,          // the front sensors see anything
    Wall(u32),         // something wider than a prey is ahead for some checks in a row (those so far)
    Ground(Zone),      // the mean floor level is in the zone
    Timed,             // some steps passed since the behavior became active
    Done,              // the active behavior has finished
    And(Box<Condition>, Box<Condition>), // the second is checked only if the first is true
    Not(Box<Condition>),
}

/// What conditions read beside the robot: whether the active behavior is done, and the step it became active at.
pub struct Context<'a> {
    pub robot: &'a Robot,
    pub done: bool,
    pub entered: u64,
}

/// Whether `condition` holds, and its next value.
pub fn check(condition: &Condition, ctx: &Context) -> (bool, Condition) {
    match condition {
        Condition::Prey => (prey::check(ctx), Condition::Prey),
        Condition::Obstacle => (obstacle::check(ctx), Condition::Obstacle),
        Condition::Wall(count) => {
            let (active, count) = wall::check(*count, ctx);
            (active, Condition::Wall(count))
        }
        Condition::Ground(zone) => (ground::check(*zone, ctx), condition.clone()),
        Condition::Timed => (timed::check(ctx), Condition::Timed),
        Condition::Done => (done::check(ctx), Condition::Done),
        Condition::And(a, b) => and::check(a, b, ctx),
        Condition::Not(a) => not::check(a, ctx),
    }
}

/// `condition` as when its behavior becomes active.
pub fn reset(condition: &Condition) -> Condition {
    match condition {
        Condition::Wall(_) => Condition::Wall(wall::reset()),
        Condition::And(a, b) => and(reset(a), reset(b)),
        Condition::Not(a) => not(reset(a)),
        _ => condition.clone(),
    }
}
