//! The condition does not hold.
use super::{check as check_any, Condition, Context};

pub fn not(a: Condition) -> Condition {
    Condition::Not(Box::new(a))
}

/// Whether `a` does not hold, and the next negation.
pub fn check(a: &Condition, ctx: &Context) -> (bool, Condition) {
    let (active, a) = check_any(a, ctx);
    (!active, not(a))
}
