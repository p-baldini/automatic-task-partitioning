//! Both conditions hold; the second is checked only if the first does.
use super::{check as check_any, Condition, Context};

pub fn and(a: Condition, b: Condition) -> Condition {
    Condition::And(Box::new(a), Box::new(b))
}

/// Whether `a` and `b` hold, and the next conjunction.
pub fn check(a: &Condition, b: &Condition, ctx: &Context) -> (bool, Condition) {
    match check_any(a, ctx) {
        (true, a) => {
            let (active, b) = check_any(b, ctx);
            (active, and(a, b))
        }
        (false, a) => (false, and(a, b.clone())),
    }
}
