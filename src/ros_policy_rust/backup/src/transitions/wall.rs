//! Something wider than a prey is ahead for `STEPS` checks in a row.
use super::Context;
use crate::robot::{front, is_wide};

const STEPS: u32 = 3; // a pushed prey looks wide too, but only for an instant while it slides across the front

/// Whether it holds, and the checks in a row with something wide ahead, `count` before.
pub fn check(count: u32, ctx: &Context) -> (bool, u32) {
    let count = if is_wide(front(ctx.robot)) { count + 1 } else { 0 };
    (count >= STEPS, count)
}

/// The count as when the behavior becomes active.
pub fn reset() -> u32 { 0 }
