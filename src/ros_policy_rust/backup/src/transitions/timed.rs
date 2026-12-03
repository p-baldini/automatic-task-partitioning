//! `STEPS` passed since the behavior became active.
use super::Context;

const STEPS: u64 = 30; // 3 s

pub fn check(ctx: &Context) -> bool {
    ctx.robot.step - ctx.entered > STEPS
}
