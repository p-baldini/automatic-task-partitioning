//! The active behavior has finished.
use super::Context;

pub fn check(ctx: &Context) -> bool {
    ctx.done
}
