//! The front sensors see anything.
use super::Context;
use crate::robot::{front, sees};

pub fn check(ctx: &Context) -> bool {
    sees(front(ctx.robot))
}
