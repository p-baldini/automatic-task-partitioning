//! The mean floor level is in a zone.
use super::Context;
use crate::robot::{contains, level, Zone};

pub fn check(zone: Zone, ctx: &Context) -> bool {
    !ctx.robot.ground.is_empty() && contains(zone, level(ctx.robot))
}
