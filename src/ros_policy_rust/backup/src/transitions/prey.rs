//! The front sensors see something no wider than a prey, and no robot is heard ahead.
use ros_utils::presence::robot_ahead;

use super::Context;
use crate::robot::{front, is_wide, sees};

pub fn check(ctx: &Context) -> bool {
    let front = front(ctx.robot);
    sees(front) && !is_wide(front) && !robot_ahead(&ctx.robot.neighbors)
}
