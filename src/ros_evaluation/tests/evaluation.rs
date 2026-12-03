use super::*;

const SEEN: [f32; 7] = [0.0, 0.0, 0.3, 0.0, 0.0, 0.0, 0.0]; // something narrow ahead, not touching
const WALL: [f32; 7] = [0.0, 0.3, 0.3, 0.3, 0.0, 0.0, 0.0]; // something wide ahead, not touching
const PREY: [f32; 7] = [0.0, 0.0, 0.9, 0.0, 0.0, 0.0, 0.0]; // touching the front center
const SOURCE: [f32; 2] = [0.5, 0.5]; // gray floor

/// An evaluation that drove `command` for one step, with the given readings.
fn after(command: (f64, f64), proximity: [f32; 7], nest: Option<(f64, f64)>, steps: u32) -> Evaluation {
    let mut e = Evaluation { proximity: proximity.to_vec(), ground: SOURCE.to_vec(), command, nest,
                             ..Evaluation::new(0.1, 0.1) };
    (0..steps).for_each(|_| e.step());
    e
}

#[test]
fn straight_free_motion_pays_more_than_turning() {
    let straight = after((0.1, 0.0), [0.0; 7], None, 2).score; // the first step has no driven command yet
    let curving = after((0.1, 0.5), [0.0; 7], None, 2).score;
    assert!((straight - MOVE_REWARD * 0.01).abs() < 1e-9, "{straight}");
    assert!((curving - straight / 2.0).abs() < 1e-9, "{curving}");
    assert_eq!(after((0.1, 2.0), [0.0; 7], None, 2).score, 0.0); // spinning
    assert_eq!(after((-0.1, 0.0), [0.0; 7], None, 2).score, 0.0); // backwards
}

#[test]
fn pushing_pays_less_while_the_nest_is_unknown() {
    let steps = CARRY_STEPS + 2; // counted as carried from the step after CARRY_STEPS
    let blind = after((0.05, 0.0), PREY, None, steps).score;
    assert!(blind > 0.0 && (blind - BLIND_PUSH_REWARD * 0.005 * 2.0).abs() < 1e-9, "{blind}");
    // nest known, straight ahead: the distance never changes here, so the reward is only for getting closer
    let mut e = after((0.05, 0.0), PREY, Some((1.0, 0.0)), steps);
    e.nest = Some((0.995, 0.0));
    e.step();
    assert!((e.score - PUSH_REWARD * 0.005).abs() < 1e-9, "{}", e.score);
}

#[test]
fn approaching_preys_pays_and_approaching_walls_costs() {
    let free = after((0.1, 0.0), [0.0; 7], None, 2).score;
    let prey = after((0.1, 0.0), SEEN, None, 2).score;
    let wall = after((0.1, 0.0), WALL, None, 2).score;
    assert!((prey - free - APPROACH_REWARD * 0.01).abs() < 1e-9, "{prey}");
    assert!((wall - free + WALL_PENALTY * 0.01).abs() < 1e-9 && wall < 0.0, "{wall}");
    assert_eq!(after((0.0, 1.5), WALL, None, 2).score, 0.0); // turning away in place
}

#[test]
fn pushing_down_the_gradient_pays_while_the_nest_is_unknown() {
    let mut e = after((0.05, 0.0), PREY, None, CARRY_STEPS + 2);
    let before = e.score;
    e.ground = vec![0.4, 0.4];
    e.step();
    e.ground = vec![0.39, 0.39];
    e.step();
    let gain = e.score - before - 2.0 * BLIND_PUSH_REWARD * 0.005;
    assert!((gain - GRADIENT_PUSH_REWARD * (0.5 - 0.39)).abs() < 1e-3, "{gain}"); // from the source side, 0.5
    e.ground = vec![1.0, 1.0]; // the white band: no gradient
    let before = e.score;
    e.step();
    assert!((e.score - before - BLIND_PUSH_REWARD * 0.005).abs() < 1e-9);
}

#[test]
fn pushing_a_prey_against_a_wall_costs() {
    let mut e = after((0.05, 0.0), PREY, None, CARRY_STEPS + 2);
    let before = e.score;
    e.proximity = vec![0.3, 0.3, 0.9, 0.3, 0.3, 0.0, 0.0]; // the prey, with a wall right behind it
    e.command = (0.0, 0.0); // stalled
    e.step();
    e.step();
    let cost = before - e.score; // once, though still pressing; driven forward only at the first step
    assert!((cost - WALL_PUSH_PENALTY - WALL_PENALTY * 0.005).abs() < 1e-9, "{cost}");
}
