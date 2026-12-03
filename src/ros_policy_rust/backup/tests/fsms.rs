use super::*;
use crate::fsm;
use crate::robot::Zone;

/// Behaviors and transitions within the limits, each transition between two different behaviors.
fn valid(fsm: &Fsm, max_behaviors: usize, max_transitions: usize) -> bool {
    let n = fsm.behaviors.len();
    let out = |origin: usize| fsm.transitions.iter().filter(|t| t.origin == origin).count();
    (1..=max_behaviors).contains(&n)
        && (0..n).all(|origin| out(origin) <= max_transitions)
        && fsm.transitions.iter().all(|t| t.origin != t.target && t.origin < n && t.target < n)
}

#[test]
fn mutants_stay_valid() {
    let (robot, rng) = (Robot::default(), &mut Rng::with_seed(1));
    let first = random_fsm(&robot, 5, 3, rng);
    let last = (0..1000).fold(first, |fsm, _| {
        assert!(valid(&fsm, 5, 3), "{fsm:?}");
        if rng.f64() < 0.1 { random_fsm(&robot, 5, 3, rng) } else { mutate(&fsm, &robot, 5, 3, 0.5, rng) }
    });
    assert!(valid(&last, 5, 3));
}

#[test]
fn recombination_adds_or_drops_a_part() {
    let rng = &mut Rng::with_seed(1);
    let pair = recombine(&Condition::Prey, rng);
    assert!(matches!(&pair, Condition::And(a, _) if **a == Condition::Prey));
    assert!(!matches!(recombine(&pair, rng), Condition::And(..))); // the random parts are never conjunctions
}

/// The minimal foraging FSM of ros_policy's minimal.py, made only of what evolution can build: it shows that the
/// search space holds a solution.
fn minimal(robot: &Robot, rng: &mut Rng) -> Fsm {
    let (descend, climb, transport, bypass) = (0, 1, 2, 3);
    let behaviors = vec![Behavior::Thigmotaxis { climb: false }, Behavior::Thigmotaxis { climb: true },
                         Behavior::Transport, Behavior::Bypass];
    let pickup = || and(Condition::Prey, not(Condition::Ground(Zone::Nest)));
    let link = |origin, condition, target| Transition { origin, target, condition };
    let transitions = vec![
        link(descend, pickup(), transport),
        link(descend, Condition::Ground(Zone::Nest), climb),
        link(descend, Condition::Wall(0), bypass),
        link(climb, pickup(), transport),
        link(climb, Condition::Ground(Zone::Source), descend),
        link(climb, Condition::Wall(0), bypass),
        link(transport, Condition::Done, bypass),
        link(bypass, and(Condition::Timed, Condition::Ground(Zone::Nest)), climb),
        link(bypass, Condition::Timed, descend),
    ];
    start(behaviors, &transitions, robot, rng)
}

#[test]
fn minimal_fsm_is_in_the_search_space_and_runs() {
    let rng = &mut Rng::with_seed(1);
    let robot = Robot { ground: vec![0.6, 0.6], ..Robot::default() };
    let fsm = minimal(&robot, rng);
    assert!(valid(&fsm, 5, 3));
    let (fsm, _) = fsm::step(&fsm, &robot, rng);
    assert_eq!(fsm.state, 0); // descending on the source
    let (fsm, _) = fsm::step(&fsm, &Robot { ground: vec![0.0, 0.0], ..robot.clone() }, rng);
    assert_eq!(fsm.state, 1); // the nest reached: climb
    let prey = Robot { proximity: vec![0.0, 0.0, 0.5, 0.0, 0.0, 0.0, 0.0], ..robot };
    let (fsm, _) = fsm::step(&fsm, &prey, rng);
    assert_eq!(fsm.state, 2); // a prey ahead: transport, done at once since the nest is unknown
    let (fsm, _) = fsm::step(&fsm, &prey, rng);
    assert_eq!(fsm.state, 3);
}
