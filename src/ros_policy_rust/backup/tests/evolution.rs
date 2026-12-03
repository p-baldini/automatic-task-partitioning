use super::*;

const PARAMS: Params = Params {
    max_behaviors: 5, max_transitions: 3, mutation_rate: 0.05, reevaluation: 0.0, discount: 0.5, bootstrap_score: 1.0,
};

#[test]
fn bootstraps_until_the_score_is_reached() {
    let (robot, rng) = (Robot::default(), &mut Rng::with_seed(1));
    let fsm = random_fsm(&robot, 5, 3, rng);
    let (rec, next) = evaluate(&record(&fsm), &fsm, 0.5, &PARAMS, &robot, rng);
    assert!(rec.bootstrapping && rec.score == 0.5 && rec.evaluations == 1);
    let (rec, _) = evaluate(&rec, &next, 2.0, &PARAMS, &robot, rng);
    assert!(!rec.bootstrapping && rec.score == 2.0);
}

#[test]
fn reevaluation_averages_the_discounted_score() {
    let (robot, rng) = (Robot::default(), &mut Rng::with_seed(1));
    let fsm = random_fsm(&robot, 5, 3, rng);
    let rec = Record { score: 4.0, evaluations: 1, reevaluating: true, ..record(&fsm) };
    let (rec, _) = evaluate(&rec, &fsm, 0.0, &PARAMS, &robot, rng);
    assert_eq!((rec.score, rec.evaluations), (1.0, 2)); // 4 discounted to 2, averaged with 0
}
