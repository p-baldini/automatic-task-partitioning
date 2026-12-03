use fastrand::Rng;

use super::*;
use crate::network::{activate, presynaptic, random, Network};

const PARAMS: Params = Params {
    rate: 0.1, max_weight: 1.0, weight_decay: 1.0, reward_scale: 1.0, activity_decay: 0.0, trace_decay: 0.5, baseline_decay: 0.5,
};

fn close(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-6)
}

#[test]
fn reward_above_the_expected_one_strengthens_the_eligible_synapses() {
    let l = Learner { initial: vec![0.0; 2], mean: vec![0.0], traces: vec![1.0, -1.0], baseline: 0.0 };
    let (_, better) = learn(&l, &[0.0, 0.0], &[0.0, 0.0], &[0.0], 1.0, &PARAMS);
    let (_, worse) = learn(&l, &[0.0, 0.0], &[0.0, 0.0], &[0.0], -1.0, &PARAMS);
    let (_, expected) = learn(&Learner { baseline: 1.0, ..l.clone() }, &[0.0, 0.0], &[0.0, 0.0], &[0.0], 1.0, &PARAMS);
    assert!(better[0] > 0.0 && better[1] < 0.0);
    assert!(worse[0] < 0.0 && worse[1] > 0.0);
    assert_eq!(expected, vec![0.0, 0.0]);
}

#[test]
fn traces_follow_the_covariance_and_weights_stay_bounded() {
    let l = Learner { initial: vec![0.0; 4], mean: vec![0.2, 0.0], traces: vec![2.0; 4], baseline: 0.0 };
    let (l, weights) = learn(&l, &[0.9, -0.9, 0.0, 0.0], &[1.0, -1.0], &[0.7, 0.0], 10.0, &PARAMS);
    assert!(close(&weights, &[1.0, -0.7, 0.2, 0.2]), "{weights:?}"); // the first clipped
    assert!(close(&l.traces, &[1.5, 0.5, 1.0, 1.0]), "{:?}", l.traces); // decayed, plus (0.7 - 0.2) * pre at neuron 0
    assert_eq!((l.mean, l.baseline), (vec![0.7, 0.0], 5.0));
}

/// Rewarding the activity of the first neuron (as the evaluation would reward driving its wheel forward) teaches the
/// network to keep it high, with no input but the bias.
#[test]
fn rewarded_activity_is_learned() {
    let params = Params { rate: 0.003, max_weight: 3.0, weight_decay: 1.0, reward_scale: 0.5, activity_decay: 0.6, trace_decay: 0.7,
                          baseline_decay: 0.99 };
    let rng = &mut Rng::with_seed(1);
    let network = random(0, 4, 1.0, rng);
    let start = (network.clone(), learner(&network.weights, 4), 0.0, 0.0);
    let (network, _, _, total) = (0..20_000).fold(start, |(net, l, reward, total), _| {
        let pre = presynaptic(&net, &[]);
        let post = activate(&net, &pre, 0.3, rng);
        let (l, weights) = learn(&l, &net.weights, &pre, &post, reward, &params);
        (Network { weights, activity: post.clone() }, l, post[0], total + post[0])
    });
    let mean = total / 20_000.0;
    assert!(mean > 0.0 && network.activity[0] > 0.5, "mean {mean}, last {network:?}");
}

#[test]
fn unreinforced_weights_decay_to_the_initial_ones() {
    let l = Learner { initial: vec![0.1, 0.0], mean: vec![0.0], traces: vec![1.0, -1.0], baseline: 1.0 }; // as expected
    let (_, weights) = learn(&l, &[0.5, -0.5], &[0.0, 0.0], &[0.0], 1.0, &Params { weight_decay: 0.9, ..PARAMS });
    assert!(close(&weights, &[0.46, -0.45]), "{weights:?}");
}
