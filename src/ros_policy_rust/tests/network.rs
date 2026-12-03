use super::*;

#[test]
fn neurons_read_the_inputs_the_bias_and_their_activity() {
    let network = Network { weights: vec![0.0; 2 * 5], activity: vec![0.5, -0.5] };
    assert_eq!(presynaptic(&network, &[0.1, 0.2]), vec![0.1, 0.2, 1.0, 0.5, -0.5]);
}

#[test]
fn activity_is_bounded_and_drives_the_motors() {
    let rng = &mut Rng::with_seed(1);
    let network = random(3, 4, 10.0, rng);
    assert_eq!(network.weights.len(), 4 * (3 + 1 + 4));
    let pre = presynaptic(&network, &[1.0, -1.0, 0.5]);
    let activity = activate(&network, &pre, 1.0, rng);
    assert!(activity.len() == 4 && activity.iter().all(|a| a.abs() <= 1.0));
    let network = Network { activity, ..network };
    assert_eq!(motors(&[network.clone()]), (network.activity[0], network.activity[1]));
}

#[test]
fn layers_after_the_first_read_the_previous_one() {
    let layers = stack(3, 3, 4, 1.0, &mut Rng::with_seed(1));
    let widths: Vec<usize> = layers.iter().map(|l| l.weights.len() / l.activity.len()).collect();
    assert_eq!(widths, vec![3 + 1 + 4, 4 + 1 + 4, 4 + 1 + 4]);
}

#[test]
fn without_noise_the_activity_is_the_squashed_sum() {
    let network = Network { weights: vec![1.0, 0.5, 0.0, -1.0, 0.0, 0.0], activity: vec![0.0, 0.0] };
    let pre = presynaptic(&network, &[]); // the bias, then the two neurons
    assert_eq!(activate(&network, &pre, 0.0, &mut Rng::with_seed(1)), vec![1f64.tanh(), -1f64.tanh()]);
}

#[test]
fn noise_is_standard_normal() {
    let rng = &mut Rng::with_seed(1);
    let samples: Vec<f64> = (0..100_000).map(|_| normal(rng)).collect();
    let mean = samples.iter().sum::<f64>() / samples.len() as f64;
    let variance = samples.iter().map(|s| (s - mean).powi(2)).sum::<f64>() / samples.len() as f64;
    assert!(mean.abs() < 0.01 && (variance - 1.0).abs() < 0.02, "{mean} {variance}");
}
