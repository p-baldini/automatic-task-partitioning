//! Layers of fully recurrent tanh neurons with noisy activity. At each step, every neuron sums the layer inputs (the
//! sensor readings for the first layer, the activity of the previous layer for the others), a bias, and the activity of
//! all the neurons of its layer at the previous step, plus some exploratory noise. The first two neurons of the last
//! layer set the left and right wheel speeds.
use fastrand::Rng;

use crate::robot::Motors;

#[derive(Clone, Debug)]
pub struct Network {
    pub weights: Vec<f64>,  // row-major, a row per neuron, a column per presynaptic value (see `presynaptic`)
    pub activity: Vec<f64>, // of each neuron at the last step, in [-1,1]
}

/// A network of `neurons` (at least 2) quiet neurons reading `inputs` values. The weights are normal, with standard
/// deviation `gain` / sqrt(presynaptic values), so that a gain above 1 makes the activity self-sustained.
pub fn random(inputs: usize, neurons: usize, gain: f64, rng: &mut Rng) -> Network {
    let width = inputs + 1 + neurons;
    let weights = (0..neurons * width).map(|_| gain * normal(rng) / (width as f64).sqrt()).collect();
    Network { weights, activity: vec![0.0; neurons] }
}

/// `layers` (at least 1) random layers of `neurons` neurons each (see `random`), the first reading `inputs` values.
pub fn stack(inputs: usize, layers: usize, neurons: usize, gain: f64, rng: &mut Rng) -> Vec<Network> {
    (0..layers).map(|layer| random(if layer == 0 { inputs } else { neurons }, neurons, gain, rng)).collect()
}

/// What each neuron reads: the `inputs`, a bias of 1, then the activity of every neuron at the last step.
pub fn presynaptic(network: &Network, inputs: &[f64]) -> Vec<f64> {
    inputs.iter().copied().chain([1.0]).chain(network.activity.iter().copied()).collect()
}

/// The activity of each neuron reading `pre`, with exploratory noise of standard deviation `noise`.
pub fn activate(network: &Network, pre: &[f64], noise: f64, rng: &mut Rng) -> Vec<f64> {
    network.weights.chunks_exact(pre.len())
        .map(|row| (row.iter().zip(pre).map(|(w, x)| w * x).sum::<f64>() + noise * normal(rng)).tanh())
        .collect()
}

/// Left and right wheel speeds, in [-1,1], set by the activity of the last of `layers`.
pub fn motors(layers: &[Network]) -> Motors {
    let activity = &layers[layers.len() - 1].activity;
    (activity[0], activity[1])
}

/// A sample of the standard normal distribution (Box-Muller transform).
pub fn normal(rng: &mut Rng) -> f64 {
    let (u, v) = (1.0 - rng.f64(), rng.f64()); // u in (0,1]: its logarithm is finite
    (-2.0 * u.ln()).sqrt() * (2.0 * std::f64::consts::PI * v).cos()
}

#[cfg(test)]
#[path = "../tests/network.rs"]
mod tests;
