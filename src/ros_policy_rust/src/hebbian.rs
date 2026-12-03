//! Reward-modulated Hebbian learning (a three-factor rule). Each synapse keeps an eligibility trace of the covariance
//! between its presynaptic value and the activity of its neuron (how far it is from its recent mean, mostly due to the
//! exploratory noise). Each weight then changes by its trace, scaled by how much the reward is above the expected one:
//! the synapses that were active as things went better than expected are strengthened, those active as they went worse
//! are weakened. Weights also decay towards their initial values, so that what is not reinforced fades, rather than
//! drifting at random; the network keeps its initial dynamics (it never fades to silence), whatever its size.
#[derive(Clone, Copy, Debug)]
pub struct Params {
    pub rate: f64,           // learning rate
    pub max_weight: f64,     // weights stay within [-max_weight, max_weight]
    pub weight_decay: f64,   // per step, of the difference between each weight and its initial value
    pub reward_scale: f64,   // reward above the expected one that modulates the learning by tanh(1)
    pub activity_decay: f64, // per step, of the mean activity of each neuron
    pub trace_decay: f64,    // per step, of the eligibility traces
    pub baseline_decay: f64, // per step, of the expected reward
}

#[derive(Clone, Debug)]
pub struct Learner {
    pub initial: Vec<f64>, // weights before any learning
    pub mean: Vec<f64>,   // recent mean activity of each neuron
    pub traces: Vec<f64>, // eligibility of each synapse, laid out as the network weights
    pub baseline: f64,    // expected reward per step
}

/// A learner for `neurons` neurons with the initial `weights`, before any step.
pub fn learner(weights: &[f64], neurons: usize) -> Learner {
    Learner { initial: weights.to_vec(), mean: vec![0.0; neurons], traces: vec![0.0; weights.len()], baseline: 0.0 }
}

/// Learn from a step: `reward` is what the evaluation gave since the last step, the outcome of the steps before (see
/// the traces); `pre` is what the neurons read at this step, and `post` their resulting activity. Returns the next
/// learner state and the changed `weights`.
pub fn learn(l: &Learner, weights: &[f64], pre: &[f64], post: &[f64], reward: f64, p: &Params) -> (Learner, Vec<f64>) {
    let modulation = ((reward - l.baseline) / p.reward_scale).tanh();
    let weights = weights.iter().zip(&l.traces).zip(&l.initial)
        .map(|((w, e), w0)| w0 + p.weight_decay * (w - w0) + p.rate * modulation * e)
        .map(|w| w.clamp(-p.max_weight, p.max_weight))
        .collect();
    let deviation: Vec<f64> = post.iter().zip(&l.mean).map(|(y, mean)| y - mean).collect();
    let traces = l.traces.iter().enumerate()
        .map(|(k, e)| p.trace_decay * e + deviation[k / pre.len()] * pre[k % pre.len()])
        .collect();
    let low_pass = |old: f64, new: f64, decay: f64| decay * old + (1.0 - decay) * new;
    let mean = l.mean.iter().zip(post).map(|(&mean, &y)| low_pass(mean, y, p.activity_decay)).collect();
    let baseline = low_pass(l.baseline, reward, p.baseline_decay);
    (Learner { initial: l.initial.clone(), mean, traces, baseline }, weights)
}

#[cfg(test)]
#[path = "../tests/hebbian.rs"]
mod tests;
