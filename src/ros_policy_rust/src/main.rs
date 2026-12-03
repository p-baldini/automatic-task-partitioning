//! A recurrent neural network policy, learning online by reward-modulated Hebbian plasticity: the reward is what the
//! evaluation node scores step by step (see hebbian.rs).
//!
//! Lockstep with ros_thymio: each tick, it waits for the command answering its last readings. The policy steps once
//! per tick of the ARGoS clock (/clock, published after each tick): as soon as a new time arrives, rather than on a
//! timer, since a sim-time timer wakes only at the next /clock message (the loop functions republish it every 100 ms of
//! wall time), which would hold the simulation at about real time. Transient local, so that neither side misses the
//! other's last message when it joins late (it would stall the simulation).
use fastrand::Rng;
use geometry_msgs::msg::{Twist, Vector3};
use rclrs::{log_error, log_info, Context, CreateBasicExecutor, IntoPrimitiveOptions};
use rclrs::{RclrsError, RclrsErrorFilter, SpinOptions};
use rclrs::vendor::rosgraph_msgs::msg::Clock;
use std_msgs::msg::{Float32MultiArray, Float64};
use std_srvs::srv::{Trigger, Trigger_Request, Trigger_Response};

mod hebbian;
mod network;
mod robot;

use hebbian::Learner;
use network::Network;
use robot::{Robot, Zone};

/// What the node keeps between callbacks.
struct Policy {
    rng: Rng,
    robot: Robot,
    layers: Vec<Network>,   // the first reads the senses, the last drives the wheels
    learners: Vec<Learner>, // one per layer
    score: f64,  // from the evaluation node: latest,
    scored: f64, // and at the last step
    tick: i64,   // time [ns] of the last tick stepped, to skip the republished ones
}

fn main() -> Result<(), RclrsError> {
    let mut executor = Context::default_from_env()?.create_basic_executor();
    let node = executor.create_node("policy")?;
    let int = |name: &str, value: i64| node.declare_parameter(name).default(value).mandatory().map(|p| p.get());
    let float = |name: &str, value: f64| node.declare_parameter(name).default(value).mandatory().map(|p| p.get());
    let control_period = float("control_period", 0.1)?; // s, the ARGoS tick (1 / ticks_per_second)
    let decay = |time: f64| (-control_period / time).exp(); // per step, of something that fades in `time` [s]
    let params = hebbian::Params {
        rate: float("learning_rate", 0.001)?,
        max_weight: float("max_weight", 1.0)?,
        weight_decay: decay(float("weight_time", 3600.0)?), // s, of what is learned; infinite: no decay
        reward_scale: float("reward_scale", 5.0)?, // about a step pushing a prey towards the nest (see ros_evaluation)
        activity_decay: decay(float("activity_time", 0.5)?),
        trace_decay: decay(float("trace_time", 3.0)?),
        baseline_decay: decay(float("baseline_time", 30.0)?),
    };
    let neurons = int("neurons", 20)?.max(2) as usize; // per layer
    let depth = int("layers", 1)?.max(1) as usize;
    let gain = float("gain", 1.0)?; // of the initial weights (see network::random)
    let noise = float("noise", 0.3)?; // standard deviation of the exploratory noise of each neuron
    let report_steps = ((float("report_period", 60.0)? / control_period).round() as u64).max(1);
    let seed = int("seed", -1)?; // < 0: random

    let mut rng = if seed < 0 { Rng::new() } else { Rng::with_seed(seed as u64) };
    let layers = network::stack(robot::SENSES, depth, neurons, gain, &mut rng);
    let learners = layers.iter().map(|l| hebbian::learner(&l.weights, neurons)).collect();
    let weights: usize = layers.iter().map(|l| l.weights.len()).sum();
    log_info!("policy", "random network: {depth} layers of {neurons} neurons, {weights} weights");
    let robot = Robot::default();
    let policy = Policy { rng, robot, layers, learners, score: 0.0, scored: 0.0, tick: i64::MIN };

    let lockstep = |topic: &'static str| topic.keep_last(1).transient_local();
    let motors = node.create_publisher::<Twist>(lockstep("motors"))?;
    let register_nest = node.create_client::<Trigger>("register/nest")?; // ros_odometry
    let worker = node.create_worker(policy);

    // Keep every handle until spinning: dropping one stops its subscription
    let _prx = worker.create_subscription(lockstep("proximity"), |p: &mut Policy, msg: Float32MultiArray| {
        p.robot.proximity = msg.data
    })?;
    let _gnd = worker.create_subscription(lockstep("ground"), |p: &mut Policy, msg: Float32MultiArray| {
        p.robot.ground = msg.data
    })?;
    let _ngb = worker.create_subscription(lockstep("neighbors"), |p: &mut Policy, msg: Float32MultiArray| {
        p.robot.neighbors = msg.data.chunks_exact(2).map(|pair| (pair[0], pair[1])).collect() // (range, bearing) pairs
    })?;
    let _nst = worker.create_subscription("positions/nest", |p: &mut Policy, msg: Vector3| {
        p.robot.nest = Some((msg.x, msg.y))
    })?;
    let _scr = worker.create_subscription("score", |p: &mut Policy, msg: Float64| p.score = msg.data)?;
    let _clk = worker.create_subscription("/clock".keep_last(1).best_effort(), move |p: &mut Policy, msg: Clock| {
        let tick = msg.clock.sec as i64 * 1_000_000_000 + msg.clock.nanosec as i64;
        if tick <= p.tick {
            return;
        }
        p.tick = tick;
        let (linear, angular) = robot::direction(step(p, &params, noise));
        if p.robot.step % report_steps == 0 {
            report(p);
        }
        // Keep the nest at the last place the robot visited in it; no need to wait for the response
        if robot::zone(&p.robot) == Some(Zone::Nest) && register_nest.service_is_ready().unwrap_or(false) {
            if let Err(error) = register_nest.call::<_, Trigger_Response>(Trigger_Request::default()) {
                log_error!("policy", "cannot register the nest: {error}");
            }
        }
        let (linear, angular) = (Vector3 { x: linear, y: 0.0, z: 0.0 }, Vector3 { x: 0.0, y: 0.0, z: angular });
        if let Err(error) = motors.publish(Twist { linear, angular }) {
            log_error!("policy", "cannot publish the motors command: {error}");
        }
    })?;

    executor.spin(SpinOptions::default()).first_error()
}

/// Learn from the score gained since the last step, and run the network for a step, layer by layer; returns the wheel
/// speeds to set. Never forward while something wide is ahead (see `robot::guarded`).
fn step(p: &mut Policy, params: &hebbian::Params, noise: f64) -> robot::Motors {
    let reward = p.score - p.scored;
    let rng = &mut p.rng;
    let (layers, learners) = p.layers.iter().zip(&p.learners).scan(robot::senses(&p.robot), |inputs, (layer, l)| {
        let pre = network::presynaptic(layer, inputs);
        let post = network::activate(layer, &pre, noise, rng);
        let (l, weights) = hebbian::learn(l, &layer.weights, &pre, &post, reward, params);
        *inputs = post.clone();
        Some((Network { weights, activity: post }, l))
    }).unzip();
    (p.layers, p.learners, p.scored) = (layers, learners, p.score);
    p.robot.step += 1;
    let (linear, angular) = robot::direction(network::motors(&p.layers));
    robot::guarded(robot::front(&p.robot), linear, angular)
}

/// Log the score and the state of the learning.
fn report(p: &Policy) {
    let weights: Vec<f64> = p.layers.iter().flat_map(|l| l.weights.iter().copied()).collect();
    let mean = weights.iter().map(|w| w.abs()).sum::<f64>() / weights.len() as f64;
    let (step, score, baseline) = (p.robot.step, p.score, p.learners[0].baseline);
    log_info!("policy", "step {step}: score {score:.3}, expected reward {baseline:.4}, mean |weight| {mean:.3}");
}
