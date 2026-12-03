//! A behavioral policy based on FSMs, evolved online (Rust port of ros_policy).
//!
//! Lockstep with ros_thymio: each tick, it waits for the command answering its last readings. The policy steps once
//! per tick of the ARGoS clock (/clock, published after each tick): as soon as a new time arrives, rather than on a
//! timer, since a sim-time timer wakes only at the next /clock message (the loop functions republish it every 100 ms of
//! wall time), which would hold the simulation at about real time. Transient local, so that neither side misses the
//! other's last message when it joins late (it would stall the simulation).
use std::time::Duration;

use fastrand::Rng;
use geometry_msgs::msg::{Twist, Vector3};
use rclrs::{log_debug, log_error, log_info, Context, CreateBasicExecutor, IntoPrimitiveOptions, IntoTimerOptions};
use rclrs::{RclrsError, RclrsErrorFilter, SpinOptions};
use rclrs::vendor::rosgraph_msgs::msg::Clock;
use std_msgs::msg::{Float32MultiArray, Float64};
use std_srvs::srv::{Trigger, Trigger_Request, Trigger_Response};

mod behaviors;
mod evolution;
mod fsm;
mod fsms;
mod robot;
mod transitions;

use evolution::{Params, Record};
use fsm::Fsm;
use robot::{Robot, Zone};

/// What the node keeps between callbacks.
struct Policy {
    rng: Rng,
    robot: Robot,
    fsm: Fsm,
    record: Record,
    score: f64,       // from the evaluation node: latest,
    evaluated: f64,   // and at the start of the trial
    trial_start: u64, // step at which the running FSM started
    tick: i64,        // time [ns] of the last tick stepped, to skip the republished ones
}

fn main() -> Result<(), RclrsError> {
    let mut executor = Context::default_from_env()?.create_basic_executor();
    let node = executor.create_node("policy")?;
    let int = |name: &str, value: i64| node.declare_parameter(name).default(value).mandatory().map(|p| p.get());
    let float = |name: &str, value: f64| node.declare_parameter(name).default(value).mandatory().map(|p| p.get());
    let params = Params {
        max_behaviors: int("max_behaviors", 5)? as usize,
        max_transitions: int("max_transitions", 3)? as usize,
        mutation_rate: float("mutation_rate", 0.05)?,
        reevaluation: float("reevaluation_probability", 0.2)?,
        discount: float("discount", 0.95)?,
        bootstrap_score: float("bootstrap_score", 0.0)?,
    };
    let evaluation_period = float("evaluation_period", 300.0)?; // s each FSM runs before being evaluated
    let grace_period = float("grace_period", 10.0)?; // s at the start of a trial that are not scored
    let seed = int("seed", -1)?; // < 0: random
    let control_period = float("control_period", 0.1)?; // s, the ARGoS tick (1 / ticks_per_second)
    let evaluation_steps = ((evaluation_period / control_period).round() as u64).max(1);
    let grace_steps = ((grace_period / control_period).round().max(0.0) as u64).min(evaluation_steps - 1);

    let mut rng = if seed < 0 { Rng::new() } else { Rng::with_seed(seed as u64) };
    let robot = Robot::default();
    let fsm = fsms::random_fsm(&robot, params.max_behaviors, params.max_transitions, &mut rng);
    log_info!("policy", "random FSM: {} behaviors, {} transitions", fsm.behaviors.len(), fsm.transitions.len());
    let record = evolution::record(&fsm);
    let policy = Policy { rng, robot, fsm, record, score: 0.0, evaluated: 0.0, trial_start: 0, tick: i64::MIN };

    let lockstep = |topic: &'static str| topic.keep_last(1).transient_local();
    let motors = node.create_publisher::<Twist>(lockstep("motors"))?;
    let register_nest = node.create_client::<Trigger>("register/nest")?; // ros_odometry
    let worker = node.create_worker(policy);

    // Keep every handle until spinning: dropping one stops its subscription or timer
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
        let (linear, angular) = robot::direction(step(p, grace_steps));
        // Keep the nest at the last place the robot visited in it; no need to wait for the response
        if robot::zone(&p.robot) == Some(Zone::Nest) && register_nest.service_is_ready().unwrap_or(false) {
            if let Err(error) = register_nest.call::<_, Trigger_Response>(Trigger_Request::default()) {
                log_error!("policy", "cannot register the nest: {error}");
            }
        }
        let (linear, angular) = (Vector3 { x: linear, y: 0.0, z: 0.0 }, Vector3 { x: 0.0, y: 0.0, z: angular });
        let command = Twist { linear, angular };
        if let Err(error) = motors.publish(command) {
            log_error!("policy", "cannot publish the motors command: {error}");
        }
    })?;
    let evaluation = Duration::from_secs_f64(evaluation_period).node_time();
    let _evl = worker.create_timer_repeating(evaluation, move |p: &mut Policy| evaluate(p, &params))?;

    executor.spin(SpinOptions::default()).first_error()
}

/// Run the FSM for a step; returns the wheel speeds to set.
fn step(p: &mut Policy, grace_steps: u64) -> robot::Motors {
    if p.robot.step - p.trial_start == grace_steps {
        p.evaluated = p.score; // the score counts from here: the start is still the previous FSM's doing
    }
    let (fsm, motors) = fsm::step(&p.fsm, &p.robot, &mut p.rng);
    if fsm.state != p.fsm.state {
        let name = |state: usize| format!("{:?}#{state}", fsm.behaviors[state]);
        let (from, to, zone) = (name(p.fsm.state), name(fsm.state), robot::zone(&p.robot));
        log_debug!("policy", "step {}: {from} -> {to} ({zone:?})", p.robot.step);
    }
    p.fsm = fsm;
    p.robot.step += 1;
    motors
}

/// Score the running FSM, and start the next one (see `evolution::evaluate`).
fn evaluate(p: &mut Policy, params: &Params) {
    let score = p.score - p.evaluated;
    log_info!("policy", "step {}: FSM score {score:.3} (best {:.3})", p.robot.step, p.record.score);
    let (record, fsm) = evolution::evaluate(&p.record, &p.fsm, score, params, &p.robot, &mut p.rng);
    let kind = match (record.reevaluating, record.bootstrapping) {
        (true, _) => "re-evaluating the best",
        (_, true) => "random",
        _ => "mutant",
    };
    log_info!("policy", "{kind} FSM: {} behaviors, {} transitions", fsm.behaviors.len(), fsm.transitions.len());
    (p.record, p.fsm, p.evaluated, p.trial_start) = (record, fsm, p.score, p.robot.step);
}
