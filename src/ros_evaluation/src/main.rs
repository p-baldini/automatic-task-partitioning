//! Online, robot-local evaluation of the running behavior, accumulated step by step.
use geometry_msgs::msg::{Twist, Vector3};
use rclrs::{Context, CreateBasicExecutor, RclrsError, RclrsErrorFilter, SpinOptions, log_error};
use std_msgs::msg::{Float32MultiArray, Float64, UInt8MultiArray};
use std_srvs::srv::{Trigger, Trigger_Request, Trigger_Response};

mod evaluation;
use evaluation::Evaluation;

fn main() -> Result<(), RclrsError> {
    let mut executor = Context::default_from_env()?.create_basic_executor();
    let node = executor.create_node("evaluation")?;
    let threshold = node.declare_parameter("obstacle_threshold").default(0.1).mandatory()?.get(); // in [0,1]

    let score = node.create_publisher::<Float64>("score")?;
    let register_nest = node.create_client::<Trigger>("register/nest")?; // ros_odometry
    let worker = node.create_worker(Evaluation::new(threshold as f32));

    // Keep every handle until spinning: dropping one stops its subscription
    let _proximity = worker.create_subscription("proximity", |e: &mut Evaluation, msg: Float32MultiArray| e.proximity = msg.data)?;
    let _motors = worker.create_subscription("motors", |e: &mut Evaluation, msg: Twist| e.command = (msg.linear.x, msg.angular.z))?;
    let _nest = worker.create_subscription("positions/nest", |e: &mut Evaluation, msg: Vector3| e.nest = Some((msg.x, msg.y)))?;
    let _messages = worker.create_subscription("messages", |e: &mut Evaluation, msg: UInt8MultiArray| e.inbox.push(msg.data))?;
    // Ground also serves as the clock, as for ros_odometry: ros_thymio publishes it once per simulation tick,
    // right after proximity, so the evaluation follows the simulation time rather than the wall clock
    let _ground = worker.create_subscription("ground", move |e: &mut Evaluation, msg: Float32MultiArray| {
        e.ground = msg.data;
        e.step();
        if let Err(error) = score.publish(Float64 { data: e.score }) {
            log_error!("evaluation", "cannot publish the score: {error}");
        }
        // Keep the nest at the last place the robot visited in it; no need to wait for the response
        if e.in_nest == Some(true) && register_nest.service_is_ready().unwrap_or(false) {
            if let Err(error) = register_nest.call::<_, Trigger_Response>(Trigger_Request::default()) {
                log_error!("evaluation", "cannot register the nest: {error}");
            }
        }
    })?;

    executor.spin(SpinOptions::default()).first_error()
}
