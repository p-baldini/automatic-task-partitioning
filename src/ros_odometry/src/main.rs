//! Odometry of the robot from its motor commands, with the vectors to a set of named positions registered on the way.
//!
//!   parameter  `positions`         string[]                    names of the positions to track (e.g., ["nest"])
//!   subscribes `motors`            geometry_msgs/Twist         (linear.x [m/s], angular.z [rad/s]), as ros_thymio does
//!   subscribes `proximity`         std_msgs/Float32MultiArray  only as a clock: ros_thymio publishes it once per
//!                                                              simulation tick, when it applies the last command
//!   service    `register/<name>`   std_srvs/Trigger            sets position <name> to the current robot position
//!   publishes  `positions/<name>`  geometry_msgs/Vector3       vector [m] from the robot to position <name>, in the
//!                                                              robot frame (x forward, y left; z always 0)
//!
//! The odometry follows the simulation time (paused, slower or faster than real time alike), not the wall clock.
//! Each position is published whenever the robot moves and when it is registered; never before its first registration.
use std::sync::Arc;

use geometry_msgs::msg::{Twist, Vector3};
use rclrs::{Context, CreateBasicExecutor, Publisher, RclrsError, RclrsErrorFilter, SpinOptions, log_error};
use std_msgs::msg::Float32MultiArray;
use std_srvs::srv::{Trigger, Trigger_Request, Trigger_Response};

mod odometry;
use odometry::Odometry;

fn main() -> Result<(), RclrsError> {
    let mut executor = Context::default_from_env()?.create_basic_executor();
    let node = executor.create_node("odometry")?;
    let max_wheel_speed = node.declare_parameter("max_wheel_speed").default(0.1).mandatory()?.get(); // m/s
    let tick = node.declare_parameter("tick_period").default(0.1).mandatory()?.get(); // s, 1 / ticks_per_second in ARGoS
    let names: Arc<[Arc<str>]> = node.declare_parameter("positions").default(Arc::from([])).mandatory()?.get();

    let publishers: Arc<[Publisher<Vector3>]> =
        names.iter().map(|name| node.create_publisher(format!("positions/{name}").as_str())).collect::<Result<_, _>>()?;
    let worker = node.create_worker(Odometry::new(max_wheel_speed, names.len()));

    // Keep every handle until spinning: dropping one stops its subscription or service
    let _motors = worker.create_subscription("motors", |o: &mut Odometry, msg: Twist| o.command = (msg.linear.x, msg.angular.z))?;
    let mut services = Vec::new();
    for (index, name) in names.iter().enumerate() {
        let publishers = publishers.clone();
        services.push(worker.create_service::<Trigger, _>(
            format!("register/{name}").as_str(),
            move |o: &mut Odometry, _: Trigger_Request| {
                o.register(index);
                publish(o, index, &publishers[index]);
                Trigger_Response { success: true, message: String::new() }
            },
        )?);
    }
    let _ticks = worker.create_subscription("proximity", move |o: &mut Odometry, _: Float32MultiArray| {
        if o.step(tick) {
            publishers.iter().enumerate().for_each(|(index, publisher)| publish(o, index, publisher));
        }
    })?;

    executor.spin(SpinOptions::default()).first_error()
}

/// Publish the vector to position `index`, if registered.
fn publish(o: &Odometry, index: usize, publisher: &Publisher<Vector3>) {
    if let Some((x, y)) = o.vector(index) {
        if let Err(error) = publisher.publish(Vector3 { x, y, z: 0.0 }) {
            log_error!("odometry", "cannot publish a position: {error}");
        }
    }
}
