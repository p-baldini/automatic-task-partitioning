//! Odometry of the robot from the velocity of its wheels, with the vectors to a set of named positions registered on
//! the way.
//!
//!   parameter  `positions`         string[]                    names of the positions to track (e.g., ["nest"])
//!   subscribes `velocity`          geometry_msgs/TwistStamped  (linear.x [m/s], angular.z [rad/s]) the wheels move at
//!                                                              from the stamp on, as ros_thymio publishes it
//!   service    `register/<name>`   std_srvs/Trigger            sets position <name> to the current robot position
//!   publishes  `positions/<name>`  geometry_msgs/Vector3       vector [m] from the robot to position <name>, in the
//!                                                              robot frame (x forward, y left; z always 0)
//!
//! Each velocity is integrated until the stamp of the next one: in simulation, exactly one step per message, however
//! fast the simulation runs (a timer would race with the lockstep of ARGoS and the policies, and integrate a command
//! for one step too many or too few now and then).
//! Each position is published whenever the robot moves and when it is registered; never before its first registration.
use std::sync::Arc;

use geometry_msgs::msg::{TwistStamped, Vector3};
use rclrs::{Context, CreateBasicExecutor, IntoPrimitiveOptions, Publisher, RclrsError, RclrsErrorFilter, SpinOptions, log_error};
use std_srvs::srv::{Trigger, Trigger_Request, Trigger_Response};

mod odometry;
use odometry::Odometry;

/// Velocities kept while the node falls behind: it must integrate every one (as ros_thymio publishes them)
const VELOCITY_DEPTH: u32 = 1000;

fn main() -> Result<(), RclrsError> {
    let mut executor = Context::default_from_env()?.create_basic_executor();
    let node = executor.create_node("odometry")?;
    let names: Arc<[Arc<str>]> = node.declare_parameter("positions").default(Arc::from([])).mandatory()?.get();

    let publishers: Arc<[Publisher<Vector3>]> =
        names.iter().map(|name| node.create_publisher(format!("positions/{name}").as_str())).collect::<Result<_, _>>()?;
    let worker = node.create_worker(Odometry::new(names.len()));

    // Keep every handle until spinning: dropping one stops its subscription or service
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
    let _velocity = worker.create_subscription("velocity".keep_last(VELOCITY_DEPTH), move |o: &mut Odometry, msg: TwistStamped| {
        let time = msg.header.stamp.sec as f64 + msg.header.stamp.nanosec as f64 * 1e-9;
        if o.drive((msg.twist.linear.x, msg.twist.angular.z), time) {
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
