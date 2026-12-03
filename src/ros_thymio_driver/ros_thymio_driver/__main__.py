"""
Driver of a physical Thymio, exposing it to ROS 2 as ros_thymio does in simulation (same topics, units and QoS):
    publishes  proximity  std_msgs/Float32MultiArray  (7 readings in [0,1]: prox.horizontal / proximity_max)
    publishes  ground     std_msgs/Float32MultiArray  (2 readings in [0,1], 0 black: prox.ground.delta / ground_max)
    publishes  neighbors  std_msgs/Float32MultiArray  (flattened (range [m], bearing [rad]) pairs, from the IR comm)
    subscribes cmd_vel    geometry_msgs/Twist         (linear.x [m/s], angular.z [rad/s])
The readings are published every control_period, the clock of the policy. Without commands for command_timeout, the
robot stops. The node exits if the link to the Thymio fails.
"""
import rclpy

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray

from .conversion import neighbors, normalize, wheel_targets
from .link import ThymioLink


class Driver(Node):

    def __init__(self) -> None:
        super().__init__("driver")
        param = lambda name, value: self.declare_parameter(name, value).value
        robot_id = param("robot_id", 0)                             # sent through the IR comm (as id + 1)
        port = param("port", "/dev/ttyACM0")
        period = param("control_period", 0.1)                       # s, as the simulation step
        self.max_speed = param("max_wheel_speed", 0.1)              # m/s per wheel, as ros_thymio's default
        self.interwheel_distance = param("interwheel_distance", 0.0935)  # m, of the real Thymio
        self.units_per_mps = param("motor_units_per_mps", 2500.0)   # 500 units ~ 20 cm/s (Thymio API)
        self.proximity_max = param("proximity_max", 4400.0)         # raw reading mapped to 1, as in thymio_model
        self.ground_max = param("ground_max", 1000.0)               # prox.ground.delta of the white band (calibrate)
        self.comm_range = param("comm_range", 0.25)                 # m, centre to centre, farthest robot heard
        self.command_timeout = param("command_timeout", 1.0)        # s

        self.error = None  # set by the link thread
        self.link = ThymioLink(port, period / 2, self.on_link_error)
        self.link["prox.comm.tx"] = robot_id + 1
        self.last_command = self.get_clock().now()

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.proximity_pub = self.create_publisher(Float32MultiArray, "proximity", qos)
        self.ground_pub = self.create_publisher(Float32MultiArray, "ground", qos)
        self.neighbors_pub = self.create_publisher(Float32MultiArray, "neighbors", qos)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd_vel, qos)
        self.create_timer(period, self.on_tick)
        self.get_logger().info(f"Thymio connected on {port}")

    def on_link_error(self, error: Exception) -> None:
        self.error = error

    def on_tick(self) -> None:
        if self.error is not None:
            raise ConnectionError("link to the Thymio lost") from self.error
        payloads, intensities = self.link["prox.comm.rx._payloads"], self.link["prox.comm.rx._intensities"]
        self.link["prox.comm.rx._intensities"] = [0] * len(intensities)  # never cleared by the firmware: 0 = not heard
        self.publish(self.proximity_pub, normalize(self.link["prox.horizontal"], self.proximity_max))
        self.publish(self.ground_pub, normalize(self.link["prox.ground.delta"], self.ground_max))
        self.publish(self.neighbors_pub, neighbors(payloads, intensities, self.comm_range))
        if (self.get_clock().now() - self.last_command).nanoseconds > self.command_timeout * 1e9:
            self.drive(0.0, 0.0)

    def on_cmd_vel(self, msg: Twist) -> None:
        self.last_command = self.get_clock().now()
        self.drive(msg.linear.x, msg.angular.z)

    def drive(self, linear: float, angular: float) -> None:
        left, right = wheel_targets(linear, angular, self.interwheel_distance, self.max_speed, self.units_per_mps)
        self.link["motor.left.target"], self.link["motor.right.target"] = left, right

    @staticmethod
    def publish(publisher, values) -> None:
        publisher.publish(Float32MultiArray(data=[float(v) for v in values]))

    def stop(self) -> None:
        """Stop the motors and close the link."""
        if self.error is None:
            self.drive(0.0, 0.0)
        self.link.close()


def main() -> None:
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # on Ctrl+C, the motors must still be stopped
    node = Driver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
