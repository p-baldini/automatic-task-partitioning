#ifndef ROS_THYMIO_HPP
#define ROS_THYMIO_HPP

#include <argos3/core/control_interface/ci_controller.h>
#include <argos3/plugins/robots/generic/control_interface/ci_differential_steering_actuator.h>
#include <argos3/plugins/robots/generic/control_interface/ci_range_and_bearing_actuator.h>
#include <argos3/plugins/robots/generic/control_interface/ci_range_and_bearing_sensor.h>
#include <argos3/plugins/robots/thymio/control_interface/ci_thymio_proximity_sensor.h>
#include <argos3/plugins/robots/thymio/control_interface/ci_thymio_ground_sensor.h>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

/**
 * Thymio controller that exposes the robot to ROS2.
 *
 * Each robot gets its own node, namespaced by its (sanitized) ARGoS id:
 *   publishes  /<id>/proximity  std_msgs/Float32MultiArray  (7 readings, [0,1]:
 *                                 [0..4] front left -> front right, [5] rear left, [6] rear right)
 *   publishes  /<id>/ground     std_msgs/Float32MultiArray  (2 readings, [0,1] grayscale: [0] left, [1] right)
 *   publishes  /<id>/neighbors  std_msgs/Float32MultiArray  (the robots heard through range and bearing, as pairs
 *                                 [range [m], bearing [rad, positive left]] one after the other; every step, empty if
 *                                 none; the robot broadcasts through range_and_bearing so that the others hear it)
 *   publishes  /<id>/velocity   geometry_msgs/TwistStamped  (linear.x [m/s], angular.z [rad/s] the wheels move at from
 *                                 the stamp on: the command, clamped; stamped with the simulation time; every step)
 *   subscribes /<id>/motors     geometry_msgs/Twist         (linear.x [m/s], angular.z [rad/s])
 * All topics but velocity keep their last message (transient local, depth 1), so late joiners get it; velocity keeps
 * the last 1000 instead, so that a subscriber that falls behind (the odometry) still gets each one.
 * Requires the differential_steering and range_and_bearing actuators, and the Thymio_proximity, Thymio_ground and
 * Thymio_range_and_bearing sensors.
 *
 * Lockstep: each step, the controller first waits for the command answering the sensor readings it published at
 * the previous step (so the policy acts with one step of delay), then publishes the new readings. The simulation
 * thus runs as fast as the policies answer. The policies step on sim-time timers driven by the /clock the loop
 * functions publish after each step, so they must send exactly one command per tick. The wait has no timeout:
 * without its policy, the simulation stalls.
 *
 * XML params (all optional):
 *   <params max_wheel_speed="10" />   wheel speed clamp [cm/s] (real Thymio tops out around 20)
 */
class CRosThymio : public argos::CCI_Controller
{
    public:
        void Init(argos::TConfigurationNode& t_node) override;
        void ControlStep() override;
        void Reset() override;
        void Destroy() override;

    private:
        // Pointers to actuators and sensors of the robot
        argos::CCI_DifferentialSteeringActuator* m_pcWheels = nullptr;
        argos::CCI_ThymioProximitySensor*        m_pcProximity = nullptr;
        argos::CCI_ThymioGroundSensor*           m_pcGround = nullptr;
        argos::CCI_RangeAndBearingSensor*        m_pcRABSensor = nullptr;

        // ROS2 nodes, topics and subscriptions
        rclcpp::Node::SharedPtr m_pcNode;
        std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> m_pcExecutor;
        rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr m_pcProximityPub;
        rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr m_pcGroundPub;
        rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr m_pcNeighborsPub;
        rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr m_pcVelocityPub;
        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr     m_pcCmdVelSub;

        geometry_msgs::msg::Twist m_cCmdVel;
        argos::Real m_fMaxWheelSpeed = 10.0;  // cm/s
        bool m_bCmdReceived = false;          // a command arrived since the last readings were published
        bool m_bAwaitingCmd = false;          // readings were published, and their command is due
};

#endif
