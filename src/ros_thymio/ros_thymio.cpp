#include "ros_thymio.hpp"

#include <algorithm>
#include <cctype>

#include <argos3/core/simulator/physics_engine/physics_engine.h>
#include <argos3/core/simulator/simulator.h>
#include <argos3/core/simulator/space/space.h>
#include <argos3/core/utility/logging/argos_log.h>

using namespace argos;

namespace
{
    // Distance between the wheels [m]. Must match the kinematics of the simulated Thymio.
    constexpr Real INTERWHEEL_DISTANCE = 0.08;

    // Velocities kept for a late subscriber: the odometry must integrate every one, even when it falls behind
    constexpr size_t VELOCITY_DEPTH = 1000;

    // Simulation time of the current step, as the loop functions publish it on /clock
    rclcpp::Time SimulationTime()
    {
        static const auto lTickNs = static_cast<int64_t>(std::llround(CPhysicsEngine::GetSimulationClockTick() * 1e9));
        return rclcpp::Time(static_cast<int64_t>(CSimulator::GetInstance().GetSpace().GetSimulationClock()) * lTickNs);
    }

    /* ROS names allow only [A-Za-z0-9_] and must not start with a digit */
    std::string ToRosName(std::string str_id)
    {
        auto isInvalidChar = [](unsigned char c){ return !std::isalnum(c) && c != '_'; };
        std::replace_if(str_id.begin(), str_id.end(), isInvalidChar, '_');
        if (str_id.empty() || std::isdigit(static_cast<unsigned char>(str_id[0])))
        {
            str_id.insert(0, "robot_");
        }
        return str_id;
    }

    // The simulated ground sensor returns CColor::ToGrayScale(), i.e., a value in [0, 255].
    constexpr Real GROUND_MAX_READING = 255.0;

    // Packs a sensor's readings into a Float32MultiArray message
    template <typename TReadings>
    std_msgs::msg::Float32MultiArray ToMultiArray(const TReadings& t_readings)
    {
        std_msgs::msg::Float32MultiArray cMsg;
        for (const auto& sReading : t_readings)
        {
            cMsg.data.push_back(static_cast<float>(sReading.Value));
        }
        return cMsg;
    }

    // Packs the ground readings into a Float32MultiArray message, normalized in [0, 1] (0 black, 1 white)
    template <typename TReadings>
    std_msgs::msg::Float32MultiArray ToNormalizedGround(const TReadings& t_readings)
    {
        auto cMsg = ToMultiArray(t_readings);
        auto normalize = [](float f_value){ return std::clamp(f_value / GROUND_MAX_READING, 0.0, 1.0); };
        std::transform(cMsg.data.begin(), cMsg.data.end(), cMsg.data.begin(), normalize);
        return cMsg;
    }
}

void CRosThymio::Init(TConfigurationNode& t_node)
{
    // All robots live in the same process: initialize the ROS context only once
    if (!rclcpp::ok())
    {
        rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    }

    m_pcWheels = GetActuator<CCI_DifferentialSteeringActuator>("differential_steering");
    m_pcProximity = GetSensor<CCI_ThymioProximitySensor>("Thymio_proximity");
    m_pcGround = GetSensor<CCI_ThymioGroundSensor>("Thymio_ground");
    m_pcRABSensor = GetSensor<CCI_RangeAndBearingSensor>("Thymio_range_and_bearing");

    // The content does not matter: being heard is what tells a robot apart
    GetActuator<CCI_RangeAndBearingActuator>("range_and_bearing")->SetData(0, 1);

    GetNodeAttributeOrDefault(t_node, "max_wheel_speed", m_fMaxWheelSpeed, m_fMaxWheelSpeed);

    m_pcNode = std::make_shared<rclcpp::Node>("controller", ToRosName(GetId()));
    const auto cQoS = rclcpp::QoS(1).transient_local();

    m_pcProximityPub = m_pcNode->create_publisher<std_msgs::msg::Float32MultiArray>("proximity", cQoS);
    m_pcGroundPub = m_pcNode->create_publisher<std_msgs::msg::Float32MultiArray>("ground", cQoS);
    m_pcNeighborsPub = m_pcNode->create_publisher<std_msgs::msg::Float32MultiArray>("neighbors", cQoS);
    m_pcVelocityPub = m_pcNode->create_publisher<geometry_msgs::msg::TwistStamped>("velocity",
                                                                                   rclcpp::QoS(VELOCITY_DEPTH));

    auto cCmdVelCallback = [this](const geometry_msgs::msg::Twist::SharedPtr pc_msg)
    {
        m_cCmdVel = *pc_msg;
        m_bCmdReceived = true;
    };
    m_pcCmdVelSub = m_pcNode->create_subscription<geometry_msgs::msg::Twist>("motors", cQoS, cCmdVelCallback);
    m_pcExecutor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    m_pcExecutor->add_node(m_pcNode);
}

void CRosThymio::ControlStep()
{
    // Process pending callbacks; in lockstep, wait for the command answering the last readings
    m_pcExecutor->spin_some();
    while (m_bAwaitingCmd && !m_bCmdReceived && rclcpp::ok())
    {
        m_pcExecutor->spin_once();
    }
    m_bCmdReceived = false;
    m_bAwaitingCmd = true;

    /* Publish sensor readings */
    m_pcProximityPub->publish(ToMultiArray(m_pcProximity->GetReadings())); // TODO: make it a custom message type
    m_pcGroundPub->publish(ToNormalizedGround(m_pcGround->GetReadings()));
    std_msgs::msg::Float32MultiArray cNeighbors;
    for (const auto& sPacket : m_pcRABSensor->GetReadings())
    {
        cNeighbors.data.push_back(static_cast<float>(sPacket.Range / 100.0));  // cm -> m
        cNeighbors.data.push_back(static_cast<float>(sPacket.HorizontalBearing.GetValue()));
    }
    m_pcNeighborsPub->publish(cNeighbors);

    /* Twist -> wheel speeds; ARGoS wants cm/s */
    const Real fV = m_cCmdVel.linear.x;
    const Real fW = m_cCmdVel.angular.z;
    Real fLeft = (fV - fW * INTERWHEEL_DISTANCE / 2.0) * 100.0;
    Real fRight = (fV + fW * INTERWHEEL_DISTANCE / 2.0) * 100.0;
    fLeft = std::clamp(fLeft, -m_fMaxWheelSpeed, m_fMaxWheelSpeed);
    fRight = std::clamp(fRight, -m_fMaxWheelSpeed, m_fMaxWheelSpeed);
    m_pcWheels->SetLinearVelocity(fLeft, fRight);

    /* The wheels move at this velocity from now on: from the next step, which starts at the current time */
    geometry_msgs::msg::TwistStamped cVelocity;
    cVelocity.header.stamp = SimulationTime();
    cVelocity.twist.linear.x = (fLeft + fRight) / 2.0 / 100.0;                       // cm/s -> m/s
    cVelocity.twist.angular.z = (fRight - fLeft) / 100.0 / INTERWHEEL_DISTANCE;
    m_pcVelocityPub->publish(cVelocity);
}

void CRosThymio::Reset()
{
    m_cCmdVel = geometry_msgs::msg::Twist();
    m_bCmdReceived = m_bAwaitingCmd = false;
}

void CRosThymio::Destroy()
{
    m_pcExecutor->remove_node(m_pcNode);
    m_pcExecutor.reset();
    m_pcCmdVelSub.reset();
    m_pcGroundPub.reset();
    m_pcNeighborsPub.reset();
    m_pcProximityPub.reset();
    m_pcVelocityPub.reset();
    m_pcNode.reset();
}

REGISTER_CONTROLLER(CRosThymio, "ros_thymio_controller")
