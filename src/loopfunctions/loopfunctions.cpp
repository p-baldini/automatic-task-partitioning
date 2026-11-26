#include "loopfunctions.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <argos3/core/simulator/physics_engine/physics_engine.h>

using namespace argos;

void CExperimentLoopFunctions::Init(TConfigurationNode& t_node)
{
    GetNodeAttributeOrDefault(t_node, "arena_side", m_fArenaSide, m_fArenaSide);
    GetNodeAttributeOrDefault(t_node, "white_width", m_fWhiteWidth, m_fWhiteWidth);
    GetNodeAttributeOrDefault(t_node, "nest_radius", m_fNestRadius, m_fNestRadius);
    GetNodeAttributeOrDefault(t_node, "nest_x", m_fNestX, m_fNestX);

    /* The farthest left-side point from the nest is one of the corners of the left side */
    const Real fHalfSide = m_fArenaSide / 2.0;
    const Real fDx = std::max(m_fNestX + fHalfSide, -m_fWhiteWidth / 2.0 - m_fNestX);
    m_fGradientEnd = std::sqrt(fDx * fDx + fHalfSide * fHalfSide);

    // All robots live in the same process: initialize the ROS context only once (as ros_thymio does)
    if (!rclcpp::ok())
    {
        rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    }
    m_pcNode = std::make_shared<rclcpp::Node>("argos_clock");
    m_pcClockPub = m_pcNode->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
    PublishClock(true);
    m_cRepublisher = std::thread([this]
    {
        while (!m_bStop)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            PublishClock(false);
        }
    });
}

void CExperimentLoopFunctions::PostStep()
{
    PublishClock(true);
}

void CExperimentLoopFunctions::Destroy()
{
    m_bStop = true;
    m_cRepublisher.join();
    m_pcClockPub.reset();
    m_pcNode.reset();
}

void CExperimentLoopFunctions::PublishClock(bool b_update)
{
    // Whole nanoseconds per tick, so that the times are exact multiples of the timer periods
    static const auto lTickNs = static_cast<int64_t>(std::llround(CPhysicsEngine::GetSimulationClockTick() * 1e9));
    const std::lock_guard<std::mutex> cLock(m_cClockMutex);
    if (b_update)
    {
        m_cClock.clock = rclcpp::Time(static_cast<int64_t>(GetSpace().GetSimulationClock()) * lTickNs);
    }
    m_pcClockPub->publish(m_cClock);
}

CColor CExperimentLoopFunctions::GetFloorColor(const CVector2& c_position_on_plane)
{
    const Real fX = c_position_on_plane.GetX();
    if (std::abs(fX) <= m_fWhiteWidth / 2.0)
    {
        return CColor::WHITE;
    }
    if (fX > 0.0)
    {
        return CColor(GRAY_LEVEL, GRAY_LEVEL, GRAY_LEVEL);
    }
    /* Left side: black at the nest border, gray at the farthest left-side point */
    const Real fDistance = (c_position_on_plane - CVector2(m_fNestX, 0.0)).Length();
    const Real fRatio = std::clamp((fDistance - m_fNestRadius) / (m_fGradientEnd - m_fNestRadius), 0.0, 1.0);
    const auto unLevel = static_cast<UInt8>(std::round(fRatio * GRAY_LEVEL));
    return CColor(unLevel, unLevel, unLevel);
}

REGISTER_LOOP_FUNCTIONS(CExperimentLoopFunctions, "loopfunctions")
