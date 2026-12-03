#include "loopfunctions.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include <argos3/core/simulator/physics_engine/physics_engine.h>
#include <argos3/core/simulator/simulator.h>
#include <argos3/core/simulator/space/space.h>
#include <argos3/core/utility/logging/argos_log.h>
#include <argos3/plugins/robots/thymio/simulator/thymio_entity.h>

using namespace argos;

void CExperimentLoopFunctions::Init(TConfigurationNode& t_node)
{
    GetNodeAttributeOrDefault(t_node, "arena_side", m_fArenaSide, m_fArenaSide);
    GetNodeAttributeOrDefault(t_node, "white_width", m_fWhiteWidth, m_fWhiteWidth);
    GetNodeAttributeOrDefault(t_node, "nest_radius", m_fNestRadius, m_fNestRadius);
    GetNodeAttributeOrDefault(t_node, "nest_x", m_fNestX, m_fNestX);
    GetNodeAttributeOrDefault(t_node, "log_period", m_unLogPeriod, m_unLogPeriod);
    GetNodeAttributeOrDefault(t_node, "pose_period", m_unPosePeriod, m_unPosePeriod);
    GetNodeAttributeOrDefault(t_node, "source_min", m_cSourceMin, m_cSourceMin);
    GetNodeAttributeOrDefault(t_node, "source_max", m_cSourceMax, m_cSourceMax);
    GetNodeAttributeOrDefault(t_node, "prey_period", m_unPreyPeriod, m_unPreyPeriod);
    GetNodeAttributeOrDefault(t_node, "max_preys", m_unMaxPreys, m_unMaxPreys);
    GetNodeAttributeOrDefault(t_node, "border_margin", m_fBorderMargin, m_fBorderMargin);
    m_pcRNG = CRandom::CreateRNG("argos");
    m_unNextId = GetSpace().GetEntitiesByType("cylinder").size();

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

void CExperimentLoopFunctions::Reset()
{
    m_mapPreyInNest.clear();
    m_unEntered = m_unLeft = m_unTotalEntered = m_unTotalLeft = 0;
    m_setDelivered.clear();
    m_vecPending.clear();
}

void CExperimentLoopFunctions::PostStep()
{
    const UInt32 unTick = GetSpace().GetSimulationClock();
    UpdatePreys(unTick);
    if (m_unPosePeriod > 0 && unTick % m_unPosePeriod == 0)
    {
        LogPoses(unTick);
    }
    PublishClock(true);  // last: the step is done
}

void CExperimentLoopFunctions::Destroy()
{
    m_bStop = true;
    m_cRepublisher.join();
    m_pcClockPub.reset();
    m_pcNode.reset();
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

bool CExperimentLoopFunctions::InNest(const CVector2& c_position) const
{
    return (c_position - CVector2(m_fNestX, 0.0)).Length() <= m_fNestRadius;
}

bool CExperimentLoopFunctions::AtBorder(const CVector2& c_position) const
{
    const Real fHalfSide = m_fArenaSide / 2.0;
    return m_fBorderMargin > 0.0
        && std::max(std::abs(c_position.GetX()), std::abs(c_position.GetY())) > fHalfSide - m_fBorderMargin;
}

std::string CExperimentLoopFunctions::NearestRobot(const CVector2& c_position) const
{
    std::string strNearest = "none";
    Real fBest = std::numeric_limits<Real>::max();
    for (const auto& [strId, cAny] : GetSpace().GetEntitiesByType("Thymio"))
    {
        const auto& cPosition = any_cast<CThymioEntity*>(cAny)->GetEmbodiedEntity().GetOriginAnchor().Position;
        const Real fDistance = (CVector2(cPosition.GetX(), cPosition.GetY()) - c_position).Length();
        if (fDistance < fBest)
        {
            fBest = fDistance;
            strNearest = strId;
        }
    }
    return strNearest;
}

std::vector<CVector2> CExperimentLoopFunctions::Occupied() const
{
    std::vector<CVector2> vecOccupied;
    const auto add = [&](const std::string& str_type, auto pc_type)  // pc_type: a null pointer of the entity type
    {
        for (const auto& [strId, cAny] : GetSpace().GetEntitiesByType(str_type))
        {
            const auto& cPosition = any_cast<decltype(pc_type)>(cAny)->GetEmbodiedEntity().GetOriginAnchor().Position;
            vecOccupied.emplace_back(cPosition.GetX(), cPosition.GetY());
        }
    };
    add("cylinder", static_cast<CCylinderEntity*>(nullptr));
    add("Thymio", static_cast<CThymioEntity*>(nullptr));
    return vecOccupied;
}

void CExperimentLoopFunctions::UpdatePreys(UInt32 un_tick)
{
    UInt32 unInNest = 0, unPreys = 0;
    std::vector<CCylinderEntity*> vecStranded;  // at the border, to remove once the scan is over
    for (const auto& [strId, cAny] : GetSpace().GetEntitiesByType("cylinder"))
    {
        if (strId.rfind("prey_", 0) != 0)
        {
            continue;
        }
        auto* pcPrey = any_cast<CCylinderEntity*>(cAny);
        const SShape sShape{pcPrey->GetRadius(), pcPrey->GetHeight(), pcPrey->GetMass()};
        m_oModel = sShape;
        const auto& cPosition = pcPrey->GetEmbodiedEntity().GetOriginAnchor().Position;
        const CVector2 cPosition2D(cPosition.GetX(), cPosition.GetY());
        const bool bInNest = InNest(cPosition2D);
        if (!bInNest && AtBorder(cPosition2D))
        {
            LOG << "[nest] tick " << un_tick << ": " << strId << " removed at the border " << cPosition2D << std::endl;
            vecStranded.push_back(pcPrey);
            m_vecPending.push_back(sShape);
            m_mapPreyInNest.erase(strId);
            continue;
        }
        unPreys++;
        unInNest += bInNest;
        const auto itPrevious = m_mapPreyInNest.find(strId);
        if (itPrevious != m_mapPreyInNest.end() && itPrevious->second != bInNest)
        {
            (bInNest ? m_unEntered : m_unLeft)++;
            (bInNest ? m_unTotalEntered : m_unTotalLeft)++;
            LOG << "[nest] tick " << un_tick << ": " << strId << (bInNest ? " entered" : " left")
                << " the nest, nearest robot " << NearestRobot(cPosition2D) << std::endl;
            if (bInNest && m_setDelivered.insert(strId).second)
            {
                m_vecPending.push_back(sShape);
            }
        }
        m_mapPreyInNest[strId] = bInNest;
    }
    for (CCylinderEntity* pcPrey : vecStranded)
    {
        RemoveEntity(*pcPrey);
    }
    if (m_unPreyPeriod > 0 && un_tick % m_unPreyPeriod == 0 && m_oModel.has_value()
        && unPreys - unInNest + m_vecPending.size() < m_unMaxPreys)
    {
        m_vecPending.push_back(*m_oModel);
    }
    if (m_unLogPeriod > 0 && un_tick % m_unLogPeriod == 0)
    {
        LOG << "[nest] tick " << un_tick << ": " << unInNest << " preys in the nest; since the last summary "
            << m_unEntered << " entered, " << m_unLeft << " left; in total " << m_unTotalEntered << " entered, "
            << m_unTotalLeft << " left" << std::endl;
        m_unEntered = m_unLeft = 0;
    }
    AddPreys(un_tick);
}

void CExperimentLoopFunctions::AddPreys(UInt32 un_tick)
{
    std::vector<CVector2> vecOccupied = Occupied();
    std::vector<SShape> vecPending;
    for (const SShape& sShape : m_vecPending)
    {
        const CVector2 cPosition(m_pcRNG->Uniform(CRange<Real>(m_cSourceMin.GetX(), m_cSourceMax.GetX())),
                                 m_pcRNG->Uniform(CRange<Real>(m_cSourceMin.GetY(), m_cSourceMax.GetY())));
        const bool bFree = std::none_of(vecOccupied.begin(), vecOccupied.end(),
                                        [&](const CVector2& c) { return (c - cPosition).Length() < CLEARANCE; });
        if (!bFree)
        {
            vecPending.push_back(sShape);  // try again at the next tick
            continue;
        }
        const std::string strId = "prey_" + std::to_string(m_unNextId++);
        AddEntity(*new CCylinderEntity(strId, CVector3(cPosition.GetX(), cPosition.GetY(), 0.0), CQuaternion(), true,
                                       sShape.Radius, sShape.Height, sShape.Mass));
        vecOccupied.push_back(cPosition);
        LOG << "[nest] tick " << un_tick << ": " << strId << " added at " << cPosition << std::endl;
    }
    m_vecPending = vecPending;
}

void CExperimentLoopFunctions::LogPoses(UInt32 un_tick) const
{
    for (const auto& [strId, cAny] : GetSpace().GetEntitiesByType("Thymio"))
    {
        const auto& cAnchor = any_cast<CThymioEntity*>(cAny)->GetEmbodiedEntity().GetOriginAnchor();
        CRadians cYaw, cPitch, cRoll;
        cAnchor.Orientation.ToEulerAngles(cYaw, cPitch, cRoll);
        LOG << "[pose] tick " << un_tick << " " << strId << " " << cAnchor.Position.GetX() << " "
            << cAnchor.Position.GetY() << " " << cYaw.GetValue() << std::endl;
    }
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

REGISTER_LOOP_FUNCTIONS(CExperimentLoopFunctions, "loopfunctions")
