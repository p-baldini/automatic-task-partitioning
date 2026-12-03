#ifndef LOOPFUNCTIONS_HPP
#define LOOPFUNCTIONS_HPP

#include <argos3/core/simulator/loop_functions.h>
#include <argos3/core/utility/datatypes/color.h>
#include <argos3/core/utility/math/rng.h>
#include <argos3/core/utility/math/vector2.h>
#include <argos3/plugins/simulator/entities/cylinder_entity.h>

#include <atomic>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

/**
 * Loop functions of the experiment. Provide the floor color seen by the Thymio ground sensors (floor source="loop").
 *
 * The arena is a square of side `arena_side` centered in the origin, X pointing right and Y pointing up. The floor is:
 * - a white vertical band of `white_width` meters around X = 0, spanning the whole arena from top to bottom;
 * - a black circle (the nest) of radius `nest_radius` centered in (`nest_x`, 0), on the left side;
 * - on the left of the white band, a radial gradient centered in the nest that goes from black (at the nest border)
 *   to gray (at the left-side point farthest from the nest), so that every left-side point leads to the nest;
 * - uniform gray on the right of the white band.
 *
 * Ground truth: a prey (cylinder whose id starts with "prey_") is in the nest when its center is inside the nest disc.
 * Each time a prey enters or leaves the nest, a line "[nest] ..." is logged with the nearest robot (the likely
 * pusher); every `log_period` ticks (0: never) a summary line "[nest] tick ..." is logged too. Every `pose_period`
 * ticks (0: never), a line "[pose] tick <tick> <robot id> <x> <y> <yaw>" [m, m, rad] is logged for each robot.
 *
 * The first time a prey enters the nest, a new prey like it is added at a random free point of the source area
 * (`source_min`, `source_max`), so that the task does not run out of preys; it is tried again at each tick until a
 * point is free. Re-entries add nothing, so that pushing a prey in and out does not multiply the preys. Furthermore,
 * every `prey_period` ticks (0: never), a new prey is added the same way while fewer than `max_preys` are out of the
 * nest (counting those still to add), so that preys stuck in unreachable places do not exhaust the task. If
 * `border_margin` > 0 [m], a prey out of the nest whose center gets that close to the arena border (where a robot can
 * no longer push it away) is removed and replaced the same way, so that the preys never pile up along the walls.
 *
 * They also publish the simulation time on /clock (rosgraph_msgs/Clock) after every step, so that the ROS nodes run
 * with use_sim_time follow ARGoS: their timers fire as the simulation advances, paused or faster than real time alike.
 * The last time is also republished every 100 ms of wall time: /clock keeps no history, so a node joining while the
 * simulation waits for it (see ros_thymio) would otherwise never get the time, and never answer. The time republished
 * is the last one published after a step, not the current simulation clock: ARGoS advances that at the start of a
 * step, so mid-step (e.g., while a controller waits for its command) it would announce a step not yet done.
 */
class CExperimentLoopFunctions : public argos::CLoopFunctions
{
    public:
        void Init(argos::TConfigurationNode& t_node) override;
        void Reset() override;
        void PostStep() override;
        void Destroy() override;
        argos::CColor GetFloorColor(const argos::CVector2& c_position_on_plane) override;

    private:
        static constexpr argos::UInt8 GRAY_LEVEL = 128;

        argos::Real m_fArenaSide = 5.0;
        argos::Real m_fWhiteWidth = 0.5;
        argos::Real m_fNestRadius = 0.35;
        argos::Real m_fNestX = -1.8;
        /* Distance from the nest center of the left-side point farthest from it (computed in Init) */
        argos::Real m_fGradientEnd = 0.0;

        /* Ground truth on the preys and the robots */
        argos::UInt32 m_unLogPeriod = 900;                 // ticks between summaries
        argos::UInt32 m_unPosePeriod = 0;                  // ticks between robot poses
        std::map<std::string, bool> m_mapPreyInNest;       // prey id -> in the nest at the last tick
        argos::UInt32 m_unEntered = 0, m_unLeft = 0;       // since the last summary
        argos::UInt32 m_unTotalEntered = 0, m_unTotalLeft = 0;

        /* New preys */
        static constexpr argos::Real CLEARANCE = 0.15;     // m, from the centers of preys and robots
        argos::CVector2 m_cSourceMin{0.5, -1.4}, m_cSourceMax{1.4, 1.4};
        std::set<std::string> m_setDelivered;              // preys that entered the nest at least once
        struct SShape { argos::Real Radius, Height, Mass; };
        std::vector<SShape> m_vecPending;                  // shapes of the preys still to add
        std::optional<SShape> m_oModel;                    // shape of the periodic preys: that of any prey seen
        argos::UInt32 m_unPreyPeriod = 0;                  // ticks between periodic new preys
        argos::UInt32 m_unMaxPreys = 10;                   // out of the nest, beyond which no periodic prey is added
        argos::Real m_fBorderMargin = 0.0;                 // m, preys closer to the border are replaced (0: never)
        argos::UInt32 m_unNextId = 0;                      // suffix of the next new prey's id
        argos::CRandom::CRNG* m_pcRNG = nullptr;

        bool InNest(const argos::CVector2& c_position) const;
        bool AtBorder(const argos::CVector2& c_position) const;
        std::string NearestRobot(const argos::CVector2& c_position) const;
        std::vector<argos::CVector2> Occupied() const;
        void UpdatePreys(argos::UInt32 un_tick);
        void AddPreys(argos::UInt32 un_tick);
        void LogPoses(argos::UInt32 un_tick) const;

        /* Simulation time */
        void PublishClock(bool b_update);  // the simulation time: the current one if b_update, else the last published

        rclcpp::Node::SharedPtr m_pcNode;
        rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr m_pcClockPub;
        rosgraph_msgs::msg::Clock m_cClock;  // the last time published
        std::mutex m_cClockMutex;  // so that the republisher never sends an older time after a newer one
        std::thread m_cRepublisher;
        std::atomic<bool> m_bStop = false;
};

#endif
