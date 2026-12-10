/// @file explo_planner_node.cpp
/// @brief Standalone SCovox Beta EIG exploration planner node — self-contained.
///
/// This is the EIG-only planner that the exploration/exploitation system is
/// built on top of. It is a deliberate DUPLICATE of ExplorationPlannerNode
/// (exploration_planner_node.hpp/.cpp): that node is the multi-planner
/// comparison harness (eig/entropy/frontier/random/ssmi) used for experiments;
/// this one is hard-wired to the SCovox Beta expected-information-gain scorer
/// and owns its own copy of the state machine so it can diverge as the
/// exploration/exploitation behaviour grows without disturbing the comparison
/// node. The reusable pieces (scoring, candidate generation, FOV evaluation,
/// cost grid, coordination, map cache, metrics) are still shared via
/// explo_planner_lib.
///
/// Map ingest is topic-based (not the old GetRegion service): the planner
/// SUBSCRIBES to the fused ScovoxMap topic (latched QoS) and rebuilds a local,
/// ROI-clipped MapCache from it each PLAN tick. All parameters, publishers,
/// subscriptions and timers are declared/wired in this file's constructor.
///
/// State machine: WAIT_FOR_MAP -> PLAN -> NAVIGATE -> INTEGRATE -> LOG_STEP -> DONE.
///
/// Exploitation overlay: when a tree target arrives on the targets topic, the
/// planner switches Phase EXPLORE -> EXPLOIT and runs a vantage sub-loop
/// (EXPLOIT_PLAN -> NAVIGATE -> EXPLOIT_DWELL -> LOG_STEP -> EXPLOIT_PLAN) that
/// circles the trunk at occlusion-free vantage points, dwelling at each so the
/// rosbag captures overlapping views (fusion is offline). When the target's
/// vantages are covered and the queue empties, it reverts to EXPLORE. With no
/// targets (or exploitation_enabled=false) behaviour is pure exploration.

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <map>
#include <memory>
#include <string>
#include <type_traits>
#include <unordered_set>
#include <utility>
#include <vector>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numeric>

#include <pwd.h>
#include <unistd.h>

#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <action_msgs/msg/goal_status.hpp>
#include <action_msgs/msg/goal_status_array.hpp>
#include <action_msgs/srv/cancel_goal.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <scovox_msgs/msg/scovox_map.hpp>
#include <scovox_msgs/msg/refinement_region.hpp>
#include <explo_planner_msgs/msg/robot_intent.hpp>
#include <explo_planner_msgs/msg/tree_target.hpp>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>  // tf2::fromMsg used by tf2::getYaw

#include "explo_planner/map_cache.hpp"
#include "explo_planner/candidate_generator.hpp"
#include "explo_planner/candidate_snap.hpp"
#include "explo_planner/fov_evaluator.hpp"
#include "explo_planner/scoring.hpp"
#include "explo_planner/metrics_logger.hpp"
#include "explo_planner/cost_grid.hpp"
#include "explo_planner/coordination.hpp"
#include "explo_planner/plan_map_query.hpp"
#include "explo_planner/planner_util.hpp"
#include "explo_planner/failed_goal_blacklist.hpp"
#include "explo_planner/proximity_guard.hpp"
#include "explo_planner/target_queue.hpp"
#include "explo_planner/traversability_accumulator.hpp"
#include "explo_planner/vantage_planner.hpp"

namespace explo_planner {

namespace {

// The home folder for a leading ~ in output_csv: $HOME, else the password
// database, else "" (the ~ is then kept).
std::string homeDir() {
  if (const char* h = std::getenv("HOME"); h != nullptr && *h != '\0') return h;
  if (const passwd* pw = ::getpwuid(::getuid());
      pw != nullptr && pw->pw_dir != nullptr) {
    return pw->pw_dir;
  }
  return "";
}

// Local wall-clock time as YYYYmmdd_HHMMSS, for {stamp} in output_csv.
std::string wallStamp() {
  const std::time_t now = std::time(nullptr);
  std::tm tm{};
  localtime_r(&now, &tm);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
  return buf;
}

}  // namespace

enum class State {
  WAIT_FOR_MAP,
  PLAN,
  NAVIGATE,
  INTEGRATE,
  LOG_STEP,
  DONE,
  // Exploitation sub-states. EXPLOIT_PLAN selects the next vantage around the
  // active target; reaching it routes to EXPLOIT_DWELL (NAVIGATE is shared with
  // exploration and branches on phase_).
  EXPLOIT_PLAN,
  EXPLOIT_DWELL,
  // Rendezvous sub-states (multi-robot). On exhausting its exploration goals a
  // robot drives back to the mission start point (RETURN_NAV) and holds there
  // (RETURN_SYNC) until the whole team is back in comms, then re-plans against
  // the merged map. Gated by rendezvous_enabled_; see the rendezvous_* params.
  RETURN_NAV,
  RETURN_SYNC,
  // Coordinated proximity stop (multi-robot). A DRIVING robot that has lost
  // right-of-way to a nearby moving teammate cancels its nav goal and parks
  // here until the peer clears off or parks, then resumes the same goal.
  // Entered only from NAVIGATE / RETURN_NAV; see checkProximityHold().
  PROXIMITY_HOLD
};

// Top-level behaviour mode. NAVIGATE / INTEGRATE / LOG_STEP are shared between
// modes and branch on this to route correctly.
enum class Phase { EXPLORE, EXPLOIT };

// action_msgs/GoalStatus label for the logs; -1 = no status seen.
static const char* navStatusName(int status) {
  switch (status) {
    case action_msgs::msg::GoalStatus::STATUS_ACCEPTED:  return "ACCEPTED";
    case action_msgs::msg::GoalStatus::STATUS_EXECUTING: return "EXECUTING";
    case action_msgs::msg::GoalStatus::STATUS_CANCELING: return "CANCELING";
    case action_msgs::msg::GoalStatus::STATUS_SUCCEEDED: return "SUCCEEDED";
    case action_msgs::msg::GoalStatus::STATUS_CANCELED:  return "CANCELED";
    case action_msgs::msg::GoalStatus::STATUS_ABORTED:   return "ABORTED";
    case -1:                                             return "no status";
    default:                                             return "UNKNOWN";
  }
}

// NavigateToPose's result carries error_code / error_msg from Jazzy on and is
// empty on Humble. Detected at compile time so one source builds on both;
// -1 / "" when the distro has no such field.
template <typename R, typename = void>
struct HasNavErrorCode : std::false_type {};
template <typename R>
struct HasNavErrorCode<R, std::void_t<decltype(std::declval<const R&>().error_code)>>
    : std::true_type {};
template <typename R, typename = void>
struct HasNavErrorMsg : std::false_type {};
template <typename R>
struct HasNavErrorMsg<R, std::void_t<decltype(std::declval<const R&>().error_msg)>>
    : std::true_type {};
template <typename R>
int navResultErrorCode(const R& r) {
  if constexpr (HasNavErrorCode<R>::value) {
    return static_cast<int>(r.error_code);
  } else {
    return -1;
  }
}
template <typename R>
std::string navResultErrorMsg(const R& r) {
  if constexpr (HasNavErrorMsg<R>::value) {
    return r.error_msg;
  } else {
    return {};
  }
}
constexpr bool kNavResultHasErrorCode =
    HasNavErrorCode<nav2_msgs::action::NavigateToPose::Result>::value;
// nav2_abort_final_after_recovery: an ABORT is final when nav2 ran at least
// kNav2RecoveriesHere recovery behaviours (costmap clears count too) within
// kNav2RecoverySpotM of where it aborts. 1 m holds a robot that is wedged,
// backs up 0.3 m and drives into the same bush again. 2, not 1: a lone
// context clear (nav2 retrying FollowPath / ComputePathToPose once) on a
// healthy pass does not count; one recovery round does (the default tree's
// first round alone is two costmap clears).
constexpr float kNav2RecoverySpotM = 1.0f;
constexpr int kNav2RecoveriesHere = 2;

// State label for diagnostics only.
static const char* stateName(State s) {
  switch (s) {
    case State::WAIT_FOR_MAP:   return "WAIT_FOR_MAP";
    case State::PLAN:           return "PLAN";
    case State::NAVIGATE:       return "NAVIGATE";
    case State::INTEGRATE:      return "INTEGRATE";
    case State::LOG_STEP:       return "LOG_STEP";
    case State::DONE:           return "DONE";
    case State::EXPLOIT_PLAN:   return "EXPLOIT_PLAN";
    case State::EXPLOIT_DWELL:  return "EXPLOIT_DWELL";
    case State::RETURN_NAV:     return "RETURN_NAV";
    case State::RETURN_SYNC:    return "RETURN_SYNC";
    case State::PROXIMITY_HOLD: return "PROXIMITY_HOLD";
  }
  return "?";
}

// ==================================================================
// ExploPlannerNode — EIG-only NBV exploration planner.
//
// Self-contained on purpose (see file header): the class is declared and
// defined here, with main() at the bottom. The scoring function is fixed to
// SCovox Beta EIG; there is no planner_type parameter.
// ==================================================================
class ExploPlannerNode : public rclcpp::Node {
public:
  ExploPlannerNode();

private:
  // ----------------------------------------------------------------
  // Map ingest
  // ----------------------------------------------------------------
  // Cache the latest fused map received on the dscovox topic. The grid is
  // rebuilt from it (ROI-clipped) in loadLatestMap() at the start of each PLAN
  // tick, so a full rebuild doesn't run on every incoming message.
  void onScovoxMap(const scovox_msgs::msg::ScovoxMap::SharedPtr& msg);
  // Rebuild map_cache_ from the latest cached ScovoxMap, clipped to the ROI.
  // Returns false if no map has been received yet.
  bool loadLatestMap();

  // Trajectory-level scoring (path-integrated EIG; param-gated ablation).
  bool scoreTrajectory(std::vector<CandidateViewpoint>& candidates);

  // ----------------------------------------------------------------
  // State machine
  // ----------------------------------------------------------------
  void tick();
  void transitionTo(State s);
  void doPlan();
  void doNavigate();
  void doIntegrate();
  void doLogStep();
  // Builds and writes one CSV row (doLogStep, and the last row on DONE).
  StepMetrics writeStepRow();
  // Columns read fresh for every kind of row.
  void fillLiveColumns(StepMetrics& m);
  // A "status" row when no row has been written for metrics_status_period_sec.
  void maybeWriteStatusRow();

  // Rendezvous (multi-robot reconnection). finishOrRendezvous decides, at
  // exploration exhaustion, between DONE and returning home;
  // startReturnHome arms the drive back; doReturnNav drives there;
  // doReturnSync holds at home until the whole team is in comms.
  // `reason` is the termination cause, for logging only — EVERY termination
  // path must route through here, not just coverage saturation.
  void finishOrRendezvous(const char* reason);
  void startReturnHome(const char* reason);
  void doReturnNav();
  void doReturnSync();
  // Presence beacon while DONE: keeps a finished robot countable at a
  // teammate's rendezvous barrier (without it the first finisher goes
  // invisible one claim TTL after finishing and the last finisher waits
  // forever).
  void publishPresenceIntent();

  // Exploitation. onTreeTarget ingests targets off the shared topic;
  // doExploitPlan generates + validates + selects the next vantage;
  // doExploitDwell holds at it; finishActiveTarget closes a target and routes
  // back to the queue or to exploration. inRoi is the shared ROI box test.
  void onTreeTarget(const explo_planner_msgs::msg::TreeTarget::SharedPtr& msg);
  // Team quota: fold a peer's exploit intent (clear-LoS dwelled vantage mask
  // on its target) into the local target queue the moment it arrives, so
  // credit is never lost to claim TTL while this robot is mid-hop/dwell.
  void onPeerExploitIntent(const explo_planner_msgs::msg::RobotIntent& msg);
  void doExploitPlan();
  void doExploitDwell();
  // exploit_role == "helper": follow the trunk an exploiter is working and park
  // at a station beside it. Called from the top of doExploitPlan; never claims
  // a vantage, never dwells, never counts toward the quota.
  void doHelperPlan();
  // exploit_after_exploration: true while targets must wait because this
  // robot, or a teammate it has heard from, is still exploring. False once
  // the whole team has finished or exploit_start_after_sec has passed since
  // the first planning step (either latches it open), or when the option is
  // off. log_hold throttles an INFO line naming the wait.
  bool targetsHeldForExploration(bool log_hold);
  // Publish current_intent_msg_, stamped with exploration_done_. Every intent
  // publish goes through here so peers always see this robot's latest status.
  void publishCurrentIntent();
  // Make the presence beacon this robot's only claim: replace anything else
  // still beating (an exploration claim carries a fov-range disc that could
  // cover a whole ring and make an exploiter yield vantages to us).
  void ensurePresenceIntent();
  // Rendezvous while targets are held: this robot has finished exploring and
  // a teammate still exploring has been silent for rendezvous_silence_sec.
  // Drives home to reconnect (once per outage, not when already home) and
  // returns true; false leaves the wait where it is.
  bool returnHomeWhileHeld();
  // exploit_start_after_sec passed while driving home or waiting there with
  // targets still waiting: leave for them (true) instead of waiting out
  // rendezvous_max_wait_sec. False on finish-mode legs and when no target
  // is waiting.
  bool fallbackEndsReturn();
  // exploit_after_exploration targets are waiting and the team gate has not
  // opened yet.
  bool targetsWaitForTeam() const {
    return exploit_after_exploration_ && !exploit_gate_open_ &&
           exploitation_enabled_ && target_queue_.hasPending();
  }
  // Pick the helper station for `tgt` (see doHelperPlan). Returns false when no
  // gap angle passes the ROI / free / clearance / reachability checks.
  bool selectHelperStation(const Target& tgt, const Eigen::Vector3f& robot_pos,
                           CandidateViewpoint& out, bool& los_clear,
                           float& cost);
  // The three peer-claim rules of the vantage filter (same-target exploit
  // claim = unconditional veto; other claim shapes = distance contest; parked
  // staged peer = position contest), extracted so doExploitPlan's candidate
  // walk and its hold branch consult ONE implementation — two hand-copies of
  // these rules would drift, and a hold decision computed from different rules
  // than the selection it suppresses could deadlock a ring. Returns true if a
  // peer claim denies `v_pos`. Caller gates on coord_->enabled().
  bool vantageVetoedByPeers(uint32_t target_id, const Eigen::Vector3f& v_pos,
                            const Eigen::Vector3f& robot_pos);
  // Hold branch of doExploitPlan: true when this robot should PARK on the
  // vantage it already dwelled (held_vantage_*) because every other angle of
  // the ring is either team-visited or peer-denied. Publishes the staged hold
  // claim / re-anchor goal as needed; the caller returns from the tick when
  // this returns true.
  bool holdDwelledVantage(Target* tgt,
                          const std::vector<CandidateViewpoint>& vantages,
                          const Eigen::Vector3f& robot_pos);
  void finishActiveTarget(bool success);
  // Fine-TSDF region relay: register (remove=false) / unregister (remove=true)
  // target `id` as a refinement cylinder on this robot's scovox_node.
  void publishRefinementRegion(uint32_t id, const Eigen::Vector3f& center,
                               float radius, bool remove);
  // Terminal cleanup: unregister every region whose target never reached
  // DONE (finishActiveTarget already removed the DONE ones).
  void removeLiveRefinementRegions();
  bool inRoi(const Eigen::Vector3f& pos) const;
  // Nearest reachable, free, in-ROI point on the line from the robot toward
  // `center` (marched from just outside the trunk outward). Lets the planner
  // drive *toward* a target whose vantage ring isn't reachable yet, mapping en
  // route, instead of abandoning it. Returns false if no such point meaningfully
  // closer than the robot exists (nothing to approach). Requires a flooded
  // cost_grid_.
  bool computeApproachGoal(const Eigen::Vector3f& center, float radius,
                           const Eigen::Vector3f& robot_pos,
                           Eigen::Vector3f& out) const;
  // Publish current_goal_ as the active EXPLOIT goal (+ MinPos intent) and arm
  // the NAVIGATE smart-timeout for the hop from robot_pos. Shared by the vantage
  // and approach paths of doExploitPlan so they stay in lock-step.
  // publish_exploit_intent=false is the helper's hop: no exploit claim, so it
  // can neither veto an exploiter's vantage nor hold its dwell-sync barrier.
  void startExploitNavigate(const Eigen::Vector3f& robot_pos,
                            bool publish_exploit_intent = true);

  // PLAN helpers. The cell classification + ROI unknown-fraction math is pure
  // (see plan_map_query.hpp); these members are thin wrappers that supply the
  // latched planning_map and ROI and handle the no-map case.
  double unknownFractionInRoi() const;
  // Coverage unknown fraction for termination, dispatched per
  // done_coverage_source_. Sets *source to the label of the source actually
  // used ("planning_map" / "scovox"); returns -1 when it cannot measure.
  double coverageUnknownFraction(const char** source) const;
  bool isCellFree(const Eigen::Vector3f& pos) const;
  bool isCellOccupied(const Eigen::Vector3f& pos) const;

  // Planning-map plumbing. onPlanMapWindow integrates one rolling window into
  // plan_map_accum_ (planning_map_mode "accumulate"); refreshAccumulatedPlanMap
  // (every tick) turns the accumulator into a new latest_plan_map_ snapshot at
  // most every planning_map_accum_refresh_sec; setPlanMap is the one place
  // latest_plan_map_ changes. ensureCostGridBuilt rebuilds cost_grid_'s layers
  // only when the planning map changed since the last build.
  void onPlanMapWindow(const nav_msgs::msg::OccupancyGrid& msg);
  void refreshAccumulatedPlanMap();
  void setPlanMap(nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void ensureCostGridBuilt();

  // NAVIGATE helpers
  void failGoal(const char* reason, double elapsed);
  // The map changed under the goal being driven to: blacklist it, stop, and
  // re-plan at once in the current phase's planner.
  void dropGoalAndReplan(const char* outcome, const char* why);
  // No-progress watchdog window: restart it at `t` from the current position,
  // and the net XY displacement since that restart.
  void resetProgressWindow(const rclcpp::Time& t);
  float progressNetM() const;
  // Start watching nav2 for the goal just published (exploration, exploit or
  // home): its nav2 counters reset, and only nav2 goals accepted from here on
  // count against it. `path_len_m` is what its nav budget was sized for.
  void startNavEpisode(float path_len_m);
  // One "Goal end [...]" line for every way a goal ends, and the matching
  // CSV columns staged for the next row. Call before leaving the driving state.
  void logGoalEnd(const char* outcome, bool warn);
  void heartbeatTick();

  // Coordinated proximity stop. checkProximityHold runs each tick while a nav
  // goal is in flight (NAVIGATE / RETURN_NAV) and enters PROXIMITY_HOLD when
  // the guard says a higher-priority teammate is moving nearby; returns true
  // when it transitioned. doProximityHold holds until the guard releases,
  // then resumes the interrupted drive on the same goal.
  bool checkProximityHold();
  void enterProximityHold(const ProximityGuard::Decision& d);
  void doProximityHold();
  /// Stop the platform when a state transition ABANDONS an in-flight drive
  /// without immediately replacing it with another goal. Same stop mechanics as
  /// enterProximityHold (cancel-all + brake goal at our own pose), none of the
  /// hold bookkeeping. See the definition for the invariant this enforces and
  /// the collision that motivated it.
  void abandonNavGoal(const char* why);
  /// Latched operator-facing hold state ("hold peer=... dist=..." / "clear
  /// reason=..."), so a field laptop can see WHO is yielding and why without
  /// grepping planner logs.
  void publishProxState(const std::string& state);

  // Pose / publishing helpers
  void updatePoseFromTF();
  void trackDistance();
  static geometry_msgs::msg::Quaternion yawToQuat(float yaw);

  // Field diagnostics. The planner commands nav2 through goal_pose alone, so
  // these are what surface the failures it cannot otherwise see: nav2 results
  // and feedback (onNavStatus / onNavFeedback / requestNavResult), stale or
  // failing TF, a stale fused map, the robot leaving the ROI, and a PLAN that
  // never selects. Logging only, with one exception: onNavStatus and
  // onNavFeedback count nav2 aborts and recoveries of the planner's goal, and
  // doNavigate / doReturnNav give the goal up when onNavStatus decides nav2
  // has (nav2_abort_limit, nav2_abort_final_after_recovery).
  void onNavStatus(const action_msgs::msg::GoalStatusArray::SharedPtr& msg);
  void onNavFeedback(
      const nav2_msgs::action::NavigateToPose::Impl::FeedbackMessage::SharedPtr&
          msg);
  // Ask nav2 why goal `id` ended (Jazzy's result error_code); the answer is
  // logged and, when `episode` is still the current one, kept for logGoalEnd.
  void requestNavResult(const std::array<uint8_t, 16>& id, uint64_t episode);
  void checkDiagnostics();
  // Age of the pose in latest_pos_ (TF data stamp, or lookup time for an
  // all-static chain); -1 before the first pose.
  double poseAgeSec() const;
  // One-line fused-map status for the no-map warnings.
  std::string mapStatusStr() const;
  // Brake-goal staleness warning shared by abandonNavGoal/enterProximityHold.
  void warnIfBrakePoseStale(const char* why);
  void publishGoal(const CandidateViewpoint& vp);
  void republishGoal(const CandidateViewpoint& vp);
  void publishCandidateViz(const std::vector<CandidateViewpoint>& candidates);

  /// Standing / sightline height for an exploitation point at (x, y). Flat
  /// mode returns the fixed absolute vantage height. Terrain mode snaps to the
  /// local ground + candidate clearance, the same way exploration candidates
  /// are placed — see the definition for why the absolute height is unusable
  /// once the map z-band is robot-relative.
  float exploitZAt(float x, float y) const;

  // --- Parameters ---
  std::string robot_name_;
  std::string output_csv_;
  std::string map_frame_;
  std::string base_frame_;
  int    max_steps_;
  double map_resolution_;
  double goal_xy_tol_;
  // Minimum XY distance from the robot to an EXPLORE candidate; 0 = off.
  double cand_min_goal_dist_{0.0};
  double goal_yaw_tol_;
  // Deadline for the post-arrival in-place rotation, measured from the first
  // tick the robot is inside goal_xy_tol_ — NOT shared with nav_budget_sec_,
  // which budgets the drive (see doNavigate).
  double goal_rotate_timeout_sec_;
  // Minimum interval between re-sends of an *unchanged* goal pose. A changed
  // pose always publishes immediately; this only throttles the keep-alive.
  // Nav2's bt_navigator turns every incoming goal_pose into a fresh
  // NavigateToPose goal, which preempts the running one and rewrites the BT
  // blackboard "goal" — so GoalUpdated (the first child of the default
  // navigate_to_pose_w_replanning_and_recovery RecoveryFallback) returns
  // SUCCESS, the recovery RoundRobin is halted before Spin/Wait/BackUp can
  // finish, and RecoveryNode still counts it as a completed recovery. At the
  // old 10 Hz re-send rate that burned all 6 retries in well under a second,
  // so any transient planning/control failure became an immediate nav2 ABORT
  // instead of a recovery. Set 0 to publish only on change (best once nav2
  // bringup is known reliable — it lets every recovery run to completion).
  double goal_republish_sec_;
  double integrate_wait_;
  double nav_speed_est_mps_;
  double nav_safety_factor_;
  double nav_min_timeout_sec_;
  double nav_max_timeout_sec_;
  double progress_window_sec_;
  double progress_min_distance_m_;
  // Reject single-tick pose jumps larger than this (m) from cumulative_distance_:
  // localization relocalization (NDT/EKF) corrections teleport the
  // map->base_link TF and would otherwise be counted as travel. 0 = disabled.
  float  max_pose_jump_m_ = 1.0f;
  double failed_goal_radius_m_;
  double failed_goal_ttl_sec_;
  double done_unknown_fraction_;
  int    done_min_consecutive_steps_;
  // Where the coverage-termination unknown fraction is measured:
  //  - "planning_map": 2D unknown cells in the latched planning_map (legacy).
  //    Returns -1 (check INACTIVE) when no planning_map is published.
  //  - "scovox": 2.5D column coverage of the ROI footprint on the fused 3D
  //    map in map_cache_ (MapCache::unknownColumnFraction) — works with no
  //    planning_map at all.
  //  - "auto" (default): planning_map when one has been received, else scovox.
  std::string done_coverage_source_{"auto"};
  // What DONE does: "shutdown" (legacy) stops the node; "idle" keeps it
  // spinning so targets released after coverage-done still pull the planner
  // into the exploit sub-loop (field flow: targets are released at the
  // coverage-done cue, which would otherwise race the shutdown).
  std::string done_action_{"shutdown"};
  // Master switch for the 2D planning_map. When true it is subscribed, treated
  // as a hard startup precondition, and drives the candidate free/occupied
  // filter + cost-grid reachability in BOTH exploration and exploitation. When
  // false (default) the planner never subscribes to it and never consults it in
  // either phase: costs fall back to straight-line distances, there is no 2D
  // obstacle / reachability filtering, and obstacle avoidance is delegated to
  // the downstream navigator. Off by default so the planner runs on the fused
  // 3D map alone (the dscovox merger publishes no planning_map).
  bool   use_planning_map_{false};
  bool   shutdown_requested_{false};

  // Utility / coordination params (cached so doPlan() doesn't re-query).
  double cost_grid_radius_cap_m_ = 0.0;
  bool   trajectory_scoring_   = false;
  double trajectory_sample_spacing_m_ = 1.5;
  bool   coord_enabled_        = false;
  double coord_claim_radius_m_ = 0.0;
  double coord_claim_ttl_sec_  = 5.0;
  // Extra retention for EXPLOIT claims past their TTL (Coordination ctor doc
  // has the full receive-side-starvation incident). 2x the TTL by default:
  // long enough to ride out the multi-second executor gaps observed in sim,
  // short enough that a genuinely dead winner frees its vantage well inside
  // the 300 s per-target budget.
  double coord_claim_grace_sec_ = 10.0;
  double coord_heartbeat_hz_   = 1.0;
  std::string coord_intent_topic_;
  // MinPos match radius for EXPLOIT vantage claims. Vantages on one trunk sit
  // only ~(radius + standoff) apart, so the exploration-scale claim disc
  // (fov_max_range) would swallow the whole ring and veto the tree outright
  // instead of assigning different angles. 0 = auto = vantage_visited_tol_m.
  double coord_vantage_claim_radius_m_ = 0.0;

  // --- Rendezvous (multi-robot reconnection) params ---
  // When true (the default), a robot that exhausts its exploration goals does
  // NOT stop while a teammate is still out of comms: it drives back to its
  // mission start point and waits until the whole team is back in range, then
  // re-plans against the merged map. Requires coordination_enabled (peers are
  // what the barrier waits on) and a positive expected-peer count; stays inert
  // otherwise (single-robot runs are unaffected).
  bool   rendezvous_enabled_       = true;
  // How many teammates to wait for at the barrier (team size minus self). The
  // multi_robot launch sets this from the robot list; override in YAML on
  // hardware. <= 0 disables rendezvous.
  int    rendezvous_expected_peers_ = 0;
  // Barrier give-up (seconds). 0 = wait forever (STAY until all connected);
  // the shipped default is 600 (shared_params.yaml AND the multi_robot launch
  // arg — the launch dict layers last and must stay in sync) so a robot whose
  // teammate died doesn't hold the rendezvous indefinitely.
  double rendezvous_max_wait_sec_  = 0.0;
  // With the team present when exploration ends, drive home before DONE
  // (true, the reconnection-paper behaviour) or stop where it is (false).
  // Reconnecting with a teammate out of comms drives home either way.
  bool   rendezvous_finish_at_home_ = true;
  // How long a teammate still exploring must be silent before a robot that
  // has finished and holds its targets for it drives home (s).
  double rendezvous_silence_sec_   = 30.0;
  // Return-leg nav budget ceiling (seconds). The drive back home can
  // be map-length, so it gets its own cap instead of sharing
  // nav_max_timeout_sec with short exploration hops — a hop-sized cap aborts
  // exactly the long-range reconnections the return exists for.
  double return_nav_max_timeout_sec_ = 600.0;

  // --- Proximity stop (coordinated yield) params ---
  // Thresholds/staleness live in the guard's Config; these are the node-side
  // knobs. max_hold <= 0 = unbounded (the guard's parked-peer and stale-data
  // releases already break every mutual-wait cycle; a positive value is a
  // field escape hatch that resumes the drive even with the peer still near).
  bool   proximity_stop_enabled_ = true;
  double proximity_max_hold_sec_ = 0.0;
  std::string proximity_nav_cancel_action_;
  // ROI — used to constrain candidate generation, the FOV raycast and the
  // clip applied when ingesting the fused map topic into map_cache_. XY bounds
  // are in the ROI frame (roi_yaw_deg / roi_origin_x / roi_origin_y).
  Roi2D roi_xy_{-15.0f, 15.0f, -15.0f, 15.0f};
  float roi_min_z_ =  -0.5f;
  float roi_max_z_ =   2.0f;
  // Terrain-relative (3D) mode. When true:
  //  - roi_min_z_/roi_max_z_ are interpreted RELATIVE to the robot's current
  //    z: the fused-map ingest clip, frontier extraction and the FOV ray
  //    z-clip all use [robot_z + roi_min_z_, robot_z + roi_max_z_], re-banded
  //    as the robot climbs/descends (see loadLatestMap);
  //  - candidates are snapped to local ground + candidate_z_clearance
  //    (CandidateGenerator terrain mode), so published goals carry a real 3D
  //    z. Nav2 consumes only (x, y, yaw) from the goal — the z rides along
  //    for 3D consumers/RViz, or is zeroed when flatten_goal_z_ is set.
  // When false, all z handling is the legacy absolute flat-world behaviour.
  bool  terrain_relative_z_ = false;
  // Effective (absolute) z band currently ingested into map_cache_. Equal to
  // roi_min_z_/roi_max_z_ in flat mode; robot-centred in terrain mode.
  float eff_roi_min_z_ = 0.0f;
  float eff_roi_max_z_ = 0.0f;
  // Robot z the current map_cache_ ingest band was centred on (terrain mode).
  // NaN until the first ingest; used to re-band after vertical travel.
  float ingest_ref_z_ = std::numeric_limits<float>::quiet_NaN();
  // Zero the z of the published goal PoseStamped (strict-2D nav consumers).
  // Markers/logs keep the true 3D z either way.
  bool  flatten_goal_z_ = false;
  // Frontier-centroid clustering bin size (m): findFrontierCentroids bins
  // frontier cells into cubes of this edge length and emits one centroid per
  // bin. Larger -> fewer, coarser long-range targets. The sibling roi_*_z args
  // to findFrontierCentroids are already params; this was the lone hardcoded one.
  float frontier_cluster_radius_m_ = 5.0f;
  // Insets (m) of the frontier search band from the bottom and top of the
  // effective ROI band. Both 0 = the whole band.
  bool  frontier_band_set_ = false;
  float frontier_z_lo_off_ = 0.0f;
  float frontier_z_hi_off_ = 0.0f;

  // --- Exploitation params ---
  // When false the exploitation overlay is inert (no target subscription is
  // consulted) and behaviour is bit-for-bit pure exploration.
  bool   exploitation_enabled_   = true;
  double target_dedup_radius_m_  = 0.0;   // 0 = dedup by id only (no merge)
  int    min_vantages_required_  = 2;     // clear-LoS dwells for "success"
  double exploit_dwell_sec_      = 8.0;   // hold time at each vantage (s)
  // Proximity tolerance for "this vantage was already dwelled". Well below the
  // chord between adjacent vantages so it never aliases two distinct vantages.
  double vantage_visited_tol_m_  = 0.75;
  // Per-target give-up budget (s): wall-clock on one trunk since the last
  // progress event (activation, approach arrival, completed dwell). When it
  // expires the target closes PARTIAL and exploration resumes. <=0 disables.
  // Must stay ABOVE nav_max_timeout_sec: failed hops keep charging it (that is
  // the termination guarantee for unreachable rings), so a smaller value gives
  // up after the FIRST failed hop with no retry. 300 = one worst-case failed
  // hop (180) + 120 to re-select and reach another angle.
  double exploit_target_timeout_sec_ = 300.0;
  // Vantage-ring rendezvous barrier. When true (the default) a robot standing on
  // its vantage does NOT start its dwell clock until every peer holding an
  // exploit claim on the same trunk is standing on the vantage IT claimed: the
  // team requirement is simultaneous capture of one trunk state, not three
  // sequential single-robot dwells. Inert with coordination off or with no peer
  // claim on this trunk (single-robot runs are bit-for-bit unaffected).
  bool   exploit_dwell_sync_enabled_ = true;
  // Barrier give-up (s), measured from EXPLOIT_DWELL entry and NOT from the
  // re-anchored dwell start. <= 0 (the default) waits until the peer actually
  // arrives; see the release-path argument in doExploitDwell for why that
  // terminates. Set a positive value only to force a deadline: a wall-clock
  // bound cannot distinguish a distant teammate from a wedged one, and 60 s
  // abandoned one that needed 111 s to cross the plot.
  double exploit_dwell_sync_max_wait_sec_ = 0.0;
  // Exploitation role. "exploiter" (default): today's behaviour; exploiters
  // share each ring and their clear-LoS dwells make up the team quota, so the
  // NUMBER of exploiters decides how the vantages are split (one exploiter
  // takes all of them). "helper": takes part in the exploit phase without
  // claiming vantages (see doHelperPlan).
  bool   exploit_helper_ = false;
  // Helper station: the gap angles midway between adjacent vantages, at trunk
  // radius + helper_standoff_m. At 7.5 m (3-vantage ring, 2.5 m vantage
  // standoff) every station stays >= ~6.8 m from every vantage, outside the
  // proximity guard's 5 m hold / 6 m resume, so the helper never brakes the
  // exploiter while it circles the trunk.
  double helper_standoff_m_ = 7.5;
  // Helper give-up: with no live exploiter claim for this long, the helper
  // closes its remaining targets and leaves the exploit phase.
  double helper_wait_timeout_sec_ = 180.0;
  // Helper bookkeeping: the station it is driving to / parked at, and when the
  // current stretch without a live exploiter claim began (< 0 = none).
  bool   helper_station_valid_ = false;
  uint32_t helper_station_target_id_ = 0;
  CandidateViewpoint helper_station_;
  double helper_no_exploiter_since_sec_ = -1.0;
  // With exploit_after_exploration and a fallback, the give-up timer only
  // runs once an exploiter claim of the batch has been seen (or the fallback
  // has passed), so the helper is not timed out while the exploiter gets to
  // its first vantage. Reset when a batch ends.
  bool   helper_seen_exploiter_ = false;
  // exploit_after_exploration: hold released targets until this robot and
  // every teammate it has heard from have finished exploring, so the team's
  // exploit phase always follows exploration. exploit_start_after_sec (> 0)
  // is the fallback: serve them anyway once that long has passed since the
  // first planning step (explore_start_sec_). The gate latches open.
  bool   exploit_after_exploration_ = false;
  double exploit_start_after_sec_ = 0.0;
  double explore_start_sec_ = -1.0;
  bool   exploit_gate_open_ = false;
  // This robot's exploration has finished (finishOrRendezvous reached);
  // broadcast as RobotIntent.exploration_done. Cleared if an exploration hop
  // starts again (transitionTo NAVIGATE), e.g. after the fallback.
  bool   exploration_done_ = false;
  // Each teammate's latest exploration_done, and when its claim expires
  // (local receipt + its ttl_sec, as Coordination times claims), by robot_id.
  struct PeerExplorationHeard {
    bool   done = false;
    double expiry_sec = 0.0;
    double heard_sec = 0.0;   // local receipt time of its latest intent
  };
  std::map<std::string, PeerExplorationHeard> peer_exploration_;
  // Why this robot's exploration last ended (coverage-saturated /
  // step-budget), for the CSV end row: a later return to finishOrRendezvous
  // after the trees must not overwrite it.
  std::string exploration_end_reason_;
  // Station searches flood the whole cost grid; while none passes, retry at
  // most every kHelperSearchPeriodSec rather than on every 10 Hz tick.
  double helper_next_search_sec_ = 0.0;
  static constexpr double kHelperSearchPeriodSec = 2.0;
  // Fine-TSDF region relay. When true, every ingested TreeTarget is registered
  // as a RefinementRegion on this robot's scovox_node the moment it arrives
  // (target release == exploitation-phase start) and unregistered when
  // finishActiveTarget closes it — so fine grids exist only while a tree is
  // under exploitation. Removal keeps already-fused fine voxels (the region
  // gate is integration-time policy, not storage); a scovox_node running with
  // fine_ratio_log2 = 0 ignores the messages, so this is safe to leave on.
  bool   publish_refinement_regions_ = true;
  // Radius forwarded to the scovox gate. TreeTarget.radius is the vantage
  // standoff radius (root flare — 1.8 m in the exploit schedules), far wider
  // than the breast-height trunk the fine slab measures, so the relay
  // substitutes this trunk-scale radius. <= 0 forwards TreeTarget.radius.
  double fine_region_radius_m_       = 0.5;

  // --- Components ---
  std::unique_ptr<MapCache> map_cache_;
  std::unique_ptr<CandidateGenerator> candidate_gen_;
  std::unique_ptr<FovEvaluator> fov_eval_;
  ScoreFn score_fn_;
  std::unique_ptr<MetricsLogger> logger_;
  // Status rows. A hung tick writes none, so a CSV whose rows just stop means
  // the node hung or died, unlike one that keeps saying which state it is in.
  double metrics_status_period_sec_ = 10.0;
  double last_row_sec_ = 0.0;
  StepMetrics last_row_;
  // "coverage-saturated" / "step-budget", for the "end" row.
  std::string run_end_reason_;
  // 1 m cells the robot's centre has been in (area_driven_m2).
  std::unordered_set<uint64_t> driven_cells_;
  std::unique_ptr<CostGrid> cost_grid_;
  std::unique_ptr<Coordination> coord_;
  std::unique_ptr<ProximityGuard> prox_guard_;
  std::unique_ptr<VantagePlanner> vantage_planner_;
  TargetQueue target_queue_;

  // --- State ---
  State state_ = State::WAIT_FOR_MAP;
  Phase phase_ = Phase::EXPLORE;
  // Vantage being navigated to / dwelled at (valid only in EXPLOIT phase).
  int   current_vantage_index_     = -1;
  bool  current_vantage_los_clear_ = false;
  // True when the current EXPLOIT goal is an APPROACH waypoint (driving toward a
  // target whose vantage ring isn't reachable yet) rather than a vantage to
  // dwell at. On reaching an approach goal the planner re-plans instead of
  // dwelling.
  bool  current_is_approach_       = false;
  // Per-target give-up timer: the active target id we started timing and when
  // (sim seconds). Latched when a target becomes active; re-armed on every
  // progress event (approach-waypoint arrival, completed dwell); refunded for
  // proximity-hold time; cleared on rendezvous stand-down so a re-activated
  // target starts fresh. Failed navigation hops deliberately keep charging it
  // — that is what makes an unreachable ring terminate PARTIAL.
  uint32_t exploit_target_started_id_  = 0;
  double   exploit_target_started_sec_ = 0.0;
  bool     exploit_target_timing_      = false;
  // Dwell-sync barrier bookkeeping, re-initialised on every EXPLOIT_DWELL entry
  // (transitionTo). The wait clock CANNOT be state_enter_time_: the barrier
  // holds by re-anchoring that to now every tick, so a wait measured from it
  // would read ~0 forever and max_wait would never fire. The latch is what
  // stops a timed-out barrier from re-entering and re-anchoring the dwell clock
  // on the next tick, which would leave the dwell never completing.
  //
  // dwell_sync_started_ is the same guarantee for the SUCCESSFUL release: the
  // barrier is a start condition, not a per-tick precondition, so once the team
  // is staged the dwell runs to completion. Re-testing the probe every tick
  // makes a running dwell hostage to the team's schedule — a peer that finishes
  // its own capture and drives off to its next angle publishes staged=false
  // again, and the barrier then re-anchored the dwell clock of a robot that had
  // been motionless on its vantage for seconds (observed: ~3 s of accumulated
  // dwell discarded and re-dwelled from zero when the peer hopped v1 -> v0,
  // i.e. a full extra 8 s capture charged per peer departure).
  rclcpp::Time dwell_sync_wait_start_;
  bool         dwell_sync_timed_out_ = false;
  bool         dwell_sync_started_   = false;
  // The vantage THIS robot last completed a dwell on — pose (position + the
  // capture yaw), ring index, and which target it belongs to. This is the
  // pose the robot parks on when the rest of the ring is covered by the team
  // (doExploitPlan's hold branch): the requirement, verbatim from the field
  // operator watching the 2-robot sim, is that the robot which does NOT get
  // the last vantage "should have kept the first vantage pose". Validity is
  // the id match — target ids are unique for the life of the queue, so a
  // stale entry from a finished target can never match the next one and no
  // explicit invalidation is needed.
  CandidateViewpoint held_vantage_pose_;
  int      held_vantage_index_     = -1;
  uint32_t held_vantage_target_id_ = 0;
  bool     held_vantage_valid_     = false;
  int   step_  = 0;
  bool  have_pose_ = false;
  bool  have_map_  = false;
  bool  have_plan_map_ = false;
  Eigen::Vector3f latest_pos_ = Eigen::Vector3f::Zero();
  float latest_yaw_ = 0.0f;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_plan_map_;
  // Bumped by setPlanMap() on every latest_plan_map_ change. Cache key for the
  // CostGrid layers and both floods — a counter, not the map pointer, because
  // a freed snapshot's address is routinely reused by the next one.
  uint64_t plan_map_gen_ = 0;
  // planning_map cells >= this are obstacles (isCellFree / isCellOccupied /
  // CostGrid). 50 = the nav2 inflated/lethal band of a costmap; on
  // traversability_mapping's 0..100 score it is "steep, stepped or rough".
  int8_t plan_map_obstacle_threshold_ = 50;
  // Path-cost shaping applied to every CostGrid build (see CostModel).
  CostModel cost_model_;
  // Moves frontier candidates off bad planning-map cells before scoring.
  std::unique_ptr<CandidateSnapper> snapper_;
  // Blocked cells within this radius of the robot are passable for its own
  // floods (planning_map_robot_clear_m; see CostGrid::floodFrom).
  float robot_clear_m_ = 0.0f;
  // A goal being driven to is dropped once a blocked cell farther than
  // robot_clear_m_ from the robot is mapped this close to it
  // (planning_map_abort_clearance_m, <= the clearance zone; 0 = off).
  float abort_clearance_m_ = 0.0f;
  // planning_map_mode "accumulate": stitches the rolling window topic into one
  // ROI-sized grid (see TraversabilityAccumulator); null in "direct" mode.
  std::unique_ptr<TraversabilityAccumulator> plan_map_accum_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr accum_map_pub_;
  double plan_map_accum_refresh_sec_ = 1.0;
  uint64_t plan_map_accum_snap_version_ = 0;
  std::chrono::steady_clock::time_point plan_map_accum_snap_time_{};
  std::chrono::steady_clock::time_point plan_map_last_window_time_{};
  size_t plan_map_windows_ok_ = 0;
  size_t plan_map_windows_rejected_ = 0;
  const char* plan_map_last_reject_ = "none";
  // CostGrid layer cache (ensureCostGridBuilt) and doPlan's flood cache.
  bool     cost_grid_built_ = false;
  uint64_t cost_grid_gen_   = 0;
  bool plan_flood_valid_ = false;
  Eigen::Vector3f plan_flood_pos_ = Eigen::Vector3f::Zero();
  size_t plan_flood_reached_ = 0;
  CandidateViewpoint current_goal_;
  rclcpp::Time state_enter_time_;
  float cumulative_distance_ = 0.0f;
  Eigen::Vector3f prev_pos_ = Eigen::Vector3f::Zero();
  bool  first_pos_ = true;

  // Recently-failed goals (TTL + radius blacklist).
  FailedGoalBlacklist failed_goals_;
  // Recently reached exploration goals: same structure, opposite trigger.
  FailedGoalBlacklist visited_goals_;
  double visited_goal_radius_m_ = 0.0;   // 0 = feature off
  double visited_goal_ttl_sec_  = 120.0;

  // Per-navigate-cycle state for the smart timeout. The no-progress window
  // measures net XY displacement from progress_check_pos_, not summed travel.
  double nav_budget_sec_ = 0.0;
  rclcpp::Time progress_check_time_;
  Eigen::Vector3f progress_check_pos_ = Eigen::Vector3f::Zero();

  // Post-arrival rotation deadline. Armed the first tick the robot is inside
  // goal_xy_tol_ but still outside goal_yaw_tol_; disarmed by transitionTo()
  // on every NAVIGATE entry.
  bool rotate_deadline_armed_ = false;
  rclcpp::Time rotate_start_time_;

  // Cache key for the UNBOUNDED exploitation flood of cost_grid_ (see
  // doExploitPlan). That flood is O(grid) and EXPLOIT_PLAN re-enters at the
  // full tick rate whenever no vantage is selectable, so it is rebuilt only
  // when its inputs change (planning-map generation, robot pose). Invalidated
  // by doPlan's radius-bounded flood, which overwrites the same grid.
  bool exploit_flood_valid_ = false;
  uint64_t exploit_flood_gen_ = 0;
  Eigen::Vector3f exploit_flood_pos_ = Eigen::Vector3f::Zero();
  size_t exploit_flood_reached_ = 0;

  // Coverage termination streak.
  int coverage_done_streak_ = 0;

  // Mission start point ("home"): where this robot began exploring, recorded
  // once at the WAIT_FOR_MAP -> PLAN transition. Rendezvous returns HERE, for
  // reconnection and for ending the mission: the team launches within one
  // comms bubble, so everyone back at their own start pose is in range of
  // everyone else by construction. (Last-contact anchors were tried first;
  // they sit ~one comms range APART when a link dies at the edge of range,
  // so both robots could wait forever on opposite sides of the gap.)
  Eigen::Vector3f home_position_ = Eigen::Vector3f::Zero();
  bool  have_home_ = false;
  // True while the RETURN states are FINISHING at home with the team
  // already complete (park where teammates expect us before DONE), rather
  // than reconnecting. Skips the en-route team-complete release and the
  // coverage-streak reset — both only make sense when a lost peer reappears.
  bool  return_is_finish_ = false;
  // Finish-at-home retry cap: an unreachable home must not livelock the
  // finish (return -> watchdog -> sync release -> re-plan -> return ...).
  // Reset when a real exploration hop starts (transitionTo NAVIGATE).
  int   return_finish_attempts_ = 0;
  static constexpr int kMaxReturnFinishAttempts = 3;
  // A reconnection drive home has been made in the current outage (at
  // exploration end or from the gate); returnHomeWhileHeld makes no other.
  // Cleared once no teammate still exploring is lost any more.
  bool  held_return_used_ = false;
  static constexpr float kHomeSlackM = 1.0f;
  // Presence-only claim radius (m) for intents that must NOT veto teammate
  // goals: the DONE beacon and the return-home leg. Positive so receivers
  // don't fall back to their own match radius, tiny so claimMatching never
  // excludes anything real.
  static constexpr float kPresenceClaimRadiusM = 0.01f;

  // Proximity-hold bookkeeping: the driving state to resume into (NAVIGATE or
  // RETURN_NAV — current_goal_ is left untouched across the hold), cumulative
  // hold count / held seconds (CSV columns, so post-hoc analysis can correlate
  // holds with the trajectory), and the drive seconds already consumed on the
  // current goal when the hold began — the resume backdates state_enter_time_
  // by it so the nav budget CONTINUES instead of restarting, keeping one
  // goal's total drive time bounded across repeated holds.
  State  prox_resume_state_    = State::NAVIGATE;
  int    prox_hold_count_      = 0;
  double prox_hold_total_sec_  = 0.0;
  double prox_nav_elapsed_sec_ = 0.0;
  // Messages seen across ALL peer pose subs — while 0 with subs configured, a
  // throttled warning says so (a typo'd topic is otherwise indistinguishable
  // from "peer far away").
  size_t peer_pose_msg_count_  = 0;

  // Per-tick utility / coord diagnostics (filled by doPlan, drained by
  // doLogStep into the StepMetrics row).
  float pending_mean_info_gain_       = 0.0f;
  float pending_mean_path_cost_       = 0.0f;
  float pending_selected_info_gain_   = 0.0f;
  float pending_selected_path_cost_   = 0.0f;
  // Metres along the selected goal's path (= path cost unless the CostModel
  // is shaped; the straight line without a cost grid). Sizes the nav budget.
  float pending_selected_path_len_    = 0.0f;
  float pending_plan_ms_              = 0.0f;
  int   pending_rejected_by_minpos_      = 0;
  int   pending_rejected_by_unreachable_ = 0;
  // "" for a normal pick, else the fallback that made it: "hop-relaxed"
  // (minimum hop dropped) or "revisit" (all near recently reached goals).
  std::string pending_pick_fallback_;
  int   pending_n_candidates_       = 0;
  int   pending_rejected_too_close_ = 0;
  int   pending_rejected_map_       = 0;
  int   pending_rejected_clearance_ = 0;
  int   pending_rejected_blacklist_ = 0;

  // Per-exploit-step diagnostics (filled by doExploitPlan/doExploitDwell,
  // drained by doLogStep when phase_ == EXPLOIT).
  int   pending_exploit_target_id_    = -1;
  int   pending_exploit_vantage_index_ = -1;
  int   pending_exploit_n_valid_      = 0;
  int   pending_exploit_los_clear_    = 0;
  float pending_exploit_dwell_sec_    = 0.0f;

  // Cached active intent so the heartbeat timer can re-publish without
  // touching planning state.
  explo_planner_msgs::msg::RobotIntent current_intent_msg_;
  bool   have_active_intent_ = false;

  // --- ROS interfaces ---
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  // Fused-map topic subscription (dscovox mode) + the latest message received.
  // ingested_scovox_map_ is the message currently built into map_cache_; when it
  // still equals latest_scovox_map_ the grid is up to date and loadLatestMap()
  // skips the (expensive) rebuild.
  rclcpp::Subscription<scovox_msgs::msg::ScovoxMap>::SharedPtr scovox_map_sub_;
  scovox_msgs::msg::ScovoxMap::SharedPtr latest_scovox_map_;
  scovox_msgs::msg::ScovoxMap::SharedPtr ingested_scovox_map_;
  // Bumped each time a new message is ingested: an identity that survives the
  // old message being freed (cf. plan_map_gen_).
  uint64_t ingested_scovox_gen_ = 0;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr plan_map_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  // Last goal actually put on the wire, for republishGoal()'s change
  // detection + keep-alive throttle. Not valid until have_last_goal_pub_.
  Eigen::Vector3f last_goal_pub_pos_ = Eigen::Vector3f::Zero();
  float           last_goal_pub_yaw_ = 0.0f;
  rclcpp::Time    last_goal_pub_time_;
  bool            have_last_goal_pub_ = false;
  // Subscriber-count edge on goal_pub_. A goal published while the navigator
  // is absent is silently dropped (there is no action feedback to notice it
  // with), so re-send once as soon as one appears — this covers a navigator
  // that is brought up, restarted, or re-configured after the planner.
  bool            goal_had_subscriber_ = false;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr viz_pub_;
  rclcpp::Publisher<explo_planner_msgs::msg::RobotIntent>::SharedPtr intent_pub_;
  rclcpp::Subscription<explo_planner_msgs::msg::RobotIntent>::SharedPtr intent_sub_;
  // Shared tree-target topic. The time-based scheduler publishes here today; a
  // detector can publish the same message later with no planner change.
  rclcpp::Subscription<explo_planner_msgs::msg::TreeTarget>::SharedPtr target_sub_;
  // Fine-TSDF region relay to this robot's own scovox_node (topic built
  // absolute from robot_name_ — this node is not namespaced by the packaged
  // launch files). Null unless exploitation and publish_refinement_regions
  // are both enabled.
  rclcpp::Publisher<scovox_msgs::msg::RefinementRegion>::SharedPtr region_pub_;
  // Proximity guard inputs + actuation. The pose subs are the peers'
  // localiser outputs (map frame, ~10 Hz) — much fresher than the 1 Hz intent
  // heartbeat that also feeds the guard. The action client exists ONLY to
  // cancel the in-flight NavigateToPose on hold entry: ceasing to publish
  // goal_pose does not stop nav2, the last accepted goal runs to completion.
  std::vector<rclcpp::Subscription<
      geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr> peer_pose_subs_;
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr
      nav_cancel_client_;
  // Latched (transient_local) hold-state string for the operator: see
  // publishProxState().
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr prox_state_pub_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;

  // --- Field diagnostics state (see onNavStatus et al.) ---
  // Thresholds (params): TF age / outage before warning (<= 0 disables), and
  // goal distance beyond which a goal is likely off nav2's costmap (0 = off).
  double tf_stale_warn_sec_ = 1.0;
  double far_goal_warn_m_   = 50.0;
  // Every rclcpp::Time below is compared against now(), so it must carry the
  // node clock's type (a default-constructed Time is SYSTEM_TIME and the
  // subtraction would throw).
  rclcpp::Time pose_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time tf_fail_since_{0, 0, RCL_ROS_TIME};
  bool         tf_failing_ = false;
  std::string  tf_last_error_;
  bool roi_known_  = false;
  bool roi_inside_ = false;
  // Fused-map freshness: receipt time + robot position at receipt.
  rclcpp::Time    last_map_rx_time_{0, 0, RCL_ROS_TIME};
  Eigen::Vector3f pos_at_last_map_ = Eigen::Vector3f::Zero();
  bool            map_rx_pos_valid_ = false;
  // Coverage streak: step + map identity (source, generation) of the last
  // increment, to flag increments that are PLAN retries on the same map rather
  // than new steps. A generation, not the map's address: a freed snapshot's
  // address is routinely reused by the next one.
  int         last_streak_step_ = -1;
  std::string last_streak_src_;
  uint64_t    last_streak_gen_  = 0;
  // nav2 NavigateToPose status watch: last status per goal id (pruned to the
  // latest array), first-array priming, publisher check, and the last cancel
  // this planner requested (so its own cancels read as expected).
  std::string nav_status_action_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr
      nav_status_sub_;
  std::map<std::array<uint8_t, 16>, int8_t> nav_goal_status_;
  bool         nav_status_primed_ = false;
  bool         have_first_goal_pub_ = false;
  bool         nav_status_pub_checked_ = false;
  rclcpp::Time first_goal_pub_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_nav_cancel_time_{0, 0, RCL_ROS_TIME};
  std::string  last_nav_cancel_why_;
  // Newest nav2 goal acceptance stamp seen on the status topic (nav2's clock).
  rclcpp::Time nav_newest_stamp_{0, 0, RCL_ROS_TIME};
  // nav2 feedback (<action>/_action/feedback) for the goal nav2 is executing,
  // and the result service (<action>/_action/get_result) for abort codes.
  rclcpp::Subscription<nav2_msgs::action::NavigateToPose::Impl::FeedbackMessage>::
      SharedPtr nav_feedback_sub_;
  rclcpp::Client<nav2_msgs::action::NavigateToPose::Impl::GetResultService>::
      SharedPtr nav_result_client_;
  std::array<uint8_t, 16> nav_fb_goal_id_{};
  bool         nav_fb_have_ = false;
  int          nav_fb_recoveries_ = 0;   // nav2's count for nav_fb_goal_id_
  float        nav_fb_dist_remaining_ = 0.0f;
  rclcpp::Time nav_fb_rx_time_{0, 0, RCL_ROS_TIME};
  // Give a goal up after this many nav2 aborts in a row from the same spot;
  // 0 = log aborts only.
  int          nav2_abort_limit_ = 2;
  // ...or after one, where nav2 already ran its recoveries.
  bool         nav2_abort_final_after_recovery_ = true;
  // nav2's view of the current planner goal ("episode", see startNavEpisode).
  uint64_t     nav_ep_id_ = 0;
  rclcpp::Time nav_ep_start_{0, 0, RCL_ROS_TIME};        // planner clock
  rclcpp::Time nav_ep_stamp_floor_{0, 0, RCL_ROS_TIME};  // nav2 clock
  float        nav_ep_path_len_m_ = 0.0f;
  AbortStreak  nav_ep_abort_streak_;
  RecoveryLog  nav_ep_recovery_log_;           // where nav2 ran recoveries
  bool         nav_ep_nav2_gave_up_ = false;  // set in onNavStatus
  int          nav_ep_aborts_ = 0;
  int          nav_ep_recoveries_ = 0;
  int          nav_ep_last_status_ = -1;
  int          nav_ep_error_code_ = -1;
  std::string  nav_ep_error_msg_;
  // The last goal end, staged by logGoalEnd for the next CSV row.
  std::string  pending_goal_outcome_;
  float        pending_nav_elapsed_sec_ = 0.0f;
  float        pending_nav_path_len_m_ = 0.0f;
  int          pending_nav2_aborts_ = 0;
  int          pending_nav2_recoveries_ = 0;
  int          pending_nav2_error_code_ = -1;
  uint64_t     pending_nav_ep_id_ = 0;  // episode of the staged numbers
  rclcpp::TimerBase::SharedPtr clock_check_timer_;
};

// ==================================================================
// Construction — parameters + ROS interface wiring
// ==================================================================

ExploPlannerNode::ExploPlannerNode()
    : Node("explo_planner"),
      tf_buffer_(this->get_clock()),
      tf_listener_(tf_buffer_) {
  // --- Parameters ---
  auto dp = [&](auto n, auto d) {
    return this->declare_parameter<decltype(d)>(n, d);
  };

  max_steps_    = dp("max_steps", 200);
  robot_name_   = dp("robot_name", std::string("atlas"));
  // A leading ~, {robot} and {stamp} (the start time) are expanded, so each
  // run gets its own file outside /tmp.
  output_csv_   = expandOutputPath(
      dp("output_csv", std::string("~/explo-output/explo_{robot}_{stamp}.csv")),
      homeDir(), robot_name_, wallStamp());
  map_resolution_ = dp("map_resolution", 0.10);
  map_frame_    = dp("map_frame", std::string("map"));
  base_frame_   = dp("base_frame", std::string(""));
  if (base_frame_.empty()) base_frame_ = robot_name_ + "/base_link";

  // Navigation
  goal_xy_tol_  = dp("goal_xy_tolerance", 0.3);
  goal_yaw_tol_ = dp("goal_yaw_tolerance", 0.2);
  // Separate deadline for the in-place rotation after the XY goal is reached.
  // Sized for a worst-case ~180 deg turn at a slow yaw rate, independent of
  // how far the hop was.
  goal_rotate_timeout_sec_ = dp("goal_rotate_timeout_sec", 15.0);
  goal_republish_sec_ = dp("goal_republish_sec", 5.0);
  // The arrival gate must be strictly LOOSER than the navigator's own goal
  // checker, or the navigator declares success and stops just outside the
  // planner's tolerance, the planner never sees arrival, and failGoal()
  // blacklists a goal the robot is standing on. nav2's shipped
  // general_goal_checker defaults are xy 0.25 / yaw 0.25.
  if (goal_yaw_tol_ < 0.3) {
    RCLCPP_WARN(get_logger(),
        "goal_yaw_tolerance=%.2f rad is at or below nav2's default "
        "yaw_goal_tolerance (0.25) — the navigator can stop inside its own "
        "tolerance but outside this gate, which fails the goal on the "
        "rotate deadline and blacklists it. Use >= 0.4, or match it to this "
        "robot's configured goal checker.", goal_yaw_tol_);
  }
  if (goal_xy_tol_ < 0.3) {
    RCLCPP_WARN(get_logger(),
        "goal_xy_tolerance=%.2f m is at or below nav2's default "
        "xy_goal_tolerance (0.25) — see the goal_yaw_tolerance warning.",
        goal_xy_tol_);
  }
  // Minimum hop. Candidates nearer than this are rejected in doPlan along with
  // those inside goal_xy_tolerance. Two frontier bins stacked in z give goals
  // ~1 m apart; once their info stops falling, utility keeps picking the
  // nearer one and the robot bounces between them, reaching each, so the
  // failed-goal blacklist only steps in when a goal fails. doPlan drops the
  // hop for a pick it would leave empty.
  const double min_hop_param = dp("candidate_min_goal_dist_m", 0.0);
  cand_min_goal_dist_ = sanitizeMinHop(min_hop_param);
  if (cand_min_goal_dist_ != min_hop_param) {
    RCLCPP_WARN(get_logger(),
        "candidate_min_goal_dist_m=%.2f is negative or not finite; the "
        "minimum hop is off (use 0 to turn it off).", min_hop_param);
  } else if (cand_min_goal_dist_ > 0.0 &&
             cand_min_goal_dist_ <= goal_xy_tol_) {
    RCLCPP_WARN(get_logger(),
        "candidate_min_goal_dist_m=%.2f is not above goal_xy_tolerance=%.2f, "
        "so it rejects nothing the arrival gate did not already reject and "
        "the near-frontier oscillation it exists to prevent is still live.",
        cand_min_goal_dist_, goal_xy_tol_);
  }
  integrate_wait_ = dp("integrate_wait", 2.0);

  // Distance-budgeted navigate timeout. The total budget for a NAVIGATE
  // cycle is computed at entry from straight-line distance to the goal:
  //   budget = clamp(dist / speed_est * safety, nav_min, nav_max)
  // so a 2 m hop gets a small budget and an 8 m hop gets a larger one,
  // instead of every goal sharing the same fixed timeout.
  nav_speed_est_mps_  = dp("nav_speed_estimate_mps", 0.5);
  nav_safety_factor_  = dp("nav_safety_factor", 2.0);
  nav_min_timeout_sec_ = dp("nav_min_timeout_sec", 8.0);
  nav_max_timeout_sec_ = dp("nav_max_timeout_sec", 60.0);

  // No-progress watchdog. Independent of the total budget: if the robot
  // hasn't accumulated at least progress_min_distance_m of travel within
  // progress_window_sec, declare the goal failed early. Catches the
  // wedged-robot case (same pose forever) in seconds instead of waiting
  // out the full budget. Mirrors the navigator's progress check.
  progress_window_sec_   = dp("progress_window_sec", 6.0);
  progress_min_distance_m_ = dp("progress_min_distance_m", 0.3);
  // Teleport guard for cumulative distance (see member doc). At the 10 Hz tick
  // this cannot reject real motion; it filters localization discontinuities so
  // they don't inflate distance_traveled or spoof the no-progress watchdog.
  max_pose_jump_m_ = static_cast<float>(dp("max_pose_jump_m", 1.0));
  // Diagnostics only: warn when the map->base TF is older than this (s), or
  // has failed to look up for this long while a pose is held. <= 0 disables.
  tf_stale_warn_sec_ = dp("tf_stale_warn_sec", 1.0);
  // Diagnostics only: warn when a published goal is farther than this (m)
  // from the robot — likely off a nav2 costmap. 0 disables.
  far_goal_warn_m_ = dp("far_goal_warn_m", 50.0);
  metrics_status_period_sec_ = dp("metrics_status_period_sec", 10.0);

  // Failed-goal blacklist. When a navigate cycle times out before reaching
  // the goal, the goal position is parked here for `failed_goal_ttl_sec`
  // seconds; subsequent picks reject any candidate within
  // `failed_goal_radius_m` of a non-expired entry. Prevents the planner
  // from re-picking the same unreachable goal forever when the robot is
  // physically stuck (same pose -> same scores -> same pick loop).
  failed_goal_radius_m_ =
      dp("failed_goal_radius_m", 2.0);
  failed_goal_ttl_sec_ =
      dp("failed_goal_ttl_sec", 60.0);
  // Visited-goal suppression: EXPLORE candidates within visited_goal_radius_m
  // of a goal reached in the last visited_goal_ttl_sec are skipped. Meant for
  // two goals further apart than the minimum hop taking turns as the nearest.
  // If it is what leaves no candidate, doPlan goes back to the area left
  // longest ago (the revisit fallback). 0 = off. Reached goals are recorded
  // either way: a pick with the minimum hop relaxed skips
  // kRelaxedRevisitRadiusM around them.
  visited_goal_radius_m_ = dp("visited_goal_radius_m", 0.0);
  visited_goal_ttl_sec_  = dp("visited_goal_ttl_sec", 120.0);

  // Coverage-based termination. Each PLAN tick we measure the unknown
  // fraction of the ROI (source per done_coverage_source below). When it
  // stays below `done_unknown_fraction` for `done_min_consecutive_steps`
  // planning cycles in a row we declare the map saturated and transition to
  // DONE. EIG scores don't fall sharply as the map saturates (the FOV raycast
  // always finds *some* unobserved voxels at the cone edge), so unknown
  // fraction is the reliable signal here. Set done_unknown_fraction <= 0 to
  // disable.
  done_unknown_fraction_ =
      dp("done_unknown_fraction", 0.05);
  done_min_consecutive_steps_ =
      dp("done_min_consecutive_steps", 3);
  // Measurement source: "planning_map" (legacy 2D; INACTIVE when none is
  // published), "scovox" (2.5D column coverage of the fused 3D map — works
  // without a planning_map), or "auto" (planning_map if present, else
  // scovox). NB the two sources measure different things — the 2D grid
  // counts nav-grid cells, the column measure counts ROI-footprint columns
  // with >= 1 observed voxel in the z band — so re-calibrate
  // done_unknown_fraction when switching.
  done_coverage_source_ = dp("done_coverage_source", std::string("auto"));
  if (done_coverage_source_ != "auto" &&
      done_coverage_source_ != "planning_map" &&
      done_coverage_source_ != "scovox") {
    RCLCPP_WARN(get_logger(),
        "Unknown done_coverage_source '%s' — falling back to 'auto'.",
        done_coverage_source_.c_str());
    done_coverage_source_ = "auto";
  }
  // DONE behaviour: "shutdown" (legacy) or "idle" (stay up; late targets are
  // still exploited — required when targets are released at the
  // coverage-done cue, which would otherwise race the shutdown).
  done_action_ = dp("done_action", std::string("shutdown"));
  if (done_action_ != "shutdown" && done_action_ != "idle") {
    RCLCPP_WARN(get_logger(),
        "Unknown done_action '%s' — falling back to 'shutdown'.",
        done_action_.c_str());
    done_action_ = "shutdown";
  }

  // Candidate generation
  CandidateConfig ccfg;
  ccfg.n_radial   = dp("candidate_n_radial", 8);
  ccfg.n_rings    = dp("candidate_n_rings", 3);
  ccfg.min_radius = static_cast<float>(dp("candidate_min_radius", 2.0));
  ccfg.max_radius = static_cast<float>(dp("candidate_max_radius", 8.0));
  ccfg.n_yaw      = dp("candidate_n_yaw", 4);
  ccfg.robot_z    = static_cast<float>(dp("candidate_robot_z", 0.3));
  ccfg.occ_thresh = static_cast<float>(dp("candidate_occ_thresh", 0.7));
  ccfg.ground_z   = static_cast<float>(dp("candidate_ground_z", 0.15));
  ccfg.enable_polar = dp("candidate_enable_polar", true);
  // Region of interest. Defaults bound the robot to a 30x30 m square
  // centred on the world origin. Must match the dscovox planning_map
  // size + origin so the global planner is constrained to the same area.
  ccfg.roi_min_x  = static_cast<float>(dp("roi_min_x", -15.0));
  ccfg.roi_max_x  = static_cast<float>(dp("roi_max_x",  15.0));
  ccfg.roi_min_y  = static_cast<float>(dp("roi_min_y", -15.0));
  ccfg.roi_max_y  = static_cast<float>(dp("roi_max_y",  15.0));
  // Rotated / offset ROI. The four bounds above are measured in the ROI frame:
  // the map frame yawed by roi_yaw_deg about map (roi_origin_x, roi_origin_y).
  // Defaults (0, 0, 0) make the ROI frame the map frame — the legacy
  // axis-aligned box, bit for bit.
  ccfg.roi_yaw      = static_cast<float>(dp("roi_yaw_deg", 0.0) * M_PI / 180.0);
  ccfg.roi_origin_x = static_cast<float>(dp("roi_origin_x", 0.0));
  ccfg.roi_origin_y = static_cast<float>(dp("roi_origin_y", 0.0));

  // Vertical ROI band. In dscovox mode this is the z-slab the fused map is
  // clipped to on ingest, and it bounds the FOV raycast, frontier
  // extraction, and map-stats volume. Keep it to the robot-relevant band so
  // the spurious vertical LiDAR smear above the robot isn't scored as
  // explorable space; FOV rays leaving the band are clipped (treated as
  // empty — no info gain, no occlusion).
  roi_min_z_ = static_cast<float>(dp("roi_min_z", -0.5));
  roi_max_z_ = static_cast<float>(dp("roi_max_z",  2.0));

  // Terrain-relative (3D) mode — see the member doc. Off by default: flat
  // mode is bit-for-bit the legacy behaviour.
  terrain_relative_z_ = dp("terrain_relative_z", false);
  ccfg.terrain_relative    = terrain_relative_z_;
  ccfg.z_clearance         = static_cast<float>(dp("candidate_z_clearance", 0.5));
  ccfg.ground_search_below = static_cast<float>(dp("ground_search_below_m", 4.0));
  ccfg.ground_search_above = static_cast<float>(dp("ground_search_above_m", 1.0));
  ccfg.ground_stack_max_m  = static_cast<float>(dp("ground_stack_max_m", 0.6));
  flatten_goal_z_          = dp("flatten_goal_z", false);
  // Until the first ingest the effective band equals the configured one
  // (flat mode keeps it that way permanently).
  eff_roi_min_z_ = roi_min_z_;
  eff_roi_max_z_ = roi_max_z_;
  // Candidate z clamp: same band the map is ingested over, so a terrain-snapped
  // candidate can't sit in space the map holds nothing for. doPlan re-points it
  // at the effective band each tick in terrain mode, exactly as it does the FOV
  // ray clip.
  ccfg.roi_min_z  = eff_roi_min_z_;
  ccfg.roi_max_z  = eff_roi_max_z_;

  // The band-floor invariant the yaml documents: ground search must stay inside
  // the ingested slab from anywhere the robot can sit before loadLatestMap()
  // re-bands. Violated, groundZAt returns NaN on a downslope and every
  // terrain-mode consumer degrades — silently, since NaN reads as "no ground
  // here" and not as "the band is misconfigured". Check it at startup rather
  // than leaving it to a comment.
  if (terrain_relative_z_) {
    const float hyst =
        std::clamp(0.25f * 0.5f * (roi_max_z_ - roi_min_z_), 0.5f, 2.0f);
    const float need_below = ccfg.ground_search_below + hyst;
    const float need_above = ccfg.ground_search_above + hyst;
    if (-roi_min_z_ < need_below || roi_max_z_ < need_above) {
      RCLCPP_WARN(get_logger(),
          "terrain_relative_z: ROI z band [%.2f, %.2f] is too tight for the "
          "ground search window (below %.2f / above %.2f) plus the re-band "
          "hysteresis %.3f — needs roi_min_z <= %.3f and roi_max_z >= %.3f. "
          "Ground search will reach outside the ingested slab on slopes, "
          "groundZAt returns NaN, and vantages get rejected for want of a "
          "ground height.",
          roi_min_z_, roi_max_z_, ccfg.ground_search_below,
          ccfg.ground_search_above, hyst, -need_below, need_above);
    }
  }

  // Frontier clustering bin size (m). See member doc; previously hardcoded 5.0f.
  frontier_cluster_radius_m_ =
      static_cast<float>(dp("frontier_cluster_radius_m", 5.0));
  // Frontier search band: insets from the effective ROI band, so in terrain
  // mode it is a flat slab at the band reference, not a height above the
  // ground. Only ever narrows: a frontier outside the ingested band would
  // reference voxels map_cache_ never loaded.
  const double f_lo_off = dp("frontier_z_lo_offset_m", 0.0);
  const double f_hi_off = dp("frontier_z_hi_offset_m", 0.0);
  frontier_z_lo_off_ = static_cast<float>(std::max(0.0, f_lo_off));
  frontier_z_hi_off_ = static_cast<float>(std::max(0.0, f_hi_off));
  frontier_band_set_ = (frontier_z_lo_off_ > 0.0f || frontier_z_hi_off_ > 0.0f);
  if (frontier_band_set_) {
    RCLCPP_INFO(get_logger(),
        "Frontier search band inset by %.2f m from the ROI floor and %.2f m "
        "from its ceiling (ROI z [%.2f, %.2f]).",
        frontier_z_lo_off_, frontier_z_hi_off_, roi_min_z_, roi_max_z_);
  }

  // FOV evaluation
  FovConfig fcfg;
  fcfg.hfov      = static_cast<float>(dp("fov_hfov", 1.047));
  fcfg.vfov      = static_cast<float>(dp("fov_vfov", 0.785));
  fcfg.min_range = static_cast<float>(dp("fov_min_range", 0.3));
  fcfg.max_range = static_cast<float>(dp("fov_max_range", 10.0));
  fcfg.h_rays    = dp("fov_h_rays", 16);
  fcfg.v_rays    = dp("fov_v_rays", 12);
  fcfg.occ_stop  = static_cast<float>(dp("fov_occ_stop", 0.7));
  fcfg.roi_min_x = ccfg.roi_min_x;
  fcfg.roi_max_x = ccfg.roi_max_x;
  fcfg.roi_min_y = ccfg.roi_min_y;
  fcfg.roi_max_y = ccfg.roi_max_y;
  fcfg.roi_yaw      = ccfg.roi_yaw;
  fcfg.roi_origin_x = ccfg.roi_origin_x;
  fcfg.roi_origin_y = ccfg.roi_origin_y;
  fcfg.roi_min_z = roi_min_z_;
  fcfg.roi_max_z = roi_max_z_;

  // 0 = auto -> candidate_max_radius + 2 m slack at flood time.
  cost_grid_radius_cap_m_ = dp("cost_grid_radius_cap_m", 0.0);

  // Planning-map path cost + goal placement (all inert at their defaults, and
  // without use_planning_map). See CostModel and CandidateSnapper.
  //   planning_map_obstacle_threshold: cells >= this are obstacles.
  //   planning_map_trav_weight: step cost x (1 + w * value / 100) on passable
  //     cells, so the Dijkstra path cost prefers smooth ground over rough.
  //   planning_map_unknown_value: the value an unseen (-1) cell is weighted
  //     as under trav_weight (0 = as cheap as open ground).
  //   planning_map_clearance_m / _penalty: passable cells this close to an
  //     obstacle are a clearance zone — never a goal, and their step cost is
  //     multiplied by the penalty.
  //   candidate_snap_radius_m: candidates on an obstacle, in the clearance
  //     zone or unreachable move to the nearest good cell within this radius
  //     before scoring (0 = reject them as before).
  //   planning_map_robot_clear_m: blocked cells this close to the robot do
  //     not wall in its path search (its own body seen by the LiDAR).
  //   planning_map_abort_clearance_m: a goal being driven to is dropped once
  //     an obstacle is mapped this close to it. Capped at the clearance zone,
  //     and best kept under it: a goal picked at the zone's edge would
  //     otherwise drop the moment one more cell beside it is mapped.
  {
    const int thr = dp("planning_map_obstacle_threshold", 50);
    plan_map_obstacle_threshold_ =
        static_cast<int8_t>(std::clamp(thr, 1, 101));
    if (thr != plan_map_obstacle_threshold_) {
      RCLCPP_WARN(get_logger(),
          "planning_map_obstacle_threshold=%d out of [1, 101]; using %d.",
          thr, plan_map_obstacle_threshold_);
    }
    cost_model_.trav_weight = static_cast<float>(
        std::max(0.0, dp("planning_map_trav_weight", 0.0)));
    cost_model_.unknown_value = static_cast<float>(
        std::clamp(dp("planning_map_unknown_value", 0.0), 0.0, 99.0));
    cost_model_.clearance_m = static_cast<float>(
        std::max(0.0, dp("planning_map_clearance_m", 0.0)));
    cost_model_.clearance_penalty = static_cast<float>(
        std::max(1.0, dp("planning_map_clearance_penalty", 1.0)));
    snapper_ = std::make_unique<CandidateSnapper>(static_cast<float>(
        std::max(0.0, dp("candidate_snap_radius_m", 0.0))));
    robot_clear_m_ = static_cast<float>(
        std::max(0.0, dp("planning_map_robot_clear_m", 0.0)));
    const double abort_m =
        std::max(0.0, dp("planning_map_abort_clearance_m", 0.0));
    abort_clearance_m_ =
        std::min(static_cast<float>(abort_m), cost_model_.clearance_m);
    if (static_cast<float>(abort_m) > cost_model_.clearance_m) {
      RCLCPP_WARN(get_logger(),
          "planning_map_abort_clearance_m=%.2f is above "
          "planning_map_clearance_m=%.2f, so goals would be dropped as soon as "
          "they were picked; using %.2f.",
          abort_m, static_cast<double>(cost_model_.clearance_m),
          static_cast<double>(abort_clearance_m_));
    }
  }

  // Trajectory-level scoring (path-integrated EIG ablation). When enabled,
  // info_gain for each candidate is the sum of score_fn evaluated at sampled
  // poses along the Dijkstra path, not just the endpoint. Evaluated locally via
  // FovEvaluator on map_cache_.
  trajectory_scoring_ = dp("trajectory_scoring", false);
  trajectory_sample_spacing_m_ = dp("trajectory_sample_spacing_m", 1.5);

  // Multi-robot coordination params. coord_claim_radius_m = 0 -> auto =
  // fov_max_range (Burgard et al. 2005 ties the discount kernel to sensor
  // range).
  coord_enabled_         = dp("coordination_enabled", false);
  coord_claim_radius_m_  = dp("coord_claim_radius_m", 0.0);
  coord_claim_ttl_sec_   = dp("coord_claim_ttl_sec", 5.0);
  coord_claim_grace_sec_ = dp("coord_claim_grace_sec", 10.0);
  coord_intent_topic_    = dp("coord_intent_topic",
                              std::string("/exploration/intents"));
  coord_heartbeat_hz_    = dp("coord_heartbeat_hz", 1.0);
  coord_vantage_claim_radius_m_ = dp("coord_vantage_claim_radius_m", 0.0);

  // Rendezvous. ON by default: return-home-and-wait on exploration
  // exhaustion. It only *activates* where it is meaningful — coordination on
  // (the barrier waits on peer claims) and a positive expected-peer count. In
  // single-robot / no-coordination runs (or a one-robot team) it silently
  // stays inert with no behaviour change, so a missing precondition is a plain
  // INFO, not a warning.
  rendezvous_enabled_        = dp("rendezvous_enabled", true);
  rendezvous_expected_peers_ = dp("rendezvous_expected_peers", 0);
  rendezvous_max_wait_sec_   = dp("rendezvous_max_wait_sec", 0.0);
  rendezvous_finish_at_home_ = dp("rendezvous_finish_at_home", true);
  rendezvous_silence_sec_    = dp("rendezvous_silence_sec", 30.0);
  return_nav_max_timeout_sec_ = dp("return_nav_max_timeout_sec", 600.0);
  if (rendezvous_enabled_ &&
      (!coord_enabled_ || rendezvous_expected_peers_ <= 0)) {
    RCLCPP_INFO(get_logger(),
        "Rendezvous inactive (coordination_enabled=%d, expected_peers=%d): "
        "running as plain exploration, finishing when goals are exhausted.",
        coord_enabled_, rendezvous_expected_peers_);
    rendezvous_enabled_ = false;
  }
  if (rendezvous_enabled_ && done_action_ == "shutdown") {
    RCLCPP_WARN(get_logger(),
        "Rendezvous is active but done_action='shutdown': the first robot to "
        "finish exits and stops beaconing, so a teammate that finishes later "
        "can wait at the barrier forever. Use done_action='idle' so finished "
        "robots stay countable.");
  }

  // Proximity stop (coordinated yield). ON by default and deliberately NOT
  // tied to coordination_enabled: the guard is inert until it actually tracks
  // a peer (intents from teammates, or the pose topics below), so single-robot
  // runs are bit-for-bit unaffected. Caveat: with coordination_enabled=false
  // the 1 Hz intent heartbeat is also off, so the guard NEEDS the pose topics
  // to see anything — the wiring below warns when that leaves it blind. See
  // the yaml section for the field rationale (documented panic line:
  // robot-robot < 1.5 m closing).
  proximity_stop_enabled_ = dp("proximity_stop_enabled", true);
  ProximityGuard::Config pcfg;
  pcfg.enabled        = proximity_stop_enabled_;
  pcfg.hold_dist_m    = static_cast<float>(dp("proximity_hold_dist_m", 5.0));
  pcfg.resume_dist_m  = static_cast<float>(dp("proximity_resume_dist_m", 6.0));
  pcfg.pose_stale_sec = static_cast<float>(dp("proximity_pose_stale_sec", 3.0));
  pcfg.peer_static_sec =
      static_cast<float>(dp("proximity_peer_static_sec", 10.0));
  pcfg.parked_keep_dist_m =
      static_cast<float>(dp("proximity_parked_keep_dist_m", 1.5));
  pcfg.peer_static_move_m =
      static_cast<float>(dp("proximity_peer_static_move_m", 0.3));
  pcfg.hold_release_stale_sec =
      static_cast<float>(dp("proximity_hold_release_stale_sec", 10.0));
  proximity_max_hold_sec_ = dp("proximity_max_hold_sec", 120.0);
  if (pcfg.resume_dist_m < pcfg.hold_dist_m) {
    RCLCPP_WARN(get_logger(),
        "proximity_resume_dist_m=%.2f < proximity_hold_dist_m=%.2f inverts "
        "the hysteresis band — raising resume to %.2f.",
        pcfg.resume_dist_m, pcfg.hold_dist_m, pcfg.hold_dist_m);
  }
  prox_guard_ = std::make_unique<ProximityGuard>(pcfg, robot_name_);

  // Exploitation. When enabled the planner ingests tree targets off
  // targets_topic and circles each at n_vantages occlusion-free vantage points
  // (default 3 => ~120 deg apart), dwelling exploit_dwell_sec at each. A target
  // is "successfully exploited" once min_vantages_required clear-LoS vantages
  // are dwelled. Standoff = trunk radius + vantage_standoff_m (clamped to the
  // FOV range). Disable to get pure exploration.
  exploitation_enabled_  = dp("exploitation_enabled", true);
  // Dedup by target id only by default (0 => no proximity merge). A positive
  // radius merges re-reports within it, but also collapses genuinely distinct
  // trunks that sit closer than the radius — only enable it when the producer
  // reuses ids unreliably (e.g. a detector with no tracker).
  target_dedup_radius_m_ = dp("target_dedup_radius_m", 0.0);
  int   n_vantages       = dp("n_vantages", 3);
  // C++ fallback 2-of-3: tolerate one occluded/unreachable angle and still call
  // a trunk "successfully exploited". shared_params.yaml ships 3, the full ring.
  min_vantages_required_ = dp("min_vantages_required", 2);
  double vantage_standoff_m   = dp("vantage_standoff_m", 2.0);
  double vantage_start_angle_deg = dp("vantage_start_angle_deg", 0.0);
  exploit_dwell_sec_     = dp("exploit_dwell_sec", 8.0);
  vantage_visited_tol_m_ = dp("vantage_visited_tol_m", 0.75);
  // Give-up timer: if an active target has no selectable vantage for this long
  // (e.g. its surroundings stay unmapped / unreachable), close it PARTIAL and
  // revert rather than blocking exploration forever. <=0 disables the timeout.
  exploit_target_timeout_sec_ = dp("exploit_target_timeout_sec", 300.0);
  // Vantage-ring rendezvous barrier. ON by default: the whole point of the ring
  // is overlapping simultaneous views of one trunk state, and without the
  // barrier the first robot to arrive burns its dwell alone while the peer is
  // still driving — on a 3/3 quota the early robot can close the target solo
  // and the peer arrives to dwell an angle nobody needs. Distinct from the
  // `rendezvous_*` params above, which are the comms-reconnection barrier at
  // the home pose; these two are the per-vantage capture barrier.
  exploit_dwell_sync_enabled_ = dp("exploit_dwell_sync_enabled", true);
  exploit_dwell_sync_max_wait_sec_ =
      dp("exploit_dwell_sync_max_wait_sec", 0.0);
  {
    const std::string role = dp("exploit_role", std::string("exploiter"));
    if (role == "helper") {
      exploit_helper_ = true;
    } else if (role != "exploiter") {
      RCLCPP_WARN(get_logger(),
          "exploit_role '%s' is not 'exploiter' or 'helper' -> exploiter.",
          role.c_str());
    }
  }
  helper_standoff_m_       = dp("helper_standoff_m", 7.5);
  helper_wait_timeout_sec_ = dp("helper_wait_timeout_sec", 180.0);
  exploit_after_exploration_ = dp("exploit_after_exploration", false);
  exploit_start_after_sec_   = dp("exploit_start_after_sec", 0.0);
  if (exploit_after_exploration_) {
    if (exploit_start_after_sec_ > 0.0) {
      RCLCPP_INFO(get_logger(),
          "exploit_after_exploration: targets wait until this robot and its "
          "teammates finish exploring, or %.0fs after the first planning "
          "step.", exploit_start_after_sec_);
    } else {
      RCLCPP_WARN(get_logger(),
          "exploit_after_exploration without a fallback "
          "(exploit_start_after_sec <= 0): targets wait until this robot and "
          "the teammates it can hear finish exploring, with no time limit.");
    }
  }
  if (exploit_helper_) {
    RCLCPP_INFO(get_logger(),
        "Exploitation role: HELPER (no vantage claims, no quota credit; "
        "station %.1f m from the bark, gives up after %.0fs without an "
        "exploiter).", helper_standoff_m_, helper_wait_timeout_sec_);
  }
  std::string targets_topic = dp("targets_topic",
                                 std::string("/exploration/targets"));
  // Fine-TSDF region relay (see the member comments). The default topic is
  // built ABSOLUTE from robot_name_, like every other cross-node topic here
  // (goal_pose, dscovox_node/*): the packaged launch files pass robot_name as
  // a parameter but do NOT namespace this node, so a relative default would
  // resolve to the global scope and silently never match the namespaced
  // scovox_node. An explicit param value is used verbatim.
  publish_refinement_regions_ = dp("publish_refinement_regions", true);
  fine_region_radius_m_       = dp("fine_region_radius_m", 0.5);
  std::string refinement_region_topic = dp(
      "refinement_region_topic", std::string(""));
  if (refinement_region_topic.empty()) {
    refinement_region_topic =
        "/" + robot_name_ + "/scovox_node/refinement_region";
  }

  // Validate the vantage counts: n_vantages must be >= 1, and
  // min_vantages_required must be in [1, n_vantages] or success is unreachable
  // and every target would close PARTIAL. Clamp + warn rather than silently
  // no-op while logging "Exploitation enabled".
  if (n_vantages < 1) {
    RCLCPP_WARN(get_logger(),
        "n_vantages=%d < 1 — clamping to 1 (exploitation would otherwise be a "
        "no-op).", n_vantages);
    n_vantages = 1;
  }
  if (min_vantages_required_ < 1) min_vantages_required_ = 1;
  if (min_vantages_required_ > n_vantages) {
    RCLCPP_WARN(get_logger(),
        "min_vantages_required=%d > n_vantages=%d — clamping to %d so success "
        "is attainable.", min_vantages_required_, n_vantages, n_vantages);
    min_vantages_required_ = n_vantages;
  }
  if (coord_enabled_ && n_vantages > 32) {
    RCLCPP_WARN(get_logger(),
        "n_vantages=%d > 32 — the team dwell-credit mask covers indices 0..31 "
        "only; higher angles are dwelled but their credit is not shared with "
        "peers.", n_vantages);
  }

  // Auto-resolve "0 means auto" knobs now that the source values are
  // declared. Cache them so the doPlan tick path doesn't re-query.
  if (cost_grid_radius_cap_m_ <= 0.0) {
    cost_grid_radius_cap_m_ = ccfg.max_radius + 2.0;
  }
  if (coord_claim_radius_m_ <= 0.0) {
    coord_claim_radius_m_ = fcfg.max_range;
  }
  // Per-vantage claim disc for exploit MinPos: defaults to the same tolerance
  // that counts a vantage "dwelled", so a claim reserves exactly one angle of
  // the ring rather than the whole tree.
  if (coord_vantage_claim_radius_m_ <= 0.0) {
    coord_vantage_claim_radius_m_ = vantage_visited_tol_m_;
  }

  // --- Components ---
  map_cache_ = std::make_unique<MapCache>(map_resolution_);
  candidate_gen_ = std::make_unique<CandidateGenerator>(ccfg);
  fov_eval_ = std::make_unique<FovEvaluator>(fcfg);
  // Fixed SCovox Beta EIG scorer — this node has no planner_type knob.
  score_fn_ = scoring::eig;
  logger_ = std::make_unique<MetricsLogger>(output_csv_);
  cost_grid_ = std::make_unique<CostGrid>();
  // Bound peer-advertised claim radii by our own exploration disc — the largest
  // claim this planner considers legitimate. Resolved above, so the auto
  // (= fov_max_range) case is already a concrete number here.
  coord_ = std::make_unique<Coordination>(
      coord_enabled_, robot_name_,
      static_cast<float>(coord_claim_radius_m_),
      static_cast<float>(coord_claim_grace_sec_));

  // Vantage planner. Geometry from the exploit params; sensor envelope + the
  // LoS occupancy threshold reuse the same FOV config as exploration so a
  // vantage frames the trunk within the modelled sensor.
  {
    VantageConfig vcfg;
    vcfg.n_vantages      = n_vantages;
    vcfg.standoff_m      = static_cast<float>(vantage_standoff_m);
    vcfg.start_angle_rad =
        static_cast<float>(vantage_start_angle_deg * M_PI / 180.0);
    vcfg.robot_z         = ccfg.robot_z;
    vcfg.fov_min_range   = fcfg.min_range;
    vcfg.fov_max_range   = fcfg.max_range;
    vcfg.occ_stop        = fcfg.occ_stop;
    vantage_planner_ = std::make_unique<VantagePlanner>(vcfg);

    // The LoS occlusion ray-march runs at the vantage sightline height
    // (vcfg.robot_z). map_cache_ is clipped to [roi_min_z_, roi_max_z_], so if
    // the sightline sits outside that band there are no voxels to hit and the
    // occlusion check silently passes everything. Warn if misconfigured.
    // Terrain mode: the band is robot-relative, so this absolute comparison is
    // meaningless — skip it. The vantage *ring geometry* is still flat-world
    // (one standoff circle, no slope-aware standoff or pitch), but the
    // sightline height is now snapped to the local ground by exploitZAt(), so
    // the LoS ray stays inside the ingested band and the occlusion test is
    // meaningful. See exploitZAt().
    if (exploitation_enabled_ && terrain_relative_z_) {
      RCLCPP_INFO(get_logger(),
          "Terrain mode + exploitation: vantage sightlines snap to local "
          "ground + %.2f m clearance. Ring geometry is still flat-world "
          "(single standoff circle, no slope-aware standoff).",
          static_cast<double>(ccfg.z_clearance));
    }
    if (exploitation_enabled_ && !terrain_relative_z_ &&
        (vcfg.robot_z < roi_min_z_ || vcfg.robot_z > roi_max_z_)) {
      RCLCPP_WARN(get_logger(),
          "Vantage sightline height candidate_robot_z=%.2f is outside the map "
          "z-band [%.2f, %.2f]; line-of-sight occlusion checks will see no "
          "voxels and pass trivially. Widen roi_min_z/roi_max_z or move "
          "candidate_robot_z into the band.",
          vcfg.robot_z, roi_min_z_, roi_max_z_);
    }
  }

  // --- ROS interfaces ---
  std::string goal_topic = dp("goal_topic",
      std::string("/" + robot_name_ + "/goal_pose"));
  // The same OccupancyGrid the global planner consumes. We use it to
  // reject candidate viewpoints whose cell is occupied/inflated/unknown
  // before publishing them as goals.
  std::string planning_map_topic = dp("planning_map_topic",
      std::string("/" + robot_name_ + "/dscovox_node/planning_map"));
  // Master switch for the 2D planning_map (default OFF). When false the planner
  // never subscribes to planning_map_topic and never consults a 2D map in
  // exploration or exploitation — straight-line costs, no obstacle/reachability
  // filtering. Set true (and point planning_map_topic at a publisher, e.g. the
  // scovox_node) to restore 2D free-cell + reachability filtering as a hard
  // startup precondition.
  use_planning_map_ = dp("use_planning_map", false);
  // How planning_map_topic is consumed:
  //   "direct"     — each message IS the planning map (a map covering the
  //                  whole ROI, e.g. dscovox's planning_map).
  //   "accumulate" — each message is a robot-centred rolling window (e.g.
  //                  traversability_mapping's /occupancy_map_local, or a nav2
  //                  rolling costmap). Windows are stitched into one grid over
  //                  the ROI bounding box + planning_map_accum_margin_m, at
  //                  planning_map_accum_resolution (coarsened to stay within
  //                  planning_map_accum_max_cells), re-snapshotted as the
  //                  planning map at most every planning_map_accum_refresh_sec
  //                  and republished on ~/traversability_map. Used raw, a
  //                  window makes every cell beyond ~10 m "off the map", i.e.
  //                  blocked, and every far frontier unreachable.
  const std::string plan_map_mode =
      dp("planning_map_mode", std::string("direct"));
  const double accum_res = dp("planning_map_accum_resolution", 0.2);
  const double accum_margin = dp("planning_map_accum_margin_m", 5.0);
  const int accum_max_cells = dp("planning_map_accum_max_cells", 4000000);
  plan_map_accum_refresh_sec_ = dp("planning_map_accum_refresh_sec", 1.0);
  if (plan_map_mode != "direct" && plan_map_mode != "accumulate") {
    RCLCPP_ERROR(get_logger(),
        "planning_map_mode='%s' is not 'direct' or 'accumulate'; using "
        "'direct'.", plan_map_mode.c_str());
  }
  const bool accumulate = use_planning_map_ && plan_map_mode == "accumulate";

  // Cache the ROI for the fused-map ingest clip (loadLatestMap()), the
  // coverage measures and inRoi().
  roi_xy_ = ccfg.roiXY();
  {
    const Roi2D bb = roi_xy_.mapAabb();
    RCLCPP_INFO(get_logger(),
        "ROI: [%.2f, %.2f] x [%.2f, %.2f] m in a frame yawed %.2f deg about "
        "map (%.2f, %.2f); map-frame extent x [%.2f, %.2f] y [%.2f, %.2f]",
        roi_xy_.min_x, roi_xy_.max_x, roi_xy_.min_y, roi_xy_.max_y,
        roi_xy_.yaw * 180.0 / M_PI, roi_xy_.origin_x, roi_xy_.origin_y,
        bb.min_x, bb.max_x, bb.min_y, bb.max_y);

    if (accumulate) {
      AccumulatorConfig acfg;
      const double margin = std::max(0.0, accum_margin);
      // An unconfigured ROI is +-1e9: fall back to a 400 x 400 m box about
      // the map origin rather than coarsening a planet-sized box into
      // kilometre cells.
      constexpr double kUnboundedRoi = 1e6;
      constexpr float kFallbackHalf = 200.0f;
      if (std::abs(bb.min_x) > kUnboundedRoi ||
          std::abs(bb.max_x) > kUnboundedRoi ||
          std::abs(bb.min_y) > kUnboundedRoi ||
          std::abs(bb.max_y) > kUnboundedRoi) {
        RCLCPP_WARN(get_logger(),
            "planning_map_mode=accumulate with an unbounded ROI: accumulating "
            "over [-%.0f, %.0f]^2 m about the map origin. Set candidate_roi_* "
            "to the area of operations.", kFallbackHalf, kFallbackHalf);
        acfg.min_x = -kFallbackHalf;
        acfg.max_x =  kFallbackHalf;
        acfg.min_y = -kFallbackHalf;
        acfg.max_y =  kFallbackHalf;
      } else {
        acfg.min_x = static_cast<float>(bb.min_x - margin);
        acfg.max_x = static_cast<float>(bb.max_x + margin);
        acfg.min_y = static_cast<float>(bb.min_y - margin);
        acfg.max_y = static_cast<float>(bb.max_y + margin);
      }
      acfg.resolution = static_cast<float>(accum_res > 0.0 ? accum_res : 0.2);
      acfg.max_cells = static_cast<size_t>(std::max(1, accum_max_cells));
      plan_map_accum_ = std::make_unique<TraversabilityAccumulator>(acfg);
      const double mb = plan_map_accum_->cellCount() / (1024.0 * 1024.0);
      RCLCPP_INFO(get_logger(),
          "planning_map accumulate: %dx%d cells at %.2f m over x [%.1f, %.1f] "
          "y [%.1f, %.1f] (grid %.1f MB; CostGrid ~%.0f MB, Dijkstra queue "
          "~%.0f MB transient per flood)",
          plan_map_accum_->width(), plan_map_accum_->height(),
          plan_map_accum_->resolution(), acfg.min_x,
          plan_map_accum_->originX() +
              plan_map_accum_->width() * plan_map_accum_->resolution(),
          acfg.min_y,
          plan_map_accum_->originY() +
              plan_map_accum_->height() * plan_map_accum_->resolution(),
          mb, 13.0 * mb, 24.0 * mb);
      if (plan_map_accum_->coarsened()) {
        if (plan_map_accum_->resolution() > 1.0f) {
          RCLCPP_ERROR(get_logger(),
              "planning_map accumulate: coarsened from %.2f m to %.2f m to "
              "stay within planning_map_accum_max_cells=%d — far too coarse "
              "to steer around bushes. Shrink the ROI or raise the cap.",
              acfg.resolution, plan_map_accum_->resolution(), accum_max_cells);
        } else {
          RCLCPP_WARN(get_logger(),
              "planning_map accumulate: coarsened from %.2f m to %.2f m to "
              "stay within planning_map_accum_max_cells=%d.",
              acfg.resolution, plan_map_accum_->resolution(), accum_max_cells);
        }
      }
    }
  }

  // The dscovox mapping node fuses every robot's voxels (multi-robot
  // consensus) and publishes the WHOLE fused map as a ScovoxMap topic. We
  // subscribe with the matching latched QoS (KeepLast(1) reliable +
  // transient_local) so the current map is delivered immediately on connect —
  // this replaces the old blocking GetRegion service call, and with it the
  // MultiThreadedExecutor + dedicated callback group that call required.
  // FOV raycasting, scoring and frontier extraction still run locally on the
  // ROI-clipped copy rebuilt into map_cache_ each PLAN tick.
  std::string dscovox_topic = dp("dscovox_topic", std::string(""));
  if (dscovox_topic.empty())
    dscovox_topic = "/" + robot_name_ + "/dscovox_node/scovox";
  scovox_map_sub_ = create_subscription<scovox_msgs::msg::ScovoxMap>(
      dscovox_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
      [this](scovox_msgs::msg::ScovoxMap::SharedPtr msg) {
        onScovoxMap(msg);
      });
  RCLCPP_INFO(get_logger(), "Subscribing to fused map (dscovox): %s",
      dscovox_topic.c_str());

  // Only subscribe when the planning_map is enabled. Leaving the subscription
  // uncreated guarantees latest_plan_map_ stays null for the whole run, so
  // every planning_map use site (all guarded on latest_plan_map_) takes its
  // map-less path — the planner cannot consult a 2D map even if one is being
  // published on the topic.
  if (use_planning_map_ && plan_map_accum_) {
    plan_map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        planning_map_topic,
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
        [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
          onPlanMapWindow(*msg);
        });
    accum_map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        "~/traversability_map",
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
  } else if (use_planning_map_) {
    plan_map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        planning_map_topic,
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
        [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
          // Consumed in map_frame_ without reframing, like the fused map.
          if (!msg->header.frame_id.empty() &&
              msg->header.frame_id != map_frame_) {
            RCLCPP_WARN_ONCE(get_logger(),
                "planning_map frame_id '%s' != planner map_frame '%s' — used "
                "without reframing, so free/occupied lookups are misplaced.",
                msg->header.frame_id.c_str(), map_frame_.c_str());
          }
          setPlanMap(msg);
        });
  }

  goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      goal_topic, 10);

  // nav2 watch. The planner drives nav2 through goal_pose, not as an action
  // client, so it reads nav2's view from the action's own topics: the status
  // array (SUCCEEDED / ABORTED / CANCELED), the feedback (distance remaining,
  // recoveries) and, on Jazzy, the result's error code via the get_result
  // service. An ABORT (no path, goal off the costmap, controller failure) is
  // otherwise invisible until the nav budget / no-progress watchdog fires —
  // and the keep-alive re-send restarts nav2 every goal_republish_sec, so its
  // giving up never sticks. nav2_abort_limit aborts in a row from the same
  // spot fail the goal, and so does one abort where nav2 already ran its
  // recoveries (nav2_abort_final_after_recovery); limit 0 = log only. ""
  // disables the whole watch.
  nav_status_action_ = dp("nav_status_action",
                          std::string("/" + robot_name_ + "/navigate_to_pose"));
  {
    const int lim = dp("nav2_abort_limit", 2);
    nav2_abort_limit_ = std::max(0, lim);
  }
  nav2_abort_final_after_recovery_ =
      dp("nav2_abort_final_after_recovery", true);
  if (!nav_status_action_.empty()) {
    using NavToPose = nav2_msgs::action::NavigateToPose;
    // rcl_action's status profile: KeepLast(1), reliable, transient_local.
    nav_status_sub_ = create_subscription<action_msgs::msg::GoalStatusArray>(
        nav_status_action_ + "/_action/status",
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
        [this](action_msgs::msg::GoalStatusArray::SharedPtr msg) {
          onNavStatus(msg);
        });
    // bt_navigator publishes feedback every BT tick (~100 Hz). Best effort,
    // depth 1: only the latest matters, and a dropped one costs nothing (the
    // recovery count is cumulative per goal).
    nav_feedback_sub_ = create_subscription<NavToPose::Impl::FeedbackMessage>(
        nav_status_action_ + "/_action/feedback",
        rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
        [this](NavToPose::Impl::FeedbackMessage::SharedPtr msg) {
          onNavFeedback(msg);
        });
    if (kNavResultHasErrorCode) {
      nav_result_client_ = create_client<NavToPose::Impl::GetResultService>(
          nav_status_action_ + "/_action/get_result");
    }
    const std::string on_abort = nav2_abort_limit_ > 0
        ? "a goal fails after " + std::to_string(nav2_abort_limit_) +
              " nav2 aborts in a row" +
              (nav2_abort_final_after_recovery_
                   ? ", or after 1 where nav2 already ran its recoveries"
                   : "")
        : std::string("aborts are logged only (nav2_abort_limit 0)");
    RCLCPP_INFO(get_logger(), "Watching nav2 on %s (status, feedback%s); %s.",
        nav_status_action_.c_str(),
        kNavResultHasErrorCode ? ", abort error codes" : "", on_abort.c_str());
  }

  viz_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "~/candidates", 10);

  // --- Intent pub/sub (always wired; payload only consumed when
  //     coord_->enabled() is true). Reliable + KeepLast(8) so a single missed
  //     broadcast doesn't drop a peer claim, but the queue stays bounded.
  //     Self-broadcasts are filtered by Coordination::onIntent.
  {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(8)).reliable();
    intent_pub_ = create_publisher<explo_planner_msgs::msg::RobotIntent>(
        coord_intent_topic_, qos);
    intent_sub_ = create_subscription<explo_planner_msgs::msg::RobotIntent>(
        coord_intent_topic_, qos,
        [this](explo_planner_msgs::msg::RobotIntent::SharedPtr msg) {
          if (coord_) coord_->onIntent(*msg, this->now());
          // exploit_after_exploration's team gate: each teammate's latest
          // exploration status (see targetsHeldForExploration).
          if (coord_ && coord_->enabled() && msg->robot_id != robot_name_) {
            // TTL clamped as Coordination does, so a bogus advertised TTL
            // cannot keep a silent teammate "live" for ever.
            const double rx = this->now().seconds();
            const float ttl = std::isfinite(msg->ttl_sec)
                ? std::clamp(msg->ttl_sec, 0.0f, Coordination::kMaxClaimTtlSec)
                : 0.0f;
            peer_exploration_[msg->robot_id] = {
                msg->exploration_done, rx + static_cast<double>(ttl), rx};
          }
          // Proximity guard: the peer's advertised live pose (refreshed by
          // its 1 Hz heartbeat). Coarse but always available in multi-robot
          // runs; the dedicated pose topics below refine it when configured.
          if (prox_guard_ && msg->robot_id != robot_name_) {
            prox_guard_->onPeerPose(
                msg->robot_id,
                Eigen::Vector3f(static_cast<float>(msg->robot_pos.x),
                                static_cast<float>(msg->robot_pos.y),
                                static_cast<float>(msg->robot_pos.z)),
                this->now());
          }
          // Team quota: merge a peer's dwell credit into the local queue
          // immediately (not only on the next EXPLOIT_PLAN tick) so credit
          // broadcast just before the peer releases its claim can't be lost
          // to the claim TTL while this robot is mid-hop or mid-dwell.
          onPeerExploitIntent(*msg);
        });
  }

  // --- Proximity-stop wiring: peer localiser poses + the nav2 cancel client.
  if (proximity_stop_enabled_) {
    // "<robot_name>:<topic>" entries, e.g. "curt:/curt/pcl_pose". These are
    // the peers' localiser poses: already map-frame, ~10 Hz, and independent
    // of the peer's planner state — the intent heartbeat alone is 1 Hz and
    // goes silent in several states, which at 0.8 m/s closing speeds leaves
    // metre-scale pose lag. With nothing configured the guard runs on
    // intents alone (the sim launches, where no localiser runs).
    const auto entries =
        dp("proximity_peer_pose_topics", std::vector<std::string>{});
    for (const auto& e : entries) {
      const auto sep = e.find(':');
      if (sep == 0 || sep == std::string::npos || sep + 1 >= e.size()) {
        RCLCPP_WARN(get_logger(),
            "proximity_peer_pose_topics entry '%s' is not "
            "'<robot_name>:<topic>' — skipped.", e.c_str());
        continue;
      }
      const std::string peer  = e.substr(0, sep);
      const std::string topic = e.substr(sep + 1);
      if (peer == robot_name_) continue;  // own localiser: not a peer
      peer_pose_subs_.push_back(
          create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
              topic, rclcpp::QoS(rclcpp::KeepLast(5)).reliable(),
              [this, peer](
                  geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m) {
                // Consumed in map_frame_ without reframing, same convention
                // as the fused map and tree targets.
                if (!m->header.frame_id.empty() &&
                    m->header.frame_id != map_frame_) {
                  RCLCPP_WARN_ONCE(get_logger(),
                      "Peer pose for '%s' arrives in frame '%s' != map_frame "
                      "'%s' — used without reframing.",
                      peer.c_str(), m->header.frame_id.c_str(),
                      map_frame_.c_str());
                }
                ++peer_pose_msg_count_;
                prox_guard_->onPeerPose(
                    peer,
                    Eigen::Vector3f(
                        static_cast<float>(m->pose.pose.position.x),
                        static_cast<float>(m->pose.pose.position.y),
                        static_cast<float>(m->pose.pose.position.z)),
                    this->now());
              }));
      RCLCPP_INFO(get_logger(),
          "Proximity stop: tracking peer '%s' via %s", peer.c_str(),
          topic.c_str());
    }

    // NavigateToPose client used purely for async_cancel_all_goals() on hold
    // entry. bt_navigator turns every goal_pose into a NavigateToPose goal it
    // sends itself; cancel-all from this client cancels that goal too. Never
    // used to SEND goals — the goal_pose topic remains the only command path.
    proximity_nav_cancel_action_ =
        dp("proximity_nav_cancel_action", std::string(""));
    if (proximity_nav_cancel_action_.empty())
      proximity_nav_cancel_action_ = "/" + robot_name_ + "/navigate_to_pose";
    nav_cancel_client_ =
        rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
            this, proximity_nav_cancel_action_);
    RCLCPP_INFO(get_logger(),
        "Proximity stop enabled: hold < %.1f m, resume > %.1f m, cancel via "
        "'%s' (%zu peer pose topic(s); intents always feed the guard).",
        pcfg.hold_dist_m, pcfg.resume_dist_m,
        proximity_nav_cancel_action_.c_str(), peer_pose_subs_.size());

    // Misconfiguration is otherwise SILENT — the guard just never holds, and
    // in the field that is indistinguishable from working. Say what it is
    // actually running on.
    if (!coord_enabled_ && peer_pose_subs_.empty()) {
      RCLCPP_WARN(get_logger(),
          "Proximity stop is enabled but coordination_enabled=false and no "
          "proximity_peer_pose_topics are set: without the 1 Hz intent "
          "heartbeat the guard only hears peers at plan time — older than "
          "pose_stale_sec by the next hop, so it will NEVER hold. Wire the "
          "peer pose topics or enable coordination.");
    } else if (peer_pose_subs_.empty()) {
      RCLCPP_WARN(get_logger(),
          "Proximity stop: no peer pose topics configured — running on the "
          "1 Hz intent heartbeat alone (up to ~1.6 m of unseen closing "
          "between updates at 2x0.8 m/s). Expected in sim; on hardware set "
          "proximity_peer_pose_topics to the peers' localiser poses.");
    }

    // Latched so a field laptop's `ros2 topic echo` shows the CURRENT state
    // immediately, not only the next transition.
    prox_state_pub_ = create_publisher<std_msgs::msg::String>(
        "proximity_hold_state",
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    publishProxState("clear");
  }

  // --- Tree-target subscription. Latched (transient_local) + a deep history so
  //     a planner that joins after the scheduler has released several targets
  //     still receives all of them. Inert unless exploitation_enabled_.
  if (exploitation_enabled_) {
    auto tqos = rclcpp::QoS(rclcpp::KeepLast(50)).reliable().transient_local();
    target_sub_ = create_subscription<explo_planner_msgs::msg::TreeTarget>(
        targets_topic, tqos,
        [this](explo_planner_msgs::msg::TreeTarget::SharedPtr msg) {
          onTreeTarget(msg);
        });
    RCLCPP_INFO(get_logger(),
        "Exploitation enabled: subscribing to tree targets on %s "
        "(n_vantages=%d, min_required=%d, dwell=%.1fs)",
        targets_topic.c_str(), n_vantages, min_vantages_required_,
        exploit_dwell_sec_);
    if (publish_refinement_regions_) {
      // Latched (transient_local) both ends, mirroring the scovox_node
      // subscription: an ADD fires exactly once per target id (ingest dedup —
      // no retry path exists), so it must survive a DDS discovery race at
      // startup-with-backlog and a restarted scovox subscription. Replay is
      // safe: adds are keyed-replace and removes are idempotent, so a late
      // joiner converges to the correct region set.
      region_pub_ = create_publisher<scovox_msgs::msg::RefinementRegion>(
          refinement_region_topic,
          rclcpp::QoS(rclcpp::KeepLast(50)).reliable().transient_local());
      RCLCPP_INFO(get_logger(),
          "Relaying tree targets as fine refinement regions on %s (r=%.2fm).",
          region_pub_->get_topic_name(), fine_region_radius_m_);
    }
  }

  // --- State machine timer (10 Hz, sim time) ---
  tick_timer_ = rclcpp::create_timer(
      this, get_clock(), std::chrono::milliseconds(100),
      [this] { tick(); });

  // One-shot WALL timer: with use_sim_time and no /clock the tick timer above
  // never fires and the node sits silent — nothing else can report it.
  clock_check_timer_ = create_wall_timer(std::chrono::seconds(10), [this] {
    clock_check_timer_->cancel();
    bool sim = false;
    get_parameter("use_sim_time", sim);
    if (sim && this->now().nanoseconds() == 0) {
      RCLCPP_WARN(get_logger(),
          "use_sim_time=true but no /clock received after 10 s — the state "
          "machine runs on sim time and will NOT tick. Play the bag with "
          "--clock / start the sim, or set use_sim_time:=false on hardware.");
    }
  });

  // --- Coord heartbeat. Re-publishes the active claim while NAVIGATE-ing
  //     so peers don't lose it through TTL. Period = 1 / coord_heartbeat_hz.
  if (coord_enabled_ && coord_heartbeat_hz_ > 0.0) {
    auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / coord_heartbeat_hz_));
    heartbeat_timer_ = rclcpp::create_timer(
        this, get_clock(), period,
        [this] { heartbeatTick(); });
  }

  RCLCPP_INFO(get_logger(),
      "EIG exploration planner ready: max_steps=%d "
      "frame=%s base=%s planning_map=%s goal=%s",
      max_steps_, map_frame_.c_str(), base_frame_.c_str(),
      use_planning_map_ ? planning_map_topic.c_str() : "(disabled)",
      goal_topic.c_str());
  RCLCPP_INFO(get_logger(), "Metrics CSV: %s", output_csv_.c_str());
  // use_planning_map defaults off for sim and bag replays, so a robot launched
  // without the hardware overlay drives to goals nothing has checked. The
  // 2026-10-16 and 2026-10-23 field runs both did; the second put goals
  // against trees and into a hill. Wall-clock time is the hardware tell.
  {
    bool sim = false;
    get_parameter("use_sim_time", sim);
    if (!sim && !use_planning_map_) {
      RCLCPP_ERROR(get_logger(),
          "use_planning_map is false on a wall-clock (hardware) run: goals get "
          "NO obstacle, clearance or reachability check and can land in "
          "bushes, against trunks or on slopes the robot cannot climb. On a "
          "robot, launch with params_file:=<explo_planner "
          "share>/config/exploration_real_robot.yaml and run "
          "traversability_mapping.");
    }
  }
  if (use_planning_map_) {
    RCLCPP_INFO(get_logger(),
        "planning_map: mode=%s obstacle>=%d trav_weight=%.2f unknown=%.0f "
        "clearance=%.2f m (x%.1f) abort_clearance=%.2f m snap_radius=%.2f m "
        "robot_clear=%.2f m flood_cap=%.1f m",
        plan_map_accum_ ? "accumulate" : "direct",
        static_cast<int>(plan_map_obstacle_threshold_),
        cost_model_.trav_weight, cost_model_.unknown_value,
        cost_model_.clearance_m,
        cost_model_.clearance_penalty, abort_clearance_m_, snapper_->radius(),
        robot_clear_m_, cost_grid_radius_cap_m_);
  }
  if (terrain_relative_z_) {
    RCLCPP_INFO(get_logger(),
        "Terrain-relative z ON: map z-band [%+.1f, %+.1f] m about the robot, "
        "candidates at ground + %.2f m (ground search -%.1f/+%.1f m, stack "
        "cap %.2f m), goal z %s.",
        static_cast<double>(roi_min_z_), static_cast<double>(roi_max_z_),
        static_cast<double>(ccfg.z_clearance),
        static_cast<double>(ccfg.ground_search_below),
        static_cast<double>(ccfg.ground_search_above),
        static_cast<double>(ccfg.ground_stack_max_m),
        flatten_goal_z_ ? "flattened to 0 (strict-2D nav)" : "3D (nav2 ignores z)");
  }
}

// ==================================================================
// Map ingest — fused ScovoxMap topic
// ==================================================================

void ExploPlannerNode::onScovoxMap(
    const scovox_msgs::msg::ScovoxMap::SharedPtr& msg) {
  // One-time guard: the fused voxels are consumed in their raw frame (no TF
  // applied), so a dscovox map published in a frame other than the planner's
  // map_frame_ would be silently misplaced. Warn once on mismatch.
  if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_) {
    RCLCPP_WARN_ONCE(get_logger(),
        "Fused map frame_id '%s' != planner map_frame '%s' — voxels are used "
        "without reframing and would be misplaced.",
        msg->header.frame_id.c_str(), map_frame_.c_str());
  }
  // Diagnostics: a header stamp far from our clock means the mapper and the
  // planner disagree on time (use_sim_time on one side only, a bag clock, or
  // unsynced hosts) — every stamp-based check downstream is then meaningless.
  const auto now = this->now();
  const rclcpp::Time stamp(msg->header.stamp, RCL_ROS_TIME);
  if (stamp.nanoseconds() != 0 && std::abs((now - stamp).seconds()) > 10.0) {
    RCLCPP_WARN_ONCE(get_logger(),
        "Fused map header stamp differs from this node's clock by %.1f s — "
        "clock mismatch between mapper and planner (use_sim_time set on only "
        "one side, bag clock, or unsynced hosts).", (now - stamp).seconds());
  }
  last_map_rx_time_ = now;
  pos_at_last_map_  = latest_pos_;
  map_rx_pos_valid_ = have_pose_;
  // Cache only. The grid is rebuilt from this (ROI-clipped) in loadLatestMap(),
  // mirroring the old per-cycle GetRegion fetch and avoiding a full grid rebuild
  // on every incoming message while the robot is NAVIGATE-ing.
  latest_scovox_map_ = msg;
}

bool ExploPlannerNode::loadLatestMap() {
  if (!latest_scovox_map_) return false;
  // Terrain mode: the ingest z-band follows the robot. Re-banding forces a
  // grid rebuild even for the same map message, but only after meaningful
  // vertical travel — the hysteresis keeps the 10 Hz PLAN retry ticks from
  // rebuilding a large grid every tick while the robot idles.
  bool reband = false;
  float band_lo = roi_min_z_, band_hi = roi_max_z_;
  if (terrain_relative_z_) {
    const float ref_z = have_pose_ ? latest_pos_.z() : 0.0f;
    // 1/4 of the band half-width, clamped to [0.5, 2] m: tight bands re-band
    // sooner, wide bands tolerate more drift before paying a rebuild.
    const float hysteresis = std::clamp(
        0.25f * 0.5f * (roi_max_z_ - roi_min_z_), 0.5f, 2.0f);
    const float drift = std::isfinite(ingest_ref_z_)
        ? std::abs(ref_z - ingest_ref_z_)
        : std::numeric_limits<float>::infinity();
    const float band_ref = (drift > hysteresis) ? ref_z : ingest_ref_z_;
    reband = (drift > hysteresis);
    band_lo = band_ref + roi_min_z_;
    band_hi = band_ref + roi_max_z_;
  }
  // Rebuild when a new message has arrived since the last ingest (onScovoxMap
  // just swaps the cached pointer, so pointer identity == unchanged snapshot)
  // or when terrain mode moved the band; otherwise repeated PLAN /
  // WAIT_FOR_MAP ticks reuse the existing grid instead of reallocating it.
  if (latest_scovox_map_ != ingested_scovox_map_ || reband) {
    // The topic carries the whole fused map; clipping here keeps map_cache_
    // bounded to the ROI as the old per-region GetRegion service did, so frontier
    // extraction and the doLogStep map stats (both walk the whole grid) stay
    // bounded. The [band_lo, band_hi] z-band defines one consistent
    // observation volume that is also what FovEvaluator clips rays to
    // (doPlan re-syncs the evaluator from eff_roi_*_z_ each tick).
    if (!map_cache_->updateFromScovoxMap(
            *latest_scovox_map_, roi_xy_, band_lo, band_hi)) {
      // Unusable resolution on the wire (see MapCache::updateFromScovoxMap).
      // The previous grid is intact, so keep planning on it; do NOT latch
      // ingested_scovox_map_, so a later good publish still triggers a rebuild.
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Fused map rejected: msg.resolution=%.6g is not a usable voxel size. "
          "Keeping the previous grid (%zu voxels). Check the scovox/dscovox "
          "publisher.",
          latest_scovox_map_->resolution, map_cache_->voxelCount());
      return map_cache_->voxelCount() > 0;
    }
    // Both pointers own their message, so neither address can be reused here.
    if (ingested_scovox_map_ != latest_scovox_map_) ++ingested_scovox_gen_;
    ingested_scovox_map_ = latest_scovox_map_;
    eff_roi_min_z_ = band_lo;
    eff_roi_max_z_ = band_hi;
    if (terrain_relative_z_)
      ingest_ref_z_ = band_lo - roi_min_z_;
    // have_map_ gates the WAIT_FOR_MAP -> PLAN transition; set it from the
    // post-clip count (matching the old service, which returned only in-ROI
    // voxels). Monotonic: once set it stays true.
    if (map_cache_->voxelCount() > 0) have_map_ = true;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
        "Loaded fused map into local map_cache_: %zu voxels in ROI (%zu in msg)",
        map_cache_->voxelCount(), latest_scovox_map_->voxels.size());
  }
  // Report whether there is actually in-ROI data to plan on. An empty ROI clip
  // (message received, but nothing inside the ROI band) returns false so doPlan
  // stays in PLAN and retries instead of scoring an all-prior, degenerate map.
  return map_cache_->voxelCount() > 0;
}

// ==================================================================
// Trajectory-level scoring (path-integrated EIG)
// ==================================================================

bool ExploPlannerNode::scoreTrajectory(
    std::vector<CandidateViewpoint>& candidates) {
  const float spacing =
      static_cast<float>(trajectory_sample_spacing_m_);

  // Build trajectory samples for all candidates. Each sample remembers
  // which parent candidate it belongs to.
  struct TrajSample {
    CandidateViewpoint vp;
    size_t parent_idx;
  };
  std::vector<TrajSample> samples;
  samples.reserve(candidates.size() * 8);

  for (size_t ci = 0; ci < candidates.size(); ++ci) {
    auto path = cost_grid_->extractPath(candidates[ci].position);
    if (path.size() < 2) {
      candidates[ci].score = 0.0f;  // unreachable → −∞ utility later
      continue;
    }

    float accum = 0.0f;
    for (size_t j = 1; j < path.size(); ++j) {
      float dx = path[j].x() - path[j - 1].x();
      float dy = path[j].y() - path[j - 1].y();
      accum += std::sqrt(dx * dx + dy * dy);

      bool at_end = (j == path.size() - 1);
      if (accum >= spacing || at_end) {
        CandidateViewpoint sample;
        sample.position = path[j];
        sample.position.z() = candidates[ci].position.z();

        if (at_end) {
          sample.yaw = candidates[ci].yaw;
        } else {
          float fdx = path[j + 1].x() - path[j].x();
          float fdy = path[j + 1].y() - path[j].y();
          sample.yaw = std::atan2(fdy, fdx);
        }

        samples.push_back({sample, ci});
        accum = 0.0f;
      }
    }
  }

  if (samples.empty()) return true;  // all candidates unreachable

  // Zero out scores — we'll accumulate from samples.
  for (auto& c : candidates) c.score = 0.0f;

  // Evaluate each trajectory sample on the local map_cache_.
  for (const auto& s : samples) {
    float sample_score =
        fov_eval_->evaluate(s.vp, *map_cache_, score_fn_).total_score;
    candidates[s.parent_idx].score += sample_score;
  }

  int traj_scored = 0;
  for (const auto& c : candidates) {
    if (c.score > 0.0f) ++traj_scored;
  }
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
      "Trajectory scoring (eig): %zu samples across %d/%zu candidates "
      "(spacing=%.1f m)",
      samples.size(), traj_scored, candidates.size(), spacing);

  return true;
}

// ==================================================================
// State machine
// ==================================================================

void ExploPlannerNode::tick() {
  updatePoseFromTF();
  trackDistance();
  checkDiagnostics();
  maybeWriteStatusRow();
  // Accumulate mode: publish a new planning-map snapshot when due. Before the
  // dispatch so WAIT_FOR_MAP sees the first one and every state plans on the
  // same map within a tick.
  refreshAccumulatedPlanMap();

  // A configured-but-silent peer pose topic (typo'd name, localiser down) is
  // indistinguishable from "peer far away" to the guard — keep saying so
  // until the first message lands.
  if (proximity_stop_enabled_ && !peer_pose_subs_.empty() &&
      peer_pose_msg_count_ == 0) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000,
        "Proximity stop: %zu peer pose topic(s) configured but nothing "
        "received on any of them yet — the guard cannot see those peers.",
        peer_pose_subs_.size());
  }

  // Coordinated proximity stop: while a nav goal is in flight, yield to a
  // higher-priority teammate moving nearby. Checked at the full 10 Hz tick
  // rate, before the state dispatch, so the hold pre-empts everything the
  // driving states would otherwise do this tick. The stationary states are
  // deliberately exempt — a dwelling/integrating/planning robot is already
  // still, and the moving peer's costmap treats it as an ordinary obstacle.
  if ((state_ == State::NAVIGATE || state_ == State::RETURN_NAV) &&
      checkProximityHold()) {
    return;
  }

  switch (state_) {
    case State::WAIT_FOR_MAP:
      // Once a fused map has been received on the topic, ingest it
      // (ROI-clipped) so have_map_ flips from the in-ROI voxel count. The map
      // arrives asynchronously via its subscription; this never blocks.
      if (!have_map_) {
        loadLatestMap();  // sets have_map_ when in-ROI voxels are present
      }
      // planning_map handling:
      //  - use_planning_map_ == true  -> hard precondition; wait for it.
      //  - use_planning_map_ == false -> not subscribed; start as soon as the
      //    fused map + pose are ready and run map-less (straight-line costs, no
      //    2D obstacle/reachability filtering, in both exploration and exploit).
      {
        const bool start = have_map_ && have_pose_ &&
                           (!use_planning_map_ || have_plan_map_);
        if (start) {
          if (use_planning_map_) {
            RCLCPP_INFO(get_logger(),
                "Map, planning_map and pose received. Starting exploration.");
          } else {
            RCLCPP_INFO(get_logger(),
                "Map and pose received; planning_map disabled "
                "(use_planning_map=false) — straight-line costs, no 2D "
                "obstacle/reachability filtering. Starting exploration.");
          }
          // Mission start point ("home"): the rendezvous target for both
          // reconnection and mission end. Recorded once, here — the team
          // launches within one comms bubble, so every robot back at its own
          // start pose is in radio range of every other by construction.
          home_position_ = latest_pos_;
          have_home_ = true;
          RCLCPP_INFO(get_logger(),
              "Rendezvous home recorded at (%.2f, %.2f).",
              home_position_.x(), home_position_.y());
          transitionTo(State::PLAN);
        } else {
          // Name the missing precondition so a stuck startup (wrong topic /
          // namespace / QoS, dead mapper, no TF) is diagnosable instead of a
          // silent indefinite wait.
          // Publisher counts + TF state make a namespace / frame mismatch
          // obvious (0 publishers = wrong topic; TF error = wrong frames).
          char plan_buf[320] = "disabled";
          if (plan_map_sub_ && plan_map_accum_) {
            std::snprintf(plan_buf, sizeof(plan_buf),
                "'%s' %zu publisher(s), accumulate: %zu windows integrated, "
                "%zu rejected (last: %s), %zu known cells",
                plan_map_sub_->get_topic_name(),
                plan_map_sub_->get_publisher_count(), plan_map_windows_ok_,
                plan_map_windows_rejected_, plan_map_last_reject_,
                plan_map_accum_->knownCells());
          } else if (plan_map_sub_) {
            std::snprintf(plan_buf, sizeof(plan_buf), "'%s' %zu publisher(s)",
                plan_map_sub_->get_topic_name(),
                plan_map_sub_->get_publisher_count());
          }
          const std::string map_str = mapStatusStr();
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
              "Waiting to start: map=%d pose=%d planning_map=%d (0 = not yet "
              "received; planning_map %s). Fused map: %s. planning_map: %s. "
              "TF %s -> %s: %s.",
              have_map_, have_pose_, have_plan_map_,
              use_planning_map_ ? "required" : "disabled", map_str.c_str(),
              plan_buf, map_frame_.c_str(), base_frame_.c_str(),
              have_pose_ ? "ok"
                         : (tf_last_error_.empty() ? "no lookup result yet"
                                                   : tf_last_error_.c_str()));
        }
      }
      break;

    case State::PLAN:
      doPlan();
      break;

    case State::NAVIGATE:
      doNavigate();
      break;

    case State::INTEGRATE:
      doIntegrate();
      break;

    case State::LOG_STEP:
      doLogStep();
      break;

    case State::EXPLOIT_PLAN:
      doExploitPlan();
      break;

    case State::EXPLOIT_DWELL:
      doExploitDwell();
      break;

    case State::RETURN_NAV:
      doReturnNav();
      break;

    case State::RETURN_SYNC:
      doReturnSync();
      break;

    case State::PROXIMITY_HOLD:
      doProximityHold();
      break;

    case State::DONE:
      // done_action == "idle": stay alive so targets released after
      // coverage-done still pull the planner into the exploit sub-loop
      // (field flow: the scheduler releases targets AT the coverage-done cue,
      // which would race a shutdown). Targets already waiting when
      // exploration ends are served before DONE (finishOrRendezvous), so this
      // path serves the ones released after it. When the queue empties the
      // exploit sub-loop reverts to
      // EXPLORE -> PLAN, whose coverage check immediately lands back in DONE
      // (streak already at threshold) unless the map regressed.
      if (done_action_ == "idle") {
        if (exploitation_enabled_ && target_queue_.hasPending()) {
          target_queue_.activate();
          phase_ = Phase::EXPLOIT;
          RCLCPP_INFO(get_logger(),
              "Target arrived while DONE-idle (%zu pending) -> EXPLOIT.",
              target_queue_.pendingCount());
          transitionTo(State::EXPLOIT_PLAN);
        } else {
          RCLCPP_INFO_ONCE(get_logger(),
              "Exploration finished; idling (done_action=idle). Planner "
              "stays up and will exploit any targets that arrive.");
        }
        break;
      }
      if (!shutdown_requested_) {
        shutdown_requested_ = true;
        // Disarm any fine-band regions whose target never reached DONE:
        // the step-budget checks and the rendezvous give-up land here
        // WITHOUT passing finishActiveTarget, and shutting down with their
        // regions live would leave scovox fine-integrating those trunks for
        // the rest of the run. The actual shutdown is deferred one tick so
        // DDS gets a cycle to flush the removes (a reliable publisher's
        // unsent history dies with the process).
        removeLiveRefinementRegions();
        RCLCPP_INFO(get_logger(),
            "Exploration finished. Shutting down planner node.");
        break;
      }
      rclcpp::shutdown();
      break;
  }
}

void ExploPlannerNode::transitionTo(State s) {
  state_ = s;
  state_enter_time_ = this->now();
  // The post-arrival rotation deadline is per-NAVIGATE-cycle and is armed
  // lazily on arrival at the XY goal; disarm it on every entry.
  if (s == State::NAVIGATE) {
    rotate_deadline_armed_ = false;
    // A real exploration hop is starting again: the finish-at-home retry
    // budget is per-exhaustion, not per-run.
    return_finish_attempts_ = 0;
    return_is_finish_ = false;
    // Exploring again (after a reconnection re-plan, or a map that regressed):
    // stop telling teammates this robot has finished exploring.
    if (phase_ == Phase::EXPLORE) exploration_done_ = false;
  }
  // DONE must stay discoverable: teammates count us at their rendezvous
  // barrier through this beacon (refreshed by the heartbeat, which fires in
  // DONE too). Without it the first finisher goes invisible one claim TTL
  // after finishing.
  if (s == State::DONE) publishPresenceIntent();
  // A goal that ended since the last row (the drive home, typically: its
  // ends go to RETURN_SYNC, not LOG_STEP) would otherwise never reach the
  // CSV. The "end" row carries it, and says why the run ended.
  if (s == State::DONE) writeStepRow();
  // The dwell-sync barrier is per-DWELL: its wait clock starts at entry (the
  // moment the robot is physically staged on the vantage) and neither latch may
  // survive into the next capture — a timed-out barrier would otherwise disable
  // the barrier for every remaining vantage of the run, and a started one would
  // skip the wait at the next vantage entirely.
  if (s == State::EXPLOIT_DWELL) {
    dwell_sync_wait_start_ = state_enter_time_;
    dwell_sync_timed_out_  = false;
    dwell_sync_started_    = false;
    // Declare this robot staged on the claim its teammates hold their barriers
    // against. This entry is the only point that can honestly say it: the dwell
    // is reached from NAVIGATE only after BOTH the XY-arrival gate and the
    // post-arrival yaw settle, so the platform is standing still on the vantage
    // it claimed — not merely inside a tolerance of it, and not parked on an
    // approach waypoint. Published on the spot instead of waiting for the next
    // ~1 Hz heartbeat, for the same reason as the post-dwell dwelled_mask
    // broadcast: a peer already parked on its own angle is re-anchoring its
    // dwell clock every tick until it hears this, so a second of stale staging
    // is a second shaved off the team's simultaneous-capture window.
    if (intent_pub_ && have_active_intent_) {
      current_intent_msg_.staged = true;
      current_intent_msg_.header.stamp = state_enter_time_;
      publishCurrentIntent();
    }
  }
}

// ==================================================================
// PLAN state
// ==================================================================

void ExploPlannerNode::doPlan() {
  // Step budget: never start a new exploration step past max_steps_. The
  // exploit sub-loop drains its queue past the budget (doLogStep does not
  // apply it to exploitation steps) and its empty-queue revert lands here;
  // without this it would sneak one stray exploration hop per drain.
  if (step_ >= max_steps_) {
    finishOrRendezvous("step-budget");
    return;
  }

  auto plan_start = this->now();

  failed_goals_.prune(plan_start.seconds(), failed_goal_ttl_sec_);
  visited_goals_.prune(plan_start.seconds(), visited_goal_ttl_sec_);
  if (coord_) coord_->prune(plan_start);
  if (explore_start_sec_ < 0.0) explore_start_sec_ = plan_start.seconds();

  // Exploitation takes priority over exploration: the moment a target is
  // waiting, activate it and hand off to the vantage sub-loop. With no targets
  // this is a single bool test and the exploration path below runs unchanged.
  // exploit_after_exploration holds them instead; DONE-idle serves them.
  if (exploitation_enabled_ && target_queue_.hasPending() &&
      !targetsHeldForExploration(/*log_hold=*/true)) {
    target_queue_.activate();
    phase_ = Phase::EXPLOIT;
    RCLCPP_INFO(get_logger(),
        "Target queued (%zu pending) -> switching to EXPLOIT.",
        target_queue_.pendingCount());
    transitionTo(State::EXPLOIT_PLAN);
    return;
  }
  phase_ = Phase::EXPLORE;

  // Rebuild the local map_cache_ from the latest fused map received on the
  // topic (ROI-clipped) so frontier extraction + FOV scoring below run on
  // fresh consensus data.
  if (!loadLatestMap()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "No usable fused map (%s); retrying next tick.",
        mapStatusStr().c_str());
    return;
  }

  // Coverage saturation check. Runs before candidate generation so we
  // can short-circuit out of PLAN entirely once the ROI is fully known.
  // Requires N consecutive low-unknown ticks to avoid premature DONE
  // from a momentary measurement gap.
  if (done_unknown_fraction_ > 0.0) {
    const char* cov_src = "";
    double unk = coverageUnknownFraction(&cov_src);
    if (unk >= 0.0 && unk < done_unknown_fraction_) {
      // Count distinct measurements, not PLAN ticks: a PLAN that rejects
      // every candidate retries next tick at the same step on the same map and
      // would re-count one measurement, reaching done_min_consecutive_steps in
      // a fraction of a second. A retry holds the streak instead.
      const uint64_t cov_gen = std::string(cov_src) == "planning_map"
          ? plan_map_gen_ : ingested_scovox_gen_;
      const bool retry = coverage_done_streak_ > 0 &&
                         last_streak_step_ == step_ &&
                         last_streak_src_ == cov_src &&
                         last_streak_gen_ == cov_gen;
      if (!retry) {
        ++coverage_done_streak_;
        last_streak_step_ = step_;
        last_streak_src_  = cov_src;
        last_streak_gen_  = cov_gen;
        RCLCPP_INFO(get_logger(),
            "Step %d: ROI unknown fraction %.3f < %.3f (source=%s, streak %d/%d)",
            step_, unk, done_unknown_fraction_, cov_src,
            coverage_done_streak_, done_min_consecutive_steps_);
      }
      if (coverage_done_streak_ >= done_min_consecutive_steps_) {
        RCLCPP_INFO(get_logger(),
            "Exploration complete: ROI saturated "
            "(unknown=%.3f, %d steps, %.2f m traveled).",
            unk, step_, cumulative_distance_);
        // With rendezvous on and a teammate still out of comms, return to the
        // start point and wait for the team instead of finishing (see below).
        finishOrRendezvous("coverage-saturated");
        return;
      }
    } else {
      coverage_done_streak_ = 0;
      last_streak_step_ = -1;
      last_streak_src_.clear();
      if (unk < 0.0) {
        // -1 = the selected source cannot measure: done_coverage_source
        // "planning_map" with no planning_map published, or a degenerate ROI
        // box. ("auto" falls back to the scovox column measure, which always
        // yields a value once the fused map is loaded, so it only lands here
        // on a bad ROI.) Surface it instead of silently relying on max_steps.
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
            "Coverage termination (done_unknown_fraction=%.3f) INACTIVE: "
            "source '%s' cannot measure the ROI unknown fraction (no "
            "planning_map / degenerate ROI); stopping only at max_steps=%d.",
            done_unknown_fraction_, cov_src, max_steps_);
      }
    }
  }

  auto robot_pos = latest_pos_;
  float robot_yaw = latest_yaw_;

  // Terrain mode: loadLatestMap() may have re-banded the map z-slab around
  // the robot; keep the FOV ray z-clip in lock-step so rays leaving the
  // ingested band are clipped, not scored against absent voxels. The candidate
  // z clamp rides the same band — a candidate above it would put its own FOV
  // origin outside the ingested volume, where every ray scores the maximal
  // Beta(1,1) prior.
  if (terrain_relative_z_) {
    fov_eval_->setRoiZ(eff_roi_min_z_, eff_roi_max_z_);
    candidate_gen_->setRoiZ(eff_roi_min_z_, eff_roi_max_z_);
  }

  // Generate candidates: a polar grid of viewpoints around the robot
  // (local EIG hops) PLUS frontier centroids anywhere in the ROI (long-
  // range targets for escaping local IG maxima). Flat mode passes a nullptr
  // map (3D occupancy check skipped; the 2D planning_map filter below
  // handles it); terrain mode passes map_cache_ so candidates snap to the
  // local ground + clearance (and get the 3D occupancy check at that
  // height). Frontiers are extracted locally from map_cache_ (the fused
  // grid pulled via the topic), over the effective (robot-relative in
  // terrain mode) z band.
  const MapCache* terrain_map =
      terrain_relative_z_ ? map_cache_.get() : nullptr;
  auto candidates =
      candidate_gen_->generate(robot_pos, robot_yaw, terrain_map);
  size_t n_radial = candidates.size();
  // Frontier search band: the effective ROI band, narrowed by
  // frontier_z_lo/hi_offset_m when set.
  float f_lo = eff_roi_min_z_, f_hi = eff_roi_max_z_;
  if (frontier_band_set_) {
    // Offsets ride the ROI band: in flat mode eff_roi_* are the absolute yaml
    // values and these are absolute heights; in terrain mode they follow the
    // band reference (a flat slab, see the param load).
    f_lo = std::max(f_lo, eff_roi_min_z_ + frontier_z_lo_off_);
    f_hi = std::min(f_hi, eff_roi_max_z_ - frontier_z_hi_off_);
    if (f_lo >= f_hi) {          // degenerate: fall back rather than find none
      f_lo = eff_roi_min_z_; f_hi = eff_roi_max_z_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000,
          "frontier_z_*_offset_m collapse the band to nothing — ignoring them "
          "for this tick and searching the full ROI band [%.2f, %.2f].",
          f_lo, f_hi);
    }
  }
  auto frontiers = map_cache_->findFrontierCentroids(
      f_lo, f_hi, frontier_cluster_radius_m_);
  candidate_gen_->addFrontierCandidates(candidates, frontiers, robot_pos,
                                        terrain_map);
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
      "Candidates: %zu radial + %zu frontier centroids = %zu total",
      n_radial, candidates.size() - n_radial, candidates.size());

  if (candidates.empty()) {
    // Throttled: PLAN retries at the tick rate. Robot outside the ROI or an
    // occupied/unmapped neighbourhood are the usual causes.
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "No valid candidates (robot (%.2f, %.2f) %s the ROI, %zu frontier "
        "centroids, polar %s). Retrying next tick.",
        robot_pos.x(), robot_pos.y(), inRoi(robot_pos) ? "inside" : "OUTSIDE",
        frontiers.size(),
        candidate_gen_->config().enable_polar ? "on" : "off");
    // Or the status rows would show the last PLAN's candidates.
    pending_n_candidates_ = pending_rejected_too_close_ = pending_rejected_map_ =
        pending_rejected_clearance_ = pending_rejected_blacklist_ =
        pending_rejected_by_minpos_ = pending_rejected_by_unreachable_ = 0;
    return;
  }

  // Build the bounded cost grid from the latched planning_map, then O(1)
  // per-candidate lookups. Both the layers and the flood are cached: a PLAN
  // that rejects every candidate retries at the full tick rate, and on an
  // accumulated ROI-sized map with a long flood cap each rebuild + flood is
  // O(ROI cells) — redo them only when the map changed (at most every
  // planning_map_accum_refresh_sec) or the robot moved.
  bool skip_reachability = false;
  int n_snapped = 0;
  int n_snap_nospot = 0;
  if (latest_plan_map_) {
    ensureCostGridBuilt();
    constexpr float kPlanFloodRefreshM = 0.25f;
    if (!plan_flood_valid_ ||
        (robot_pos - plan_flood_pos_).head<2>().norm() > kPlanFloodRefreshM) {
      cost_grid_->floodFrom(robot_pos,
                            static_cast<float>(cost_grid_radius_cap_m_),
                            robot_clear_m_);
      plan_flood_valid_ = true;
      plan_flood_pos_ = robot_pos;
      plan_flood_reached_ = cost_grid_->reachedCellCount();
      // cost_grid_ is shared with the exploitation planner, and this flood is
      // RADIUS-BOUNDED while that one is unbounded — invalidate its cache so
      // it does not reuse a truncated flood as if it were the full one.
      exploit_flood_valid_ = false;
    }
    size_t reached = plan_flood_reached_;
    // If the flood barely escaped the source (e.g. robot is surrounded
    // by inflated cells in a dense forest), the reachability filter would
    // reject every candidate. Fall back to no-reachability filtering for
    // this tick so the planner can still make progress.
    constexpr size_t kMinReachedForFilter = 10;
    if (reached < kMinReachedForFilter) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "CostGrid: flood reached only %zu cells (robot=%.2f,%.2f "
          "robotCost=%.2f map %dx%d origin=%.1f,%.1f). "
          "Skipping reachability filter this tick.",
          reached, robot_pos.x(), robot_pos.y(),
          cost_grid_->costTo(robot_pos),
          cost_grid_->dimsX(), cost_grid_->dimsY(),
          latest_plan_map_->info.origin.position.x,
          latest_plan_map_->info.origin.position.y);
      skip_reachability = true;
    }

    // Goal placement: a frontier centroid on an obstacle (a bush), inside
    // the clearance zone or in a pocket the flood cannot reach moves to the
    // nearest good cell within candidate_snap_radius_m, BEFORE scoring, so
    // the FOV gain is that of the viewpoint actually sent. Frontier
    // candidates may stand on unknown ground (they border unexplored space by
    // construction); anything else must be known free. Candidates with no
    // spot stay put and fall to the filters below.
    if (snapper_->radius() > 0.0f) {
      const auto in_roi = [this](float x, float y) {
        return roi_xy_.contains(x, y);
      };
      for (auto& c : candidates) {
        Eigen::Vector2f to;
        const auto out = snapper_->snap(*cost_grid_, c.position,
                                        /*allow_unknown=*/c.is_frontier,
                                        /*require_reachable=*/!skip_reachability,
                                        in_roi, to);
        if (out == CandidateSnapper::Outcome::kSnapped) {
          candidate_gen_->relocate(c, to.x(), to.y(), terrain_map);
          ++n_snapped;
        } else if (out == CandidateSnapper::Outcome::kNoSpot) {
          ++n_snap_nospot;
        }
      }
    }
  } else {
    // Best-effort mode: no planning_map this tick -> fall back to straight-line
    // distances and skip the reachability filter (there is no grid to flood).
    // The candidate free/occupied filter below is likewise skipped when absent.
    skip_reachability = true;
    // With use_planning_map off this is the configured mode, already stated
    // once at startup; warning every PLAN tick buried the real warnings.
    if (use_planning_map_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "No planning_map available — using straight-line distances and "
          "skipping reachability filtering this tick.");
    }
  }

  // Evaluate candidates -> populates per-candidate FOV info gain.
  //
  // trajectory_scoring (param, default false): when true, info_gain is the
  // sum of EIG scores at poses sampled along the Dijkstra path, not just the
  // endpoint. Otherwise endpoint scoring. Both run locally via FovEvaluator
  // on map_cache_ (the fused ROI grid in dscovox mode).
  {
    const bool use_traj = trajectory_scoring_
                          && cost_grid_ && !skip_reachability;
    if (use_traj) {
      if (!scoreTrajectory(candidates)) {
        RCLCPP_WARN(get_logger(),
            "Trajectory scoring failed, retrying next tick.");
        return;
      }
    } else {
      // Endpoint EIG scoring on the local map.
      fov_eval_->evaluateAll(candidates, *map_cache_, score_fn_);
    }
  }

  // SSMI-style denominator-normalised utility (Asgharivaskasi & Atanasov,
  // TRO 2023):
  //
  //   U(c) = info_gain(c) / (ε + path_cost(c))
  //
  // Information per unit distance — longer paths dilute their score.
  // ε (0.1 m) prevents division-by-zero for candidates at the robot's
  // feet and matches the SSMI reference implementation.
  //
  // Unreachable candidates (inf cost) get U = −∞ and sort to the bottom.
  constexpr float kCostEpsilon = 0.1f;

  std::vector<float> info_gain(candidates.size(), 0.0f);
  std::vector<float> path_cost(candidates.size(), 0.0f);
  float sum_info = 0.0f;
  float sum_cost_finite = 0.0f;
  int   n_cost_finite = 0;
  {
    // Single pass: collect raw info_gain + path_cost, accumulate the means,
    // and overwrite each candidate's score with the SSMI-style utility.
    // info_gain[i] is cached before the score is overwritten.
    for (size_t i = 0; i < candidates.size(); ++i) {
      info_gain[i] = candidates[i].score;  // from FovEvaluator
      float c;
      if (skip_reachability || !cost_grid_) {
        float dx = candidates[i].position.x() - robot_pos.x();
        float dy = candidates[i].position.y() - robot_pos.y();
        c = std::sqrt(dx * dx + dy * dy);
      } else {
        c = cost_grid_->costTo(candidates[i].position);
      }
      path_cost[i] = c;
      sum_info += info_gain[i];
      if (std::isfinite(c)) {
        sum_cost_finite += c;
        ++n_cost_finite;
        candidates[i].score = info_gain[i] / (kCostEpsilon + c);
      } else {
        // Unreachable (inf cost): U = -inf, sorts to the bottom.
        candidates[i].score = -std::numeric_limits<float>::infinity();
      }
    }
  }

  // A NaN utility sorts last but can still be selected when nothing else
  // passes, and says the map or scorer produced garbage — surface it.
  {
    const auto n_nan = std::count_if(candidates.begin(), candidates.end(),
        [](const CandidateViewpoint& c) { return std::isnan(c.score); });
    if (n_nan > 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
          "Step %d: %ld/%zu candidates have NaN utility (non-finite info gain "
          "or position) — check the fused map / terrain z for NaNs.",
          step_, static_cast<long>(n_nan), candidates.size());
    }
  }

  // Sort the selection order by utility descending. The cost-grid
  // reachability filter runs after the sort as one of the candidate filters
  // in the walk below.
  std::vector<size_t> order(candidates.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(),
      [&candidates](size_t a, size_t b) {
        // NaN-safe descending order. A bare `>` is undefined behaviour for
        // std::sort if any score is NaN (breaks strict-weak-ordering); sort
        // NaNs to the bottom so a degenerate score can never corrupt `order`.
        const float sa = candidates[a].score;
        const float sb = candidates[b].score;
        if (std::isnan(sa)) return false;
        if (std::isnan(sb)) return true;
        return sa > sb;
      });

  int rejected_map = 0;
  int rejected_clearance = 0;
  int rejected_blacklist = 0;
  int rejected_unreachable = 0;
  int rejected_minpos = 0;
  int rejected_too_close = 0;
  int rejected_under_hop = 0;  // the part of close= past goal_xy_tol_
  bool found = false;
  bool hop_relaxed = false;
  bool revisit = false;
  size_t selected_idx = 0;
  // Candidates the first walk rejected only for being near a recently reached
  // goal (everything before that check passed). The revisit fallback below.
  std::vector<size_t> visited_pool;
  // At most two walks, then the revisit fallback. When the minimum hop helped
  // reject everything, the second walk drops it: those candidates stay near a
  // robot that is not moving, so retrying with the hop could keep it in PLAN
  // until the map or a blacklist entry changes. The second walk still skips
  // candidates near a recently reached goal (at least kRelaxedRevisitRadiusM),
  // so it does not hand back the goal the robot just came from.
  for (int pass = 0; pass < 2 && !found; ++pass) {
    double min_hop = cand_min_goal_dist_;
    if (pass == 1) {
      if (rejected_under_hop == 0) break;  // the hop rejected nothing
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Step %d: all %zu candidates rejected with the %.1f m minimum hop "
          "(close=%d, %d of them past the arrival tolerance; map=%d clear=%d "
          "unreach=%d blk=%d minpos=%d). Relaxing it for this pick.",
          step_, candidates.size(), cand_min_goal_dist_, rejected_too_close,
          rejected_under_hop, rejected_map, rejected_clearance,
          rejected_unreachable, rejected_blacklist, rejected_minpos);
      hop_relaxed = true;
      min_hop = goal_xy_tol_;
      rejected_map = rejected_clearance = rejected_blacklist = 0;
      rejected_unreachable = rejected_minpos = 0;
      rejected_too_close = rejected_under_hop = 0;
    }
    for (size_t idx : order) {
      const auto& vp = candidates[idx];
      // 0. Skip candidates at the robot's feet — these are "already reached"
      //    by goal_xy_tolerance so they waste a step without any movement —
      //    and anything inside candidate_min_goal_dist_m (see the param load).
      {
        float dx = vp.position.x() - robot_pos.x();
        float dy = vp.position.y() - robot_pos.y();
        const HopGate gate = hopGate(dx * dx + dy * dy, goal_xy_tol_, min_hop);
        if (gate != HopGate::kPass) {
          ++rejected_too_close;
          if (gate == HopGate::kUnderHop) ++rejected_under_hop;
          continue;
        }
      }
      // 1. Single-cell free check on the planning_map. Frontier centroid
      //    candidates are exempt from the unknown-cell rejection because
      //    they naturally sit at the boundary where the 2D planning_map
      //    cell is still unknown (-1). They are still rejected if the cell
      //    is occupied/inflated (>= 50). Skipped entirely when no planning_map
      //    is available (best-effort mode) — there is nothing to check against.
      if (latest_plan_map_) {
        if (vp.is_frontier) {
          if (isCellOccupied(vp.position)) { ++rejected_map; continue; }
        } else {
          if (!isCellFree(vp.position)) { ++rejected_map; continue; }
        }
        // 1b. Not inside the clearance zone around an obstacle (on when
        //     planning_map_clearance_m > 0): a goal brushing a bush is one the
        //     navigator ends up pushing into. The snap above has already moved
        //     what it could out of the zone.
        if (cost_model_.clearance_m > 0.0f &&
            cost_grid_->inClearanceZone(vp.position)) {
          ++rejected_clearance;
          continue;
        }
      }
      // 2. Cost-grid reachability — catches free pockets sealed off by
      //    inflated obstacles. Skipped when the flood barely reached
      //    anything (robot trapped in inflation zone).
      if (!skip_reachability && cost_grid_ &&
          !cost_grid_->reachable(vp.position)) {
        ++rejected_unreachable;
        continue;
      }
      // 3. Failed-goal blacklist (existing) + recently-visited suppression.
      //    Both counted as `blk` in the per-step log: they reject for the same
      //    reason from the planner's point of view -- do not go back there yet.
      //    The relaxed walk keeps at least kRelaxedRevisitRadiusM of it.
      const double visited_r = pass == 1
          ? std::max(visited_goal_radius_m_, kRelaxedRevisitRadiusM)
          : visited_goal_radius_m_;
      if (visited_r > 0.0 && visited_goals_.isNear(vp.position, visited_r)) {
        ++rejected_blacklist;
        if (pass == 0) visited_pool.push_back(idx);
        continue;
      }
      if (failed_goals_.isNear(vp.position, failed_goal_radius_m_)) {
        ++rejected_blacklist;
        continue;
      }
      // 4. MinPos peer-claim check (only when coordination is enabled).
      // live_after: exploration contests LIVE claims only. Exploit claims are
      // retained past expiry by the grace window so the vantage contests stay
      // closed across delivery gaps, but out here a graced claim would keep a
      // frontier candidate yielded to a peer we have not heard from in 10+
      // seconds — exploration keeps the original TTL semantics.
      if (coord_ && coord_->enabled()) {
        const auto* peer = coord_->claimMatching(
            vp.position, static_cast<float>(coord_claim_radius_m_),
            &plan_start);
        if (peer && !coord_->selfWinsAgainst(robot_pos, vp.position,
                                              *peer, robot_name_)) {
          ++rejected_minpos;
          continue;
        }
      }
      current_goal_ = vp;
      selected_idx = idx;
      found = true;
      break;
    }
  }
  // Revisit fallback. When every candidate left is near a goal reached in the
  // last visited_goal_ttl_sec, go back to the area left longest ago instead of
  // idling until an entry expires: a tour of the old goals, not a back and
  // forth between the newest two. Only first-walk candidates, so the minimum
  // hop still holds. The failed-goal and peer-claim checks never ran on them.
  if (!found && !visited_pool.empty()) {
    std::vector<Eigen::Vector3f> pool_pos;
    pool_pos.reserve(visited_pool.size());
    for (size_t idx : visited_pool) pool_pos.push_back(candidates[idx].position);
    for (size_t k : leastRecentFirst(visited_goals_, pool_pos,
                                     visited_goal_radius_m_)) {
      const size_t idx = visited_pool[k];
      const auto& vp = candidates[idx];
      if (failed_goals_.isNear(vp.position, failed_goal_radius_m_)) continue;
      if (coord_ && coord_->enabled()) {
        const auto* peer = coord_->claimMatching(
            vp.position, static_cast<float>(coord_claim_radius_m_),
            &plan_start);
        if (peer && !coord_->selfWinsAgainst(robot_pos, vp.position,
                                              *peer, robot_name_)) {
          continue;
        }
      }
      current_goal_ = vp;
      selected_idx = idx;
      found = true;
      revisit = true;
      RCLCPP_WARN(get_logger(),
          "Step %d: every candidate is near a goal reached in the last %.0f s; "
          "going back to the area left longest ago, (%.2f, %.2f), last reached "
          "near there %.0f s ago.",
          step_, visited_goal_ttl_sec_, vp.position.x(), vp.position.y(),
          plan_start.seconds() -
              visited_goals_.newestTimeNear(vp.position,
                                            visited_goal_radius_m_));
      break;
    }
  }
  // Staged here as well as on success: a PLAN that rejects everything is what
  // the status rows then have to explain.
  pending_n_candidates_       = static_cast<int>(candidates.size());
  pending_rejected_too_close_ = rejected_too_close;
  pending_rejected_map_       = rejected_map;
  pending_rejected_clearance_ = rejected_clearance;
  pending_rejected_blacklist_ = rejected_blacklist;
  pending_rejected_by_minpos_      = rejected_minpos;
  pending_rejected_by_unreachable_ = rejected_unreachable;

  if (!found) {
    // Throttled: this retries at the tick rate (the counters say why).
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Step %d: all %zu candidates rejected (close=%d map=%d clear=%d "
        "unreach=%d blk=%d minpos=%d; snapped=%d nospot=%d). Retrying next "
        "tick.%s%s",
        step_, candidates.size(), rejected_too_close,
        rejected_map, rejected_clearance, rejected_unreachable,
        rejected_blacklist, rejected_minpos, n_snapped, n_snap_nospot,
        hop_relaxed ? " Minimum hop already relaxed; blk= includes goals near "
                      "ones reached in the last visited_goal_ttl_sec."
                    : "",
        visited_pool.empty() ? ""
            : " No revisit either: those are failed or claimed by a peer.");
    return;  // stay in PLAN, retry next tick
  }

  // Drain utility / coord diagnostics into pending_* fields for the
  // upcoming LOG_STEP. doLogStep() will copy these into StepMetrics.
  pending_mean_info_gain_ =
      candidates.empty()
          ? 0.0f
          : sum_info / static_cast<float>(candidates.size());
  pending_mean_path_cost_ =
      n_cost_finite > 0
          ? sum_cost_finite / static_cast<float>(n_cost_finite)
          : 0.0f;
  pending_selected_info_gain_ = info_gain[selected_idx];
  pending_selected_path_cost_ = path_cost[selected_idx];
  pending_selected_path_len_ = (skip_reachability || !cost_grid_)
      ? path_cost[selected_idx]
      : cost_grid_->pathLengthTo(current_goal_.position);
  pending_pick_fallback_ = revisit ? "revisit"
                         : hop_relaxed ? "hop-relaxed" : "";

  auto plan_end = this->now();
  float plan_ms = static_cast<float>(
      (plan_end - plan_start).nanoseconds() * 1e-6);
  pending_plan_ms_ = plan_ms;  // drained into StepMetrics by doLogStep

  RCLCPP_INFO(get_logger(),
      "Step %d: selected goal (%.2f, %.2f) yaw=%.2f U=%.3f "
      "info=%.2f cost=%.2f path=%.1fm [%zu cand, close=%d map=%d clear=%d "
      "unreach=%d blk=%d minpos=%d, snapped=%d nospot=%d, peers=%zu, %.1fms]%s",
      step_, current_goal_.position.x(), current_goal_.position.y(),
      current_goal_.yaw, current_goal_.score,
      pending_selected_info_gain_, pending_selected_path_cost_,
      pending_selected_path_len_,
      candidates.size(), rejected_too_close, rejected_map, rejected_clearance,
      rejected_unreachable, rejected_blacklist, rejected_minpos, n_snapped,
      n_snap_nospot, coord_ ? coord_->livePeerCount(plan_end) : 0u, plan_ms,
      revisit ? " REVISIT (counts are from the last walk)"
      : hop_relaxed ? " HOP RELAXED (counts are from the relaxed walk)" : "");

  publishGoal(current_goal_);
  publishCandidateViz(candidates);

  // Build & publish the multi-robot intent for this goal. Always
  // published (even single-robot) for diagnostic visibility; peers only
  // act on it when their own coord_->enabled() is true. EIG planner id = 0.
  if (intent_pub_ && coord_) {
    current_intent_msg_ = coord_->buildIntent(
        current_goal_, robot_pos, plan_end,
        static_cast<float>(coord_claim_ttl_sec_),
        static_cast<float>(coord_claim_radius_m_),
        /*planner_type_id (eig)=*/0u, map_frame_);
    publishCurrentIntent();
    have_active_intent_ = true;
  }

  transitionTo(State::NAVIGATE);

  // Initialise smart-timeout state for this NAVIGATE cycle. Budget the DRIVEN
  // distance, not the straight line: a goal 5 m away in a straight line that
  // needs a 15 m detour around an obstacle used to get a 5 m budget, time out,
  // and be blacklisted for being "unreachable" when it was merely far. Metres,
  // not the shaped path cost: a speed only converts metres to seconds, and
  // the cost's weighting of rough ground (up to ~4.5x) is a preference, not
  // extra distance. With no cost grid the length IS the straight line, so this
  // is a no-op in the default use_planning_map=false configuration.
  float dx = current_goal_.position.x() - robot_pos.x();
  float dy = current_goal_.position.y() - robot_pos.y();
  float dist = std::sqrt(dx * dx + dy * dy);
  if (std::isfinite(pending_selected_path_len_))
    dist = std::max(dist, pending_selected_path_len_);
  nav_budget_sec_ = navBudgetSec(dist, nav_speed_est_mps_, nav_safety_factor_,
                                 nav_min_timeout_sec_, nav_max_timeout_sec_);
  // The window starts at NAVIGATE entry; reuse the timestamp transitionTo()
  // just stamped rather than re-reading the clock.
  resetProgressWindow(state_enter_time_);
  startNavEpisode(dist);
  RCLCPP_DEBUG(get_logger(),
      "Step %d: nav budget %.1fs for %.2f m goal", step_,
      nav_budget_sec_, dist);
}

// Thin wrappers over the pure plan_map_query helpers: supply the latched
// planning_map + ROI and define the no-map behaviour. The grid math itself is
// tested in test_plan_map_query.

double ExploPlannerNode::unknownFractionInRoi() const {
  if (!latest_plan_map_) return -1.0;
  return explo_planner::unknownFractionInRoi(
      *latest_plan_map_, roi_xy_);
}

double ExploPlannerNode::coverageUnknownFraction(const char** source) const {
  const bool use_plan_map =
      done_coverage_source_ == "planning_map" ||
      (done_coverage_source_ == "auto" && latest_plan_map_ != nullptr);
  if (use_plan_map) {
    *source = "planning_map";
    return unknownFractionInRoi();
  }
  // scovox source: 2.5D column coverage of the ROI footprint, measured on the
  // fused 3D map already ingested (ROI + z-band clipped) into map_cache_ by
  // loadLatestMap() this tick. NB in flat mode the ingest band is the absolute
  // [roi_min_z, roi_max_z]: on terrain outside that band the cache stays empty
  // and this reads 1.0 (never done) — set a per-area z band or
  // terrain_relative_z when the ground leaves the default band.
  *source = "scovox";
  return map_cache_->unknownColumnFraction(roi_xy_);
}

bool ExploPlannerNode::isCellFree(const Eigen::Vector3f& pos) const {
  // No map: not free (matches the old kCellNoData -> v >= 0 failure).
  return latest_plan_map_ &&
         explo_planner::isCellFree(*latest_plan_map_, pos,
                                   plan_map_obstacle_threshold_);
}

bool ExploPlannerNode::isCellOccupied(const Eigen::Vector3f& pos) const {
  // No map: conservatively occupied (matches the old kCellNoData default).
  return !latest_plan_map_ ||
         explo_planner::isCellOccupied(*latest_plan_map_, pos,
                                       plan_map_obstacle_threshold_);
}

// ==================================================================
// Planning map — direct / accumulated, and the CostGrid cache
// ==================================================================

void ExploPlannerNode::setPlanMap(nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
  latest_plan_map_ = std::move(msg);
  have_plan_map_ = latest_plan_map_ != nullptr;
  ++plan_map_gen_;
}

void ExploPlannerNode::onPlanMapWindow(
    const nav_msgs::msg::OccupancyGrid& msg) {
  // The accumulator stitches in map_frame_; a window in another frame would
  // be written at the wrong place for good, so drop it (unlike direct mode,
  // where a misframed map is at least replaced by the next one).
  if (!msg.header.frame_id.empty() && msg.header.frame_id != map_frame_) {
    ++plan_map_windows_rejected_;
    plan_map_last_reject_ = "wrong frame";
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
        "planning_map window frame_id '%s' != map_frame '%s' — dropped (the "
        "accumulator does not reframe).",
        msg.header.frame_id.c_str(), map_frame_.c_str());
    return;
  }
  using St = TraversabilityAccumulator::Status;
  const St st = plan_map_accum_->integrate(msg);
  plan_map_last_window_time_ = std::chrono::steady_clock::now();
  if (st == St::kIntegrated || st == St::kNoKnownCells) {
    ++plan_map_windows_ok_;
    return;
  }
  ++plan_map_windows_rejected_;
  plan_map_last_reject_ = TraversabilityAccumulator::statusName(st);
  RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
      "planning_map window rejected: %s (%ux%u @ %.3f m, origin %.1f, %.1f; "
      "%zu rejected / %zu integrated so far).",
      plan_map_last_reject_, msg.info.width, msg.info.height,
      msg.info.resolution, msg.info.origin.position.x,
      msg.info.origin.position.y, plan_map_windows_rejected_,
      plan_map_windows_ok_);
}

void ExploPlannerNode::refreshAccumulatedPlanMap() {
  if (!plan_map_accum_) return;
  const auto now = std::chrono::steady_clock::now();
  // The accumulated map outlives its source: if the window topic stops, the
  // planner keeps steering on what it last saw. Say so.
  if (plan_map_windows_ok_ > 0 &&
      now - plan_map_last_window_time_ > std::chrono::seconds(5)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
        "planning_map: no window for %.0f s — planning on the stale "
        "accumulated map.",
        std::chrono::duration<double>(now - plan_map_last_window_time_)
            .count());
  }
  // Snapshot only when the content changed, and at most once per refresh
  // period: each snapshot is a full grid copy and invalidates the CostGrid
  // layers + floods, so a window rate snapshot would re-flood at 5+ Hz.
  // Steady clock: the period is a CPU budget, not a sim-time quantity.
  const uint64_t v = plan_map_accum_->version();
  if (v == 0 || v == plan_map_accum_snap_version_) return;
  if (latest_plan_map_ &&
      now - plan_map_accum_snap_time_ <
          std::chrono::duration<double>(plan_map_accum_refresh_sec_)) {
    return;
  }
  auto snap = std::make_shared<nav_msgs::msg::OccupancyGrid>();
  plan_map_accum_->toMsg(*snap);
  snap->header.frame_id = map_frame_;
  snap->header.stamp = this->now();
  plan_map_accum_snap_version_ = v;
  plan_map_accum_snap_time_ = now;
  setPlanMap(snap);
  // Latched, so a late rviz gets the current grid; <= 1 Hz of one grid copy.
  if (accum_map_pub_) accum_map_pub_->publish(*latest_plan_map_);
}

void ExploPlannerNode::ensureCostGridBuilt() {
  if (cost_grid_built_ && cost_grid_gen_ == plan_map_gen_) return;
  cost_grid_->build(*latest_plan_map_, plan_map_obstacle_threshold_,
                    cost_model_);
  cost_grid_built_ = true;
  cost_grid_gen_ = plan_map_gen_;
  // build() clears the flood both callers cache.
  plan_flood_valid_ = false;
  exploit_flood_valid_ = false;
}

// ==================================================================
// NAVIGATE state
// ==================================================================

void ExploPlannerNode::doNavigate() {
  // Responsiveness: if a target appears while we're mid-hop on an EXPLORE goal,
  // release the goal and switch to exploitation immediately rather than
  // finishing the exploration hop first.
  if (phase_ == Phase::EXPLORE && exploitation_enabled_ &&
      target_queue_.hasPending() &&
      !targetsHeldForExploration(/*log_hold=*/false)) {
    RCLCPP_INFO(get_logger(),
        "Target waiting mid-hop -> releasing exploration goal, switching "
        "to EXPLOIT.");
    logGoalEnd("target-switch", false);
    have_active_intent_ = false;
    target_queue_.activate();
    phase_ = Phase::EXPLOIT;
    // The released hop must be stopped, not just forgotten: EXPLOIT_PLAN can
    // sit on "no vantage and no reachable approach yet — retrying" for as long
    // as the give-up timer allows without ever publishing a goal, and nav2
    // would drive out the abandoned exploration hop underneath it (invariant:
    // see abandonNavGoal).
    abandonNavGoal("target released mid-hop");
    transitionTo(State::EXPLOIT_PLAN);
    return;
  }

  // Abort early if the map has updated and the goal cell is now inside
  // an obstacle (or its inflation zone). This avoids wasting time
  // navigating toward goals that were valid at selection but became
  // occupied as the map grew. Skipped when no planning_map is available
  // (best-effort mode) — isCellOccupied treats "no map" as occupied, which
  // would otherwise abort every goal immediately.
  if (latest_plan_map_ && isCellOccupied(current_goal_.position)) {
    RCLCPP_WARN(get_logger(),
        "Step %d: goal (%.2f, %.2f) is now inside an obstacle — "
        "aborting navigation and re-planning.",
        step_, current_goal_.position.x(),
        current_goal_.position.y());
    dropGoalAndReplan("goal-in-obstacle", "goal inside obstacle");
    return;
  }

  // Same for a goal that now has an obstacle within abort_clearance_m_ of it.
  // A frontier goal is often picked over unseen ground, and the trunk or bush
  // beside it only shows up as the robot drives in. The radius sits inside the
  // clearance zone that selection keeps goals out of, so one new cell at the
  // zone's edge does not drop the goal. Cells within robot_clear of the robot
  // do not count: a robot can map its own body as a ring of obstacles
  // (planning_map_robot_clear_m), and near the goal that ring is beside it.
  if (latest_plan_map_ && abort_clearance_m_ > 0.0f &&
      occupiedWithin(*latest_plan_map_, current_goal_.position,
                     abort_clearance_m_, plan_map_obstacle_threshold_,
                     latest_pos_, robot_clear_m_)) {
    RCLCPP_WARN(get_logger(),
        "Step %d: goal (%.2f, %.2f) is now within %.2f m of an obstacle — "
        "aborting navigation and re-planning.",
        step_, current_goal_.position.x(), current_goal_.position.y(),
        static_cast<double>(abort_clearance_m_));
    dropGoalAndReplan("goal-near-obstacle", "goal beside obstacle");
    return;
  }

  // In-flight cross-pick tiebreak, exploit VANTAGE hops only. The claim
  // heartbeat is 1 Hz, so around a target release both robots can select the
  // SAME ring angle before either has heard the other's claim — the
  // selection-time yield in doExploitPlan cannot see a claim that has not
  // arrived yet, and with that yield in place neither would ever release the
  // angle afterwards. Settle it with the same total order MinPos uses:
  // selfWinsAgainst is strict closer-distance with a lexicographic robot_id
  // tiebreak, so on the same pair of inputs exactly one of the two abandons —
  // never both (the ring silently loses an angle) and never neither (they
  // re-converge on one point and the proximity guard brakes the loser).
  // Approach hops carry no ring angle to contest; exploration hops are
  // deconflicted at selection time by the exploration-scale MinPos disc.
  if (phase_ == Phase::EXPLOIT && !current_is_approach_ &&
      pending_exploit_target_id_ >= 0 && coord_ && coord_->enabled()) {
    const auto* peer = coord_->claimMatching(
        current_goal_.position,
        static_cast<float>(coord_vantage_claim_radius_m_));
    if (peer && peer->exploit &&
        peer->target_id == static_cast<uint32_t>(pending_exploit_target_id_) &&
        !coord_->selfWinsAgainst(latest_pos_, current_goal_.position, *peer,
                                 robot_name_)) {
      RCLCPP_INFO(get_logger(),
          "Yielding vantage %d of target %d to '%s' (simultaneous pick) -> "
          "re-planning another angle.",
          current_vantage_index_, pending_exploit_target_id_,
          peer->robot_id.c_str());
      logGoalEnd("yielded", false);
      // Release the claim WITH the hop. The winner does not need it — its
      // symmetric check computes the same total order whether it sees our claim
      // or none at all — but its dwell-sync barrier reads it: a kept claim is
      // this yielded angle with staged=false, republished by the heartbeat for
      // as long as we sit in EXPLOIT_PLAN with nothing else selectable (the
      // 3-vantage / 2-robot final round), so the robot standing on the angle we
      // yielded would hold its dwell against US until our per-target give-up
      // fired, ~minutes for a hop we abandoned in one tick. Our next real claim
      // is whatever the re-plan picks. The DRIVE is stopped as well, and for
      // the same final round: the re-plan may find nothing selectable at all
      // (visited + claimed exhaust the ring between two robots), and a planner
      // retrying in EXPLOIT_PLAN must not still be rolling toward the angle it
      // just conceded — that heading is a collision course with the winner
      // standing on it.
      have_active_intent_ = false;
      abandonNavGoal("yielded vantage");
      transitionTo(State::EXPLOIT_PLAN);
      return;
    }
  }

  auto robot_pos = latest_pos_;
  float dx = robot_pos.x() - current_goal_.position.x();
  float dy = robot_pos.y() - current_goal_.position.y();
  float dist = std::sqrt(dx * dx + dy * dy);

  // Goal reached only when BOTH position and orientation are within
  // tolerance. The yaw check ensures the robot is facing the planned
  // direction before we transition to INTEGRATE, so the sensor actually
  // observes the region the planner scored.
  if (dist < goal_xy_tol_) {
    float yaw_err = std::remainder(latest_yaw_ - current_goal_.yaw,
                                   2.0f * static_cast<float>(M_PI));
    if (std::abs(yaw_err) < goal_yaw_tol_) {
      if (phase_ == Phase::EXPLOIT) {
        if (current_is_approach_) {
          // Reached an approach waypoint (not a vantage): re-plan from here so
          // the now-better-mapped surroundings can yield a selectable vantage.
          // Keep the claim — we are still working this target. Arriving IS
          // progress on the target, so re-arm the give-up timer exactly like a
          // completed dwell does — otherwise the drive toward a distant trunk
          // (~18 m at 0.15 m/s eats a 120 s budget) closes the target PARTIAL
          // before the ring is ever tried. Termination is preserved: each
          // approach must land meaningfully NEARER the trunk than the last
          // (computeApproachGoal returns false otherwise), so the resets are
          // finite and the hold-and-retry path still runs down the timer.
          if (exploit_target_timing_)
            exploit_target_started_sec_ = this->now().seconds();
          RCLCPP_INFO(get_logger(),
              "Reached approach waypoint for target %d (dist=%.2f) -> "
              "re-planning vantages.", pending_exploit_target_id_, dist);
          logGoalEnd("reached", false);
          transitionTo(State::EXPLOIT_PLAN);
          return;
        }
        // Reached a vantage: dwell. Hold the MinPos claim through the dwell so a
        // peer doesn't poach this angle mid-capture; finishActiveTarget releases
        // it when the target closes.
        RCLCPP_INFO(get_logger(),
            "Reached vantage %d of target %d (dist=%.2f) -> dwelling %.1fs.",
            current_vantage_index_, pending_exploit_target_id_, dist,
            exploit_dwell_sec_);
        logGoalEnd("reached", false);
        transitionTo(State::EXPLOIT_DWELL);
        return;
      }
      // Exploration goal reached: integrate the new observation.
      have_active_intent_ = false;
      // Park it in the visited set so the next PLANs do not pick it again
      // (visited_goal_radius_m; with that 0 only a relaxed pick checks it).
      visited_goals_.add(current_goal_.position, this->now().seconds());
      RCLCPP_INFO(get_logger(),
          "Goal reached: dist=%.2f yaw_err=%.1f deg", dist,
          yaw_err * 180.0f / static_cast<float>(M_PI));
      logGoalEnd("reached", false);
      transitionTo(State::INTEGRATE);
      return;
    }
    // At XY, waiting for the controller to finish rotating. This gets its OWN
    // deadline, armed on arrival. Reusing nav_budget_sec_ was wrong twice
    // over: that budget covers the DRIVE and is measured from NAVIGATE entry,
    // so a robot that arrived at 15.9 s against a 16 s budget was failed on
    // the very next tick with the goal already underfoot — and failGoal()
    // blacklists current_goal_.position, so the robot then rejected every
    // candidate within failed_goal_radius_m of where it was standing for the
    // whole failed_goal_ttl_sec.
    auto now = this->now();
    if (!rotate_deadline_armed_) {
      rotate_deadline_armed_ = true;
      rotate_start_time_ = now;
    }
    // nav2 gave the goal up (below) during the final turn: end it now rather
    // than on the rotate deadline, under the outcome that says why.
    if (nav_ep_nav2_gave_up_) {
      failGoal("nav2-aborted", (now - state_enter_time_).seconds());
      return;
    }
    if ((now - rotate_start_time_).seconds() > goal_rotate_timeout_sec_) {
      failGoal("budget-rotate", (now - state_enter_time_).seconds());
      return;
    }
    // Keep re-publishing so the navigator keeps servicing the yaw — the old
    // early return skipped this, so a goal dropped by the controller mid-turn
    // was never re-sent. The no-progress watchdog is deliberately NOT applied
    // here: rotating in place accumulates no translation, so it would fire on
    // every correct rotation.
    republishGoal(current_goal_);
    return;
  }

  auto now = this->now();
  double elapsed = (now - state_enter_time_).seconds();

  // 1) nav2 gave the goal up for good (onNavStatus): nav2_abort_limit times
  //    in a row without the robot getting anywhere in between (each
  //    keep-alive re-send restarts it), or once right where it had already
  //    run its recoveries. GOAL_OUTSIDE_MAP aborts within milliseconds, so
  //    this ends such a goal in ~one goal_republish_sec instead of the whole
  //    nav budget.
  if (nav_ep_nav2_gave_up_) {
    failGoal("nav2-aborted", elapsed);
    return;
  }

  // 2) Distance-budgeted hard timeout: the backstop for everything nav2 does
  //    not end itself (no nav2 status, or nav2 still trying).
  if (elapsed > nav_budget_sec_) {
    failGoal("budget", elapsed);
    return;
  }

  // 3) No-progress watchdog on NET displacement over the window. Summed
  //    per-tick travel let pose jitter on a parked robot (~1.5 m per 30 s on
  //    the 2026-07-31 bag) satisfy it indefinitely.
  double window_elapsed = (now - progress_check_time_).seconds();
  if (window_elapsed > progress_window_sec_) {
    if (progressNetM() < progress_min_distance_m_) {
      failGoal("no-progress", elapsed);
      return;
    }
    resetProgressWindow(now);
  }

  // Keep-alive re-send (throttled; see republishGoal).
  republishGoal(current_goal_);
}

// Blacklisted like a failed goal, or a cell that flickers across the
// threshold as the map updates is picked straight back. Straight to the
// phase's planner: no INTEGRATE, so logGoalEnd stages the outcome for the next
// row, and not PLAN in EXPLOIT, where PLAN ends the run once the step budget
// is spent. The drive is stopped because the re-plan may not re-goal at once,
// and until it does nav2 is still driving at the obstacle (invariant: see
// abandonNavGoal).
void ExploPlannerNode::dropGoalAndReplan(const char* outcome,
                                         const char* why) {
  failed_goals_.add(current_goal_.position, this->now().seconds());
  logGoalEnd(outcome, true);
  have_active_intent_ = false;
  abandonNavGoal(why);
  transitionTo(phase_ == Phase::EXPLOIT ? State::EXPLOIT_PLAN : State::PLAN);
}

// Park the current goal in the failed-goal blacklist with a tagged reason
// and transition out of NAVIGATE. Centralised so every failure path (nav2
// aborts, budget exceeded, no progress, rotate timeout) shares the same
// logging + bookkeeping.
void ExploPlannerNode::failGoal(const char* reason, double elapsed) {
  failed_goals_.add(current_goal_.position, this->now().seconds());
  RCLCPP_WARN(get_logger(),
      "Step %d: navigation failed [%s] after %.1fs at goal (%.2f, %.2f), "
      "robot at (%.2f, %.2f) %.2f m short. Blacklisted; %zu active "
      "failed-goal entries.",
      step_, reason, elapsed,
      current_goal_.position.x(), current_goal_.position.y(),
      latest_pos_.x(), latest_pos_.y(),
      (latest_pos_ - current_goal_.position).head<2>().norm(),
      failed_goals_.size());
  logGoalEnd(reason, true);
  have_active_intent_ = false;  // release the claim on failure
  // The planner gives up on this goal; nav2 may not know that — the goal can
  // still be accepted and driving (invariant: see abandonNavGoal), and
  // INTEGRATE is one of the states presumed stationary.
  abandonNavGoal(reason);
  transitionTo(State::INTEGRATE);
}

void ExploPlannerNode::resetProgressWindow(const rclcpp::Time& t) {
  progress_check_time_ = t;
  progress_check_pos_ = latest_pos_;
}

float ExploPlannerNode::progressNetM() const {
  return (latest_pos_ - progress_check_pos_).head<2>().norm();
}

void ExploPlannerNode::startNavEpisode(float path_len_m) {
  ++nav_ep_id_;
  nav_ep_start_ = this->now();
  // The goal was published just before this call and nav2 has not accepted it
  // yet, so everything nav2 holds now predates it.
  nav_ep_stamp_floor_ = nav_newest_stamp_;
  nav_ep_path_len_m_ = path_len_m;
  nav_ep_abort_streak_.reset();
  nav_ep_recovery_log_.reset();
  nav_ep_nav2_gave_up_ = false;
  nav_ep_aborts_ = 0;
  nav_ep_recoveries_ = 0;
  nav_ep_last_status_ = -1;
  nav_ep_error_code_ = -1;
  nav_ep_error_msg_.clear();
}

// Fixed shape, so a run's goals tabulate from the log alone:
//   Goal end [<outcome>] step <n> <kind> (<x>, <y>): <t>s of <budget>s budget,
//   path <m> m, <m> m short; nav2 <status>, <n> abort(s), <n> recovery(ies)
//   [, last error <code> <NAME> "<msg>"][, <m> m to go]
// kind is explore / vantage / approach / home. The same outcome, time, path
// and nav2 counts go into the next CSV row. Some ends write no row of their
// own (goal-in-obstacle, goal-near-obstacle, target-switch, yielded and
// team-reconnected re-plan; an approach waypoint reached goes on to the
// vantage; every drive home goes to RETURN_SYNC), so outcomes since the last
// row are joined with '+' and the numbers describe the last goal. Outcomes
// still pending when the run ends get a last row on DONE.
void ExploPlannerNode::logGoalEnd(const char* outcome, bool warn) {
  const double elapsed = (this->now() - state_enter_time_).seconds();
  const float short_m =
      (latest_pos_ - current_goal_.position).head<2>().norm();
  const char* kind = state_ == State::RETURN_NAV ? "home"
      : phase_ == Phase::EXPLOIT ? (current_is_approach_ ? "approach"
                                                         : "vantage")
      : "explore";
  std::string nav2 = "nav2 not watched";
  if (nav_status_sub_) {
    char buf[160];
    std::snprintf(buf, sizeof(buf), "nav2 %s, %d abort(s), %d recovery(ies)",
                  navStatusName(nav_ep_last_status_), nav_ep_aborts_,
                  nav_ep_recoveries_);
    nav2 = buf;
    if (nav_ep_error_code_ >= 0) {
      nav2 += ", last error " + std::to_string(nav_ep_error_code_) + " " +
              nav2ErrorName(nav_ep_error_code_);
      if (!nav_ep_error_msg_.empty()) nav2 += " \"" + nav_ep_error_msg_ + "\"";
    }
    if (nav_fb_have_ && nav_fb_rx_time_ >= nav_ep_start_) {
      std::snprintf(buf, sizeof(buf), ", %.1f m to go", nav_fb_dist_remaining_);
      nav2 += buf;
    }
  }
  char line[256];
  std::snprintf(line, sizeof(line),
      "Goal end [%s] step %d %s (%.2f, %.2f): %.1fs of %.0fs budget, path "
      "%.1f m, %.2f m short; ",
      outcome, step_, kind, current_goal_.position.x(),
      current_goal_.position.y(), elapsed, nav_budget_sec_, nav_ep_path_len_m_,
      short_m);
  if (warn) {
    RCLCPP_WARN(get_logger(), "%s%s", line, nav2.c_str());
  } else {
    RCLCPP_INFO(get_logger(), "%s%s", line, nav2.c_str());
  }

  if (!pending_goal_outcome_.empty()) pending_goal_outcome_ += '+';
  pending_goal_outcome_   += outcome;
  pending_nav_elapsed_sec_ = static_cast<float>(elapsed);
  pending_nav_path_len_m_  = nav_ep_path_len_m_;
  pending_nav2_aborts_     = nav_ep_aborts_;
  pending_nav2_recoveries_ = nav_ep_recoveries_;
  pending_nav2_error_code_ = nav_ep_error_code_;
  pending_nav_ep_id_       = nav_ep_id_;
}

// ==================================================================
// Rendezvous (multi-robot reconnection)
// ==================================================================

// Called at exploration exhaustion (coverage saturated / step budget). If
// rendezvous is on, home is recorded, and a teammate is still out of comms,
// drive back to the mission start point and wait for the team there. With the
// team present, robots still FINISH at home and keep beaconing in DONE, so the
// mission ends with the whole team parked together inside the starting comms
// bubble, each robot countable by later finishers.
void ExploPlannerNode::finishOrRendezvous(const char* reason) {
  // Exploration is over for this robot: say so on every intent from now on,
  // so teammates holding targets for the whole team (exploit_after_
  // exploration) can release them. A fresh end (not the return here after
  // the trees) records why, for the CSV end row; the flag is cleared when an
  // exploration hop starts again (transitionTo NAVIGATE).
  if (!exploration_done_) exploration_end_reason_ = reason;
  exploration_done_ = true;
  run_end_reason_ = exploration_end_reason_;
  // livePeerCount, not the raw table size: exploit claims are retained past
  // expiry by the grace window (vantage-contest lenience), and a graced claim
  // must not count a 10-s-silent teammate as "present" for the barrier.
  const int active =
      coord_ ? static_cast<int>(coord_->livePeerCount(this->now())) : 0;
  // A teammate out of comms comes first: drive home and reconnect, as
  // before. Waiting targets stay pending and are served after the barrier.
  if (shouldRendezvous(rendezvous_enabled_, have_home_, active,
                       rendezvous_expected_peers_)) {
    return_is_finish_ = false;
    startReturnHome(reason);
    return;
  }
  // Targets still waiting when exploration ends (held by
  // exploit_after_exploration, or released during the last step) are served
  // next, from where exploration ended, before the finishing drive home.
  // With exploit_after_exploration, doExploitPlan first waits there for
  // teammates still exploring. The empty-queue revert lands back in PLAN,
  // whose budget or coverage check returns here to finish as usual.
  if (exploitation_enabled_ && target_queue_.hasPending()) {
    target_queue_.activate();
    phase_ = Phase::EXPLOIT;
    RCLCPP_INFO(get_logger(),
        "Exploration finished [%s] with %zu target(s) waiting -> EXPLOIT.",
        reason, target_queue_.pendingCount());
    transitionTo(State::EXPLOIT_PLAN);
    return;
  }
  if (rendezvous_enabled_ && rendezvous_expected_peers_ > 0 &&
      !rendezvous_finish_at_home_) {
    RCLCPP_INFO(get_logger(),
        "Rendezvous: exploration ended [%s] with full team present (%d/%d "
        "peers) -> DONE here (rendezvous_finish_at_home is off).",
        reason, active, rendezvous_expected_peers_);
    transitionTo(State::DONE);
    return;
  }
  if (rendezvous_enabled_ && rendezvous_expected_peers_ > 0) {
    if (!have_home_) {
      // Defensive: home is recorded before the first PLAN, so this can only
      // fire if exploration somehow ended without ever starting. Say so
      // honestly instead of a "full team present" line that reads as success
      // in a post-mortem.
      RCLCPP_WARN(get_logger(),
          "Rendezvous: exploration ended [%s] but no home position was ever "
          "recorded (%d/%d peers) — cannot return to start, finishing here.",
          reason, active, rendezvous_expected_peers_);
      transitionTo(State::DONE);
      return;
    }
    // Team present: end the mission AT the start point, not wherever
    // exploration happened to exhaust. Start poses share one comms bubble, so
    // every robot finishing at its own home is a genuine convergence — the
    // team ends the mission parked together where the crew launched it. The
    // DONE presence beacon keeps each parked robot countable, so a later
    // finisher's barrier releases the moment it gets back in range. Bounded
    // by the retry cap below in case the way home has become blocked.
    const float dxa = latest_pos_.x() - home_position_.x();
    const float dya = latest_pos_.y() - home_position_.y();
    const float home_dist = std::sqrt(dxa * dxa + dya * dya);
    if (home_dist > goal_xy_tol_) {
      if (return_finish_attempts_ < kMaxReturnFinishAttempts) {
        ++return_finish_attempts_;
        return_is_finish_ = true;
        startReturnHome(reason);
        return;
      }
      RCLCPP_WARN(get_logger(),
          "Rendezvous: exploration ended [%s] with full team present, but "
          "home stayed unreachable after %d attempts (%.1f m away) — "
          "finishing here.",
          reason, return_finish_attempts_, home_dist);
      transitionTo(State::DONE);
      return;
    }
    RCLCPP_INFO(get_logger(),
        "Rendezvous: exploration ended [%s] with full team present "
        "(%d/%d peers) at the start point -> DONE.",
        reason, active, rendezvous_expected_peers_);
  }
  transitionTo(State::DONE);
}

// Arm the drive back to the mission start point, reusing the NAVIGATE
// smart-timeout + arrival test. A presence intent is published (and re-sent by
// the heartbeat, which fires in the RETURN states) so teammates arriving
// later count us at the barrier the moment they are back in radio range.
void ExploPlannerNode::startReturnHome(const char* reason) {
  // The rendezvous barrier is HARD: nothing preempts it. doNavigate()
  // interrupts an exploration hop the moment a target arrives, but the RETURN
  // states deliberately do NOT check target_queue_ (except to leave at the
  // exploit_after_exploration fallback, fallbackEndsReturn) — with
  // rendezvous_max_wait_sec <= 0 (wait forever, the default) a robot that
  // serviced trees on the way back would leave its teammate blocked at the
  // rendezvous indefinitely.
  //
  // Stand the queue down rather than destroying it: the ACTIVE target is
  // demoted to PENDING and the phase reset to EXPLORE, so the exploit claim
  // stops being broadcast (the fresh non-exploit intent published below
  // overwrites current_intent_msg_, clearing exploit/target_id/dwelled_mask and
  // staged — peers must not merge dwell credit from a robot that is driving
  // home, nor hold a vantage barrier open for one) and
  // doPlan() picks the target back up once the barrier releases. Defensive
  // now: finishOrRendezvous serves waiting targets before it gets here, and
  // the step budget no longer ends a run mid-exploitation.
  if (target_queue_.active() || target_queue_.hasPending()) {
    RCLCPP_INFO(get_logger(),
        "Rendezvous: standing down exploitation (%zu target(s) still open) — "
        "the barrier takes priority; they resume after the team reconnects.",
        target_queue_.pendingCount());
    target_queue_.deactivate();
    phase_ = Phase::EXPLORE;
    // Stop the give-up timer along with the queue. The demoted target comes
    // back with the SAME id after the barrier, so doExploitPlan's re-latch
    // check ("different id?") would keep the old start time — the whole
    // return drive plus the barrier wait would count against the target and
    // it would re-activate already past exploit_target_timeout_sec, closing
    // PARTIAL without a single new dwell attempt.
    exploit_target_timing_ = false;
  }

  if (!return_is_finish_) held_return_used_ = true;

  current_goal_ = CandidateViewpoint{};
  current_goal_.position = home_position_;
  current_goal_.yaw = latest_yaw_;

  RCLCPP_INFO(get_logger(),
      "Rendezvous: exploration ended [%s], %s (%d/%d peers) "
      "-> returning home (%.2f, %.2f).",
      reason,
      return_is_finish_ ? "finishing at home" : "team incomplete",
      coord_ ? static_cast<int>(coord_->livePeerCount(this->now())) : 0,
      rendezvous_expected_peers_,
      home_position_.x(), home_position_.y());

  publishGoal(current_goal_);

  if (intent_pub_ && coord_) {
    // Tiny claim radius, like the DONE presence beacon: the return goal is
    // not an exploration claim, and at coord_claim_radius_m_ (~sensor range)
    // it would veto a still-exploring teammate's candidates around home for
    // the whole leg. The intent's job here is presence + live pose only.
    current_intent_msg_ = coord_->buildIntent(
        current_goal_, latest_pos_, this->now(),
        static_cast<float>(coord_claim_ttl_sec_),
        kPresenceClaimRadiusM,
        /*planner_type_id (eig)=*/0u, map_frame_);
    publishCurrentIntent();
    have_active_intent_ = true;
  }

  transitionTo(State::RETURN_NAV);

  const float dx = current_goal_.position.x() - latest_pos_.x();
  const float dy = current_goal_.position.y() - latest_pos_.y();
  const float dist = std::sqrt(dx * dx + dy * dy);
  // Own ceiling: the return can be a map-length drive, and the hop-sized
  // nav_max_timeout_sec would abort exactly the long legs this state is for.
  nav_budget_sec_ = navBudgetSec(dist, nav_speed_est_mps_, nav_safety_factor_,
                                 nav_min_timeout_sec_,
                                 return_nav_max_timeout_sec_);
  resetProgressWindow(state_enter_time_);
  startNavEpisode(dist);
}

// Drive toward home. If the whole team reconnects en route, the barrier
// is already satisfied — re-plan without finishing the drive. On arrival (or if
// home turns out unreachable) hand off to RETURN_SYNC to wait for the
// team from wherever we ended up.
void ExploPlannerNode::doReturnNav() {
  if (fallbackEndsReturn()) return;
  // livePeerCount — presence semantics, same note as finishOrRendezvous().
  const int active =
      coord_ ? static_cast<int>(coord_->livePeerCount(this->now())) : 0;
  // Finish-mode legs skip the release: there the team is complete by
  // construction, and the whole point is to complete the drive home.
  if (!return_is_finish_ && teamComplete(active, rendezvous_expected_peers_)) {
    RCLCPP_INFO(get_logger(),
        "Rendezvous: team reconnected en route (%d/%d) -> re-planning against "
        "merged map.", active, rendezvous_expected_peers_);
    logGoalEnd("team-reconnected", false);
    have_active_intent_ = false;
    // The re-plan must actually SEE the merged map: the streak that declared
    // exhaustion was measured pre-reconnection, and left at threshold it
    // re-finishes on the next PLAN tick — before the peer's 2 Hz map share
    // can arrive and fuse. Not while targets wait for the team
    // (exploit_after_exploration): merging can only lower the unknown
    // fraction, so the robot re-finishes at once and goes back to waiting
    // instead of taking new exploration hops.
    if (!targetsWaitForTeam()) coverage_done_streak_ = 0;
    // Invariant (see abandonNavGoal): leaving a driving state without an
    // immediate replacement goal must stop the platform — PLAN publishes
    // nothing this tick and can dead-end straight into DONE.
    abandonNavGoal("rendezvous-replan");
    transitionTo(State::PLAN);
    return;
  }

  const auto robot_pos = latest_pos_;
  const float dx = robot_pos.x() - current_goal_.position.x();
  const float dy = robot_pos.y() - current_goal_.position.y();
  const float dist = std::sqrt(dx * dx + dy * dy);
  if (dist < goal_xy_tol_) {
    RCLCPP_INFO(get_logger(),
        "Rendezvous: reached home (dist=%.2f) -> waiting for team.", dist);
    logGoalEnd("reached", false);
    // Same invariant as the watchdog exits: RETURN_SYNC is presumed
    // stationary, but nav2 may still be finishing the last <goal_xy_tol_ m
    // plus the in-place rotation — stop it so the wait clock does not run on
    // a still-moving platform.
    abandonNavGoal("rendezvous-arrived");
    transitionTo(State::RETURN_SYNC);
    return;
  }

  const auto now = this->now();
  const double elapsed = (now - state_enter_time_).seconds();
  // nav2 aborts / distance-budgeted timeout / no-progress watchdog (same
  // three as doNavigate): if home can't be reached, wait for the team from
  // here rather than looping on the drive (we're at least closer to comms
  // than where exploration stranded us).
  if (nav_ep_nav2_gave_up_) {
    RCLCPP_WARN(get_logger(),
        "Rendezvous: nav2 gave the drive home up (%d abort(s) in a row from "
        "here, dist=%.2f) -> waiting for team from current pose.",
        nav_ep_abort_streak_.count(), dist);
    logGoalEnd("nav2-aborted", true);
    abandonNavGoal("rendezvous-home-nav2-aborted");
    transitionTo(State::RETURN_SYNC);
    return;
  }
  if (elapsed > nav_budget_sec_) {
    RCLCPP_WARN(get_logger(),
        "Rendezvous: home unreachable within budget (%.1fs, dist=%.2f) "
        "-> waiting for team from current pose.", elapsed, dist);
    logGoalEnd("budget", true);
    // RETURN_SYNC is presumed stationary (the guard doesn't run there) and
    // its wait clock starts now — stop the platform instead of letting nav2
    // keep driving the abandoned home goal under a "waiting" state.
    abandonNavGoal("rendezvous-home-budget");
    transitionTo(State::RETURN_SYNC);
    return;
  }
  const double window_elapsed = (now - progress_check_time_).seconds();
  if (window_elapsed > progress_window_sec_) {
    if (progressNetM() < progress_min_distance_m_) {
      RCLCPP_WARN(get_logger(),
          "Rendezvous: no progress toward home -> waiting for team from "
          "current pose.");
      logGoalEnd("no-progress", true);
      abandonNavGoal("rendezvous-home-stuck");  // same invariant as above
      transitionTo(State::RETURN_SYNC);
      return;
    }
    resetProgressWindow(now);
  }
  republishGoal(current_goal_);
}

// Hold at home until the whole team is back in comms, then re-plan. With
// rendezvous_max_wait_sec <= 0 the wait is unbounded (STAY until all connected,
// the requested default); a positive value is the field escape hatch. The
// heartbeat keeps broadcasting our presence throughout so arriving peers count
// us and release their own barriers.
void ExploPlannerNode::doReturnSync() {
  if (fallbackEndsReturn()) return;
  // livePeerCount — presence semantics, same note as finishOrRendezvous().
  const int active =
      coord_ ? static_cast<int>(coord_->livePeerCount(this->now())) : 0;
  if (teamComplete(active, rendezvous_expected_peers_)) {
    RCLCPP_INFO(get_logger(),
        "Rendezvous: full team connected (%d/%d) -> re-planning against "
        "merged map.", active, rendezvous_expected_peers_);
    have_active_intent_ = false;
    // Reconnection releases re-measure coverage against the merged map (see
    // doReturnNav); a finish-mode release must NOT reset the streak — the
    // team never left comms, the map is already merged, and the next PLAN
    // tick should fall straight through to DONE at home.
    if (!return_is_finish_ && !targetsWaitForTeam()) {
      coverage_done_streak_ = 0;
    }
    return_is_finish_ = false;
    transitionTo(State::PLAN);
    return;
  }

  const double waited = (this->now() - state_enter_time_).seconds();
  if (rendezvousWaitExpired(waited, rendezvous_max_wait_sec_)) {
    RCLCPP_WARN(get_logger(),
        "Rendezvous: waited %.0fs for team (%d/%d present); "
        "max_wait=%.0fs reached -> giving up and finishing.",
        waited, active, rendezvous_expected_peers_, rendezvous_max_wait_sec_);
    have_active_intent_ = false;
    transitionTo(State::DONE);
    return;
  }

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
      "Rendezvous: waiting at home for team (%d/%d present)%s.",
      active, rendezvous_expected_peers_,
      rendezvous_max_wait_sec_ > 0.0 ? "" : " (no timeout)");
}

// Presence beacon for DONE. A finished robot must keep answering the 1 Hz
// roll call: a teammate that exhausts later counts live peers at its barrier,
// and a silent DONE robot reads as "out of comms" forever.
//
// The claim radius must be a TINY POSITIVE value, not 0: claimMatching()
// reads radius_m <= 0 on the wire as "peer sent nothing usable" and falls
// back to the RECEIVER's own exploration disc (coord_claim_radius_m ~= 10 m),
// which would make a parked finisher win MinPos for every candidate within
// ~10 m of it — a permanent unwinnable hole in a still-exploring teammate's
// candidate set, refreshed forever by this 1 Hz beat. A small advertised
// radius makes claimMatching test at the claimer's scale, so the beacon
// occupies essentially a point and vetoes nothing real (a candidate within
// kPresenceClaimRadiusM of the parked robot is on top of it and the
// too-close / proximity checks already handle that). livePeerCount is
// radius-independent, so the barrier-counting purpose is unaffected.
void ExploPlannerNode::publishPresenceIntent() {
  if (!coord_enabled_ || !coord_ || !intent_pub_ || !have_pose_) return;
  CandidateViewpoint here;
  here.position = latest_pos_;
  here.yaw = latest_yaw_;
  current_intent_msg_ = coord_->buildIntent(
      here, latest_pos_, this->now(),
      static_cast<float>(coord_claim_ttl_sec_),
      kPresenceClaimRadiusM,
      /*planner_type_id (eig)=*/0u, map_frame_);
  publishCurrentIntent();
  have_active_intent_ = true;
}

// Re-publish the active intent on a fixed sim-time cadence so peers
// don't lose the claim through TTL while we're navigating to it.
// Stamps the message with the current time so peer expiry resets.
void ExploPlannerNode::heartbeatTick() {
  if (!coord_enabled_) return;
  // PLAN publishes nothing of its own and can retry for a long time (no
  // fused map, every candidate rejected). Beat a presence beacon there so
  // teammates do not take this robot for out of comms (rendezvous, the
  // exploit_after_exploration gate). PLAN only: the last hop's claim is done
  // with there, while LOG_STEP must leave a staged exploit claim alone.
  if (state_ == State::PLAN &&
      (!have_active_intent_ || current_intent_msg_.exploit ||
       current_intent_msg_.claim_radius_m > kPresenceClaimRadiusM)) {
    publishPresenceIntent();
    return;
  }
  if (!have_active_intent_) return;
  // Re-publish while we hold a claim: NAVIGATE/INTEGRATE (exploration), the
  // EXPLOIT states, and the RETURN states. The dwell in particular can outlast
  // the claim TTL, so a peer would otherwise poach the vantage angle
  // mid-capture; in RETURN the beacon is what lets teammates arriving at the
  // rendezvous count us and release the barrier. PROXIMITY_HOLD keeps beating
  // too: the interrupted goal is resumed after the hold, so its claim must
  // survive, and the beacon (with the live robot_pos refreshed below) is what
  // feeds the right-of-way peer's view of us while we sit in its way.
  // DONE keeps beating too, as a pure presence beacon: a finished teammate
  // must stay countable at a peer's rendezvous barrier (publishPresenceIntent
  // arms it on entry; this refresh keeps it alive past the claim TTL).
  if (state_ != State::NAVIGATE && state_ != State::INTEGRATE &&
      state_ != State::EXPLOIT_PLAN && state_ != State::EXPLOIT_DWELL &&
      state_ != State::RETURN_NAV && state_ != State::RETURN_SYNC &&
      state_ != State::DONE && state_ != State::PROXIMITY_HOLD &&
      state_ != State::PLAN) {
    return;
  }
  if (!intent_pub_) return;
  current_intent_msg_.header.stamp = this->now();
  // Refresh robot_pos too, not just the stamp. Coordination::selfWinsAgainst
  // compares the receiver's LIVE pose against this field, so a frozen value
  // breaks the MinPos guarantee that exactly one robot yields per pairwise
  // conflict — and it breaks it in the harmful direction: as we close on our
  // own claimed goal we keep advertising the far-away pose we held at claim
  // time, a peer computes that it is the closer robot, and it poaches a goal
  // under active pursuit. nav_max_timeout_sec (60 s) is 12x the claim TTL
  // (5 s), and the heartbeat exists precisely to hold a claim across a long
  // hop, so the stale pose was broadcast for that entire window.
  current_intent_msg_.robot_pos.x = latest_pos_.x();
  current_intent_msg_.robot_pos.y = latest_pos_.y();
  current_intent_msg_.robot_pos.z = latest_pos_.z();
  publishCurrentIntent();
}

// ==================================================================
// Proximity stop (coordinated yield)
// ==================================================================
//
// While driving (NAVIGATE / RETURN_NAV), yield to a higher-priority teammate
// moving nearby: cancel the in-flight nav2 goal, hold still, and resume the
// same goal once the teammate has cleared off (hysteresis) or parked. Right of
// way is the lexicographically SMALLER robot_name — the same total order as
// the MinPos tiebreak — computed from ids alone, so both robots always agree
// on who yields: exactly one of any pair stops, never both (standoff) and
// never neither (race). See ProximityGuard for the freshness/parked rules.
//
// This is a best-effort COORDINATION layer, not a certified safety function:
// it needs live peer pose data (intents at 1 Hz + the optional localiser
// topics at ~10 Hz), both planners alive, and a nav2 that honours the cancel.
// The right-of-way robot does NOT stop — its costmap sees the held robot as an
// ordinary obstacle — and the crewed 1.5 m panic stop from the experiment
// script remains the hard backstop.

bool ExploPlannerNode::checkProximityHold() {
  if (!prox_guard_ || !prox_guard_->enabled() || !have_pose_) return false;
  const auto d =
      prox_guard_->evaluate(latest_pos_, this->now(), /*holding=*/false);
  if (!d.hold) return false;
  enterProximityHold(d);
  return true;
}

void ExploPlannerNode::enterProximityHold(const ProximityGuard::Decision& d) {
  prox_resume_state_ = state_;
  // Bank the drive time already spent on this goal: the resume backdates
  // state_enter_time_ by it, so the nav budget continues rather than
  // restarting — without this, every hold refunded the FULL budget and
  // repeated holds on a crossing route left one goal's drive time unbounded.
  prox_nav_elapsed_sec_ = (this->now() - state_enter_time_).seconds();
  ++prox_hold_count_;
  RCLCPP_WARN(get_logger(),
      "Proximity hold #%d: yielding to '%s' at %.2f m (< %.2f m). Cancelling "
      "the nav goal; resuming beyond %.2f m or when the peer parks.",
      prox_hold_count_, d.peer_id.c_str(), d.dist_m,
      prox_guard_->config().hold_dist_m, prox_guard_->config().resume_dist_m);

  // Stop the platform. Ceasing to publish goal_pose does NOT stop nav2 — the
  // last accepted NavigateToPose goal runs to completion — so the in-flight
  // goal is cancelled through the action interface (bt_navigator's server
  // honours cancel-all from any client, including for the goals it sent
  // itself off the goal_pose topic). The cancel is fire-and-forget on the
  // wire, so a brake goal at the robot's own pose goes out AS WELL: a lost or
  // rejected cancel must not leave nav2 driving while the planner believes it
  // holds, and whichever order bt_navigator processes the pair, the robot
  // ends with either no goal or a zero-travel goal. The cancel response is
  // checked async below purely to say out loud when it did not land.
  // current_goal_ is left untouched; the resume re-publishes it fresh.
  if (nav_cancel_client_ && nav_cancel_client_->action_server_is_ready()) {
    last_nav_cancel_time_ = this->now();  // diagnostics: expected CANCELED
    last_nav_cancel_why_  = "proximity hold";
    nav_cancel_client_->async_cancel_all_goals(
        [this](auto resp) {
          if (!resp ||
              resp->return_code !=
                  action_msgs::srv::CancelGoal::Response::ERROR_NONE) {
            RCLCPP_WARN(get_logger(),
                "Proximity hold: nav goal cancel returned code %d — the "
                "brake goal is the only thing stopping the robot.",
                resp ? static_cast<int>(resp->return_code) : -1);
          } else {
            RCLCPP_INFO(get_logger(),
                "Proximity hold: nav cancel accepted (%zu goal(s) "
                "cancelling).", resp->goals_canceling.size());
          }
        });
  } else {
    RCLCPP_WARN(get_logger(),
        "Proximity hold: action server '%s' unavailable for cancel — the "
        "brake goal is the only stop command.",
        proximity_nav_cancel_action_.c_str());
  }
  CandidateViewpoint brake;
  brake.position = latest_pos_;
  brake.yaw = latest_yaw_;
  warnIfBrakePoseStale("proximity hold");
  publishGoal(brake);

  char buf[160];
  std::snprintf(buf, sizeof(buf), "hold peer=%s dist=%.2f n=%d",
                d.peer_id.c_str(), d.dist_m, prox_hold_count_);
  publishProxState(buf);
  transitionTo(State::PROXIMITY_HOLD);
}

// Stop the platform on a transition that ABANDONS the in-flight hop instead of
// replacing it. Same wire mechanics as enterProximityHold, no hold state.
//
// The invariant: the proximity guard runs ONLY in NAVIGATE / RETURN_NAV (see
// tick()), on the explicit assumption that every other state is stationary. So
// any transition out of a driving state that does not IMMEDIATELY publish a
// replacement goal must stop the platform itself — because ceasing to publish
// goal_pose does NOT stop nav2: the last accepted NavigateToPose goal runs to
// completion. Without this, the robot keeps rolling in a state the guard has
// been told is standing still, which is the one combination the coordination
// layer cannot see.
//
// That is not hypothetical. In a 2-robot run both robots' rendezvous-synced
// dwells ended 3 ms apart, both re-planned in the same instant, and both picked
// the last remaining vantage of the target before either had heard the other's
// 1 Hz claim. The loser took the cross-pick yield in doNavigate, hopped to
// EXPLOIT_PLAN — and its re-plan found NOTHING selectable (two vantages
// visited, the third claimed by the winner), so it never published another
// goal. nav2 spent the next 29 s driving a robot the guard believed was
// "planning" 6.6 m across the ring into the peer standing on the very vantage
// it had just yielded. They collided.
//
// Belt and braces, for the same reason enterProximityHold uses both: the cancel
// is fire-and-forget on the wire (a dropped or rejected cancel must not leave
// nav2 driving), so a brake goal at our own pose goes out as well, and
// whichever order bt_navigator processes the pair the robot ends with either no
// goal or a zero-travel one. The brake is harmlessly preempted the moment a
// later tick does select a real goal — it costs one goal_pose message.
//
// Every call site is an exit from a DRIVING state, so latest_pos_ is a live
// pose and the brake is genuinely zero-travel; do not call this from a state
// entered before the first pose, where it would command the frame origin.
void ExploPlannerNode::abandonNavGoal(const char* why) {
  if (nav_cancel_client_ && nav_cancel_client_->action_server_is_ready()) {
    last_nav_cancel_time_ = this->now();  // diagnostics: expected CANCELED
    last_nav_cancel_why_  = why;
    // The reason is copied into the callback, not captured as a pointer: the
    // response lands ticks later and one caller forwards failGoal's `reason`
    // argument, so nothing here may assume the string outlives this call.
    nav_cancel_client_->async_cancel_all_goals(
        [this, tag = std::string(why)](auto resp) {
          if (!resp ||
              resp->return_code !=
                  action_msgs::srv::CancelGoal::Response::ERROR_NONE) {
            RCLCPP_WARN(get_logger(),
                "Nav abandon [%s]: cancel returned code %d — the brake goal is "
                "the only stop command.",
                tag.c_str(), resp ? static_cast<int>(resp->return_code) : -1);
          }
        });
  } else {
    RCLCPP_WARN(get_logger(),
        "Nav abandon [%s]: cancel client for '%s' unavailable (proximity stop "
        "disabled, or the action server is not up) — the brake goal is the "
        "only stop command.",
        why, proximity_nav_cancel_action_.c_str());
  }
  // Brake in place. current_goal_ is deliberately left alone: callers still
  // read it (failGoal blacklists it) and the states we transition INTO
  // overwrite it when they select their own goal.
  CandidateViewpoint brake;
  brake.position = latest_pos_;
  brake.yaw = latest_yaw_;
  warnIfBrakePoseStale(why);
  publishGoal(brake);

  RCLCPP_INFO(get_logger(),
      "Abandoning nav goal [%s] in %s: cancelled + braking in place at "
      "(%.2f, %.2f) (pose age %.2fs).",
      why, stateName(state_), brake.position.x(), brake.position.y(),
      poseAgeSec());
}

void ExploPlannerNode::doProximityHold() {
  const auto now = this->now();
  const double held = (now - state_enter_time_).seconds();
  const auto d = prox_guard_->evaluate(latest_pos_, now, /*holding=*/true);

  const bool timed_out =
      proximity_max_hold_sec_ > 0.0 && held >= proximity_max_hold_sec_;
  if (d.hold && !timed_out) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
        "Proximity hold: '%s' at %.2f m (resume > %.2f m); held %.0fs.",
        d.peer_id.c_str(), d.dist_m, prox_guard_->config().resume_dist_m,
        held);
    return;
  }
  // The escape-hatch warning only applies when the peer is genuinely still
  // near — when the timeout lands on the same tick the guard releases, the
  // ordinary release below tells the story.
  if (timed_out && d.hold) {
    RCLCPP_WARN(get_logger(),
        "Proximity hold: max_hold_sec=%.0f reached with '%s' still at %.2f m "
        "— resuming anyway (escape hatch).",
        proximity_max_hold_sec_, d.peer_id.c_str(), d.dist_m);
  }

  // Resume the interrupted drive on the SAME goal. The re-publish is
  // mandatory — the cancel consumed nav2's goal, so only a fresh goal_pose
  // restarts it. state_enter_time_ is backdated by the drive time the goal
  // had already consumed, so the nav budget CONTINUES across the hold; the
  // progress window starts fresh (held time is not lack of progress). The
  // exploit give-up timer gets the held time back for the same reason: a
  // hold is not target stall.
  if (exploit_target_timing_) exploit_target_started_sec_ += held;
  prox_hold_total_sec_ += held;
  const char* why = d.hold ? "max-hold" : d.note.c_str();
  RCLCPP_INFO(get_logger(),
      "Proximity hold released after %.1fs [%s: '%s' at %.2f m] -> resuming "
      "drive to (%.2f, %.2f).",
      held, why, d.peer_id.c_str(), d.dist_m,
      current_goal_.position.x(), current_goal_.position.y());
  char buf[160];
  std::snprintf(buf, sizeof(buf), "clear reason=%s held=%.1f", why, held);
  publishProxState(buf);
  transitionTo(prox_resume_state_);
  state_enter_time_ =
      now - rclcpp::Duration::from_seconds(prox_nav_elapsed_sec_);
  resetProgressWindow(now);
  // The hold's brake goal is nav2's newest so far; only goals from the
  // re-send below count against this goal again.
  nav_ep_stamp_floor_ = nav_newest_stamp_;
  publishGoal(current_goal_);
}

void ExploPlannerNode::publishProxState(const std::string& state) {
  if (!prox_state_pub_) return;
  std_msgs::msg::String m;
  m.data = state;
  prox_state_pub_->publish(m);
}

// ==================================================================
// INTEGRATE state
// ==================================================================

void ExploPlannerNode::doIntegrate() {
  double elapsed = (this->now() - state_enter_time_).seconds();
  if (elapsed >= integrate_wait_) {
    transitionTo(State::LOG_STEP);
  }
}

// ==================================================================
// LOG_STEP state
// ==================================================================

void ExploPlannerNode::fillLiveColumns(StepMetrics& m) {
  const auto now = this->now();
  m.step = step_;
  m.sim_time_sec = now.seconds();
  m.distance_traveled = cumulative_distance_;
  // livePeerCount: the column documents "peers heard within one TTL", and
  // grace-retained exploit claims must not inflate it (CSV schema unchanged,
  // only the count's honesty restored).
  m.coord_active_peers  = coord_
      ? static_cast<int>(coord_->livePeerCount(now))
      : 0;
  m.rejected_by_minpos        = pending_rejected_by_minpos_;
  m.rejected_by_unreachable   = pending_rejected_by_unreachable_;
  if (phase_ != Phase::EXPLOIT) {
    m.n_candidates       = pending_n_candidates_;
    m.rejected_too_close = pending_rejected_too_close_;
    m.rejected_map       = pending_rejected_map_;
    m.rejected_clearance = pending_rejected_clearance_;
    m.rejected_blacklist = pending_rejected_blacklist_;
  } else {
    m.n_candidates = m.rejected_too_close = m.rejected_map =
        m.rejected_clearance = m.rejected_blacklist = 0;
  }

  // Cumulative proximity-hold columns. LOG_STEP is never reached mid-hold
  // (holds only interrupt driving states), so these are settled on a step row;
  // a status row during a hold leaves that hold out of them.
  m.prox_hold_count     = prox_hold_count_;
  m.prox_hold_total_sec = static_cast<float>(prox_hold_total_sec_);

  m.planner_state = stateName(state_);
  // Not set until the first transition, in WAIT_FOR_MAP.
  m.state_elapsed_sec = state_enter_time_.nanoseconds() > 0
      ? static_cast<float>(m.sim_time_sec - state_enter_time_.seconds())
      : 0.0f;

  if (have_pose_) {
    m.robot_x = latest_pos_.x();
    m.robot_y = latest_pos_.y();
    m.robot_z = latest_pos_.z();
    m.robot_yaw = latest_yaw_;
    m.robot_in_roi = inRoi(latest_pos_) ? 1 : 0;
  }
  // current_goal_ outlives its goal: while planning or finished it is stale.
  const bool goal_in_play =
      have_first_goal_pub_ && state_ != State::WAIT_FOR_MAP &&
      state_ != State::PLAN && state_ != State::EXPLOIT_PLAN &&
      state_ != State::RETURN_SYNC && state_ != State::DONE;
  if (goal_in_play) {
    m.goal_x = current_goal_.position.x();
    m.goal_y = current_goal_.position.y();
    m.goal_z = current_goal_.position.z();
    m.goal_yaw = current_goal_.yaw;
    if (have_pose_) {
      m.goal_dist_m = (latest_pos_ - current_goal_.position).head<2>().norm();
    }
    m.goal_trav_value = latest_plan_map_
        ? planMapCellAt(*latest_plan_map_, current_goal_.position)
        : kCellNoData;
  } else {
    m.goal_x = m.goal_y = m.goal_z = m.goal_yaw = m.goal_dist_m =
        std::numeric_limits<float>::quiet_NaN();
    m.goal_trav_value = kCellNoData;
  }

  m.done_streak = coverage_done_streak_;
  m.area_driven_m2 = static_cast<float>(driven_cells_.size());

  m.nav2_status = navStatusName(nav_ep_last_status_);
  m.nav2_publishers = nav_status_sub_
      ? static_cast<int>(nav_status_sub_->get_publisher_count())
      : -1;
  m.goal_subscribers = goal_pub_
      ? static_cast<int>(goal_pub_->get_subscription_count())
      : 0;
  m.map_age_sec = latest_scovox_map_
      ? static_cast<float>(m.sim_time_sec - last_map_rx_time_.seconds())
      : -1.0f;
  // Rejected windows count: they still show the mapper is alive.
  m.plan_map_age_sec = plan_map_windows_ok_ + plan_map_windows_rejected_ > 0
      ? static_cast<float>(std::chrono::duration<double>(
            std::chrono::steady_clock::now() - plan_map_last_window_time_)
            .count())
      : -1.0f;
}

void ExploPlannerNode::maybeWriteStatusRow() {
  if (metrics_status_period_sec_ <= 0.0) return;
  // A clock that went back (a restarted bag) writes a row now, rather than none
  // until it catches up, which would read as a hung node.
  const double since = this->now().seconds() - last_row_sec_;
  if (since >= 0.0 && since < metrics_status_period_sec_) return;
  // The map and area columns repeat the last step's: computing them needs a
  // map walk, and map_cache_ only refreshes in PLAN anyway.
  StepMetrics m = last_row_;
  m.row_type = "status";
  m.run_end_reason.clear();
  // The latest plan's pick, which is the goal being driven, not the last row's.
  m.selected_score      = current_goal_.score;
  m.selected_utility    = current_goal_.score;
  m.plan_time_ms        = pending_plan_ms_;
  m.mean_info_gain      = pending_mean_info_gain_;
  m.mean_path_cost      = pending_mean_path_cost_;
  m.selected_info_gain  = pending_selected_info_gain_;
  m.selected_path_cost  = pending_selected_path_cost_;
  m.pick_fallback       = pending_pick_fallback_;
  m.goal_outcome.clear();
  m.nav_elapsed_sec = 0.0f;
  m.goal_path_length_m = 0.0f;
  m.nav2_aborts = 0;
  m.nav2_recoveries = 0;
  m.nav2_error_code = -1;
  fillLiveColumns(m);
  m.phase = phase_ == Phase::EXPLOIT ? "exploit" : "explore";
  if (state_ == State::NAVIGATE || state_ == State::RETURN_NAV ||
      state_ == State::PROXIMITY_HOLD) {
    // The goal still being driven, so far.
    m.nav_elapsed_sec = m.state_elapsed_sec;
    m.goal_path_length_m = nav_ep_path_len_m_;
    m.nav2_aborts = nav_ep_aborts_;
    m.nav2_recoveries = nav_ep_recoveries_;
    m.nav2_error_code = nav_ep_error_code_;
  }
  logger_->logStep(m);
  last_row_sec_ = m.sim_time_sec;
}

StepMetrics ExploPlannerNode::writeStepRow() {
  StepMetrics m;
  m.row_type = state_ == State::DONE ? "end" : "step";
  if (state_ == State::DONE) m.run_end_reason = run_end_reason_;
  fillLiveColumns(m);
  m.selected_score = current_goal_.score;
  m.plan_time_ms = pending_plan_ms_;

  // Drain utility / coord diagnostics from doPlan().
  m.mean_info_gain      = pending_mean_info_gain_;
  m.mean_path_cost      = pending_mean_path_cost_;
  m.selected_info_gain  = pending_selected_info_gain_;
  m.selected_path_cost  = pending_selected_path_cost_;
  m.selected_utility    = current_goal_.score;
  // Cleared here: only doPlan sets it, so an exploit step reads "".
  m.pick_fallback             = pending_pick_fallback_;
  pending_pick_fallback_.clear();

  // How the goal behind this row ended (staged by logGoalEnd), then cleared
  // so a row with no goal end in between reads "" rather than a stale one.
  m.goal_outcome       = pending_goal_outcome_;
  m.nav_elapsed_sec    = pending_nav_elapsed_sec_;
  m.goal_path_length_m = pending_nav_path_len_m_;
  m.nav2_aborts        = pending_nav2_aborts_;
  m.nav2_recoveries    = pending_nav2_recoveries_;
  m.nav2_error_code    = pending_nav2_error_code_;
  pending_goal_outcome_.clear();
  pending_nav_elapsed_sec_ = 0.0f;
  pending_nav_path_len_m_  = 0.0f;
  pending_nav2_aborts_     = 0;
  pending_nav2_recoveries_ = 0;
  pending_nav2_error_code_ = -1;
  pending_nav_ep_id_       = 0;

  // Exploitation columns. Left at the "explore"/-1/0 defaults for exploration
  // rows; filled from the dwelled vantage for exploitation rows.
  if (phase_ == Phase::EXPLOIT) {
    m.phase             = "exploit";
    m.target_id         = pending_exploit_target_id_;
    m.vantage_index     = pending_exploit_vantage_index_;
    m.n_vantages_valid  = pending_exploit_n_valid_;
    m.vantage_los_clear = pending_exploit_los_clear_;
    m.dwell_sec         = pending_exploit_dwell_sec_;
  }

  // Aggregate map stats from map_cache_ (the fused ROI grid). The dscovox node
  // no longer computes these — scoring and stats both live in the planner now.
  // The grid walk + frontier-neighbour logic lives in MapCache::computeStats()
  // (shared with findFrontierCentroids, unit-testable in isolation).
  const auto stats = map_cache_->computeStats();
  m.total_observed_voxels = stats.total_voxels;
  m.frontier_voxels       = stats.frontier_voxels;
  m.mean_eig              = stats.mean_eig;
  m.mean_entropy          = stats.mean_entropy;
  m.mean_variance         = stats.mean_variance;

  // Area covered, on the same map_cache_ as the stats above.
  const auto columns = map_cache_->columnCoverage(roi_xy_);
  const double column_m2 = map_cache_->resolution() * map_cache_->resolution();
  m.area_mapped_m2 = static_cast<float>(columns.observed * column_m2);
  m.roi_area_m2    = static_cast<float>(columns.total * column_m2);
  const char* cov_src = "";
  m.unknown_fraction = static_cast<float>(coverageUnknownFraction(&cov_src));
  if (latest_plan_map_) {
    const auto cells = roiCellCounts(*latest_plan_map_, roi_xy_,
                                     plan_map_obstacle_threshold_);
    const double cell_m2 = static_cast<double>(latest_plan_map_->info.resolution) *
                           latest_plan_map_->info.resolution;
    m.area_traversable_m2 = static_cast<float>(
        (cells.total - cells.unknown - cells.obstacle) * cell_m2);
    m.area_obstacle_m2 = static_cast<float>(cells.obstacle * cell_m2);
  }

  logger_->logStep(m);
  last_row_ = m;
  last_row_sec_ = m.sim_time_sec;
  if (m.row_type == "end") {
    // step_ is the number of steps done by now, not a step of its own.
    RCLCPP_INFO(get_logger(),
        "End row logged (%s): %d steps, voxels=%d frontiers=%d dist=%.2f",
        m.run_end_reason.c_str(), step_, m.total_observed_voxels,
        m.frontier_voxels, m.distance_traveled);
  } else {
    RCLCPP_INFO(get_logger(),
        "Step %d logged: voxels=%d frontiers=%d dist=%.2f mean_eig=%.4f",
        step_, m.total_observed_voxels, m.frontier_voxels,
        m.distance_traveled, m.mean_eig);
  }
  return m;
}

void ExploPlannerNode::doLogStep() {
  const StepMetrics m = writeStepRow();
  step_++;
  // The budget limits exploration only. An exploitation step past it goes on
  // to the next vantage, and the empty-queue revert to PLAN ends the run
  // there (doPlan's budget check). Ending it here instead would send the robot
  // through DONE, or home with rendezvous on, after every vantage.
  if (step_ >= max_steps_ && phase_ != Phase::EXPLOIT) {
    RCLCPP_INFO(get_logger(),
        "Step budget reached: %d steps, %.2fm traveled, %d final voxels.",
        step_, cumulative_distance_, m.total_observed_voxels);
    // Route through finishOrRendezvous, NOT straight to DONE. This is the
    // dominant termination path in dense terrain (the coverage threshold may
    // never be reached), and going directly to DONE meant a robot that spent
    // its step budget shut down wherever it happened to stop — never returning
    // to home_position_ and never releasing its teammate's barrier.
    // The return drive happens after the budget is spent, so it costs no steps.
    finishOrRendezvous("step-budget");
  } else {
    // Route by phase: exploitation steps loop back to the vantage planner,
    // exploration steps to the exploration planner.
    transitionTo(phase_ == Phase::EXPLOIT ? State::EXPLOIT_PLAN
                                          : State::PLAN);
  }
}

// ==================================================================
// EXPLOIT states — vantage-point selection + dwell around a tree target
// ==================================================================

void ExploPlannerNode::onTreeTarget(
    const explo_planner_msgs::msg::TreeTarget::SharedPtr& msg) {
  // STATUS_DONE is a completion broadcast (reserved for a future peer/detector
  // marking a tree already inspected), not a request to inspect — never queue
  // it for circling.
  if (msg->status == explo_planner_msgs::msg::TreeTarget::STATUS_DONE) {
    RCLCPP_DEBUG(get_logger(),
        "Tree target id=%u arrived STATUS_DONE — not queued.", msg->target_id);
    return;
  }

  // Targets are consumed in map_frame_ without reframing (same convention as
  // the fused map). Warn once on a frame mismatch so a misplaced target is
  // diagnosable rather than silently circled at the wrong spot.
  if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_) {
    RCLCPP_WARN_ONCE(get_logger(),
        "Tree target frame_id '%s' != planner map_frame '%s' — target is used "
        "without reframing and would be misplaced.",
        msg->header.frame_id.c_str(), map_frame_.c_str());
  }
  Eigen::Vector3f center(static_cast<float>(msg->center.x),
                         static_cast<float>(msg->center.y),
                         static_cast<float>(msg->center.z));
  const bool added = target_queue_.ingest(
      msg->target_id, center, msg->radius, msg->height,
      static_cast<float>(target_dedup_radius_m_));
  if (added) {
    RCLCPP_INFO(get_logger(),
        "Ingested tree target id=%u at (%.2f, %.2f) r=%.2f by '%s' "
        "(%zu pending).",
        msg->target_id, center.x(), center.y(), msg->radius,
        msg->discovered_by.c_str(), target_queue_.pendingCount());
    // Arm the fine band the moment the target enters the queue (release ==
    // exploitation-phase start for the whole team), not on activation: every
    // robot then fine-maps any released trunk its lidar reaches — including
    // the approach drive and a tree a peer is circling. Dedup'd re-reports
    // skip this (their region is already registered).
    if (region_pub_) {
      publishRefinementRegion(msg->target_id, center, msg->radius,
                              /*remove=*/false);
    }
  } else {
    RCLCPP_DEBUG(get_logger(),
        "Duplicate tree target id=%u ignored.", msg->target_id);
  }
}

void ExploPlannerNode::onPeerExploitIntent(
    const explo_planner_msgs::msg::RobotIntent& msg) {
  if (!coord_enabled_ || !exploitation_enabled_) return;
  if (!msg.exploit || msg.dwelled_mask == 0u) return;
  if (msg.robot_id == robot_name_) return;  // echo of our own broadcast

  // Find the peer's target in the local queue. Both robots ingest the same
  // global targets topic, so ids agree; if the TreeTarget hasn't arrived here
  // yet (ordering race) the merge silently no-ops and the per-tick merge in
  // doExploitPlan catches up while the peer's claim is still alive.
  const Target* local = nullptr;
  for (const auto& t : target_queue_.targets()) {
    if (t.id == msg.target_id) { local = &t; break; }
  }
  if (!local || local->status == Target::Status::DONE) return;

  // Ring indices are only meaningful on the identical ring, so regenerate it
  // from the locally stored (center, radius) — same inputs on every robot.
  const auto vantages =
      vantage_planner_->generateVantages(local->center, local->radius);
  std::vector<Eigen::Vector3f> ring;
  ring.reserve(vantages.size());
  for (const auto& v : vantages) ring.push_back(v.position);

  if (target_queue_.mergePeerDwells(msg.target_id, msg.dwelled_mask, ring)) {
    RCLCPP_INFO(get_logger(),
        "Merged peer '%s' dwell credit on target %u (mask=0x%x): team "
        "clear-LoS dwells now %d/%d.",
        msg.robot_id.c_str(), msg.target_id, msg.dwelled_mask,
        local->clear_los_dwells, min_vantages_required_);
  }
}

bool ExploPlannerNode::inRoi(const Eigen::Vector3f& pos) const {
  return roi_xy_.contains(pos.x(), pos.y());
}

// Close the active target (success or partial) and route back to the queue or
// to exploration. Shared by both DONE paths in doExploitPlan.
void ExploPlannerNode::finishActiveTarget(bool success) {
  const Target* t = target_queue_.active();
  const uint32_t id = t ? t->id : 0u;
  const int clear = t ? t->clear_los_dwells : 0;
  // Disarm the fine band for this trunk — integration stops, the fine voxels
  // already fused stay in the lattice for offline post-processing. Only on
  // DONE: a stand-down (deactivate) keeps the region live because the target
  // returns to PENDING and the phase is still exploitation.
  if (t && region_pub_) {
    publishRefinementRegion(t->id, t->center, t->radius, /*remove=*/true);
  }
  target_queue_.markActiveDone();
  have_active_intent_ = false;     // release the claim now the target is closed
  exploit_target_timing_ = false;  // next active target re-latches the timer
  current_is_approach_   = false;
  RCLCPP_INFO(get_logger(),
      "Target %u exploitation %s (%d/%d clear-LoS vantages dwelled).",
      id, success ? "COMPLETE" : "PARTIAL", clear, min_vantages_required_);

  if (target_queue_.hasPending()) {
    transitionTo(State::EXPLOIT_PLAN);  // doExploitPlan activates the next one
  } else {
    phase_ = Phase::EXPLORE;
    helper_seen_exploiter_ = false;  // a later batch waits for a claim again
    RCLCPP_INFO(get_logger(),
        "Target queue empty -> reverting to EXPLORE.");
    transitionTo(State::PLAN);
  }
}

// Fine-TSDF region relay (RefinementRegion is field-compatible with TreeTarget
// by design — see scovox_msgs/msg/RefinementRegion.msg). center.z forwards as
// base_z, the trunk base the scovox slab params offset from; the radius is
// swapped for the trunk-scale fine_region_radius_m unless that is <= 0.
void ExploPlannerNode::publishRefinementRegion(uint32_t id,
                                               const Eigen::Vector3f& center,
                                               float radius, bool remove) {
  scovox_msgs::msg::RefinementRegion m;
  m.id = id;
  m.x = center.x();
  m.y = center.y();
  m.base_z = center.z();
  m.radius = fine_region_radius_m_ > 0.0
                 ? static_cast<float>(fine_region_radius_m_)
                 : radius;
  m.remove = remove;
  region_pub_->publish(m);
  RCLCPP_INFO(get_logger(),
      "%s fine refinement region id=%u at (%.2f, %.2f) r=%.2f.",
      remove ? "Removed" : "Registered", id, m.x, m.y, m.radius);
}

// Called once, on the tick that latches shutdown_requested_ (State::DONE,
// done_action=shutdown). DONE-idle deliberately does NOT clean up: its
// regions stay armed because a target released while idling resumes the
// exploit sub-loop. Removes here are idempotent with the per-target remove
// in finishActiveTarget.
void ExploPlannerNode::removeLiveRefinementRegions() {
  if (!region_pub_) return;
  for (const auto& t : target_queue_.targets()) {
    if (t.status == Target::Status::DONE) continue;
    publishRefinementRegion(t.id, t.center, t.radius, /*remove=*/true);
  }
}

// March from just outside the trunk outward along the line toward the robot and
// return the point closest to the trunk that is in-ROI, a free planning_map cell
// outside the clearance zone, reachable from the robot via the (already-flooded)
// cost grid, and not blacklisted. This is the nearest spot we can actually drive to that makes
// progress toward a target whose vantage ring is still unmapped/unreachable;
// driving there maps the surroundings so a vantage can pass on a later tick.
// Returns false if no such point exists meaningfully nearer the trunk than the
// robot already is. Caller must have flooded cost_grid_ from robot_pos.
bool ExploPlannerNode::computeApproachGoal(const Eigen::Vector3f& center,
                                           float radius,
                                           const Eigen::Vector3f& robot_pos,
                                           Eigen::Vector3f& out) const {
  const float dx = robot_pos.x() - center.x();
  const float dy = robot_pos.y() - center.y();
  const float robot_dist = std::sqrt(dx * dx + dy * dy);
  if (robot_dist < 1e-3f) return false;  // robot sits on the trunk axis
  const float ux = dx / robot_dist;
  const float uy = dy / robot_dist;

  // Step at the cost-grid resolution (fall back if the grid isn't sized yet).
  float step = cost_grid_->resolution();
  if (!(step > 0.0f)) step = 0.25f;

  // Never place the approach goal inside the trunk: start at the vantage
  // standoff for this radius. Require a real move (so we don't re-issue a goal
  // we're effectively already at) by stopping short of the robot.
  const float start_d = vantage_planner_->standoffFor(radius);
  const float min_progress =
      std::max(2.0f * static_cast<float>(goal_xy_tol_), step);
  for (float d = start_d; d <= robot_dist - min_progress; d += step) {
    const float px = center.x() + ux * d;
    const float py = center.y() + uy * d;
    // An approach waypoint's z is inert downstream (see exploitZAt), so an
    // unmapped column falls back to the robot's own altitude rather than
    // dropping the point — the whole purpose of the march is to go map ground
    // we have no height for yet.
    float pz = exploitZAt(px, py);
    if (!std::isfinite(pz)) pz = robot_pos.z();
    Eigen::Vector3f p(px, py, pz);
    if (!inRoi(p)) continue;
    if (latest_plan_map_ && !isCellFree(p)) continue;
    // Not beside an obstacle: the same clearance zone exploration goals keep
    // out of (planning_map_clearance_m).
    if (latest_plan_map_ && cost_model_.clearance_m > 0.0f &&
        cost_grid_->inClearanceZone(p)) continue;
    // Reachability only when a planning_map/cost grid exists; with no map,
    // accept the straight-line point (same fallback as the vantage loop).
    if (latest_plan_map_ && !cost_grid_->reachable(p)) continue;
    if (failed_goals_.isNear(p, failed_goal_radius_m_)) continue;
    out = p;
    return true;  // closest-to-trunk reachable point on the ray
  }
  return false;
}

// Standing / sightline height for an exploitation point at (x, y).
//
// Flat mode: the fixed absolute vantage height, as before.
//
// Terrain mode: the ingest band is robot-relative ([z_robot + roi_min_z,
// z_robot + roi_max_z]), so an absolute vantage height leaves the band entirely
// once the robot is on ground far from z = 0 — over this AO's ~14 m of relief
// that is most of it. generateVantages() puts the vantage at that height and
// lineOfSightClear() marches its ray at the vantage z, so the occlusion test
// would find no voxels at all and pass every angle trivially: vantages accepted
// with no visibility check, and `vantage_los_clear` logged as a meaningless 1.
// Snapping to local ground + the candidate clearance keeps the sightline in the
// observed volume, the same way exploration candidates are placed.
//
// Returns NaN in terrain mode when no ground is found under (x, y), and the
// CALLER decides — because the two consumers need opposite things and the old
// shared "fall back to the robot's own z" was wrong for one of them:
//
//   - A vantage's z IS the measurement. lineOfSightClear() marches its ray at
//     exactly this height, so standing the ray at the robot's altitude over a
//     column whose ground is unknown re-creates the very bug this function was
//     added to fix, one level up: the ray leaves the observed volume, finds no
//     occluders, and the angle passes with a meaningless vantage_los_clear=1.
//     The vantage must be REJECTED instead (rej_noground), and the target left
//     open — its own give-up timer closes it PARTIAL, which is the honest
//     outcome for a trunk we could never see.
//   - An approach waypoint's z is inert: it feeds inRoi (XY-only), isCellFree
//     and reachable (both 2D), the failed-goal disc (XY) and then a nav2 goal,
//     which is a 2D navigator. So the robot's own z is a fine stand-in there,
//     and rejecting would be actively harmful — the approach march exists to
//     go MAP the unmapped ground, so refusing to drive anywhere the ground is
//     unmapped deadlocks exactly the case it is for.
float ExploPlannerNode::exploitZAt(float x, float y) const {
  const float flat_z = vantage_planner_->config().robot_z;
  if (!terrain_relative_z_ || !map_cache_) return flat_z;
  const auto& c = candidate_gen_->config();
  const float z_ref = have_pose_ ? latest_pos_.z() : 0.0f;
  const float gz = map_cache_->groundZAt(
      x, y, z_ref - c.ground_search_below, z_ref + c.ground_search_above,
      c.occ_thresh, c.ground_stack_max_m);
  if (!std::isfinite(gz)) return std::numeric_limits<float>::quiet_NaN();
  // Same band clamp exploration candidates get (CandidateConfig::roi_min_z):
  // the LoS ray has to march inside the ingested volume to mean anything.
  const float z = gz + c.z_clearance;
  if (!(eff_roi_max_z_ >= eff_roi_min_z_)) return z;
  return std::clamp(z, eff_roi_min_z_, eff_roi_max_z_);
}

void ExploPlannerNode::startExploitNavigate(const Eigen::Vector3f& robot_pos,
                                            bool publish_exploit_intent) {
  publishGoal(current_goal_);

  // Publish the goal as an exploit intent: peers on the same trunk consult it
  // in their vantage loop (MinPos, per-vantage radius) to take a different
  // angle, and the dwelled_mask carries this robot's clear-LoS credit for the
  // team quota. claim_radius_m ships the per-vantage disc so the claim's
  // stored radius matches its exploit semantics.
  if (publish_exploit_intent && intent_pub_ && coord_) {
    const Target* t = target_queue_.active();
    current_intent_msg_ = coord_->buildIntent(
        current_goal_, robot_pos, this->now(),
        static_cast<float>(coord_claim_ttl_sec_),
        static_cast<float>(coord_vantage_claim_radius_m_),
        /*planner_type_id (eig)=*/0u, map_frame_,
        /*exploit=*/true,
        /*target_id=*/t ? t->id : 0u,
        /*dwelled_mask=*/t ? t->clear_mask : 0u);
    publishCurrentIntent();
    have_active_intent_ = true;
  }

  transitionTo(State::NAVIGATE);

  // Initialise the smart-timeout state for this NAVIGATE cycle (same as doPlan,
  // including the driven path length the caller staged).
  const float dx = current_goal_.position.x() - robot_pos.x();
  const float dy = current_goal_.position.y() - robot_pos.y();
  float dist = std::sqrt(dx * dx + dy * dy);
  if (std::isfinite(pending_selected_path_len_))
    dist = std::max(dist, pending_selected_path_len_);
  nav_budget_sec_ = navBudgetSec(dist, nav_speed_est_mps_, nav_safety_factor_,
                                 nav_min_timeout_sec_, nav_max_timeout_sec_);
  resetProgressWindow(state_enter_time_);
  startNavEpisode(dist);
}

bool ExploPlannerNode::vantageVetoedByPeers(uint32_t target_id,
                                            const Eigen::Vector3f& v_pos,
                                            const Eigen::Vector3f& robot_pos) {
  // Uses the small per-vantage disc, NOT the exploration-scale
  // coord_claim_radius_m — one fov-range disc would swallow the whole ring
  // and veto the tree outright instead of splitting the angles across the
  // team. Two claim rules, and which one applies is decided by the CLAIM
  // KIND, not by geometry; a third rule then contests the peers that are
  // parked on this ring with no claim on this angle yet. NOTE the default
  // (nullptr) liveness on claimMatching: exploit claims are read as RETAINED
  // — grace included — because a vantage under recent pursuit must stay
  // denied across a receive-side delivery gap (see Coordination's ctor doc
  // for the starved-executor incident that motivated the grace window).
  const auto* peer = coord_->claimMatching(
      v_pos, static_cast<float>(coord_vantage_claim_radius_m_));
  // An EXPLOIT claim on THIS trunk is not contested by distance at all: a
  // ring angle under active pursuit belongs to its claimant until the claim
  // lapses. Live-distance MinPos is what lost a ring — a robot standing at
  // the trunk having just finished one angle was, by construction, closer to
  // every remaining vantage than a peer 12 m out and 19 s into its drive, so
  // it took the angle the peer was already committed to, both converged on
  // one point, the proximity right-of-way braked the loser 8 times, and the
  // winner closed the 3/3 quota solo. The comparison was never meaningful
  // here: cost-to-go, not cost-so-far, is what a peer mid-hop has left.
  if (peer && peer->exploit && peer->target_id == target_id) return true;
  // Any other claim shape keeps the distance contest. An EXPLORATION claim
  // carries the fov-range disc (~8-10 m), wide enough to cover the entire
  // ring, so yielding to it unconditionally would veto every vantage of the
  // tree for as long as a peer explores anywhere near it.
  if (peer && !coord_->selfWinsAgainst(robot_pos, v_pos, *peer, robot_name_))
    return true;
  // Third rule, and it is not about claims on this angle at all — both
  // rules above can only see a vantage a peer has ALREADY claimed, and the
  // race that actually hurts happens BEFORE any claim exists. When the
  // dwell-sync barrier releases the team, every parked robot re-plans within
  // milliseconds of every other, and the 1 Hz claim exchange is blind for
  // that first instant: with one angle left, every free robot picks it.
  // Observed: two robots picked the same last vantage 3 ms apart, and the
  // loser's in-flight yield (doNavigate) came 83 ms too late to prevent the
  // drive — they collided.
  //
  // So contest the peers we KNOW are parked on this ring. A staged claim is
  // set at dwell entry and kept while its producer re-plans in place, i.e.
  // that peer is about to pick from a dead standstill beside the ring;
  // settle it now with the same total order the in-flight tiebreak would
  // use later, and if the parked peer strictly wins the angle simply do not
  // select it — no goal, no drive, no yield to walk back. Because staged
  // claims come only from stationary producers, its broadcast robot_pos
  // still matches reality, both sides evaluate the same antisymmetric
  // comparison, and exactly one robot admits the vantage without exchanging
  // a message.
  //
  // DRIVING peers are deliberately not contested by position here — their
  // claim discs above are their instrument. A mover's wire pose is a
  // heartbeat stale, and a robot still approaching from far away is farther
  // from EVERY angle on the ring, so position-contesting movers would freeze
  // it out of the whole tree and serialize exactly what the barrier exists
  // to parallelize. The doNavigate tiebreak remains the backstop for the
  // residual race between two robots that each believed they had won
  // (comms skew).
  return coord_->stagedExploitPeerWinning(
             target_id, v_pos, robot_pos, robot_name_, this->now()) != nullptr;
}

bool ExploPlannerNode::holdDwelledVantage(
    Target* tgt, const std::vector<CandidateViewpoint>& vantages,
    const Eigen::Vector3f& robot_pos) {
  // The requirement, from the operator watching the 2-robot sim live: "both
  // robot go to their vantage poses[,] the dwell time starts, then one of the
  // robots get the next vantage pose, it goes there then dwell time starts[,]
  // then after dwell time finishes the exploitation finishes" — and the robot
  // that does NOT get the last vantage "should have kept the first vantage
  // pose". What it did instead (run9) was thrash: every time the winner's
  // claim aged out of the table mid-delivery-gap, the parked loser re-selected
  // the winner's vantage, rolled toward it for ~0.6 s, yielded it back, and
  // braked ~0.15 m further off its own vantage — twice, plus 25 s of retry
  // log spam, ending 0.3 m off-pose with a random heading.
  //
  // So: once THIS robot has completed a dwell on this target and every other
  // angle of the ring is either team-visited or peer-denied (the SAME rules
  // the selection walk uses — vantageVetoedByPeers), there is nothing left
  // for it to contribute by driving. Park on the dwelled vantage, keep the
  // staged claim beating (a peer's dwell barrier reads it as "released"),
  // and let the tick's earlier stages — team-quota merge, per-target timeout
  // — end the hold. Exit paths, all above or upstream of this branch:
  //   * peer's mask merge completes the quota -> finishActiveTarget;
  //   * the winner dies -> its claim ages out (TTL + grace) -> the angle
  //     stops being vetoed -> this returns false and the normal walk selects;
  //   * per-target timeout -> PARTIAL.
  // This branch also runs BEFORE the fused-map refresh and flood, so a
  // holding robot's ticks drop from seconds to microseconds — which is what
  // lets the single-threaded executor actually deliver the peer's heartbeats
  // while we hold (the receive-side gap that started all of this).
  if (!held_vantage_valid_ || held_vantage_target_id_ != tgt->id) return false;

  for (const auto& v : vantages) {
    if (target_queue_.isVantageVisited(
            v.position, static_cast<float>(vantage_visited_tol_m_)))
      continue;
    // NOT visited: only a peer-denial keeps it off the table. Blacklist alone
    // is deliberately NOT enough to hold on — a blacklisted-but-unclaimed
    // angle means nobody is going there, and parking would leave the ring
    // permanently short; the normal walk's retry/approach/timeout machinery
    // owns that case.
    if (!vantageVetoedByPeers(tgt->id, v.position, robot_pos)) return false;
  }

  // Ring covered. Re-anchor if the yield-roll drifted us off the pose (the
  // brake goal in abandonNavGoal stops the platform where it happens to be,
  // which after a ~0.6 s roll is decimetres off the vantage): publish the
  // held vantage itself as the nav goal. This is a sub-metre reposition onto
  // our own angle — the contested angle is a third of the ring away — and
  // publishGoal alone is correct here: there is no in-flight hop to cancel
  // (the yield already abandoned it) and EXPLOIT_PLAN is re-entered every
  // tick, so arrival needs no state transition.
  {
    const float dx = robot_pos.x() - held_vantage_pose_.position.x();
    const float dy = robot_pos.y() - held_vantage_pose_.position.y();
    const float yaw_err = std::remainder(
        latest_yaw_ - held_vantage_pose_.yaw, 2.0f * static_cast<float>(M_PI));
    if (dx * dx + dy * dy > goal_xy_tol_ * goal_xy_tol_ ||
        std::abs(yaw_err) > goal_yaw_tol_) {
      publishGoal(held_vantage_pose_);
    }
  }

  // Keep the staged hold-claim beating. After a completed dwell the cached
  // intent already IS this claim (dwell entry set staged=true, the dwell-end
  // broadcast patched the mask, and LOG_STEP left it alone) — but after a
  // YIELD the intent was released (have_active_intent_=false, deliberately:
  // a kept claim would have been the CONCEDED angle with staged=false, which
  // would hold the winner's barrier open against us). Rebuild it here as
  // what we actually are: staged on our own dwelled vantage. The heartbeat
  // then re-publishes it at 1 Hz for as long as we hold.
  if (intent_pub_ && (!have_active_intent_ || !current_intent_msg_.staged ||
                      current_intent_msg_.target_id != tgt->id)) {
    current_intent_msg_ = coord_->buildIntent(
        held_vantage_pose_, robot_pos, this->now(),
        static_cast<float>(coord_claim_ttl_sec_),
        static_cast<float>(coord_vantage_claim_radius_m_),
        /*planner_type_id (eig)=*/0u, map_frame_,
        /*exploit=*/true, tgt->id, tgt->clear_mask, /*staged=*/true);
    publishCurrentIntent();
    have_active_intent_ = true;
  } else if (have_active_intent_) {
    // Team credit can grow while we hold (the winner's dwell lands in our
    // clear_mask via the merge above this branch); keep the broadcast mask
    // current so OUR heartbeat also carries the newest union.
    current_intent_msg_.dwelled_mask = tgt->clear_mask;
  }

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
      "Target %u: holding vantage %d (staged) — ring covered by team; "
      "waiting for quota (%d/%d clear-LoS dwells).",
      tgt->id, held_vantage_index_, tgt->clear_los_dwells,
      min_vantages_required_);
  return true;
}

void ExploPlannerNode::doExploitPlan() {
  // exploit_after_exploration: this robot has finished exploring, but a
  // teammate is still at it. Wait here, beaconing presence, until it finishes
  // or the fallback passes. Ahead of everything else, so the wait never runs
  // a target's give-up timer or a helper's.
  if (targetsHeldForExploration(/*log_hold=*/true)) {
    if (returnHomeWhileHeld()) return;
    ensurePresenceIntent();
    return;
  }
  if (exploit_helper_) {
    doHelperPlan();
    return;
  }
  auto plan_start = this->now();

  // NOTE the ordering here: target bookkeeping, the team-quota merge and the
  // per-target timeout all run BEFORE the fused-map / planning_map waits
  // further down. None of them need a map, and putting them first means a map
  // that never arrives cannot pin the planner in EXPLOIT_PLAN — a peer
  // completing the ring or the wall-clock timeout still closes the target and
  // reverts to EXPLORE.

  // Ensure we have an active target (the doPlan / mid-hop hooks activate one;
  // after a target finishes we promote the next here).
  Target* tgt = target_queue_.active();
  if (!tgt) {
    tgt = target_queue_.activate();
    if (!tgt) {  // queue drained
      phase_ = Phase::EXPLORE;
      transitionTo(State::PLAN);
      return;
    }
  }

  // (Re)start the per-target give-up timer whenever a new target becomes
  // active, so the timeout below measures time spent on *this* trunk only.
  // The !timing_ disjunct also catches a rendezvous stand-down re-activating
  // the SAME id (startReturnHome clears timing_): the return drive and
  // barrier wait must not count against the target. Progress events re-arm
  // the timer elsewhere: approach arrival (doNavigate) and completed dwell
  // (doExploitDwell); proximity holds refund it (doProximityHold release).
  if (!exploit_target_timing_ || exploit_target_started_id_ != tgt->id) {
    exploit_target_started_id_  = tgt->id;
    exploit_target_started_sec_ = this->now().seconds();
    exploit_target_timing_      = true;
  }

  // Generate the fixed angular vantage set around the trunk. Deterministic
  // from (center, radius), so ring index k names the same pose on every
  // robot — generated before the quota check because the peer-credit merge
  // below needs the canonical ring positions.
  auto vantages = vantage_planner_->generateVantages(tgt->center, tgt->radius);
  // Terrain mode: lift each vantage (and therefore its LoS ray, which marches
  // at the vantage z) onto the local ground — see exploitZAt(). Ring identity
  // across robots is unaffected: every ring/visited comparison in TargetQueue
  // is XY-only (dist2xy), so only the angular index has to agree.
  if (terrain_relative_z_) {
    for (auto& v : vantages)
      v.position.z() = exploitZAt(v.position.x(), v.position.y());
  }

  // Team quota: fold peers' clear-LoS dwell masks (carried on their exploit
  // intents) into this target before checking success. The event-driven merge
  // in onPeerExploitIntent normally gets there first; this per-tick pass
  // catches the ordering race where a peer's intent arrived before the
  // TreeTarget was ingested locally.
  if (coord_ && coord_->enabled()) {
    coord_->prune(plan_start);
    const uint32_t peer_mask = coord_->peerDwellUnion(tgt->id);
    if (peer_mask != 0u) {
      std::vector<Eigen::Vector3f> ring;
      ring.reserve(vantages.size());
      for (const auto& v : vantages) ring.push_back(v.position);
      if (target_queue_.mergePeerDwells(tgt->id, peer_mask, ring)) {
        RCLCPP_INFO(get_logger(),
            "Target %u: merged peer dwell credit (mask=0x%x) -> team "
            "clear-LoS dwells %d/%d.",
            tgt->id, peer_mask, tgt->clear_los_dwells,
            min_vantages_required_);
      }
    }
  }

  // Already enough clear-LoS vantages dwelled (team union when coordination
  // is on) -> success for the whole trunk.
  if (tgt->clear_los_dwells >= min_vantages_required_) {
    finishActiveTarget(/*success=*/true);
    return;
  }

  // Hard per-target wall-clock bound. This sits ABOVE all vantage-selection
  // logic AND above the map waits below on purpose:
  //   * a target can keep producing a "selectable" vantage every tick (e.g.
  //     the blacklist TTL re-offers vantages faster than the nav budget can
  //     exhaust the ring) and spin here forever, never reaching the give-up
  //     path further down;
  //   * a map that never arrives (field runs publish NO planning_map) would
  //     otherwise pin the planner in the early returns below with no escape.
  // Bounding it here makes exploitation of one trunk provably terminate, so
  // the phase always reverts to EXPLORE.
  if (exploit_target_timeout_sec_ > 0.0) {
    const double waited = this->now().seconds() - exploit_target_started_sec_;
    if (waited >= exploit_target_timeout_sec_) {
      RCLCPP_WARN(get_logger(),
          "Target %u: exploitation timeout after %.0fs (limit %.0fs) -> PARTIAL.",
          tgt->id, waited, exploit_target_timeout_sec_);
      finishActiveTarget(/*success=*/false);
      return;
    }
  }

  // Hold branch: with a dwell of our own banked and every other ring angle
  // team-visited or peer-denied, PARK on the dwelled vantage instead of
  // running the full selection below (see holdDwelledVantage for the run9
  // thrash this replaces). Placed above the map refresh + flood on purpose:
  // a holding robot's tick must cost microseconds, not seconds, or the
  // executor starves the very intent subscription whose claims the hold
  // decision reads. Quota merge and the per-target timeout stay ABOVE this,
  // so a hold can always end.
  if (coord_ && coord_->enabled() &&
      holdDwelledVantage(tgt, vantages, latest_pos_)) {
    return;
  }

  // The LoS ray-march reads the fused grid; refresh it (cheap when unchanged).
  if (!loadLatestMap()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "EXPLOIT_PLAN: no usable fused map (%s); retrying next tick.",
        mapStatusStr().c_str());
    return;
  }

  // Vantage validation (free-cell + reachability) and the approach fallback use
  // the 2D planning_map when it is enabled. With use_planning_map=false there is
  // never a map: vantages are then validated on straight-line geometry (no
  // obstacle/reachability check — avoidance is delegated to the navigator,
  // mirroring exploration's map-less fallback), so we do NOT wait here.
  // When the map IS enabled but has not arrived yet, wait rather than drive
  // blind toward the trunk. The wait is BOUNDED: the per-target timeout above
  // keeps ticking, so a mis-wired planning_map times the target out PARTIAL
  // instead of hanging in EXPLOIT_PLAN forever.
  if (use_planning_map_ && !latest_plan_map_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "EXPLOIT_PLAN: no planning_map yet; waiting before selecting vantages "
        "(gives up PARTIAL at exploit_target_timeout_sec=%.0fs).",
        exploit_target_timeout_sec_);
    return;
  }

  // Age out stale blacklist entries (same TTL as exploration) so a vantage that
  // failed earlier can be retried once its entry expires.
  failed_goals_.prune(plan_start.seconds(), failed_goal_ttl_sec_);
  visited_goals_.prune(plan_start.seconds(), visited_goal_ttl_sec_);

  const auto robot_pos = latest_pos_;

  // Build the cost grid for reachability + nearest-vantage ordering, but only
  // when a planning_map is available. Unlike exploration (a bounded local
  // flood), exploitation may have to drive across the map to reach the trunk,
  // so the flood is UNBOUNDED (cap <= 0) — a target released while the robot is
  // far away must still resolve as reachable as long as a known-free path
  // exists. ~5 ms once per vantage, infrequent. With use_planning_map=false
  // there is no obstacle layer to flood: have_cost stays false and every
  // vantage is ordered by straight-line distance with no reachability filter.
  //
  // Cached on (map generation, source pose). "once per vantage" only held while
  // a vantage was selectable: when none is, EXPLOIT_PLAN does NOT transition
  // and is therefore re-entered at the full 10 Hz tick rate until the target
  // times out — up to ~1200 whole-grid floods per target, all identical, on
  // the single-threaded executor that also has to service the map and TF
  // callbacks. Rebuild only when the planning map or the robot pose actually
  // changed.
  bool have_cost = false;
  if (latest_plan_map_) {
    constexpr float kFloodRefreshM = 0.5f;
    ensureCostGridBuilt();  // clears exploit_flood_valid_ on a new map
    const bool stale =
        !exploit_flood_valid_ ||
        exploit_flood_gen_ != plan_map_gen_ ||
        (robot_pos - exploit_flood_pos_).head<2>().norm() > kFloodRefreshM;
    if (stale) {
      cost_grid_->floodFrom(robot_pos, /*radius_cap_m (unbounded)=*/0.0f,
                            robot_clear_m_);
      exploit_flood_valid_   = true;
      exploit_flood_gen_     = plan_map_gen_;
      exploit_flood_pos_     = robot_pos;
      exploit_flood_reached_ = cost_grid_->reachedCellCount();
      // Same grid as doPlan's bounded flood — that cache is now overwritten.
      plan_flood_valid_ = false;
    }
    constexpr size_t kMinReachedForFilter = 10;
    have_cost = exploit_flood_reached_ >= kMinReachedForFilter;
  }

  // Validate every vantage; pick the nearest (by path cost) that is valid,
  // unvisited and not blacklisted. Validation = ROI + free-cell + reachable +
  // LoS-clear (the first three reuse the exploration filters).
  int   best_idx  = -1;
  float best_cost = std::numeric_limits<float>::infinity();
  int   n_valid   = 0;
  int rej_roi = 0, rej_map = 0, rej_clear = 0, rej_unreach = 0, rej_los = 0,
      rej_visited = 0, rej_blk = 0, rej_minpos = 0, rej_noground = 0;

  for (size_t i = 0; i < vantages.size(); ++i) {
    const auto& v = vantages[i];
    // Terrain mode with no ground under this angle: exploitZAt returned NaN and
    // there is no honest height to march the LoS ray at. Reject rather than
    // guess — see exploitZAt. Counted separately from rej_roi because in the
    // field the two mean completely different things ("outside the AO box" vs
    // "this column is not mapped yet"), and inRoi is XY-only so it would not
    // catch a NaN z anyway.
    if (!std::isfinite(v.position.z())) { ++rej_noground; continue; }
    if (!inRoi(v.position)) { ++rej_roi; continue; }
    // Free-cell check only when a planning_map is present; without one
    // isCellFree() is conservatively false and would reject every vantage.
    if (latest_plan_map_ && !isCellFree(v.position)) { ++rej_map; continue; }
    // Not beside an obstacle (planning_map_clearance_m), like exploration
    // goals. Vantages are not snapped: the ring angle is the point of them.
    if (latest_plan_map_ && cost_model_.clearance_m > 0.0f &&
        cost_grid_->inClearanceZone(v.position)) {
      ++rej_clear;
      continue;
    }

    float cost;
    if (have_cost) {
      if (!cost_grid_->reachable(v.position)) { ++rej_unreach; continue; }
      cost = cost_grid_->costTo(v.position);
    } else {
      // Straight-line fallback when no usable cost grid this tick.
      const float dx = v.position.x() - robot_pos.x();
      const float dy = v.position.y() - robot_pos.y();
      cost = std::sqrt(dx * dx + dy * dy);
    }

    if (!vantage_planner_->lineOfSightClear(v.position, tgt->center,
                                            tgt->radius, *map_cache_)) {
      ++rej_los;
      continue;
    }
    ++n_valid;  // a valid (reachable + clear-LoS + in-ROI + free) vantage

    if (target_queue_.isVantageVisited(
            v.position, static_cast<float>(vantage_visited_tol_m_))) {
      ++rej_visited;
      continue;
    }
    // Scope the failed-goal match to ~one vantage (vantage_visited_tol_m_), not
    // the exploration-scale failed_goal_radius_m_, so blacklisting one occluded
    // angle doesn't also veto the other vantages circling the same small trunk.
    if (failed_goals_.isNear(v.position,
                             static_cast<double>(vantage_visited_tol_m_))) {
      ++rej_blk;
      continue;
    }
    // Per-vantage deconfliction: yield an angle a peer currently claims
    // (in-flight or mid-dwell) or that a parked peer is about to win. The
    // three rules live in vantageVetoedByPeers() — the hold branch above this
    // walk consults the same implementation, which is what keeps "nothing
    // selectable, park on my own vantage" and "this vantage is selectable"
    // mutually exclusive by construction.
    if (coord_ && coord_->enabled() &&
        vantageVetoedByPeers(tgt->id, v.position, robot_pos)) {
      ++rej_minpos;  // all three rules fold here: the CSV schema is unchanged
      continue;
    }
    if (cost < best_cost) {
      best_cost = cost;
      best_idx  = static_cast<int>(i);
    }
  }

  if (best_idx < 0) {
    // Throttled: this branch re-runs at the 10 Hz tick rate while nothing is
    // selectable, and an unthrottled print turned a 25 s hold into 200
    // identical lines that buried the two log lines that actually explained
    // the round (run9). The rejection counters still tell the whole story
    // once per window.
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
        "Target %u: no selectable vantage (valid=%d noground=%d roi=%d map=%d "
        "clear=%d unreach=%d los=%d visited=%d blk=%d minpos=%d).",
        tgt->id, n_valid, rej_noground, rej_roi, rej_map, rej_clear,
        rej_unreach, rej_los, rej_visited, rej_blk, rej_minpos);

    // Quota-met and the per-target timeout are both handled unconditionally at
    // the top of this function, so neither can apply here. Drive *toward* the
    // trunk instead: head for the nearest reachable point
    // on the line to it so the area maps en route and a vantage can pass on a
    // later tick. Re-planning (not dwelling) resumes on arrival.
    Eigen::Vector3f approach;
    // Approach when we have a usable cost grid, OR when the planning_map is
    // disabled (no grid to have — computeApproachGoal then uses straight-line
    // geometry). The remaining case (map enabled but flood reached too little,
    // robot trapped in inflation) still skips the approach as before.
    if ((have_cost || !latest_plan_map_) &&
        computeApproachGoal(tgt->center, tgt->radius, robot_pos, approach)) {
      current_is_approach_   = true;
      current_vantage_index_ = -1;
      // Approach hops carry no verified sightline; keep the staged verdict
      // honest in case a future path ever dwells off an approach goal.
      current_vantage_los_clear_ = false;
      current_goal_ = CandidateViewpoint{};
      current_goal_.position = approach;
      current_goal_.yaw = std::atan2(tgt->center.y() - approach.y(),
                                     tgt->center.x() - approach.x());

      pending_exploit_target_id_     = static_cast<int>(tgt->id);
      pending_exploit_vantage_index_ = -1;  // an approach hop, not a vantage
      pending_exploit_n_valid_       = n_valid;
      pending_exploit_los_clear_     = 0;
      pending_exploit_dwell_sec_     = 0.0f;
      pending_plan_ms_ = static_cast<float>(
          (this->now() - plan_start).nanoseconds() * 1e-6);
      pending_mean_info_gain_          = 0.0f;
      pending_mean_path_cost_          = 0.0f;
      pending_selected_info_gain_      = 0.0f;
      pending_selected_path_cost_      = 0.0f;
      pending_selected_path_len_ = have_cost
          ? cost_grid_->pathLengthTo(approach)
          : (approach - robot_pos).head<2>().norm();
      pending_rejected_by_minpos_      = rej_minpos;
      pending_rejected_by_unreachable_ = rej_unreach;

      RCLCPP_INFO(get_logger(),
          "Target %u: no vantage reachable yet -> approaching trunk via "
          "(%.2f, %.2f) to map the area.",
          tgt->id, approach.x(), approach.y());
      startExploitNavigate(robot_pos);
      return;
    }

    // No vantage and no closer reachable approach point this tick. Do NOT
    // abandon the target — the map may still grow (other robots, late sensor
    // returns). Hold in EXPLOIT_PLAN and retry; the give-up timer above is what
    // eventually closes a genuinely unreachable target PARTIAL.
    const double waited = this->now().seconds() - exploit_target_started_sec_;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
        "Target %u: no vantage and no reachable approach yet (waited %.0fs / "
        "%.0fs) — retrying.",
        tgt->id, waited, exploit_target_timeout_sec_);
    return;
  }

  current_goal_ = vantages[best_idx];
  current_vantage_index_ = best_idx;
  current_is_approach_   = false;  // a real vantage to dwell at
  // Stage the selection-time LoS verdict (this vantage just passed
  // lineOfSightClear above). It is what the dwell's map-unavailable fallback
  // reads — before this was staged here, that fallback silently reused
  // whatever verdict the PREVIOUS dwell left behind, possibly from another
  // vantage or another target, and could credit an unverified capture toward
  // the team quota.
  current_vantage_los_clear_ = true;

  // Stage the exploit diagnostics for the upcoming LOG_STEP. los_clear is staged
  // 0 here and only set to 1 when the dwell completes and re-confirms LoS from
  // the actual final pose — so a navigation failure logs an honest los_clear=0
  // / dwell_sec=0 rather than claiming a clear dwell that never happened.
  pending_exploit_target_id_     = static_cast<int>(tgt->id);
  pending_exploit_vantage_index_ = best_idx;
  pending_exploit_n_valid_       = n_valid;
  pending_exploit_los_clear_     = 0;
  pending_exploit_dwell_sec_     = 0.0f;
  pending_plan_ms_ = static_cast<float>(
      (this->now() - plan_start).nanoseconds() * 1e-6);

  // Repurpose the shared utility/coord diagnostics for the exploit row so they
  // don't carry stale exploration values: path-cost columns hold the travel
  // cost to the chosen vantage; info-gain is not meaningful here.
  pending_mean_info_gain_          = 0.0f;
  pending_mean_path_cost_          = best_cost;
  pending_selected_info_gain_      = 0.0f;
  pending_selected_path_cost_      = best_cost;
  pending_selected_path_len_ = have_cost
      ? cost_grid_->pathLengthTo(current_goal_.position)
      : best_cost;
  pending_rejected_by_minpos_      = rej_minpos;
  pending_rejected_by_unreachable_ = rej_unreach;

  RCLCPP_INFO(get_logger(),
      "Target %u: vantage %d/%zu selected at (%.2f, %.2f) yaw=%.2f "
      "cost=%.2f (%d valid, %d clear-LoS dwelled).",
      tgt->id, best_idx, vantages.size(), current_goal_.position.x(),
      current_goal_.position.y(), current_goal_.yaw, best_cost, n_valid,
      tgt->clear_los_dwells);

  publishCandidateViz(vantages);
  startExploitNavigate(robot_pos);
}

// ==================================================================
// Helper role (exploit_role: helper)
// ==================================================================
//
// A helper takes part in the exploit phase without being part of the ring:
//
//   * It never publishes an exploit claim. Its only intent is the presence
//     beacon (a 0.01 m disc), so it cannot veto an exploiter's vantage
//     (vantageVetoedByPeers), hold its dwell-sync barrier
//     (firstUnstagedExploitPeer) or add to the quota (peerDwellUnion). The team
//     quota is therefore made up by the exploiters alone, and the number of
//     exploiters decides how each ring is split: one exploiter takes every
//     vantage.
//   * It follows the trunk an exploiter is working, read off that exploiter's
//     live exploit claim, and parks at a station beside it: a gap angle midway
//     between two adjacent vantages, helper_standoff_m from the bark, facing
//     the trunk. From there its lidar maps the trunk from another side while
//     staying out of the proximity guard's range of every vantage.
//   * It closes a trunk when the exploiters' dwell credit completes it (the
//     same merge every robot runs), and leaves the exploit phase after
//     helper_wait_timeout_sec without any live exploiter claim.
//
// Its hops are approach hops (current_is_approach_): arrival returns to
// EXPLOIT_PLAN, so the helper never enters EXPLOIT_DWELL and none of the
// vantage yield / dwell / hold machinery runs for it.

bool ExploPlannerNode::selectHelperStation(const Target& tgt,
                                           const Eigen::Vector3f& robot_pos,
                                           CandidateViewpoint& out,
                                           bool& los_clear, float& cost) {
  const auto& vc = vantage_planner_->config();
  const int n = std::max(vc.n_vantages, 1);
  const float step = 2.0f * static_cast<float>(M_PI) / static_cast<float>(n);
  const float d =
      std::max(tgt.radius, 0.0f) + static_cast<float>(helper_standoff_m_);

  // Reachability and path cost from the planning map when there is one, as in
  // doExploitPlan (unbounded flood: the trunk may be across the plot).
  bool have_cost = false;
  if (latest_plan_map_) {
    ensureCostGridBuilt();
    cost_grid_->floodFrom(robot_pos, /*radius_cap_m (unbounded)=*/0.0f,
                          robot_clear_m_);
    // The grid now holds this flood; neither cached flood describes it.
    exploit_flood_valid_ = false;
    plan_flood_valid_    = false;
    constexpr size_t kMinReachedForFilter = 10;
    have_cost = cost_grid_->reachedCellCount() >= kMinReachedForFilter;
  }

  bool found = false;
  for (int i = 0; i < n; ++i) {
    const float th =
        vc.start_angle_rad + (static_cast<float>(i) + 0.5f) * step;
    Eigen::Vector3f p(tgt.center.x() + d * std::cos(th),
                      tgt.center.y() + d * std::sin(th), vc.robot_z);
    // The station's z only sets the LoS sightline. With no ground under it the
    // station is still drivable (nav2 is 2D); it just cannot claim a clear view.
    bool ground_ok = true;
    if (terrain_relative_z_) {
      const float z = exploitZAt(p.x(), p.y());
      if (std::isfinite(z)) {
        p.z() = z;
      } else {
        p.z() = robot_pos.z();
        ground_ok = false;
      }
    }
    if (!inRoi(p)) continue;
    if (latest_plan_map_ && !isCellFree(p)) continue;
    if (latest_plan_map_ && cost_model_.clearance_m > 0.0f &&
        cost_grid_->inClearanceZone(p)) continue;
    float c;
    if (have_cost) {
      if (!cost_grid_->reachable(p)) continue;
      c = cost_grid_->costTo(p);
    } else {
      c = (p - robot_pos).head<2>().norm();
    }
    if (failed_goals_.isNear(p, static_cast<double>(vantage_visited_tol_m_)))
      continue;
    const bool los = ground_ok && map_cache_ &&
        vantage_planner_->lineOfSightClear(p, tgt.center, tgt.radius,
                                           *map_cache_);
    // A clear view of the trunk first (that view is the helper's purpose),
    // then the cheaper drive.
    if (!found || (los && !los_clear) || (los == los_clear && c < cost)) {
      found = true;
      los_clear = los;
      cost = c;
      out = CandidateViewpoint{};
      out.position = p;
      out.yaw = std::atan2(tgt.center.y() - p.y(), tgt.center.x() - p.x());
    }
  }
  return found;
}

bool ExploPlannerNode::targetsHeldForExploration(bool log_hold) {
  if (!exploit_after_exploration_ || exploit_gate_open_) return false;
  if (exploitFallbackReached(exploit_start_after_sec_, explore_start_sec_,
                             this->now().seconds())) {
    exploit_gate_open_ = true;
    RCLCPP_INFO(get_logger(),
        "exploit_start_after_sec (%.0fs) reached -> targets are no longer "
        "held.", exploit_start_after_sec_);
    return false;
  }
  // A silent teammate is waited for only while the fallback bounds the wait.
  const double now_s = this->now().seconds();
  const bool wait_for_silent = exploit_start_after_sec_ > 0.0;
  std::vector<PeerExploration> peers;
  size_t peers_done = 0;
  for (const auto& [id, p] : peer_exploration_) {
    peers.push_back({p.done, now_s < p.expiry_sec});
    if (p.done) ++peers_done;
  }
  if (teamExplorationDone(exploration_done_, peers, wait_for_silent)) {
    exploit_gate_open_ = true;
    RCLCPP_INFO(get_logger(),
        "Exploration finished here and on %zu teammate(s) -> targets are no "
        "longer held.", peers_done);
    return false;
  }
  if (log_hold) {
    if (exploration_done_) {
      std::string exploring;
      for (const auto& [id, p] : peer_exploration_) {
        if (p.done) continue;
        if (!exploring.empty()) exploring += ", ";
        exploring += id;
      }
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
          "Exploration finished; %zu target(s) held until %s finishes "
          "exploring (exploit_after_exploration).",
          target_queue_.pendingCount(), exploring.c_str());
    } else {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 30000,
          "%zu target(s) held until exploration finishes "
          "(exploit_after_exploration).", target_queue_.pendingCount());
    }
  }
  return true;
}

void ExploPlannerNode::publishCurrentIntent() {
  current_intent_msg_.exploration_done = exploration_done_;
  intent_pub_->publish(current_intent_msg_);
}

void ExploPlannerNode::ensurePresenceIntent() {
  if (!have_active_intent_ || current_intent_msg_.exploit ||
      current_intent_msg_.claim_radius_m > kPresenceClaimRadiusM) {
    publishPresenceIntent();
  }
}

bool ExploPlannerNode::returnHomeWhileHeld() {
  if (!rendezvous_enabled_ || rendezvous_expected_peers_ <= 0 || !have_home_) {
    return false;
  }
  const double now_s = this->now().seconds();
  std::vector<PeerExploration> peers;
  std::string lost;
  double lost_for = 0.0;
  for (const auto& [id, p] : peer_exploration_) {
    const PeerExploration pe{p.done, now_s < p.expiry_sec, now_s - p.heard_sec};
    if (teammateLostWhileExploring(true, {pe}, rendezvous_silence_sec_)) {
      if (!lost.empty()) lost += ", ";
      lost += id;
      lost_for = std::max(lost_for, pe.silent_sec);
    }
    peers.push_back(pe);
  }
  if (!teammateLostWhileExploring(exploration_done_, peers,
                                  rendezvous_silence_sec_)) {
    held_return_used_ = false;  // heard again: a later outage gets its drive
    return false;
  }
  // One drive per outage, counting the one at exploration end
  // (startReturnHome sets the flag): a robot back from it
  // (rendezvous_max_wait_sec ran out, or home was unreachable) waits where it
  // is from then on.
  if (held_return_used_) return false;
  held_return_used_ = true;
  // At home already, with slack: RETURN_NAV arrives within goal_xy_tol_ and
  // the platform may coast a little past it while braking.
  const float dx = latest_pos_.x() - home_position_.x();
  const float dy = latest_pos_.y() - home_position_.y();
  if (std::sqrt(dx * dx + dy * dy) <= goal_xy_tol_ + kHomeSlackM) return false;
  RCLCPP_INFO(get_logger(),
      "Exploration finished; %s silent for %.0fs while still exploring -> "
      "driving home to reconnect (rendezvous).", lost.c_str(), lost_for);
  return_is_finish_ = false;
  startReturnHome(exploration_end_reason_.c_str());
  return true;
}

bool ExploPlannerNode::fallbackEndsReturn() {
  if (return_is_finish_ || !exploit_after_exploration_ ||
      !exploitation_enabled_ || !target_queue_.hasPending() ||
      !exploitFallbackReached(exploit_start_after_sec_, explore_start_sec_,
                              this->now().seconds())) {
    return false;
  }
  const bool driving = state_ == State::RETURN_NAV;
  RCLCPP_INFO(get_logger(),
      "Rendezvous: exploit_start_after_sec (%.0fs) reached with %zu "
      "target(s) waiting -> leaving the %s to serve them.",
      exploit_start_after_sec_, target_queue_.pendingCount(),
      driving ? "drive home" : "wait for the team");
  if (driving) {
    logGoalEnd("exploit-fallback", false);
    // Same invariant as doReturnNav's exits: stop the abandoned home goal.
    abandonNavGoal("rendezvous-exploit-fallback");
  }
  have_active_intent_ = false;
  // Straight to the targets, not through PLAN: doPlan checks the step budget
  // first, and a robot whose exploration ended on it would go back to
  // finishOrRendezvous and home again. doExploitPlan opens the gate (the
  // fallback has passed).
  target_queue_.activate();
  phase_ = Phase::EXPLOIT;
  transitionTo(State::EXPLOIT_PLAN);
  return true;
}

void ExploPlannerNode::doHelperPlan() {
  const auto now = this->now();
  const double now_s = now.seconds();

  // The helper's only claim is the presence beacon (ensurePresenceIntent).

  if (coord_) coord_->prune(now);
  const auto* ex = (coord_ && coord_->enabled())
                       ? coord_->firstLiveExploitClaim(now)
                       : nullptr;

  // Trunks an exploiter already finished, e.g. after the fallback while this
  // robot was still exploring: its credit was merged as its claims came in
  // (onPeerExploitIntent) and nobody will claim them again, so close them
  // instead of waiting for a claim. One per tick; finishActiveTarget routes on.
  for (const auto& t : target_queue_.targets()) {
    if (t.status == Target::Status::DONE ||
        t.clear_los_dwells < min_vantages_required_) {
      continue;
    }
    const uint32_t id = t.id;
    if (target_queue_.activateId(id)) {
      if (helper_station_target_id_ == id) helper_station_valid_ = false;
      finishActiveTarget(/*success=*/true);
    }
    return;
  }

  // With exploit_after_exploration the team gate has just opened, and the
  // exploiter may not have claimed its first vantage yet, so until its first
  // claim of this batch the helper waits without the give-up timer — bounded
  // by the fallback deadline, after which the timer applies again. Without a
  // fallback there is no bound, so the timer applies throughout.
  const bool exploiter_may_be_exploring = helperAwaitsFirstClaim(
      exploit_after_exploration_, coord_ && coord_->enabled(),
      helper_seen_exploiter_, exploit_start_after_sec_, explore_start_sec_,
      now_s);
  if (!ex && exploiter_may_be_exploring) {
    ensurePresenceIntent();
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
        "Helper: waiting for an exploiter's first claim.");
    return;
  }
  if (!ex) {
    if (helper_no_exploiter_since_sec_ < 0.0)
      helper_no_exploiter_since_sec_ = now_s;
    const double idle = now_s - helper_no_exploiter_since_sec_;
    if (helper_wait_timeout_sec_ > 0.0 && idle >= helper_wait_timeout_sec_) {
      RCLCPP_INFO(get_logger(),
          "Helper: no exploiter claim for %.0fs -> closing %zu remaining "
          "target(s) and leaving EXPLOIT.",
          idle, target_queue_.pendingCount());
      while (Target* t = target_queue_.activate()) {
        if (region_pub_) {
          publishRefinementRegion(t->id, t->center, t->radius,
                                  /*remove=*/true);
        }
        target_queue_.markActiveDone();
      }
      helper_station_valid_ = false;
      helper_no_exploiter_since_sec_ = -1.0;
      helper_seen_exploiter_ = false;  // next batch waits for a claim again
      exploit_target_timing_ = false;
      current_is_approach_ = false;
      phase_ = Phase::EXPLORE;
      transitionTo(State::PLAN);
      return;
    }
    ensurePresenceIntent();
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
        "Helper: waiting for an exploiter's claim (%.0fs / %.0fs).",
        idle, helper_wait_timeout_sec_);
    return;
  }
  helper_no_exploiter_since_sec_ = -1.0;
  helper_seen_exploiter_ = true;

  Target* tgt = target_queue_.activateId(ex->target_id);
  if (!tgt) {
    // Not ingested here yet (ordering race) or already closed here.
    ensurePresenceIntent();
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
        "Helper: exploiter '%s' is on target %u, which is not open here; "
        "waiting.", ex->robot_id.c_str(), ex->target_id);
    return;
  }
  if (helper_station_valid_ && helper_station_target_id_ != tgt->id) {
    helper_station_valid_ = false;
  }

  // The exploiters' clear-LoS credit closes the trunk here too.
  {
    const auto vantages =
        vantage_planner_->generateVantages(tgt->center, tgt->radius);
    std::vector<Eigen::Vector3f> ring;
    ring.reserve(vantages.size());
    for (const auto& v : vantages) ring.push_back(v.position);
    const uint32_t peer_mask = coord_->peerDwellUnion(tgt->id);
    if (peer_mask != 0u) target_queue_.mergePeerDwells(tgt->id, peer_mask, ring);
  }
  if (tgt->clear_los_dwells >= min_vantages_required_) {
    helper_station_valid_ = false;
    finishActiveTarget(/*success=*/true);
    return;
  }

  const auto robot_pos = latest_pos_;
  if (helper_station_valid_) {
    const float dx = robot_pos.x() - helper_station_.position.x();
    const float dy = robot_pos.y() - helper_station_.position.y();
    if (dx * dx + dy * dy <= goal_xy_tol_ * goal_xy_tol_) {
      ensurePresenceIntent();
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
          "Helper: parked beside target %u for '%s' (%d/%d clear-LoS "
          "dwells).",
          tgt->id, ex->robot_id.c_str(), tgt->clear_los_dwells,
          min_vantages_required_);
      return;
    }
  }

  if (now_s < helper_next_search_sec_) return;
  helper_next_search_sec_ = now_s + kHelperSearchPeriodSec;

  if (!loadLatestMap()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Helper: no usable fused map (%s); retrying.", mapStatusStr().c_str());
    return;
  }
  if (use_planning_map_ && !latest_plan_map_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Helper: no planning_map yet; waiting before choosing a station.");
    return;
  }
  failed_goals_.prune(now_s, failed_goal_ttl_sec_);

  CandidateViewpoint station;
  bool los = false;
  float cost = 0.0f;
  if (!selectHelperStation(*tgt, robot_pos, station, los, cost)) {
    helper_station_valid_ = false;
    ensurePresenceIntent();
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
        "Helper: no station beside target %u passes ROI / free / reachable "
        "checks; staying put.", tgt->id);
    return;
  }

  helper_station_ = station;
  helper_station_valid_ = true;
  helper_station_target_id_ = tgt->id;

  current_goal_ = station;
  current_vantage_index_ = -1;
  current_is_approach_ = true;          // arrival re-plans; never a dwell
  current_vantage_los_clear_ = false;   // a helper station earns no credit

  pending_exploit_target_id_     = static_cast<int>(tgt->id);
  pending_exploit_vantage_index_ = -1;
  pending_exploit_n_valid_       = 0;
  pending_exploit_los_clear_     = 0;
  pending_exploit_dwell_sec_     = 0.0f;
  pending_plan_ms_ = static_cast<float>((this->now() - now).nanoseconds() * 1e-6);
  pending_mean_info_gain_          = 0.0f;
  pending_mean_path_cost_          = cost;
  pending_selected_info_gain_      = 0.0f;
  pending_selected_path_cost_      = cost;
  pending_selected_path_len_ =
      (latest_plan_map_ && cost_grid_->reachable(station.position))
          ? cost_grid_->pathLengthTo(station.position)
          : (station.position - robot_pos).head<2>().norm();
  pending_rejected_by_minpos_      = 0;
  pending_rejected_by_unreachable_ = 0;

  RCLCPP_INFO(get_logger(),
      "Helper: target %u (exploiter '%s') -> station at (%.2f, %.2f), "
      "%.1f m from the bark, view of the trunk %s.",
      tgt->id, ex->robot_id.c_str(), station.position.x(),
      station.position.y(), helper_standoff_m_, los ? "clear" : "blocked");

  publishPresenceIntent();
  startExploitNavigate(robot_pos, /*publish_exploit_intent=*/false);
}

void ExploPlannerNode::doExploitDwell() {
  const double elapsed = (this->now() - state_enter_time_).seconds();

  // Clock regression (a bag loop / sim reset rewinds sim time): elapsed goes
  // negative and the dwell would never complete. Re-anchor the dwell start to
  // now and retry next tick rather than hang.
  if (elapsed < 0.0) {
    RCLCPP_WARN(get_logger(),
        "EXPLOIT_DWELL: clock went backwards (elapsed=%.2fs) — re-anchoring "
        "dwell start.", elapsed);
    state_enter_time_ = this->now();
    // Carry the dwell-sync wait clock back with it. That one is anchored ONCE at
    // state entry and never re-anchored per tick, so a rewind leaves it in the
    // future: the wait reads negative, stays below max_wait forever, and the
    // barrier holds the robot at the vantage for the rest of the run.
    dwell_sync_wait_start_ = state_enter_time_;
    return;
  }

  // Vantage-ring rendezvous barrier. Hold here — dwell clock NOT started — while
  // any peer holds an exploit claim on this trunk and has not yet declared
  // itself staged on the vantage it claimed. The ring exists to capture ONE
  // trunk state from several angles at once; a robot that arrives first and
  // dwells alone spends the team's 3/3 quota on sequential single-robot views,
  // and the peer that arrives after the target closed dwells an angle nobody
  // needs.
  //
  // "Staged" is PRODUCER-DECLARED (each robot sets the flag on its own claim at
  // dwell entry, i.e. after arrival AND the post-arrival rotation settle) rather
  // than inferred here from the claim's robot_pos against its goal_pos. Only the
  // producer knows whether the exploit hop it is holding is a vantage at all (an
  // approach waypoint is not) and whether it has stopped turning: the geometric
  // test read a peer that had arrived in XY but was still rotating as staged
  // ~5 s early, and the team's overlap collapsed to ~3 s of an 8 s dwell.
  //
  // The barrier is a START condition, latched by dwell_sync_started_ once
  // satisfied. It must not be re-tested per tick: peers go staged=false again
  // the moment they leave for their next angle, and re-testing then wiped the
  // accumulated dwell of a robot that had been motionless all along (see the
  // member's declaration). Started dwells therefore RUN TO COMPLETION.
  //
  // The wait mechanism is a per-tick re-anchor of state_enter_time_, not a
  // separate hold state: `elapsed` below therefore still measures real
  // motionless seconds at the vantage from the moment the team was staged, so
  // the CSV dwell_sec stays an honest capture length rather than wait time plus
  // capture. Release paths (unchanged): every claiming peer staged, no peer
  // claims this trunk, a peer's claim ages out (firstUnstagedExploitPeer filters
  // expiry itself — prune() runs in the PLAN ticks, which do not happen while we
  // sit here), or max_wait below. The 1 Hz heartbeat republish of each claim is
  // what carries a peer's staging to us; it bounds the residual asymmetry to
  // one heartbeat plus the DDS hop, and the immediate publish at dwell entry
  // (transitionTo) removes even that for the common case.
  if (exploit_dwell_sync_enabled_ && coord_ && coord_->enabled() &&
      !dwell_sync_started_ && !dwell_sync_timed_out_) {
    const Target* synced_target = target_queue_.active();
    if (synced_target) {
      const auto now = this->now();
      const auto* waiting_on =
          coord_->firstUnstagedExploitPeer(synced_target->id, now);
      if (!waiting_on) {
        // Barrier satisfied -> latch the start for the rest of this dwell.
        //
        // Logged only when we actually held for somebody. The probe returns
        // nullptr for two different situations — every same-target peer staged,
        // and no peer claiming this trunk at all (the solo capture, which is the
        // single-robot-equivalent case and must not produce a "team staged" line
        // per vantage) — and the Coordination API exposes no per-target peer
        // claim count to separate them. The hold branch's re-anchor IS that
        // record: state_enter_time_ sits past the entry-time wait clock iff this
        // barrier held for at least one tick. A peer that was already staged when
        // we arrived consequently starts its dwell silently too.
        if (state_enter_time_ > dwell_sync_wait_start_) {
          RCLCPP_INFO(get_logger(),
              "dwell-sync: team staged on target %u — dwell runs to "
              "completion.", synced_target->id);
        }
        dwell_sync_started_ = true;
      } else {
        const double waited = (now - dwell_sync_wait_start_).seconds();
        // max_wait <= 0 means "wait until the peer actually arrives", which is
        // the default. A wall-clock bound cannot tell a teammate that is merely
        // FAR from one that is wedged: the ring of the next trunk can be 30 m
        // away across the plot, and a peer that is still driving toward its own
        // angle was abandoned at 60 s while it needed 111 s — the capture went
        // solo for no reason. Waiting indefinitely does not hang the run,
        // because a robot that is waiting is by definition standing on its
        // vantage with staged=true already on the wire (published at dwell
        // entry), so it never holds a peer's barrier: only a DRIVING peer
        // holds, and that peer is bounded by its own timers, which do tick
        // while it drives. It arrives, or it goes silent and its claim ages out
        // of the table on the receipt-time TTL, or its own per-target give-up
        // closes the trunk and it stops claiming it. All three release us.
        const bool wait_bounded = exploit_dwell_sync_max_wait_sec_ > 0.0;
        if (!wait_bounded || waited < exploit_dwell_sync_max_wait_sec_) {
          state_enter_time_ = now;
          if (wait_bounded) {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                "dwell-sync: holding at vantage %d, waiting for '%s' to stage "
                "on target %u (%.0fs / %.0fs).",
                current_vantage_index_, waiting_on->robot_id.c_str(),
                synced_target->id, waited, exploit_dwell_sync_max_wait_sec_);
          } else {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                "dwell-sync: holding at vantage %d, waiting for '%s' to stage "
                "on target %u (%.0fs, no deadline — until it arrives).",
                current_vantage_index_, waiting_on->robot_id.c_str(),
                synced_target->id, waited);
          }
          return;
        }
        // Give-up bound: a peer wedged in a proximity hold or cycling
        // EXPLOIT_PLAN with no selectable vantage must not cost this robot its
        // capture. Latched for the rest of THIS dwell — re-testing would
        // re-anchor the dwell clock on the next tick and the dwell would never
        // complete. transitionTo clears the latch on the next EXPLOIT_DWELL
        // entry, so one timed-out barrier does not disable the feature.
        dwell_sync_timed_out_ = true;
        RCLCPP_WARN(get_logger(),
            "dwell-sync: barrier timed out after %.0fs waiting for '%s' on "
            "target %u (limit %.0fs) — DWELLING SOLO. This capture is not "
            "simultaneous with the team's; check that peer for a proximity hold "
            "or an unreachable ring.",
            waited, waiting_on->robot_id.c_str(), synced_target->id,
            exploit_dwell_sync_max_wait_sec_);
      }
    }
  }

  // NO goal re-send during the dwell. The dwell is only ever entered from
  // NAVIGATE *after* arrival, so nav2 has already reported the goal reached and
  // the controller has stopped — there is nothing to keep alive, and every
  // re-send is a fresh NavigateToPose that preempts nothing and re-drives a
  // goal the robot is standing on.
  //
  // Throttling it was not enough. goal_republish_sec 5.0 against
  // exploit_dwell_sec 8.0 puts exactly one re-navigation at t~5 s of every
  // capture — the midpoint — and the widened goal_yaw_tolerance (0.4, needed so
  // the planner's arrival gate stays looser than nav2's 0.25 checker) means the
  // pose nav2 stopped at can be up to 0.4 rad off the vantage yaw, so the
  // re-send is a real rotation, not a no-op. controller_server::computeControl()
  // also calls computeAndPublishVelocity() BEFORE isGoalReached(), so even an
  // exactly-satisfied goal emits at least one velocity command. That is a
  // rotation through the middle of the RGB-D/LiDAR capture the dwell exists to
  // take, i.e. motion blur and a viewpoint shift in the one window where the
  // platform is supposed to be still.
  if (elapsed < exploit_dwell_sec_) return;

  // Dwell complete. Re-confirm line-of-sight from the pose we actually settled
  // at (the controller may have stopped slightly off the planned vantage, and
  // the map has grown during the dwell) — that is the honest "was this a
  // clear-LoS capture?" answer, and it is what counts toward the success quota
  // and what the CSV logs. Falls back to the selection-time verdict — staged in
  // doExploitPlan when THIS vantage was chosen — if the map or active target is
  // momentarily unavailable.
  //
  // Settled XY, SIGHTLINE z. latest_pos_.z() is base_link — 0.09-0.13 m on a
  // UGV, and it bobs by more than a voxel as the platform settles — so marching
  // the ray at it samples the voxel row the mapped ground surface occupies and
  // reports BLOCKED for the ray's whole length, on a trunk in the open, at
  // random depending on where the suspension came to rest. The measurement
  // height is ground + candidate_z_clearance: exactly what generateVantages()
  // used at selection time, and what exploitZAt() is for (see its contract
  // above — "a vantage's z IS the measurement"). Ground unknown under the
  // settled pose => keep the selection-time verdict rather than march the ray
  // outside the observed volume, where it would pass trivially.
  bool los_clear = current_vantage_los_clear_;
  Target* t = target_queue_.active();
  if (t && loadLatestMap()) {
    const float sight_z = exploitZAt(latest_pos_.x(), latest_pos_.y());
    if (std::isfinite(sight_z)) {
      const Eigen::Vector3f from(latest_pos_.x(), latest_pos_.y(), sight_z);
      los_clear = vantage_planner_->lineOfSightClear(
          from, t->center, t->radius, *map_cache_);
    }
  }
  current_vantage_los_clear_ = los_clear;
  pending_exploit_los_clear_ = los_clear ? 1 : 0;

  // Record it on the active target and stage the dwell time for LOG_STEP.
  // The ring index makes the credit shareable: peers merge it by index into
  // their own copy of this target (team quota).
  target_queue_.recordVantageDwell(current_goal_.position, los_clear,
                                   current_vantage_index_);
  pending_exploit_dwell_sec_ = static_cast<float>(elapsed);

  // Remember the exact pose this dwell was captured from. If the rest of the
  // ring ends up covered by the team, doExploitPlan's hold branch parks the
  // robot back on precisely this position AND yaw — the operator requirement
  // is that the robot which does not get the last vantage keeps its vantage
  // pose, not "stops somewhere near it".
  if (t) {
    held_vantage_pose_      = current_goal_;
    held_vantage_index_     = current_vantage_index_;
    held_vantage_target_id_ = t->id;
    held_vantage_valid_     = true;
  }

  // Broadcast the updated team-credit mask immediately (don't wait for the
  // next selection or heartbeat) so a peer picking its next angle right now
  // already sees this dwell — and so the credit lands before this robot
  // could release the claim on target completion.
  //
  // Patch the cached message in place; do NOT rebuild it through buildIntent().
  // Rebuilding would reset `staged` to false while the robot is still standing
  // on the vantage, which is exactly wrong for the last round of a ring: a robot
  // with no selectable vantage left holds here, and the heartbeat republish of
  // THIS message (staged, at the vantage) is what keeps a peer's barrier
  // released while that peer takes the final angle.
  if (intent_pub_ && coord_ && have_active_intent_ && t) {
    current_intent_msg_.dwelled_mask = t->clear_mask;
    current_intent_msg_.header.stamp = this->now();
    publishCurrentIntent();
  }

  // Reaching + dwelling a vantage is progress: reset the per-target give-up
  // timer so the timeout only fires on a genuine no-progress stall.
  exploit_target_started_sec_ = this->now().seconds();

  RCLCPP_INFO(get_logger(),
      "Dwelled %.1fs at vantage %d of target %d (LoS %s; clear-LoS dwells now "
      "%d/%d).",
      elapsed, current_vantage_index_, pending_exploit_target_id_,
      los_clear ? "clear" : "BLOCKED",
      t ? t->clear_los_dwells : 0, min_vantages_required_);
  transitionTo(State::LOG_STEP);
}

// ==================================================================
// Helpers
// ==================================================================

// Look up base_frame -> map_frame via TF and cache the robot pose. Replaces
// the odom subscription so the planner reads the same source-of-truth that
// the rest of the nav stack uses, and so candidates/goals share the same
// frame as the dscovox map.
void ExploPlannerNode::updatePoseFromTF() {
  geometry_msgs::msg::TransformStamped tf;
  const auto now = this->now();
  try {
    tf = tf_buffer_.lookupTransform(
        map_frame_, base_frame_, tf2::TimePointZero,
        tf2::durationFromSec(0.05));
  } catch (const std::exception& e) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "TF lookup %s -> %s failed: %s",
        map_frame_.c_str(), base_frame_.c_str(), e.what());
    // Diagnostics: a failure keeps the LAST pose, so every consumer (arrival,
    // watchdog, brake goals, candidates) silently runs on a frozen position.
    tf_last_error_ = e.what();
    if (!tf_failing_) {
      tf_failing_ = true;
      tf_fail_since_ = now;
    }
    const double down = (now - tf_fail_since_).seconds();
    if (have_pose_ && tf_stale_warn_sec_ > 0.0 && down > tf_stale_warn_sec_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "TF %s -> %s failing for %.1fs: planning on a FROZEN pose from %.1fs "
          "ago at (%.2f, %.2f) in %s. Check hmr_localisation (NDT map->odom) "
          "and the odom->base publisher.",
          map_frame_.c_str(), base_frame_.c_str(), down, poseAgeSec(),
          latest_pos_.x(), latest_pos_.y(), stateName(state_));
    }
    return;
  }
  if (tf_failing_) {
    const double down = (now - tf_fail_since_).seconds();
    if (have_pose_ && tf_stale_warn_sec_ > 0.0 && down > tf_stale_warn_sec_) {
      RCLCPP_INFO(get_logger(), "TF %s -> %s recovered after a %.1fs outage.",
          map_frame_.c_str(), base_frame_.c_str(), down);
    }
    tf_failing_ = false;
  }
  tf_last_error_.clear();
  // TimePointZero returns the latest common time of the chain with no age
  // check. A zero stamp = all-static chain (nothing to age); otherwise warn
  // when localisation / odom stops publishing and the pose goes stale.
  const rclcpp::Time stamp(tf.header.stamp, RCL_ROS_TIME);
  if (stamp.nanoseconds() != 0) {
    const double age = (now - stamp).seconds();
    if (tf_stale_warn_sec_ > 0.0 && age > tf_stale_warn_sec_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "TF %s -> %s is %.1fs old (tf_stale_warn_sec=%.1f): the planner is "
          "using a stale pose. Check the NDT map->odom and odom->base publish "
          "rates (ros2 run tf2_ros tf2_monitor).",
          map_frame_.c_str(), base_frame_.c_str(), age, tf_stale_warn_sec_);
    } else if (tf_stale_warn_sec_ > 0.0 && age < -tf_stale_warn_sec_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "TF %s -> %s is stamped %.1fs in the FUTURE — clock mismatch between "
          "localisation and this node (use_sim_time, unsynced hosts).",
          map_frame_.c_str(), base_frame_.c_str(), -age);
    }
    pose_stamp_ = stamp;
  } else {
    pose_stamp_ = now;
  }
  latest_pos_ = Eigen::Vector3f(
      static_cast<float>(tf.transform.translation.x),
      static_cast<float>(tf.transform.translation.y),
      static_cast<float>(tf.transform.translation.z));
  latest_yaw_ = static_cast<float>(tf2::getYaw(tf.transform.rotation));
  have_pose_ = true;
}

void ExploPlannerNode::trackDistance() {
  if (!have_pose_) return;
  if (!first_pos_) {
    float step = (latest_pos_ - prev_pos_).norm();
    // Reject implausible single-tick pose jumps. Localization relocalization
    // (NDT / EKF corrections) teleports the map->base_link TF by metres in one
    // tick; at the 10 Hz tick this guard can't reject real motion (even a 1 m/s
    // robot moves 0.1 m/tick), so anything above max_pose_jump_m_ is a
    // discontinuity, not travel. Counting it would inflate distance_traveled (a
    // headline metric) AND let a stationary-but-relocalizing robot satisfy the
    // no-progress watchdog. prev_pos_ is still advanced so the next tick
    // measures from the corrected pose. 0 disables the guard.
    if (max_pose_jump_m_ > 0.0f && step > max_pose_jump_m_) {
      const Eigen::Vector3f d = latest_pos_ - prev_pos_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Pose jump of %.2f m in one tick (d=(%+.2f, %+.2f, %+.2f), (%.2f, "
          "%.2f) -> (%.2f, %.2f), state %s) exceeds max_pose_jump_m=%.2f — "
          "treating as a localization discontinuity (NDT relocalisation?), "
          "not travel.",
          step, d.x(), d.y(), d.z(), prev_pos_.x(), prev_pos_.y(),
          latest_pos_.x(), latest_pos_.y(), stateName(state_),
          max_pose_jump_m_);
      // Carry the progress anchors with the jump: a relocalisation is not the
      // robot getting anywhere.
      progress_check_pos_ += d;
      nav_ep_abort_streak_.shiftAnchor(d.x(), d.y());
      nav_ep_recovery_log_.shiftAll(d.x(), d.y());
    } else {
      cumulative_distance_ += step;
    }
  }
  prev_pos_ = latest_pos_;
  first_pos_ = false;
  driven_cells_.insert(
      (static_cast<uint64_t>(static_cast<uint32_t>(
           static_cast<int32_t>(std::floor(latest_pos_.x())))) << 32) |
      static_cast<uint32_t>(static_cast<int32_t>(std::floor(latest_pos_.y()))));
}

// ==================================================================
// Field diagnostics (logging only, except the nav2 abort and recovery counts
// behind the nav2_abort_limit rule)
// ==================================================================

double ExploPlannerNode::poseAgeSec() const {
  if (!have_pose_) return -1.0;
  return (this->now() - pose_stamp_).seconds();
}

std::string ExploPlannerNode::mapStatusStr() const {
  char buf[256];
  if (!latest_scovox_map_) {
    std::snprintf(buf, sizeof(buf),
        "no ScovoxMap received on '%s' (%zu publisher(s))",
        scovox_map_sub_->get_topic_name(),
        scovox_map_sub_->get_publisher_count());
  } else {
    // Received but empty after the clip: the ROI / z-band misses the map
    // (wrong roi_* / map frame, or terrain outside a flat band).
    std::snprintf(buf, sizeof(buf),
        "last ScovoxMap had %zu voxels (res %.3g), %zu inside the ROI x z-band "
        "[%.2f, %.2f]",
        latest_scovox_map_->voxels.size(),
        static_cast<double>(latest_scovox_map_->resolution),
        map_cache_->voxelCount(), eff_roi_min_z_, eff_roi_max_z_);
  }
  return buf;
}

void ExploPlannerNode::warnIfBrakePoseStale(const char* why) {
  const double age = poseAgeSec();
  if (tf_stale_warn_sec_ > 0.0 && age > tf_stale_warn_sec_) {
    RCLCPP_WARN(get_logger(),
        "Brake goal [%s] in %s uses a pose %.1fs old at (%.2f, %.2f): if the "
        "robot moved since, nav2 drives it BACK there. See the TF warnings.",
        why, stateName(state_), age, latest_pos_.x(), latest_pos_.y());
  }
}

// nav2 NavigateToPose status, per goal id, logging transitions.
// bt_navigator ABORTs the running goal whenever a new goal_pose preempts it —
// i.e. on every keep-alive re-send — so only the NEWEST goal (by acceptance
// stamp) is reported; older ABORTs are routine preemptions. The first array
// (the latched snapshot, possibly from before this node started) only seeds
// the table. A status of the planner's own goal (driving, the real goal on
// the wire, accepted since startNavEpisode) is kept for logGoalEnd, and its
// ABORTs feed the nav2_abort_limit / nav2_abort_final_after_recovery rule.
void ExploPlannerNode::onNavStatus(
    const action_msgs::msg::GoalStatusArray::SharedPtr& msg) {
  using action_msgs::msg::GoalStatus;
  rclcpp::Time newest(0, 0, RCL_ROS_TIME);
  for (const auto& st : msg->status_list) {
    const rclcpp::Time t(st.goal_info.stamp, RCL_ROS_TIME);
    if (t > newest) newest = t;
  }
  if (newest > nav_newest_stamp_) nav_newest_stamp_ = newest;
  const auto now = this->now();
  const bool own_cancel = last_nav_cancel_time_.nanoseconds() != 0 &&
                          (now - last_nav_cancel_time_).seconds() < 5.0;
  const float dist =
      (latest_pos_ - current_goal_.position).head<2>().norm();
  const float yaw_err = std::remainder(latest_yaw_ - current_goal_.yaw,
                                       2.0f * static_cast<float>(M_PI));
  const bool driving =
      state_ == State::NAVIGATE || state_ == State::RETURN_NAV;
  // The last goal on the wire is the planner's real goal, not a brake.
  const bool real_goal = have_last_goal_pub_ &&
      (last_goal_pub_pos_ - current_goal_.position).squaredNorm() < 1e-6f;
  // ...and nav2 accepted it after this planner goal started: an older goal
  // (the previous goal's brake, say) is not this goal's business.
  const bool ours = driving && real_goal && newest > nav_ep_stamp_floor_;

  // Rebuilt from this array alone, so ids nav2 has dropped are pruned.
  std::map<std::array<uint8_t, 16>, int8_t> seen;
  for (const auto& st : msg->status_list) {
    const auto& id = st.goal_info.goal_id.uuid;
    seen[id] = st.status;
    const auto it = nav_goal_status_.find(id);
    if (!nav_status_primed_ ||
        (it != nav_goal_status_.end() && it->second == st.status))
      continue;
    if (rclcpp::Time(st.goal_info.stamp, RCL_ROS_TIME) != newest) {
      RCLCPP_DEBUG(get_logger(), "nav2: superseded goal -> status %d.",
                   static_cast<int>(st.status));
      continue;
    }
    if (ours) nav_ep_last_status_ = st.status;
    switch (st.status) {
      case GoalStatus::STATUS_SUCCEEDED: {
        RCLCPP_INFO(get_logger(),
            "nav2: goal SUCCEEDED (planner %s, %.2f m / %.2f rad from the "
            "planner goal).", stateName(state_), dist, yaw_err);
        // Only for the planner's real goal (not a brake): nav2 is done, the
        // planner is not, and nothing re-drives until the keep-alive — the
        // goal then fails on a timeout.
        const bool yaw_off = state_ == State::NAVIGATE &&
                             std::abs(yaw_err) >= goal_yaw_tol_;
        if (driving && real_goal && (dist >= goal_xy_tol_ || yaw_off)) {
          RCLCPP_WARN(get_logger(),
              "nav2 reports SUCCEEDED but the planner has NOT arrived (%s): "
              "dist %.2f m (goal_xy_tolerance %.2f), yaw err %.2f rad "
              "(goal_yaw_tolerance %.2f). nav2's goal checker must be tighter "
              "than the planner's tolerances, and TF %s -> %s must agree with "
              "nav2's pose.",
              stateName(state_), dist, goal_xy_tol_, yaw_err, goal_yaw_tol_,
              map_frame_.c_str(), base_frame_.c_str());
        }
        break;
      }
      case GoalStatus::STATUS_ABORTED: {
        // Ask why (Jazzy); the answer lands in its own log line.
        requestNavResult(id, ours ? nav_ep_id_ : 0);
        if (!ours) {
          RCLCPP_WARN(get_logger(),
              "nav2 ABORTED its newest goal, which is not the planner's "
              "active goal (planner %s; a brake or an earlier goal).",
              stateName(state_));
          break;
        }
        ++nav_ep_aborts_;
        // "Same spot" = within the watchdog's distance; 0.25 m when the
        // watchdog is off (progress_min_distance_m 0 would make every abort
        // a new streak and switch the limit off with it).
        const float still_m = progress_min_distance_m_ > 0.0
            ? static_cast<float>(progress_min_distance_m_) : 0.25f;
        const int streak = nav_ep_abort_streak_.onAbort(
            latest_pos_.x(), latest_pos_.y(), still_m);
        // nav2 aborting after its own recovery rounds here is its considered
        // answer: a re-send would run the same rounds from the same place
        // (minutes on the default tree) and abort again.
        const int recoveries_here = nav_ep_recovery_log_.countNear(
            latest_pos_.x(), latest_pos_.y(), kNav2RecoverySpotM);
        const Nav2GiveUp give_up = nav2GiveUp(
            nav2_abort_limit_, streak, nav2_abort_final_after_recovery_,
            recoveries_here, kNav2RecoveriesHere);
        if (give_up != Nav2GiveUp::kRetry) nav_ep_nav2_gave_up_ = true;
        std::string next;
        if (nav2_abort_limit_ <= 0) {
          next = "nav2_abort_limit 0: the planner waits for the nav budget / "
                 "no-progress watchdog";
        } else if (give_up == Nav2GiveUp::kAbortLimit) {
          next = "giving the goal up";
        } else if (give_up == Nav2GiveUp::kAfterRecovery) {
          next = "giving the goal up: nav2 ran " +
                 std::to_string(recoveries_here) + " recovery(ies) here first";
        } else {
          char buf[96];
          std::snprintf(buf, sizeof(buf),
              "the keep-alive re-sends it within %.0fs; gives up at %d",
              goal_republish_sec_, nav2_abort_limit_);
          next = buf;
        }
        RCLCPP_WARN(get_logger(),
            "nav2 ABORTED the current goal (planner %s, goal (%.2f, %.2f), "
            "robot (%.2f, %.2f), %.2f m to go): abort %d in a row from this "
            "spot, %d for this goal — %s.",
            stateName(state_), current_goal_.position.x(),
            current_goal_.position.y(), latest_pos_.x(), latest_pos_.y(),
            dist, streak, nav_ep_aborts_, next.c_str());
        break;
      }
      case GoalStatus::STATUS_CANCELED:
        if (own_cancel) {
          RCLCPP_INFO(get_logger(), "nav2: goal CANCELED (planner-requested: %s).",
              last_nav_cancel_why_.c_str());
        } else {
          RCLCPP_WARN(get_logger(),
              "nav2 goal CANCELED without a planner cancel (planner %s, goal "
              "(%.2f, %.2f), robot (%.2f, %.2f), %.2f m to go) — an operator or "
              "another node stopped nav2; the planner still thinks it drives.",
              stateName(state_), current_goal_.position.x(),
              current_goal_.position.y(), latest_pos_.x(), latest_pos_.y(),
              dist);
        }
        break;
      default:
        break;
    }
  }
  nav_goal_status_.swap(seen);
  nav_status_primed_ = true;
}

// nav2 feedback for the goal it is executing: distance remaining (for the
// goal-end line) and the recovery count. bt_navigator restarts the count with
// every goal, and the keep-alive re-send makes a new goal every
// goal_republish_sec, so the count is followed per goal id: a new id's first
// value is its baseline, and only increases after it are recoveries. Where
// the robot stood for each feeds nav2_abort_final_after_recovery.
void ExploPlannerNode::onNavFeedback(
    const nav2_msgs::action::NavigateToPose::Impl::FeedbackMessage::SharedPtr&
        msg) {
  const auto& fb = msg->feedback;
  const int rec = fb.number_of_recoveries;
  const bool same_goal = nav_fb_have_ && msg->goal_id.uuid == nav_fb_goal_id_;
  const int added =
      newRecoveries(!nav_fb_have_, same_goal, nav_fb_recoveries_, rec);
  nav_fb_have_ = true;
  nav_fb_goal_id_ = msg->goal_id.uuid;
  nav_fb_recoveries_ = rec;
  nav_fb_dist_remaining_ = fb.distance_remaining;
  nav_fb_rx_time_ = this->now();
  if (added <= 0) return;
  const bool driving =
      state_ == State::NAVIGATE || state_ == State::RETURN_NAV;
  const bool real_goal = have_last_goal_pub_ &&
      (last_goal_pub_pos_ - current_goal_.position).squaredNorm() < 1e-6f;
  if (!driving || !real_goal) return;
  nav_ep_recoveries_ += added;
  nav_ep_recovery_log_.add(latest_pos_.x(), latest_pos_.y(), added);
  RCLCPP_WARN(get_logger(),
      "nav2 ran a recovery on the current goal (%.2f, %.2f): %d for this "
      "goal; %.1f m to go per nav2, robot at (%.2f, %.2f).",
      current_goal_.position.x(), current_goal_.position.y(),
      nav_ep_recoveries_, fb.distance_remaining, latest_pos_.x(),
      latest_pos_.y());
}

// get_result on nav2's action server: answers at once for a finished goal.
// Only Jazzy's result says why (error_code / error_msg); on Humble there is no
// client and this returns immediately.
void ExploPlannerNode::requestNavResult(const std::array<uint8_t, 16>& id,
                                        uint64_t episode) {
  using GetResult = nav2_msgs::action::NavigateToPose::Impl::GetResultService;
  if (!nav_result_client_ || !nav_result_client_->service_is_ready()) return;
  // One request in flight at most: an unanswered one (server gone) would
  // otherwise sit in the client's pending table for the rest of the run.
  nav_result_client_->prune_pending_requests();
  auto req = std::make_shared<GetResult::Request>();
  req->goal_id.uuid = id;
  nav_result_client_->async_send_request(req,
      [this, episode](rclcpp::Client<GetResult>::SharedFuture f) {
        const auto resp = f.get();
        if (!resp) return;
        const int code = navResultErrorCode(resp->result);
        if (code < 0) return;
        const std::string text = navResultErrorMsg(resp->result);
        if (episode != 0 && episode == nav_ep_id_) {
          nav_ep_error_code_ = code;
          nav_ep_error_msg_ = text;
          // The goal can end (failGoal on the next tick) before this answer
          // lands; its CSV row is still pending, so it gets the code too.
          if (episode == pending_nav_ep_id_) pending_nav2_error_code_ = code;
        }
        RCLCPP_WARN(get_logger(),
            "nav2 abort reason: error_code %d %s%s%s%s", code,
            nav2ErrorName(code), text.empty() ? "" : " \"", text.c_str(),
            text.empty() ? "" : "\"");
      });
}

// Per-tick checks that need no state of their own beyond the diagnostics
// members. Every message is throttled or one-shot.
void ExploPlannerNode::checkDiagnostics() {
  const auto now = this->now();

  // nav2 status topic silent: wrong nav_status_action / namespace, or no
  // bt_navigator. Checked once, ~10 s after the first goal went out.
  if (nav_status_sub_ && have_first_goal_pub_ && !nav_status_pub_checked_ &&
      (now - first_goal_pub_time_).seconds() > 10.0) {
    nav_status_pub_checked_ = true;
    if (nav_status_sub_->get_publisher_count() == 0) {
      RCLCPP_WARN(get_logger(),
          "No publisher on '%s' 10 s after the first goal — nav2 results are "
          "invisible. Check nav_status_action / the robot namespace (goal "
          "topic has %zu subscriber(s)).",
          nav_status_sub_->get_topic_name(),
          goal_pub_->get_subscription_count());
    }
  }

  if (!have_pose_) return;

  // ROI membership: candidates, frontiers and the map ingest are all
  // ROI-clipped, so a robot outside it plans on nothing.
  const bool inside = inRoi(latest_pos_);
  if (!roi_known_) {
    if (!inside) {
      const Roi2D bb = roi_xy_.mapAabb();
      RCLCPP_WARN(get_logger(),
          "First pose (%.2f, %.2f) is OUTSIDE the ROI (map-frame extent x "
          "[%.2f, %.2f] y [%.2f, %.2f]). Check roi_* / roi_origin_* / "
          "roi_yaw_deg against this map frame (NDT map origin).",
          latest_pos_.x(), latest_pos_.y(), bb.min_x, bb.max_x, bb.min_y,
          bb.max_y);
    }
  } else if (inside != roi_inside_) {
    if (!inside) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Robot left the ROI at (%.2f, %.2f) in %s — planning from outside "
          "finds few or no candidates. Localisation jump, or a goal/approach "
          "on the boundary?",
          latest_pos_.x(), latest_pos_.y(), stateName(state_));
    } else {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
          "Robot back inside the ROI at (%.2f, %.2f).",
          latest_pos_.x(), latest_pos_.y());
    }
  }
  roi_known_  = true;
  roi_inside_ = inside;

  // Fused map gone quiet while the robot travels: the mapper died, the
  // share link dropped, or the topic changed — planning on a stale map.
  if (latest_scovox_map_) {
    if (!map_rx_pos_valid_) {
      pos_at_last_map_  = latest_pos_;
      map_rx_pos_valid_ = true;
    }
    const double since = (now - last_map_rx_time_).seconds();
    const float moved = (latest_pos_ - pos_at_last_map_).head<2>().norm();
    if (since > 30.0 && moved > 5.0f) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000,
          "No new fused map on '%s' for %.0fs while the robot moved %.1f m — "
          "planning on a STALE map (%zu publisher(s)). Check the mapper / map "
          "share (ros2 topic hz).",
          scovox_map_sub_->get_topic_name(), since, moved,
          scovox_map_sub_->get_publisher_count());
    }
  }

  // PLAN has no timeout of its own: every candidate rejected, tick after
  // tick, leaves the robot idle indefinitely.
  if (state_ == State::PLAN) {
    const double in_plan = (now - state_enter_time_).seconds();
    if (in_plan > 30.0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000,
          "Stuck in PLAN for %.0fs at step %d without selecting a goal — the "
          "robot is idle. See the candidate-rejection / map lines above.",
          in_plan, step_);
    }
  }
}

// Yaw-only (Z-axis) quaternion message. Shared by goal + candidate viz
// publishing so the yaw->quat conversion lives in one place.
geometry_msgs::msg::Quaternion ExploPlannerNode::yawToQuat(float yaw) {
  geometry_msgs::msg::Quaternion q;
  q.w = std::cos(yaw * 0.5);
  q.z = std::sin(yaw * 0.5);
  return q;
}

void ExploPlannerNode::publishGoal(const CandidateViewpoint& vp) {
  geometry_msgs::msg::PoseStamped goal;
  goal.header.stamp = this->now();
  goal.header.frame_id = map_frame_;
  goal.pose.position.x = vp.position.x();
  goal.pose.position.y = vp.position.y();
  // Nav2's 2D planners consume only (x, y, yaw) and ignore z, so the true
  // 3D waypoint z rides along by default (terrain mode makes it the ground
  // + clearance elevation). flatten_goal_z zeroes it for consumers that
  // choke on a non-zero z; markers/logs keep the 3D value either way.
  goal.pose.position.z = flatten_goal_z_ ? 0.0 : vp.position.z();
  goal.pose.orientation = yawToQuat(vp.yaw);
  // Diagnostics (the goal is published regardless).
  if (!vp.position.allFinite() || !std::isfinite(vp.yaw)) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "Publishing a NON-FINITE goal (%.2f, %.2f) yaw=%.2f in %s — nav2 will "
        "reject it. A NaN reached the goal path (fused map / terrain z / TF).",
        vp.position.x(), vp.position.y(), vp.yaw, stateName(state_));
  }
  const float goal_dist = (vp.position - latest_pos_).head<2>().norm();
  if (!use_planning_map_) {
    RCLCPP_DEBUG(get_logger(),
        "Goal (%.2f, %.2f) is %.2f m straight-line from the robot (no "
        "planning_map: nav2 plans the real path).",
        vp.position.x(), vp.position.y(), goal_dist);
  }
  if (far_goal_warn_m_ > 0.0 && goal_dist > far_goal_warn_m_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
        "Goal (%.2f, %.2f) is %.1f m from the robot (> far_goal_warn_m=%.0f): "
        "likely beyond nav2's costmap, so the global planner may reject it "
        "and ABORT. Check the global costmap size / rolling window.",
        vp.position.x(), vp.position.y(), goal_dist, far_goal_warn_m_);
  }
  if (!have_first_goal_pub_) {
    have_first_goal_pub_ = true;
    first_goal_pub_time_ = goal.header.stamp;
  }
  // No navigator listening: the goal goes nowhere and, with no action
  // feedback, the only symptom is every goal failing on the nav budget /
  // no-progress watchdog. Say so instead of letting it look like a slow robot.
  if (goal_pub_->get_subscription_count() == 0) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "No subscriber on the goal topic — nothing is navigating. Check the "
        "navigator is up and its goal_pose topic matches goal_topic.");
  }
  goal_pub_->publish(goal);
  last_goal_pub_pos_  = vp.position;
  last_goal_pub_yaw_  = vp.yaw;
  last_goal_pub_time_ = goal.header.stamp;
  have_last_goal_pub_ = true;
}

// Keep-alive re-send used by the states that are still DRIVING toward a goal
// across ticks (NAVIGATE, RETURN_NAV). Publishes when the pose changed, when a
// subscriber has just appeared, or when goal_republish_sec_ has elapsed — never
// at the tick rate. See goal_republish_sec_ for why the old unthrottled 10 Hz
// re-send actively provoked nav2 aborts.
//
// Deliberately NOT called from EXPLOIT_DWELL: that state is entered only after
// nav2 has reported arrival, so there is no in-flight goal to keep alive and a
// re-send just re-drives a satisfied goal through the capture window. See
// doExploitDwell().
void ExploPlannerNode::republishGoal(const CandidateViewpoint& vp) {
  const bool has_sub = goal_pub_->get_subscription_count() > 0;
  const bool sub_appeared = has_sub && !goal_had_subscriber_;
  goal_had_subscriber_ = has_sub;

  if (!have_last_goal_pub_ || sub_appeared) {
    publishGoal(vp);
    return;
  }
  // Pose change is compared against what was last put on the wire, so a goal
  // edited in place (e.g. a re-planned vantage on the same ring) still goes
  // out immediately.
  const bool moved =
      (vp.position - last_goal_pub_pos_).squaredNorm() > 1e-6f ||
      std::abs(std::remainder(vp.yaw - last_goal_pub_yaw_,
                              2.0f * static_cast<float>(M_PI))) > 1e-3f;
  if (moved) {
    publishGoal(vp);
    return;
  }
  if (goal_republish_sec_ <= 0.0) return;  // publish-on-change only
  if ((this->now() - last_goal_pub_time_).seconds() >= goal_republish_sec_)
    publishGoal(vp);
}

void ExploPlannerNode::publishCandidateViz(
    const std::vector<CandidateViewpoint>& candidates) {
  if (viz_pub_->get_subscription_count() == 0) return;

  visualization_msgs::msg::MarkerArray ma;

  // Clear previous markers
  visualization_msgs::msg::Marker clear;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  ma.markers.push_back(clear);

  int id = 0;
  // Compute max over finite scores only to avoid NaN/inf in color ratio.
  float max_score = 0.0f;
  for (const auto& c : candidates)
    if (std::isfinite(c.score))
      max_score = std::max(max_score, c.score);

  for (const auto& c : candidates) {
    if (!std::isfinite(c.position.x()) || !std::isfinite(c.position.y()))
      continue;

    visualization_msgs::msg::Marker m;
    m.header.frame_id = map_frame_;
    m.header.stamp = this->now();
    m.ns = "candidates";
    m.id = id++;
    m.type = visualization_msgs::msg::Marker::ARROW;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.position.x = c.position.x();
    m.pose.position.y = c.position.y();
    m.pose.position.z = c.position.z();
    m.pose.orientation = yawToQuat(c.yaw);
    m.scale.x = 0.4;
    m.scale.y = 0.1;
    m.scale.z = 0.1;

    // Clamp score for color: -inf/NaN → red, finite → green gradient
    float safe_score = std::isfinite(c.score) ? c.score : 0.0f;
    float ratio = (max_score > 0.0f) ? std::clamp(safe_score / max_score, 0.0f, 1.0f) : 0.0f;
    m.color.r = 1.0f - ratio;
    m.color.g = ratio;
    m.color.b = 0.0f;
    m.color.a = 0.7f;

    ma.markers.push_back(m);
  }

  // Highlight selected goal
  visualization_msgs::msg::Marker sel;
  sel.header.frame_id = map_frame_;
  sel.header.stamp = this->now();
  sel.ns = "selected";
  sel.id = 0;
  sel.type = visualization_msgs::msg::Marker::SPHERE;
  sel.action = visualization_msgs::msg::Marker::ADD;
  sel.pose.position.x = current_goal_.position.x();
  sel.pose.position.y = current_goal_.position.y();
  sel.pose.position.z = current_goal_.position.z() + 0.5;
  sel.scale.x = sel.scale.y = sel.scale.z = 0.5;
  sel.color.r = 0.0f;
  sel.color.g = 1.0f;
  sel.color.b = 1.0f;
  sel.color.a = 1.0f;
  ma.markers.push_back(sel);

  viz_pub_->publish(ma);
}

} // namespace explo_planner

// ==================================================================
// Entry point
// ==================================================================

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  // Single-threaded executor: the planner ingests the fused map over a topic
  // subscription (non-blocking), so there is no blocking service future to
  // service on a second thread. All callbacks and timers run on one thread,
  // which also makes the map-callback / state-machine interaction race-free.
  rclcpp::spin(std::make_shared<explo_planner::ExploPlannerNode>());
  rclcpp::shutdown();
  return 0;
}
