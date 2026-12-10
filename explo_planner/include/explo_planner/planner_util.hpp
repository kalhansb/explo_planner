#pragma once
/// @file planner_util.hpp
/// @brief Small pure helpers shared by the exploration planner node.

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace explo_planner {

/// Map a planner_type string to the diagnostic enum used in RobotIntent:
/// 0=eig, 1=entropy, 2=frontier, 3=random, 4=ssmi, 255=unknown.
uint8_t plannerTypeId(const std::string& planner_type);

/// Distance-budgeted NAVIGATE timeout (seconds):
///   budget = clamp(dist / max(speed_est, 1e-3) * safety, min_sec, max_sec)
/// so a short hop gets a small budget and a long hop a larger one, instead of
/// every goal sharing one fixed timeout.
double navBudgetSec(double dist_m, double speed_est_mps, double safety_factor,
                    double min_sec, double max_sec);

// --- Rendezvous barrier (see explo_planner_node.cpp) ---
// A robot that exhausts its exploration goals returns to the mission start
// point ("home") and holds there until the team is back in comms. These three
// pure predicates encode the decisions; the node supplies the live counts.

/// True when the whole team is currently in comms range: `expected` > 0 and at
/// least `expected` unexpired peer claims are held. Doubles as the barrier
/// release test and the "safe to declare DONE" test.
bool teamComplete(int active_peers, int expected_peers);

/// Decision at exploration exhaustion: return home and wait for the
/// team (true), or finish now (false). Returns true only when the feature is
/// on, the start point has been recorded, and the team is NOT already complete
/// (if it is, we are synced and can finish straight away).
bool shouldRendezvous(bool rendezvous_enabled, bool have_home,
                      int active_peers, int expected_peers);

/// Barrier give-up test: with `max_wait_sec` <= 0 the robot waits forever
/// (always false); otherwise true once `waited_sec` >= `max_wait_sec`.
bool rendezvousWaitExpired(double waited_sec, double max_wait_sec);

// --- exploit_after_exploration (see targetsHeldForExploration / doHelperPlan) ---

/// True once `fallback_sec` has passed since the first planning step at
/// `start_sec`: held targets are then served even though exploration has not
/// finished. Never true with `fallback_sec` <= 0 (no fallback) or before the
/// first planning step (`start_sec` < 0).
bool exploitFallbackReached(double fallback_sec, double start_sec,
                            double now_sec);

/// Whether a helper with open targets waits for an exploiter's first claim of
/// the batch without its give-up timer, because the exploiter may still be
/// exploring. Only with exploit_after_exploration, coordination on, no
/// exploiter claim seen yet in this batch, and a fallback set that has not
/// been reached: the fallback is what bounds the wait.
bool helperAwaitsFirstClaim(bool after_exploration, bool coordinating,
                            bool seen_exploiter, double fallback_sec,
                            double start_sec, double now_sec);

/// One teammate's exploration status as the team gate sees it.
struct PeerExploration {
  bool done = false;  ///< latest RobotIntent.exploration_done heard from it
  bool live = false;  ///< heard within its claim TTL
  double silent_sec = 0.0;  ///< time since it was last heard (s)
};

/// exploit_after_exploration's team gate: true once this robot's exploration
/// has finished (`self_done`) and every teammate heard from reports the same.
/// With `wait_for_silent` (a fallback bounds the wait) a teammate that has
/// gone silent is still waited for; without it only live teammates are, so a
/// lost or crashed teammate cannot hold the targets for ever. A teammate
/// never heard from is not in `peers` and is not waited for.
bool teamExplorationDone(bool self_done,
                         const std::vector<PeerExploration>& peers,
                         bool wait_for_silent);

/// With rendezvous, a robot that has finished exploring and holds its targets
/// for the team drives home to reconnect once a teammate still exploring has
/// gone quiet: true when `self_done` and some teammate that has not reported
/// done is not live and has been silent for at least `min_silence_sec`.
bool teammateLostWhileExploring(bool self_done,
                                const std::vector<PeerExploration>& peers,
                                double min_silence_sec);

// --- nav2 result handling (see onNavStatus in explo_planner_node.cpp) ---

/// Consecutive nav2 aborts of the planner's goal with the robot (nearly)
/// standing still. An abort within `still_m` (XY) of where the streak's first
/// abort happened extends the streak; one farther away starts a new streak of
/// 1 there, because the robot got somewhere in between. The planner keeps
/// re-sending its goal, so nav2 giving up once is not final; giving up again
/// from the same spot is.
class AbortStreak {
public:
  /// Record an abort with the robot at (x, y); returns the new streak length.
  int onAbort(float x, float y, float still_m);
  void reset() { count_ = 0; }
  int count() const { return count_; }
  /// Move the anchor with a localisation jump so the jump is not read as the
  /// robot driving somewhere.
  void shiftAnchor(float dx, float dy) {
    ax_ += dx;
    ay_ += dy;
  }

private:
  int count_ = 0;
  float ax_ = 0.0f;
  float ay_ = 0.0f;
};

/// Where nav2 ran recovery behaviours during one goal, so an abort can be
/// asked "had nav2 already tried its recoveries here?". Keeps the last
/// kMaxSpots records (a wedged robot's full give-up on nav2's default tree is
/// ~15-20 recoveries).
class RecoveryLog {
public:
  /// Record `n` recoveries with the robot at (x, y).
  void add(float x, float y, int n = 1);
  /// Recoveries recorded within `radius_m` (XY) of (x, y).
  int countNear(float x, float y, float radius_m) const;
  void reset() { spots_.clear(); }
  /// Move every record with a localisation jump, as AbortStreak does.
  void shiftAll(float dx, float dy);

private:
  struct Spot {
    float x, y;
    int n;
  };
  static constexpr std::size_t kMaxSpots = 64;
  std::vector<Spot> spots_;
};

/// Recoveries new in one nav2 feedback message. bt_navigator counts
/// number_of_recoveries per goal from 0, and every keep-alive re-send is a
/// new goal id (a preemption, which restarts the count at 0), so a new id's
/// whole count is new. The exception is the first message this node sees: its
/// goal may predate the node, so its count only sets the baseline.
/// `prev_count` is the count last seen for the same goal id.
int newRecoveries(bool first_message, bool same_goal, int prev_count,
                  int count);

/// What an ABORT of the planner's goal means for that goal.
enum class Nav2GiveUp {
  kRetry,          ///< not final: the keep-alive re-send gets another try
  kAbortLimit,     ///< `abort_limit` aborts in a row from one spot
  kAfterRecovery,  ///< nav2 had already run its recoveries where it aborted
};

/// The decision for an ABORT just recorded: `streak` is the AbortStreak
/// length, `recoveries_here` the RecoveryLog count near the abort.
/// `abort_limit` <= 0 means aborts are only logged (always kRetry).
Nav2GiveUp nav2GiveUp(int abort_limit, int streak, bool final_after_recovery,
                      int recoveries_here, int recoveries_needed);

/// Name of a nav2 error code as forwarded in a NavigateToPose result (Jazzy
/// and later): the FollowPath (1xx), ComputePathToPose (2xx), SmoothPath (5xx)
/// and behaviour (7xx) codes. "" for 0 and for codes it does not know.
const char* nav2ErrorName(int code);

/// Distance gate for an exploration candidate `dist_sq` (squared XY metres)
/// from the robot.
enum class HopGate {
  kPass,      ///< far enough
  kAtFeet,    ///< inside the arrival tolerance: already reached
  kUnderHop,  ///< past the arrival tolerance but inside the minimum hop
};

/// The gate for `dist_sq` with arrival tolerance `xy_tol` and minimum hop
/// `min_hop` (m); both bounds are exclusive, so a candidate exactly at one
/// passes it. A `min_hop` at or below `xy_tol`, negative or NaN never gives
/// kUnderHop.
HopGate hopGate(float dist_sq, double xy_tol, double min_hop);

/// `candidate_min_goal_dist_m` as the walk uses it: a negative or non-finite
/// value is off (0).
double sanitizeMinHop(double min_hop);

/// When the walk relaxes the minimum hop it also skips candidates within this
/// XY radius (m) of a goal reached in the last visited_goal_ttl_sec, so the
/// pick is not the goal the robot just came from. Above the widest bounce pair
/// seen in the field (1.12 m).
constexpr double kRelaxedRevisitRadiusM = 2.0;

/// `output_csv` as the node opens it: a leading `~` becomes `home` (kept when
/// `home` is empty), and every `{robot}` and `{stamp}` becomes `robot` and
/// `stamp`.
std::string expandOutputPath(const std::string& path, const std::string& home,
                             const std::string& robot, const std::string& stamp);

} // namespace explo_planner
