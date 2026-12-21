#include <gtest/gtest.h>
#include "explo_planner/map_cache.hpp"
#include <scovox_msgs/msg/scovox_map.hpp>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

using namespace explo_planner;

namespace {

// Build a MapCache at 0.1 m resolution holding the given voxel positions via
// the ScovoxMap ingest path: `occupied` strongly occupied (p_occ ~ 0.91),
// `free` strongly free (p_occ ~ 0.09). Mirrors test_candidate_generator.
MapCache makeMap(const std::vector<Eigen::Vector3f>& occupied,
                 const std::vector<Eigen::Vector3f>& free = {}) {
  scovox_msgs::msg::ScovoxMap msg;
  msg.resolution = 0.1f;
  auto add = [&msg](const Eigen::Vector3f& p, float a_occ, float a_free) {
    scovox_msgs::msg::ScovoxVoxel v;
    v.position.x = p.x();
    v.position.y = p.y();
    v.position.z = p.z();
    v.a_occ = a_occ;
    v.a_free = a_free;
    msg.voxels.push_back(v);
  };
  for (const auto& p : occupied) add(p, 10.0f, 1.0f);
  for (const auto& p : free) add(p, 1.0f, 10.0f);
  MapCache map(0.1);
  map.updateFromScovoxMap(msg);
  return map;
}

// The 10x10-column test box: [0, 0.95] x [0, 0.95] at 0.1 m resolution spans
// coords 0..9 on both axes (posToCoord floors), i.e. exactly 100 columns whose
// cell centers are 0.05 + 0.1k, k = 0..9.
constexpr float kBoxMax = 0.95f;
constexpr int kCols = 10;

float center(int k) { return 0.05f + 0.1f * static_cast<float>(k); }

} // namespace

TEST(MapCacheColumnFraction, EmptyGridIsAllUnknown) {
  MapCache map(0.1);
  EXPECT_NEAR(map.unknownColumnFraction(0.0f, kBoxMax, 0.0f, kBoxMax),
              1.0, 1e-9);
}

TEST(MapCacheColumnFraction, FullCoverageIsZero) {
  std::vector<Eigen::Vector3f> occ;
  for (int i = 0; i < kCols; ++i)
    for (int j = 0; j < kCols; ++j)
      occ.emplace_back(center(i), center(j), 0.5f);
  MapCache map = makeMap(occ);
  EXPECT_NEAR(map.unknownColumnFraction(0.0f, kBoxMax, 0.0f, kBoxMax),
              0.0, 1e-9);
}

// The counts behind the fraction, which the CSV turns into square metres.
TEST(MapCacheColumnFraction, CoverageCountsColumns) {
  std::vector<Eigen::Vector3f> occ;
  for (int i = 0; i < kCols / 2; ++i)
    for (int j = 0; j < kCols; ++j)
      occ.emplace_back(center(i), center(j), 0.5f);
  MapCache map = makeMap(occ);
  const auto c = map.columnCoverage(0.0f, kBoxMax, 0.0f, kBoxMax);
  EXPECT_EQ(c.total, static_cast<int64_t>(kCols) * kCols);
  EXPECT_EQ(c.observed, static_cast<int64_t>(kCols / 2) * kCols);
  EXPECT_EQ(map.columnCoverage(1.0f, 0.0f, 0.0f, kBoxMax).total, 0);
}

TEST(MapCacheColumnFraction, HalfCoverageIsHalf) {
  // Fill only the 5 low-x column rows: 50 of 100 columns observed.
  std::vector<Eigen::Vector3f> occ;
  for (int i = 0; i < kCols / 2; ++i)
    for (int j = 0; j < kCols; ++j)
      occ.emplace_back(center(i), center(j), 0.5f);
  MapCache map = makeMap(occ);
  EXPECT_NEAR(map.unknownColumnFraction(0.0f, kBoxMax, 0.0f, kBoxMax),
              0.5, 1e-9);
}

TEST(MapCacheColumnFraction, FreeVoxelsCountAsObserved) {
  // Coverage means "seen", not "occupied": a column holding only a strongly
  // free voxel (swept space) is covered.
  MapCache map = makeMap({}, {{center(3), center(4), 0.5f}});
  EXPECT_NEAR(map.unknownColumnFraction(0.0f, kBoxMax, 0.0f, kBoxMax),
              1.0 - 1.0 / (kCols * kCols), 1e-9);
}

TEST(MapCacheColumnFraction, ColumnStackCountsOnce) {
  // A full vertical stack in one column scores the same as a single voxel.
  std::vector<Eigen::Vector3f> occ;
  for (float z = 0.05f; z <= 1.0f; z += 0.1f)
    occ.emplace_back(center(2), center(7), z);
  MapCache map = makeMap(occ);
  EXPECT_NEAR(map.unknownColumnFraction(0.0f, kBoxMax, 0.0f, kBoxMax),
              1.0 - 1.0 / (kCols * kCols), 1e-9);
}

TEST(MapCacheColumnFraction, VoxelsOutsideBoxIgnored) {
  // Observed columns beyond the box neither shrink nor grow the fraction.
  MapCache map = makeMap({{2.0f, 2.0f, 0.5f}, {-1.0f, 0.5f, 0.5f}});
  EXPECT_NEAR(map.unknownColumnFraction(0.0f, kBoxMax, 0.0f, kBoxMax),
              1.0, 1e-9);
}

TEST(MapCacheColumnFraction, NegativeCoordsCovered) {
  // Box straddling the origin: negative coords pack/count correctly.
  MapCache map = makeMap({{-0.55f, -0.55f, 0.5f}});
  // Box [-0.95, 0.95]^2 -> coords -10..9 -> 20x20 = 400 columns.
  EXPECT_NEAR(map.unknownColumnFraction(-0.95f, kBoxMax, -0.95f, kBoxMax),
              1.0 - 1.0 / 400.0, 1e-9);
}

TEST(MapCacheColumnFraction, DegenerateBoxReturnsMinusOne) {
  MapCache map = makeMap({{0.5f, 0.5f, 0.5f}});
  EXPECT_DOUBLE_EQ(map.unknownColumnFraction(1.0f, 0.0f, 0.0f, 1.0f), -1.0);
  EXPECT_DOUBLE_EQ(map.unknownColumnFraction(0.5f, 0.5f, 0.0f, 1.0f), -1.0);
}

// A non-positive / non-finite voxel size makes Bonxai's inv_resolution inf or
// NaN and every posToCoord then casts a non-finite float to int32 — UB that
// surfaces as garbage coordinates, not a crash. Refuse it at construction the
// way CostGrid::build() refuses a degenerate grid.
TEST(MapCacheIngest, RejectsNonPositiveResolution) {
  EXPECT_THROW(MapCache(0.0), std::invalid_argument);
  EXPECT_THROW(MapCache(-0.1), std::invalid_argument);
  EXPECT_THROW(MapCache(std::numeric_limits<double>::quiet_NaN()),
               std::invalid_argument);
  EXPECT_NO_THROW(MapCache(0.1));
}

// Positions are already screened for NaN/inf; the Beta parameters were not.
// A non-finite a_occ/a_free yields a NaN p_occ (the sum test cannot catch it —
// every comparison against NaN is false, and the division happens anyway),
// which propagates into the per-voxel scorers and the aggregate metrics.
TEST(MapCacheIngest, DropsVoxelsWithNonFiniteBetaParameters) {
  scovox_msgs::msg::ScovoxMap msg;
  msg.resolution = 0.1f;
  auto add = [&msg](float x, float a_occ, float a_free) {
    scovox_msgs::msg::ScovoxVoxel v;
    v.position.x = x;
    v.position.y = 0.0f;
    v.position.z = 0.0f;
    v.a_occ = a_occ;
    v.a_free = a_free;
    msg.voxels.push_back(v);
  };
  const float kNan = std::numeric_limits<float>::quiet_NaN();
  add(0.05f, 10.0f, 1.0f);   // good
  add(0.15f, kNan,  1.0f);   // NaN a_occ
  add(0.25f, 1.0f,  kNan);   // NaN a_free
  add(0.35f, std::numeric_limits<float>::infinity(), 1.0f);
  add(0.45f, -1.0f, 1.0f);   // negative Beta parameter

  MapCache map(0.1);
  map.updateFromScovoxMap(msg);

  // Only the well-formed voxel is ingested; the rest read as unobserved.
  EXPECT_TRUE(map.getVoxel(Eigen::Vector3f(0.05f, 0.0f, 0.0f)).observed);
  for (float x : {0.15f, 0.25f, 0.35f, 0.45f}) {
    const auto v = map.getVoxel(Eigen::Vector3f(x, 0.0f, 0.0f));
    EXPECT_FALSE(v.observed) << "x=" << x;
    EXPECT_TRUE(std::isfinite(v.p_occ)) << "x=" << x;
  }
}

// ==================================================================
// groundZAt — local ground elevation under one column
// ==================================================================
// This is the load-bearing function of terrain_relative_z mode: exploration
// candidates, exploitation vantages and (through the vantage z) every
// line-of-sight occlusion ray are placed at ground + clearance. It had no test
// coverage at all before these.
//
// Contract, from the implementation: coords are voxel corners, so the returned
// elevation is the TOP FACE of the top voxel of the ground stack, i.e.
// (coord_z + 1) * resolution. At 0.1 m a single ground voxel whose centre is
// 0.05 sits in coord 0 and reports 0.1.

namespace {

// One occupied voxel per 0.1 m cell, cell CENTRES from z_from to z_to inclusive.
void addColumn(std::vector<Eigen::Vector3f>& out, float x, float y,
               float z_from, float z_to) {
  for (float z = z_from; z <= z_to + 1e-4f; z += 0.1f)
    out.emplace_back(x, y, z);
}

constexpr float kOcc = 0.7f;

} // namespace

TEST(MapCacheGroundZ, FlatGroundReportsTheTopFaceOfTheGroundVoxel) {
  auto map = makeMap({{0.05f, 0.05f, 0.05f}});
  EXPECT_FLOAT_EQ(map.groundZAt(0.05f, 0.05f, -1.0f, 1.0f, kOcc, 0.6f), 0.1f);
}

TEST(MapCacheGroundZ, ScanIsBottomUpSoAnOverhangAboveIsIgnored) {
  // Ground at 0.05 plus canopy at 3.05 in the same column. The lowest occupied
  // voxel anchors the ground; the canopy must not lift it. This is what keeps a
  // vantage under a tree at head height instead of up in the branches.
  std::vector<Eigen::Vector3f> occ{{0.05f, 0.05f, 0.05f}, {0.05f, 0.05f, 3.05f}};
  auto map = makeMap(occ);
  EXPECT_FLOAT_EQ(map.groundZAt(0.05f, 0.05f, -1.0f, 4.0f, kOcc, 0.6f), 0.1f);
}

// CHARACTERISATION, not an endorsement. With no ground voxel in the column but
// an overhang inside the window (a fallen log, a ledge, a low branch, or simply
// ground that the sensor has not seen yet under something it has), groundZAt
// returns the overhang's top face — a plausible, FINITE, wrong answer. Every
// caller's only defence is std::isfinite, which this passes.
//
// The consequence in terrain mode: the vantage is placed z_clearance above a
// branch, and lineOfSightClear marches its occlusion ray at that height. With
// use_planning_map false, that LoS test is the only real vantage filter, so a
// wrong-but-finite ground silently produces a confidently-wrong capture pose.
// The dwell re-confirms LoS from the settled pose, which limits the damage to a
// wasted vantage rather than a false success, but nothing detects the cause.
// If this behaviour is ever changed (e.g. require a supporting stack, or return
// NaN when the column below the hit is unobserved rather than free), this test
// is the one that should fail and be updated deliberately.
TEST(MapCacheGroundZ, AnOverhangWithNoGroundBelowIsReportedAsGround) {
  auto map = makeMap({{0.05f, 0.05f, 2.05f}});
  const float gz = map.groundZAt(0.05f, 0.05f, -1.0f, 4.0f, kOcc, 0.6f);
  EXPECT_TRUE(std::isfinite(gz));
  EXPECT_FLOAT_EQ(gz, 2.1f);
}

TEST(MapCacheGroundZ, StackCapStopsTheGroundClimbingATrunk) {
  // A 2.1 m contiguous occupied column (trunk / wall). The walk up the
  // contiguous stack is capped at floor(stack_max_m / resolution) voxels, so the
  // reported ground stays near the base instead of jumping to the top.
  std::vector<Eigen::Vector3f> occ;
  addColumn(occ, 0.05f, 0.05f, 0.05f, 2.05f);
  auto map = makeMap(occ);

  // 0.25 m cap -> floor(2.5) = 2 voxels up from the first hit -> top face of
  // coord 2 = 0.3. (0.25 rather than the shipped 0.6 so the floor() is not on a
  // float knife-edge in the test itself.)
  EXPECT_NEAR(map.groundZAt(0.05f, 0.05f, -1.0f, 4.0f, kOcc, 0.25f), 0.3f, 1e-5f);
  // A zero cap degenerates to "the first occupied voxel is the ground".
  EXPECT_NEAR(map.groundZAt(0.05f, 0.05f, -1.0f, 4.0f, kOcc, 0.0f), 0.1f, 1e-5f);
  // A cap wider than the column lets the walk run to the real top (2.1), which
  // is exactly the failure the cap exists to prevent — so the cap, not the
  // geometry, is what bounds the result above.
  EXPECT_NEAR(map.groundZAt(0.05f, 0.05f, -1.0f, 4.0f, kOcc, 3.0f), 2.1f, 1e-5f);
}

TEST(MapCacheGroundZ, GroundOutsideTheSearchWindowIsNotFound) {
  // THE field failure mode the roi_min_z band-floor invariant guards against:
  // ground search is referenced to the robot's z and the window must land inside
  // the ingested slab. Miss it and the answer is "no ground here", which is
  // indistinguishable from genuinely unmapped ground.
  auto map = makeMap({{0.05f, 0.05f, 0.05f}});
  EXPECT_FALSE(std::isfinite(
      map.groundZAt(0.05f, 0.05f, 1.0f, 2.0f, kOcc, 0.6f)));   // window above
  EXPECT_FALSE(std::isfinite(
      map.groundZAt(0.05f, 0.05f, -2.0f, -1.0f, kOcc, 0.6f))); // window below
  // Positive control: a window containing the ground still finds it.
  EXPECT_TRUE(std::isfinite(
      map.groundZAt(0.05f, 0.05f, -1.0f, 1.0f, kOcc, 0.6f)));
}

TEST(MapCacheGroundZ, EmptyColumnAndFreeSpaceAreNotGround) {
  MapCache empty(0.1);
  EXPECT_FALSE(std::isfinite(
      empty.groundZAt(0.05f, 0.05f, -1.0f, 1.0f, kOcc, 0.6f)));

  // A strongly-FREE voxel (p_occ ~ 0.09) is not ground at occ_thresh 0.7.
  auto freemap = makeMap({}, {{0.05f, 0.05f, 0.05f}});
  EXPECT_FALSE(std::isfinite(
      freemap.groundZAt(0.05f, 0.05f, -1.0f, 1.0f, kOcc, 0.6f)));
  // ... but it IS ground once the threshold drops below its p_occ.
  EXPECT_TRUE(std::isfinite(
      freemap.groundZAt(0.05f, 0.05f, -1.0f, 1.0f, 0.05f, 0.6f)));
}

TEST(MapCacheGroundZ, NeighbouringColumnsDoNotLeak) {
  // The scan is one column, selected by the query x/y alone. A ground voxel one
  // cell over must not answer for this column — otherwise a vantage would be
  // placed on its neighbour's terrain.
  auto map = makeMap({{0.05f, 0.05f, 0.05f}});
  EXPECT_TRUE(std::isfinite(
      map.groundZAt(0.05f, 0.05f, -1.0f, 1.0f, kOcc, 0.6f)));
  EXPECT_FALSE(std::isfinite(
      map.groundZAt(0.15f, 0.05f, -1.0f, 1.0f, kOcc, 0.6f)));
  EXPECT_FALSE(std::isfinite(
      map.groundZAt(0.05f, 0.15f, -1.0f, 1.0f, kOcc, 0.6f)));
}

TEST(MapCacheGroundZ, DegenerateAndNonFiniteQueriesReturnNotFinite) {
  auto map = makeMap({{0.05f, 0.05f, 0.05f}});
  const float kNan = std::numeric_limits<float>::quiet_NaN();
  const float kInf = std::numeric_limits<float>::infinity();
  // Empty / inverted window.
  EXPECT_FALSE(std::isfinite(map.groundZAt(0.05f, 0.05f, 0.0f, 0.0f, kOcc, 0.6f)));
  EXPECT_FALSE(std::isfinite(map.groundZAt(0.05f, 0.05f, 1.0f, -1.0f, kOcc, 0.6f)));
  // Non-finite inputs must be rejected before posToCoord, whose float->int32
  // cast is UB on NaN/inf.
  EXPECT_FALSE(std::isfinite(map.groundZAt(kNan, 0.05f, -1.0f, 1.0f, kOcc, 0.6f)));
  EXPECT_FALSE(std::isfinite(map.groundZAt(0.05f, kNan, -1.0f, 1.0f, kOcc, 0.6f)));
  EXPECT_FALSE(std::isfinite(map.groundZAt(0.05f, 0.05f, -kInf, 1.0f, kOcc, 0.6f)));
  EXPECT_FALSE(std::isfinite(map.groundZAt(0.05f, 0.05f, -1.0f, kInf, kOcc, 0.6f)));
}

// ==================================================================
// Ingest rejects an unusable wire resolution instead of trusting it
// ==================================================================
TEST(MapCacheIngest, NonFiniteWireResolutionIsRejectedAndKeepsThePreviousGrid) {
  // A positive-but-infinite msg.resolution passed the old `> 0.0f` guard
  // straight into the Grid, making inv_resolution zero and every posToCoord a
  // float->int32 cast of a non-finite value: UB that shows up as garbage
  // coordinates, not a crash. Reject the MESSAGE (this arrives over the wire
  // mid-run) rather than throwing, so one malformed publish cannot take the
  // planner down in the field.
  scovox_msgs::msg::ScovoxMap good;
  good.resolution = 0.1f;
  scovox_msgs::msg::ScovoxVoxel v;
  v.position.x = 0.05f;
  v.position.y = 0.05f;
  v.position.z = 0.05f;
  v.a_occ = 10.0f;
  v.a_free = 1.0f;
  good.voxels.push_back(v);

  MapCache map(0.1);
  EXPECT_TRUE(map.updateFromScovoxMap(good));
  const size_t before = map.voxelCount();
  EXPECT_GT(before, 0u);

  scovox_msgs::msg::ScovoxMap bad = good;
  bad.resolution = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(map.updateFromScovoxMap(bad));
  // Previous grid intact: still queryable, still the same size, resolution
  // unchanged.
  EXPECT_EQ(map.voxelCount(), before);
  // The wire field is a float, so the stored double is static_cast<double>(0.1f).
  EXPECT_NEAR(map.resolution(), 0.1, 1e-6);
  EXPECT_TRUE(map.getVoxel(Eigen::Vector3f(0.05f, 0.05f, 0.05f)).observed);

  // A non-positive or NaN resolution is not an error: it means "unspecified",
  // and ingest falls back to the cache's current resolution.
  scovox_msgs::msg::ScovoxMap unspecified = good;
  unspecified.resolution = 0.0f;
  EXPECT_TRUE(map.updateFromScovoxMap(unspecified));
  // The wire field is a float, so the stored double is static_cast<double>(0.1f).
  EXPECT_NEAR(map.resolution(), 0.1, 1e-6);
  unspecified.resolution = std::numeric_limits<float>::quiet_NaN();
  EXPECT_TRUE(map.updateFromScovoxMap(unspecified));
  // The wire field is a float, so the stored double is static_cast<double>(0.1f).
  EXPECT_NEAR(map.resolution(), 0.1, 1e-6);
}

// --- Rotated ROI -----------------------------------------------------------

// An untransformed Roi2D is exactly the box overload.
TEST(MapCacheColumnFraction, UntransformedRoiMatchesTheBoxOverload) {
  MapCache map = makeMap({{0.15f, 0.25f, 0.5f}, {0.85f, 0.05f, 0.5f}});
  EXPECT_DOUBLE_EQ(map.unknownColumnFraction(Roi2D{0.0f, kBoxMax, 0.0f, kBoxMax}),
                   map.unknownColumnFraction(0.0f, kBoxMax, 0.0f, kBoxMax));
}

// A 90 deg ROI offset to (1, 0) with 1 m sides covers map [0, 1]^2 — the
// same 10x10 columns (centres 0.05 m clear of every edge, so float noise in
// cos(90 deg) cannot move one across) — so full coverage reads 0 and half
// reads 0.5.
TEST(MapCacheColumnFraction, RotatedRoiCountsItsOwnColumns) {
  const Roi2D roi{0.0f, 1.0f, 0.0f, 1.0f,
                  static_cast<float>(M_PI / 2.0), 1.0f, 0.0f};
  std::vector<Eigen::Vector3f> all, half;
  for (int i = 0; i < kCols; ++i)
    for (int j = 0; j < kCols; ++j) {
      all.emplace_back(center(i), center(j), 0.5f);
      if (i < kCols / 2) half.emplace_back(center(i), center(j), 0.5f);
    }
  EXPECT_NEAR(makeMap(all).unknownColumnFraction(roi), 0.0, 1e-9);
  EXPECT_NEAR(makeMap(half).unknownColumnFraction(roi), 0.5, 1e-9);
  EXPECT_NEAR(MapCache(0.1).unknownColumnFraction(roi), 1.0, 1e-9);
}

// A column inside the ROI's bounding box but outside the rotated square does
// not count as covered; one inside it does.
TEST(MapCacheColumnFraction, RotatedRoiIgnoresBoundingBoxCorners) {
  const Roi2D roi{0.0f, 1.0f, 0.0f, 1.0f, static_cast<float>(M_PI / 4.0)};
  EXPECT_NEAR(makeMap({{0.65f, 0.15f, 0.5f}}).unknownColumnFraction(roi), 1.0,
              1e-9);
  EXPECT_LT(makeMap({{0.05f, 0.75f, 0.5f}}).unknownColumnFraction(roi), 1.0);
}

TEST(MapCacheColumnFraction, DegenerateRotatedRoiReturnsMinusOne) {
  MapCache map = makeMap({{0.5f, 0.5f, 0.5f}});
  EXPECT_DOUBLE_EQ(
      map.unknownColumnFraction(Roi2D{1.0f, 0.0f, 0.0f, 1.0f, 0.3f}), -1.0);
  EXPECT_DOUBLE_EQ(
      map.unknownColumnFraction(Roi2D{0.0f, 1.0f, 0.0f, 1.0f, NAN}), -1.0);
}

// The ingest clip applies the rotated ROI: a voxel inside the bounding box
// but outside the rotated square is dropped, one inside is kept, and the z
// band still applies.
TEST(MapCacheIngest, RotatedRoiClipsInItsOwnFrame) {
  scovox_msgs::msg::ScovoxMap msg;
  msg.resolution = 0.1f;
  auto add = [&msg](float x, float y, float z) {
    scovox_msgs::msg::ScovoxVoxel v;
    v.position.x = x;
    v.position.y = y;
    v.position.z = z;
    v.a_occ = 10.0f;
    v.a_free = 1.0f;
    msg.voxels.push_back(v);
  };
  add(0.05f, 0.75f, 0.5f);  // inside the diamond
  add(0.65f, 0.15f, 0.5f);  // inside its bbox, outside the diamond
  add(0.05f, 0.75f, 5.0f);  // inside the diamond, above the z band
  const Roi2D roi{0.0f, 1.0f, 0.0f, 1.0f, static_cast<float>(M_PI / 4.0)};
  MapCache map(0.1);
  ASSERT_TRUE(map.updateFromScovoxMap(msg, roi, 0.0f, 1.0f));
  EXPECT_EQ(map.voxelCount(), 1u);
  EXPECT_TRUE(map.getVoxel({0.05f, 0.75f, 0.5f}).observed);
}

// ==================================================================
// Coverage over all heights
// ==================================================================
// The planner's z band rides with the robot. Coverage measured inside it kept
// mapped ground further up the slope "unknown", so the run could not finish.

namespace {

// A ramp over the 10x10 test box: one ground voxel per column, rising 1 m per
// column in x (z = 0.05 .. 9.05).
scovox_msgs::msg::ScovoxMap rampMsg() {
  scovox_msgs::msg::ScovoxMap msg;
  msg.resolution = 0.1f;
  for (int i = 0; i < kCols; ++i)
    for (int j = 0; j < kCols; ++j) {
      scovox_msgs::msg::ScovoxVoxel v;
      v.position.x = center(i);
      v.position.y = center(j);
      v.position.z = 0.05f + static_cast<float>(i);
      v.a_occ = 10.0f;
      v.a_free = 1.0f;
      msg.voxels.push_back(v);
    }
  return msg;
}

// The same 10x10 columns as kBoxMax, with the edge clear of the last voxel
// centres (0.95): the ingest clip tests the position itself.
const Roi2D kBoxRoi{0.0f, 0.99f, 0.0f, 0.99f};

}  // namespace

// Fully mapped ground reads fully covered wherever the robot stands on the
// slope, while the grid the planner scores on stays inside the band.
TEST(MapCacheColumnFraction, CoverageIgnoresTheZBand) {
  const auto msg = rampMsg();
  for (const float robot_z : {0.0f, 4.5f, 9.0f}) {
    MapCache map(0.1);
    ASSERT_TRUE(map.updateFromScovoxMap(msg, kBoxRoi, robot_z - 2.0f,
                                        robot_z + 2.0f));
    EXPECT_LT(map.voxelCount(), msg.voxels.size()) << "robot_z=" << robot_z;
    EXPECT_NEAR(map.unknownColumnFraction(kBoxRoi), 0.0, 1e-9)
        << "robot_z=" << robot_z;
    EXPECT_EQ(map.columnCoverage(kBoxRoi).observed,
              static_cast<int64_t>(kCols) * kCols);
  }
}

// Ground that was never mapped still reads unknown: half the ramp missing is
// half the box, at any robot height.
TEST(MapCacheColumnFraction, UnmappedSlopeStaysUnknown) {
  auto msg = rampMsg();
  msg.voxels.resize(msg.voxels.size() / 2);  // the low-x half
  for (const float robot_z : {0.0f, 9.0f}) {
    MapCache map(0.1);
    ASSERT_TRUE(map.updateFromScovoxMap(msg, kBoxRoi, robot_z - 2.0f,
                                        robot_z + 2.0f));
    EXPECT_NEAR(map.unknownColumnFraction(kBoxRoi), 0.5, 1e-9)
        << "robot_z=" << robot_z;
  }
}

// The same for a rotated ROI, which also still drops columns outside it.
TEST(MapCacheColumnFraction, CoverageIgnoresTheZBandInARotatedRoi) {
  const Roi2D roi{0.0f, 1.0f, 0.0f, 1.0f, static_cast<float>(M_PI / 4.0)};
  scovox_msgs::msg::ScovoxMap msg;
  msg.resolution = 0.1f;
  auto add = [&msg](float x, float y, float z) {
    scovox_msgs::msg::ScovoxVoxel v;
    v.position.x = x;
    v.position.y = y;
    v.position.z = z;
    v.a_occ = 10.0f;
    v.a_free = 1.0f;
    msg.voxels.push_back(v);
  };
  add(0.05f, 0.75f, 0.5f);   // inside the diamond, in the band
  add(0.05f, 0.75f, 5.0f);   // same column, above the band: counted once
  add(0.05f, 0.95f, 5.0f);   // inside, above the band only
  add(0.05f, 0.55f, -5.0f);  // inside, below the band only
  add(0.65f, 0.15f, 5.0f);   // inside its bbox, outside the diamond
  MapCache map(0.1);
  ASSERT_TRUE(map.updateFromScovoxMap(msg, roi, 0.0f, 1.0f));
  EXPECT_EQ(map.voxelCount(), 1u);
  EXPECT_EQ(map.columnCoverage(roi).observed, 3);
}

// Coverage follows the grid: a new map replaces the old columns, a rejected
// message keeps them, and a voxel dropped for bad evidence is not a sighting.
TEST(MapCacheColumnFraction, CoverageFollowsTheLastGoodMap) {
  MapCache map(0.1);
  ASSERT_TRUE(map.updateFromScovoxMap(rampMsg(), kBoxRoi, -1.0f, 1.0f));
  ASSERT_EQ(map.columnCoverage(kBoxRoi).observed, 100);

  auto bad = rampMsg();
  bad.resolution = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(map.updateFromScovoxMap(bad, kBoxRoi, -1.0f, 1.0f));
  EXPECT_EQ(map.columnCoverage(kBoxRoi).observed, 100);

  auto next = rampMsg();
  next.voxels.resize(2);
  next.voxels[1].a_occ = std::numeric_limits<float>::quiet_NaN();
  ASSERT_TRUE(map.updateFromScovoxMap(next, kBoxRoi, -1.0f, 1.0f));
  EXPECT_EQ(map.columnCoverage(kBoxRoi).observed, 1);
}
