// SPDX-License-Identifier: AGPL-3.0-only
// Tests for the pure-math calibration pipeline in include/overlay/CalibrationMath.h.
//
// Covers the IRLS-reweighted Kabsch solve: clean samples, outlier injection,
// low-weight prior.
//
// Standalone binary, no gtest. ctest just checks the exit code.
//
// Build: enabled under ENABLE_SPACESYNC_TESTS.

#include "CalibrationMath.h"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

using calmath::DSample;
using calmath::IRLSStats;

static int failures = 0;

#define CHECK(cond, ...) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL (%s:%d): %s\n  ", __FILE__, __LINE__, #cond); \
        std::fprintf(stderr, __VA_ARGS__); \
        std::fprintf(stderr, "\n"); \
        failures++; \
    } \
} while (0)

#define SECTION(name) std::printf("\n== %s ==\n", name)

// Build a 3-DOF rotation from yaw/pitch/roll degrees (SteamVR's ZYX
// convention, same as Calibration.cpp uses).
static Eigen::Matrix3d MakeRot(double yawDeg, double pitchDeg, double rollDeg)
{
    double y = yawDeg   * EIGEN_PI / 180.0;
    double p = pitchDeg * EIGEN_PI / 180.0;
    double r = rollDeg  * EIGEN_PI / 180.0;
    return (Eigen::AngleAxisd(r, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(y, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(p, Eigen::Vector3d::UnitX())).toRotationMatrix();
}

// Synthesize N delta samples where each ref = truth * target + noise.
static std::vector<DSample> MakeDeltas(const Eigen::Matrix3d& truth,
                                       int n, double noiseRad, uint32_t seed)
{
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> axU(-1.0, 1.0);
    std::uniform_real_distribution<double> angU(0.1, 1.5);  // radians
    std::normal_distribution<double> noiseU(0.0, noiseRad);

    std::vector<DSample> out;
    out.reserve(n);
    for (int i = 0; i < n; i++)
    {
        Eigen::Vector3d axis(axU(rng), axU(rng), axU(rng));
        if (axis.norm() < 1e-6) axis = Eigen::Vector3d::UnitY();
        axis.normalize();
        double angle = angU(rng);
        Eigen::Vector3d targetVec = axis * angle;

        Eigen::Vector3d refVec = truth * targetVec;
        refVec += Eigen::Vector3d(noiseU(rng), noiseU(rng), noiseU(rng));

        DSample d;
        d.valid = true;
        d.target = targetVec;
        d.ref = refVec;
        d.weight = 1.0;
        out.push_back(d);
    }
    return out;
}

static double AngleBetweenRot(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b)
{
    Eigen::AngleAxisd d(a.transpose() * b);
    return std::fabs(d.angle()) * 180.0 / EIGEN_PI;
}

// --- Test 1: clean samples converge to truth ---
static void TestCleanKabsch()
{
    SECTION("IRLS clean");
    Eigen::Matrix3d truth = MakeRot(37.0, 0.0, 0.0);
    auto deltas = MakeDeltas(truth, 30, 0.002, 1u);
    std::vector<double> priors(deltas.size(), 1.0);

    IRLSStats stats;
    Eigen::Matrix3d fit = calmath::SolveKabschIRLS(deltas, priors, &stats, 3);
    double err = AngleBetweenRot(truth, fit);
    std::printf("  fit error=%.4f deg, RMS %.4f -> %.4f deg, rejected=%d\n",
                err, stats.initialRmsRad * 180 / EIGEN_PI,
                stats.finalRmsRad * 180 / EIGEN_PI, stats.rejected);
    CHECK(err < 0.1, "clean fit should land within 0.1 deg of truth, got %.4f", err);
    CHECK(stats.rejected == 0, "clean samples should produce no rejections, got %d", stats.rejected);
    // Raw RMS is unweighted; IRLS minimises the weighted version, so we
    // only assert the raw RMS is still in the same ballpark, not strictly
    // non-increasing.
    CHECK(stats.finalRmsRad < stats.initialRmsRad * 1.05 + 1e-6,
          "IRLS shouldn't inflate raw RMS by more than 5%% on clean data");
}

// --- Test 2: outliers get down-weighted, fit still correct ---
static void TestOutlierRejection()
{
    SECTION("IRLS with 5 injected outliers");
    Eigen::Matrix3d truth = MakeRot(20.0, 0.0, 0.0);
    auto deltas = MakeDeltas(truth, 30, 0.002, 2u);

    // Inject 5 outliers by overwriting their ref vectors with a wildly
    // different rotation (yaw 90 deg).
    Eigen::Matrix3d wrong = MakeRot(90.0, 0.0, 0.0);
    std::vector<int> outlierIdx = { 2, 7, 13, 19, 25 };
    for (int k : outlierIdx)
        deltas[k].ref = wrong * deltas[k].target;

    std::vector<double> priors(deltas.size(), 1.0);
    IRLSStats stats;
    Eigen::Matrix3d fit = calmath::SolveKabschIRLS(deltas, priors, &stats, 3);
    double err = AngleBetweenRot(truth, fit);
    std::printf("  fit error=%.4f deg, final rejected=%d, down-weighted=%d\n",
                err, stats.rejected, stats.downWeighted);
    CHECK(err < 0.3, "with 5 outliers, fit should still land within 0.3 deg of truth, got %.4f", err);
    CHECK(stats.rejected >= 4, "at least 4 of 5 injected outliers should be rejected (robust<0.1), got %d", stats.rejected);

    // All 5 injected outliers should have robust factors below 0.1 individually.
    int flagged = 0;
    for (int k : outlierIdx)
        if (stats.finalRobustFactors[k] < 0.1) flagged++;
    CHECK(flagged >= 4, "at least 4 of the 5 specific outliers should be flagged, got %d", flagged);
}

// --- Test 3: low-weight prior still converges ---
static void TestLowWeightPrior()
{
    SECTION("IRLS with mixed-weight prior");
    Eigen::Matrix3d truth = MakeRot(-15.0, 0.0, 0.0);
    auto deltas = MakeDeltas(truth, 40, 0.002, 3u);

    std::vector<double> priors(deltas.size());
    for (size_t i = 0; i < deltas.size(); i++)
        priors[i] = (i % 2 == 0) ? 0.1 : 1.0;  // alternating low/high prior weight

    IRLSStats stats;
    Eigen::Matrix3d fit = calmath::SolveKabschIRLS(deltas, priors, &stats, 3);
    double err = AngleBetweenRot(truth, fit);
    std::printf("  fit error=%.4f deg\n", err);
    CHECK(err < 0.15, "mixed-weight prior should still converge within 0.15 deg, got %.4f", err);
}

int main()
{
    std::printf("calibration_solver_test: CalibrationMath.h\n");
    TestCleanKabsch();
    TestOutlierRejection();
    TestLowWeightPrior();

    if (failures)
    {
        std::fprintf(stderr, "\n%d assertion(s) failed.\n", failures);
        return 1;
    }
    std::printf("\nall tests passed.\n");
    return 0;
}
