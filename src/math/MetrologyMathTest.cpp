// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later

#include "math/MetrologyMath.h"
#include <BRepPrimAPI_MakeBox.hxx>
#include <cmath>
#include <iostream>
#include <vector>

namespace {
    constexpr double PI = 3.14159265358979323846;

    bool approx(double a, double b, double tol = 1e-4) {
        return std::isfinite(a) && std::abs(a - b) <= tol;
    }

    std::vector<Eigen::Vector3d> makeCylinderHits(
        const Eigen::Vector3d& center,
        const Eigen::Vector3d& axisIn,
        double radius,
        double height,
        int rings = 3,
        int ptsPerRing = 6
    ) {
        Eigen::Vector3d a = axisIn.normalized();
        Eigen::Vector3d ref = (std::abs(a.z()) < 0.9) ? Eigen::Vector3d::UnitZ() : Eigen::Vector3d::UnitX();
        Eigen::Vector3d u = ref.cross(a).normalized();
        Eigen::Vector3d v = a.cross(u).normalized();

        std::vector<Eigen::Vector3d> hits;
        for (int r = 0; r < rings; ++r) {
            double z = -0.5 * height + (static_cast<double>(r) / (rings - 1)) * height;
            for (int i = 0; i < ptsPerRing; ++i) {
                double theta = (2.0 * PI * i) / ptsPerRing + 0.17 * r;
                hits.push_back(center + z * a + radius * (std::cos(theta) * u + std::sin(theta) * v));
            }
        }
        return hits;
    }
}

int main() {
    using namespace OpenCMM;
    int failures = 0;

    auto check = [&](bool cond, const char* msg) {
        if (!cond) {
            std::cerr << "[FAIL] " << msg << "\n";
            ++failures;
        }
        else {
            std::cout << "[PASS] " << msg << "\n";
        }
    };

    // 1. Vertical internal bore cylinder (probe R = 1.5 mm, true bore R = 10.0 mm -> center path R = 8.5 mm)
    {
        auto hits = makeCylinderHits({ 25.0, -15.0, 10.0 }, { 0.0, 0.0, 1.0 }, 8.5, 30.0);
        auto res = MetrologyMath::fitCylinderLeastSquares(hits, 1.5, ProbeCompMode::Internal);
        check(res.success && approx(res.radius, 10.0) && approx(res.diameter, 20.0) &&
            std::abs(res.axis.dot(Eigen::Vector3d::UnitZ())) > 0.99999 &&
            (res.center - Eigen::Vector3d(25.0, -15.0, 10.0)).norm() < 1e-4 &&
            res.cylindricity < 1e-6,
            "Vertical internal cylinder fit with probe compensation");
    }

    // 2. Horizontal X-axis external pin cylinder (previously broken by frozen Vz & radialDir.z=0!)
    {
        auto hits = makeCylinderHits({ 10.0, 40.0, 12.0 }, { 1.0, 0.0, 0.0 }, 11.5, 40.0);
        auto res = MetrologyMath::fitCylinderLeastSquares(hits, 1.5, ProbeCompMode::External);
        check(res.success && approx(res.radius, 10.0) &&
            std::abs(res.axis.dot(Eigen::Vector3d::UnitX())) > 0.99999 &&
            (res.center - Eigen::Vector3d(10.0, 40.0, 12.0)).norm() < 1e-4,
            "Horizontal X-axis external cylinder fit");
    }

    // 3. Arbitrarily tilted 3D cylinder (45 deg diagonal)
    {
        Eigen::Vector3d tiltedAxis = Eigen::Vector3d(1.0, 2.0, 3.0).normalized();
        auto hits = makeCylinderHits({ -5.0, 8.0, 20.0 }, tiltedAxis, 7.5, 25.0);
        auto res = MetrologyMath::fitCylinderLeastSquares(hits, 0.0, ProbeCompMode::Uncompensated);
        check(res.success && approx(res.radius, 7.5) &&
            std::abs(res.axis.dot(tiltedAxis)) > 0.99999 &&
            res.rmsError < 1e-6,
            "Tilted 3D cylinder fit");
    }

    // 4. Short/wide shallow bore (height 6 mm < diameter 40 mm — smallest PCA eigenvector is axis!)
    {
        auto hits = makeCylinderHits({ 0.0, 0.0, 5.0 }, { 0.0, 0.0, 1.0 }, 18.5, 6.0);
        auto res = MetrologyMath::fitCylinderLeastSquares(hits, 1.5, ProbeCompMode::Internal);
        check(res.success && approx(res.radius, 20.0) &&
            std::abs(res.axis.dot(Eigen::Vector3d::UnitZ())) > 0.99999,
            "Short/wide shallow bore cylinder fit (H < D)");
    }

    // 5. Plane fit with external probe compensation
    {
        std::vector<Eigen::Vector3d> planeHits = {
            { 0.0, 0.0, 11.5 }, { 50.0, 0.0, 11.5 }, { 50.0, 40.0, 11.5 }, { 0.0, 40.0, 11.5 }
        };
        Eigen::Vector3d refPt(25.0, 20.0, 35.0);
        auto res = MetrologyMath::fitPlaneLeastSquares(planeHits, 1.5, ProbeCompMode::External, &refPt);
        check(res.success && approx(res.centroid.z(), 10.0) && approx(res.normal.z(), 1.0) && res.flatness < 1e-6,
            "Plane fit with external probe compensation");
    }

    // 6. Probe collision check with explicit ProbeStemGeometry (verifies thresholds vs stem dimensions)
    {
        TopoDS_Shape box = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), 50.0, 50.0, 20.0).Shape();
        ProbeStemGeometry geom;
        geom.tipRadiusMm = 1.5;
        geom.stemRadiusMm = 1.0;
        geom.stemLengthMm = 30.0;
        geom.stemAxisDir = Eigen::Vector3d::UnitZ();

        // 18 mm above top face (Z = 20 + 1.5 + 18 = 39.5) -> clearance is 18 mm (> 10 mm warning): must be SAFE!
        auto safeRes = MetrologyMath::checkProbeCollision({ 25.0, 25.0, 39.5 }, geom, box, 10.0, 1.5);
        check(!safeRes.collision && !safeRes.warningProximity && safeRes.minDistanceMm > 15.0,
            "30mm stylus at 18mm standoff is safe (not false-warned by stem length)");

        // 0.5 mm above top face (Z = 20 + 1.5 + 0.5 = 22.0) -> clearance 0.5 mm (<= 1.5 mm): must COLLIDE!
        auto colRes = MetrologyMath::checkProbeCollision({ 25.0, 25.0, 22.0 }, geom, box, 10.0, 1.5);
        check(colRes.collision && approx(colRes.minDistanceMm, 0.5, 0.02),
            "Probe at 0.5mm clearance detects collision");
    }

    if (failures > 0) {
        std::cerr << failures << " MetrologyMath test(s) failed.\n";
        return 1;
    }
    std::cout << "All MetrologyMath unit tests passed.\n";
    return 0;
}
