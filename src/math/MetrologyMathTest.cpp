// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later

#include "math/MetrologyMath.h"
#include "core/GdtEvaluator.h"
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

    // 7. Obround Slot 2D fit (rotated 37 deg, spine = 20 mm, rubyRadius = 4.0 mm -> total length = 28 mm, width = 8 mm)
    {
        const double ang = 37.0 * PI / 180.0;
        const Eigen::Vector3d maj(std::cos(ang), std::sin(ang), 0.0);
        const Eigen::Vector3d perp(-std::sin(ang), std::cos(ang), 0.0);
        const Eigen::Vector3d center(15.0, -10.0, 5.0);
        const double halfSpine = 10.0;
        const double r = 4.0;

        std::vector<Eigen::Vector3d> slotHits;
        // Two parallel side walls
        for (double s : { -8.0, -2.0, 4.0, 9.0 }) {
            slotHits.push_back(center + s * maj + r * perp);
            slotHits.push_back(center + s * maj - r * perp);
        }
        // Two semicircular end caps
        const Eigen::Vector3d cPos = center + halfSpine * maj;
        const Eigen::Vector3d cNeg = center - halfSpine * maj;
        for (double phi : { -60.0, 0.0, 60.0 }) {
            const double rad = phi * PI / 180.0;
            slotHits.push_back(cPos + r * (std::cos(rad) * maj + std::sin(rad) * perp));
            slotHits.push_back(cNeg + r * (-std::cos(rad) * maj + std::sin(rad) * perp));
        }

        const Slot2DFitResult fit = MetrologyMath::fitObroundSlot2D(slotHits, Eigen::Vector3d::UnitZ());
        check(fit.success &&
            approx(fit.rubyRadius, 4.0, 1e-3) &&
            approx(fit.spineLength, 20.0, 1e-3) &&
            (fit.center - center).norm() < 1e-3 &&
            std::abs(fit.majorAxis.dot(maj)) > 0.9999 &&
            fit.formError < 1e-3,
            "Rotated 37 deg obround 2D slot fit converges to exact center, spine, radius, and orientation");
    }

    // 8. GdtEvaluator: True Position with MMC bonus cap & size out-of-tolerance detection
    {
        MeasuredFeature hole;
        hole.id = 10;
        hole.name = "Bore_10";
        hole.kind = FeatureKind::Circle2D;
        hole.location = { 50.03, 20.04, 0.0 }; // radial err = 0.05 mm -> true pos = 0.10 mm
        hole.primaryVector = Eigen::Vector3d::UnitZ();
        hole.diameter = 10.20; // nominal 10.00 +/- 0.05 -> oversize! maxSize=10.05, minSize=9.95, maxBonus=0.10

        GdtCalloutRequest req;
        req.calloutType = "POSITION";
        req.targetFeature = hole;
        req.toleranceMm = 0.05;
        req.materialCondition = "MMC";
        req.axesMode = "XY";
        req.isInternalBore = true;
        req.nominalSizeMm = 10.00;
        req.sizePlusTolMm = 0.05;
        req.sizeMinusTolMm = 0.05;
        req.hasBasicX = true; req.basicX = 50.0;
        req.hasBasicY = true; req.basicY = 20.0;

        const GdtCalloutResult res = GdtEvaluator::evaluate(req);
        check(res.success &&
            approx(res.actualErrorMm, 0.10, 1e-6) &&
            approx(res.bonusToleranceMm, 0.10, 1e-6) && // capped at full size tolerance band (0.10), not 0.25!
            res.sizeOutOfTolerance &&
            !res.passed, // must FAIL because size is out of tolerance even though pos <= 0.15!
            "GdtEvaluator caps MMC bonus at full size tolerance band and fails out-of-tolerance size");
    }

    // 9. GdtEvaluator: Cylinder Perpendicularity uses axial span (40mm), not diameter (10mm)
    {
        MeasuredFeature datumPlane;
        datumPlane.id = 1;
        datumPlane.kind = FeatureKind::Plane3D;
        datumPlane.primaryVector = Eigen::Vector3d::UnitZ();

        const double tiltRad = 0.01; // ~0.573 deg
        MeasuredFeature cyl;
        cyl.id = 2;
        cyl.kind = FeatureKind::Cylinder3D;
        cyl.location = { 0.0, 0.0, 20.0 };
        cyl.primaryVector = Eigen::Vector3d(std::sin(tiltRad), 0.0, std::cos(tiltRad));
        cyl.diameter = 10.0;
        cyl.length = 40.0;

        GdtCalloutRequest req;
        req.calloutType = "PERP";
        req.targetFeature = cyl;
        req.hasDatumFeature = true;
        req.datumFeature = datumPlane;
        req.toleranceMm = 0.20;

        const GdtCalloutResult res = GdtEvaluator::evaluate(req);
        // Expected perpendicularity zone = span * sin(tiltRad) = 40.0 * sin(0.01) ~= 0.40 mm (> 0.20 -> FAIL)
        check(res.success &&
            approx(res.evaluatedSpanMm, 40.0, 1e-4) &&
            approx(res.actualErrorMm, 40.0 * std::sin(tiltRad), 1e-4) &&
            !res.passed,
            "GdtEvaluator evaluates cylinder perpendicularity over axial span rather than bore diameter");
    }

    // 10. GdtEvaluator: Coaxiality on tilted cylinder catches endpoint runout even when midpoints align
    {
        MeasuredFeature datumCyl;
        datumCyl.id = 1;
        datumCyl.kind = FeatureKind::Cylinder3D;
        datumCyl.location = { 0.0, 0.0, 0.0 };
        datumCyl.primaryVector = Eigen::Vector3d::UnitZ();
        datumCyl.diameter = 20.0;
        datumCyl.length = 40.0;

        const double tiltRad = 0.01;
        MeasuredFeature tiltedCyl;
        tiltedCyl.id = 2;
        tiltedCyl.kind = FeatureKind::Cylinder3D;
        tiltedCyl.location = { 0.0, 0.0, 0.0 }; // exact midpoint match!
        tiltedCyl.primaryVector = Eigen::Vector3d(std::sin(tiltRad), 0.0, std::cos(tiltRad));
        tiltedCyl.diameter = 12.0;
        tiltedCyl.length = 40.0; // halfLen = 20 -> end radial offset = 20 * sin(0.01) ~= 0.20 -> coaxiality = 0.40

        GdtCalloutRequest req;
        req.calloutType = "COAXIALITY";
        req.targetFeature = tiltedCyl;
        req.hasDatumFeature = true;
        req.datumFeature = datumCyl;
        req.toleranceMm = 0.10;

        const GdtCalloutResult res = GdtEvaluator::evaluate(req);
        check(res.success &&
            approx(res.actualErrorMm, 40.0 * std::sin(tiltRad), 1e-4) &&
            !res.passed,
            "GdtEvaluator coaxiality checks tilted cylinder endpoints even when midpoints coincide");
    }

    // 11. GdtEvaluator: Sphere3D rejected for orientation callouts
    {
        MeasuredFeature sph;
        sph.id = 3;
        sph.kind = FeatureKind::Sphere3D;
        sph.diameter = 25.4;

        MeasuredFeature datumPlane;
        datumPlane.id = 1;
        datumPlane.kind = FeatureKind::Plane3D;
        datumPlane.primaryVector = Eigen::Vector3d::UnitZ();

        GdtCalloutRequest req;
        req.calloutType = "PARALLELISM";
        req.targetFeature = sph;
        req.hasDatumFeature = true;
        req.datumFeature = datumPlane;

        const GdtCalloutResult res = GdtEvaluator::evaluate(req);
        check(!res.success && !res.errorMessage.empty(),
            "GdtEvaluator rejects unoriented Sphere3D for Parallelism callout");
    }

    if (failures > 0) {
        std::cerr << failures << " MetrologyMath test(s) failed.\n";
        return 1;
    }
    std::cout << "All MetrologyMath & GdtEvaluator unit tests passed.\n";
    return 0;
}
