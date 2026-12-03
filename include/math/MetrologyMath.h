// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <vector>
#include <Eigen/Dense>
#include <TopoDS_Shape.hxx>
#include "core/Units.h"

namespace OpenCMM {

    enum class FeatureKind {
        Plane3D,
        Circle2D,
        Line2D,
        Sphere3D,
        Cylinder3D,
        Slot2D
    };

    struct MeasuredFeature {
        int id = 0;
        std::string name;
        FeatureKind kind = FeatureKind::Circle2D;
        Eigen::Vector3d location = Eigen::Vector3d::Zero();
        Eigen::Vector3d primaryVector = Eigen::Vector3d::UnitZ();
        Eigen::Vector3d secondaryVector = Eigen::Vector3d::UnitX();
        double diameter = 0.0;
        double formError = 0.0;
        double length = 0.0; // Axial height for Cylinder3D, or total length L for Slot2D
    };

    struct SphereFitResult {
        bool success = false;
        Eigen::Vector3d center = Eigen::Vector3d::Zero();
        double radius = 0.0;
        double formError = 0.0;
    };

    struct CylinderFitResult {
        bool success = false;
        Eigen::Vector3d center = Eigen::Vector3d::Zero();
        Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();
        double radius = 0.0;
        double diameter = 0.0;
        double cylindricity = 0.0;
        double rmsError = 0.0;
    };

    struct PlaneFitResult {
        bool success = false;
        Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
        Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
        double flatness = 0.0;
    };

    struct Circle2DFitResult {
        bool success = false;
        Eigen::Vector3d center = Eigen::Vector3d::Zero();
        Eigen::Vector3d planeNormal = Eigen::Vector3d::UnitZ();
        double radius = 0.0;
        double circularity = 0.0;
    };

    struct DmisRecordedHit {
        Eigen::Vector3d surfacePt = Eigen::Vector3d::Zero();
        Eigen::Vector3d normalVec = Eigen::Vector3d::UnitZ();
    };

    struct Slot2DFitResult {
        bool success = false;
        Eigen::Vector3d center = Eigen::Vector3d::Zero();
        Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
        Eigen::Vector3d majorAxis = Eigen::Vector3d::UnitX();
        double rubyRadius = 0.0;
        double spineLength = 0.0;
        double formError = 0.0;
    };

    struct Line2DFitResult {
        bool success = false;
        Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
        Eigen::Vector3d direction = Eigen::Vector3d::UnitX();
        Eigen::Vector3d edgeNormal = Eigen::Vector3d::UnitY();
        double straightness = 0.0;
    };

    struct ProbeCalibrationResult {
        bool success = false;
        double certifiedDiameter = 25.4000;
        double effectiveRadius = 1.5000;
        double formError = 0.0;
        Eigen::Vector3d masterBallCenter = Eigen::Vector3d::Zero();
    };

    struct FeatureRelationResult {
        bool success = false;
        double distance3D = 0.0;
        double distance2D = 0.0;
        double normalDistance = 0.0;
        double angleDegrees = 0.0;
        Eigen::Vector3d deltaXYZ = Eigen::Vector3d::Zero();
        bool hasIntersection = false;
        Eigen::Vector3d intersectionPoint = Eigen::Vector3d::Zero();
    };

    struct Alignment321Result {
        bool success = false;
        Eigen::Matrix4d transformationMatrix = Eigen::Matrix4d::Identity();
    };

    struct DeviationResult {
        bool success = false;
        Eigen::Vector3d measuredPoint = Eigen::Vector3d::Zero();
        Eigen::Vector3d nearestCadPoint = Eigen::Vector3d::Zero();
        Eigen::Vector3d surfaceNormal = Eigen::Vector3d::UnitZ();
        double signedDeviationMm = 0.0;
    };

    struct ProbeStemGeometry {
        double tipRadiusMm = 1.5;
        double stemRadiusMm = 0.0;      // <= 0 disables shank check
        double stemLengthMm = 0.0;      // <= 0 disables shank check
        Eigen::Vector3d stemAxisDir = Eigen::Vector3d::UnitZ();
    };

    struct CollisionCheckResult {
        bool collision = false;
        bool warningProximity = false;
        double minDistanceMm = 1e9;
        std::string message;
    };

    class MetrologyMath {
    public:
        static SphereFitResult fitSphereLeastSquares(
            const std::vector<Eigen::Vector3d>& hits,
            double probeRadiusMm = 0.0,
            ProbeCompMode compMode = ProbeCompMode::External
        );

        static CylinderFitResult fitCylinderLeastSquares(
            const std::vector<Eigen::Vector3d>& hits,
            double probeRadius = 0.0,
            ProbeCompMode compMode = ProbeCompMode::External,
            const Eigen::Vector3d* initialAxisHint = nullptr
        );

        static CollisionCheckResult checkProbeCollision(
            const Eigen::Vector3d& probePosition,
            const ProbeStemGeometry& probeGeom,
            const TopoDS_Shape& cadShape,
            double safetyWarningThresholdMm = 10.0,
            double collisionThresholdMm = 1.5
        );

        static CollisionCheckResult checkProbeCollision(
            const Eigen::Vector3d& probePosition,
            double probeRadiusMm,
            const TopoDS_Shape& cadShape,
            double safetyWarningThresholdMm = 10.0,
            double collisionThresholdMm = 1.5
        );
        static ProbeCalibrationResult calibrateProbeOnMasterBall(
            const std::vector<Eigen::Vector3d>& hits,
            double certifiedBallDiameterMm = 25.4000
        );

        static PlaneFitResult fitPlaneLeastSquares(
            const std::vector<Eigen::Vector3d>& hits,
            double probeRadiusMm = 0.0,
            ProbeCompMode compMode = ProbeCompMode::External,
            const Eigen::Vector3d* approachRefPoint = nullptr
        );

        static Circle2DFitResult fitCircle2DLeastSquares(
            const std::vector<Eigen::Vector3d>& hits,
            const WorkplaneFrame& workplane,
            double probeRadiusMm = 0.0,
            ProbeCompMode compMode = ProbeCompMode::External
        );

        static Line2DFitResult fitLine2DLeastSquares(
            const std::vector<Eigen::Vector3d>& hits,
            const WorkplaneFrame& workplane,
            double probeRadiusMm = 0.0,
            ProbeCompMode compMode = ProbeCompMode::External,
            const Eigen::Vector3d* approachRefPoint = nullptr
        );

        static Slot2DFitResult fitObroundSlot2D(
            const std::vector<Eigen::Vector3d>& hits,
            const Eigen::Vector3d& planeNormal
        );

        static FeatureRelationResult computeFeatureRelation(
            const MeasuredFeature& featA,
            const MeasuredFeature& featB,
            const WorkplaneFrame& workplane
        );

        static Alignment321Result compute321Alignment(
            const MeasuredFeature& levelPlane,
            const MeasuredFeature& rotateFeat,
            const MeasuredFeature& originFeat
        );

        static Eigen::Vector3d transformPoint(
            const Eigen::Vector3d& pt,
            const Eigen::Matrix4d& trsfMatrix
        );

        static DeviationResult computePointToCadDeviation(
            const Eigen::Vector3d& point,
            const TopoDS_Shape& cadShape,
            double probeRadiusMm = 0.0,
            ProbeCompMode compMode = ProbeCompMode::External
        );
    };

} // namespace OpenCMM