// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "math/MetrologyMath.h"
#include <Eigen/Dense>
#include <string>
#include <vector>

namespace OpenCMM {

    struct GdtCalloutRequest {
        std::string calloutType = "POSITION"; // POSITION, PERPENDICULARITY, PARALLELISM, CONCENTRICITY
        MeasuredFeature targetFeature;
        bool hasDatumFeature = false;
        MeasuredFeature datumFeature;
        std::vector<DmisRecordedHit> targetHits;

        double toleranceMm = 0.05;
        std::string materialCondition = "RFS"; // RFS, MMC, LMC
        std::string axesMode = "XY";           // XY, YZ, ZX, XYZ
        bool isInternalBore = true;

        double nominalSizeMm = 0.0;
        double sizePlusTolMm = 0.025;
        double sizeMinusTolMm = 0.025;

        bool hasBasicX = false;
        bool hasBasicY = false;
        bool hasBasicZ = false;
        double basicX = 0.0;
        double basicY = 0.0;
        double basicZ = 0.0;

        bool isPartAligned = false;
        Eigen::Matrix4d pcsMatrix = Eigen::Matrix4d::Identity();
    };

    struct GdtCalloutResult {
        bool success = false;
        std::string errorMessage;
        std::string canonicalType;     // POSITION, PERPENDICULARITY, PARALLELISM, CONCENTRICITY
        std::string materialCondition; // RFS, MMC, LMC
        std::string axesMode;

        double actualErrorMm = 0.0;
        double geometricToleranceMm = 0.0;
        double bonusToleranceMm = 0.0;
        double totalAllowedToleranceMm = 0.0;
        bool sizeOutOfTolerance = false;
        bool passed = false;

        // Position details
        Eigen::Vector3d basicPcsMm = Eigen::Vector3d::Zero();
        Eigen::Vector3d actualPcsMm = Eigen::Vector3d::Zero();
        Eigen::Vector3d deltaMm = Eigen::Vector3d::Zero();
        double radialOffsetMm = 0.0;

        // Orientation details
        bool hasAngularError = false;
        double angularErrorDeg = 0.0;
        double evaluatedSpanMm = 0.0;

        // Concentricity details
        bool hasRadialEccentricity = false;
        double radialEccentricityMm = 0.0;
    };

    class GdtEvaluator {
    public:
        static std::string canonicalizeCalloutType(const std::string& rawType);
        static double computeEvaluatedSpanMm(
            const MeasuredFeature& feat,
            const std::vector<DmisRecordedHit>& hits
        );
        static GdtCalloutResult evaluate(const GdtCalloutRequest& req);
    };

} // namespace OpenCMM
