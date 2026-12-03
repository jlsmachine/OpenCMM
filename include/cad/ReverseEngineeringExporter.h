// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "core/Units.h"
#include "math/MetrologyMath.h"
#include <Eigen/Dense>
#include <QJsonObject>
#include <QString>
#include <map>
#include <vector>

namespace OpenCMM {

    struct ReverseEngineeringInput {
        QString mode = "PRISMATIC_SOLID"; // PRISMATIC_SOLID, PRIMITIVES_COMPOUND, DXF_2D_PROFILE
        QString filePath;
        double thicknessMm = 15.0;
        double edgeMarginMm = 10.0;
        bool usePcsCoordinates = false;
        bool isPartAligned = false;
        Eigen::Matrix4d pcsMatrix = Eigen::Matrix4d::Identity();
        UnitSystem unitSystem = UnitSystem::Millimeters;

        std::vector<MeasuredFeature> solvedFeatures;
        std::map<int, std::vector<DmisRecordedHit>> featureDmisHits;
        std::vector<Eigen::Vector3d> recordedHits;
    };

    struct ReverseEngineeringResult {
        bool success = false;
        QString error;
        QString mode;
        QString outputFilePath;
        int circlesExported = 0;
        int linesExported = 0;
        int pointsExported = 0;
        int primitivesBuilt = 0;
        int holesCut = 0;
        QJsonObject toJson() const;
    };

    class ReverseEngineeringExporter {
    public:
        static ReverseEngineeringResult exportPart(const ReverseEngineeringInput& input);
    };

} // namespace OpenCMM
