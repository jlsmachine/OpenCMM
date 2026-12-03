// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later

#include "core/GdtEvaluator.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>

namespace OpenCMM {

    namespace {
        constexpr double RAD_TO_DEG = 180.0 / 3.14159265358979323846;

        std::string trimUpper(std::string s) {
            auto notSpace = [](unsigned char c) { return !std::isspace(c); };
            s.erase(s.begin(), std::find_if(s.begin(), s.end(), notSpace));
            s.erase(std::find_if(s.rbegin(), s.rend(), notSpace).base(), s.end());
            std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
            return s;
        }
    }

    std::string GdtEvaluator::canonicalizeCalloutType(const std::string& rawType) {
        const std::string t = trimUpper(rawType);
        if (t == "TRUE_POSITION" || t == "POS") return "POSITION";
        if (t == "PERP") return "PERPENDICULARITY";
        if (t == "PARALLEL") return "PARALLELISM";
        if (t == "COAXIALITY" || t == "COAX") return "CONCENTRICITY";
        return t;
    }

    double GdtEvaluator::computeEvaluatedSpanMm(
        const MeasuredFeature& feat,
        const std::vector<DmisRecordedHit>& hits) {

        if ((feat.kind == FeatureKind::Cylinder3D || feat.kind == FeatureKind::Line2D) &&
            hits.size() >= 2 && feat.primaryVector.norm() > 1e-9) {
            const Eigen::Vector3d ax = feat.primaryVector.normalized();
            double minProj = std::numeric_limits<double>::max();
            double maxProj = std::numeric_limits<double>::lowest();
            for (const auto& h : hits) {
                const double p = (h.surfacePt - feat.location).dot(ax);
                minProj = std::min(minProj, p);
                maxProj = std::max(maxProj, p);
            }
            if (maxProj - minProj > 1e-3) return maxProj - minProj;
        }
        if ((feat.kind == FeatureKind::Cylinder3D || feat.kind == FeatureKind::Line2D) && feat.length > 1e-3) {
            return feat.length;
        }
        if (hits.size() >= 2) {
            double maxPairDist = 0.0;
            for (size_t i = 0; i < hits.size(); ++i) {
                for (size_t j = i + 1; j < hits.size(); ++j) {
                    maxPairDist = std::max(maxPairDist, (hits[i].surfacePt - hits[j].surfacePt).norm());
                }
            }
            if (maxPairDist > 1e-3) return maxPairDist;
        }
        return (feat.diameter > 1e-3) ? feat.diameter : 25.0;
    }

    GdtCalloutResult GdtEvaluator::evaluate(const GdtCalloutRequest& req) {
        GdtCalloutResult res;
        res.canonicalType = canonicalizeCalloutType(req.calloutType);
        res.materialCondition = trimUpper(req.materialCondition.empty() ? "RFS" : req.materialCondition);
        res.axesMode = trimUpper(req.axesMode.empty() ? "XY" : req.axesMode);
        res.geometricToleranceMm = std::max(0.0001, req.toleranceMm);
        res.totalAllowedToleranceMm = res.geometricToleranceMm;

        const MeasuredFeature& targetFeat = req.targetFeature;
        const Eigen::Vector3d tgtLocPcs = req.isPartAligned
            ? MetrologyMath::transformPoint(targetFeat.location, req.pcsMatrix)
            : targetFeat.location;
        res.actualPcsMm = tgtLocPcs;

        if (res.canonicalType == "POSITION") {
            const double nomSizeMm = (req.nominalSizeMm > 0.0) ? req.nominalSizeMm : targetFeat.diameter;
            if (targetFeat.diameter > 0.0 && nomSizeMm > 0.0) {
                const double minSize = nomSizeMm - req.sizeMinusTolMm;
                const double maxSize = nomSizeMm + req.sizePlusTolMm;
                const double maxBonusCap = std::max(0.0, req.sizePlusTolMm + req.sizeMinusTolMm);
                res.sizeOutOfTolerance = (targetFeat.diameter < minSize - 1e-7) || (targetFeat.diameter > maxSize + 1e-7);

                if (res.materialCondition == "MMC") {
                    const double rawBonus = req.isInternalBore
                        ? (targetFeat.diameter - minSize)
                        : (maxSize - targetFeat.diameter);
                    res.bonusToleranceMm = std::clamp(rawBonus, 0.0, maxBonusCap);
                }
                else if (res.materialCondition == "LMC") {
                    const double rawBonus = req.isInternalBore
                        ? (maxSize - targetFeat.diameter)
                        : (targetFeat.diameter - minSize);
                    res.bonusToleranceMm = std::clamp(rawBonus, 0.0, maxBonusCap);
                }
            }

            res.totalAllowedToleranceMm = res.geometricToleranceMm + res.bonusToleranceMm;

            const double bx = req.hasBasicX ? req.basicX : tgtLocPcs.x();
            const double by = req.hasBasicY ? req.basicY : tgtLocPcs.y();
            const double bz = req.hasBasicZ ? req.basicZ : tgtLocPcs.z();
            res.basicPcsMm = Eigen::Vector3d(bx, by, bz);

            const double dX = (res.axesMode.find('X') != std::string::npos) ? (tgtLocPcs.x() - bx) : 0.0;
            const double dY = (res.axesMode.find('Y') != std::string::npos) ? (tgtLocPcs.y() - by) : 0.0;
            const double dZ = (res.axesMode.find('Z') != std::string::npos) ? (tgtLocPcs.z() - bz) : 0.0;
            res.deltaMm = Eigen::Vector3d(dX, dY, dZ);
            res.radialOffsetMm = res.deltaMm.norm();
            res.actualErrorMm = 2.0 * res.radialOffsetMm;
        }
        else if (res.canonicalType == "PERPENDICULARITY") {
            if (!req.hasDatumFeature) {
                res.errorMessage = "Perpendicularity requires a valid datumFeatureId.";
                return res;
            }
            const MeasuredFeature& datumFeat = req.datumFeature;
            if (targetFeat.kind == FeatureKind::Sphere3D || datumFeat.kind == FeatureKind::Sphere3D ||
                targetFeat.primaryVector.norm() <= 1e-9 || datumFeat.primaryVector.norm() <= 1e-9) {
                res.errorMessage = "Perpendicularity requires oriented features (planes, cylinders, circles, slots, or lines).";
                return res;
            }

            const Eigen::Vector3d datVec = datumFeat.primaryVector.normalized();
            const Eigen::Vector3d tgtVec = targetFeat.primaryVector.normalized();
            const double dotVal = std::clamp(std::abs(tgtVec.dot(datVec)), 0.0, 1.0);

            const bool targetIsPlane = (targetFeat.kind == FeatureKind::Plane3D);
            const bool datumIsPlane = (datumFeat.kind == FeatureKind::Plane3D);
            const double angleErrRad = (targetIsPlane == datumIsPlane)
                ? std::asin(dotVal)
                : std::acos(dotVal);

            const double spanMm = computeEvaluatedSpanMm(targetFeat, req.targetHits);
            if (targetIsPlane && datumIsPlane && req.targetHits.size() >= 3) {
                Eigen::Vector3d idealNorm = tgtVec - (tgtVec.dot(datVec)) * datVec;
                if (idealNorm.norm() > 1e-6) {
                    idealNorm.normalize();
                    double minProj = std::numeric_limits<double>::max();
                    double maxProj = std::numeric_limits<double>::lowest();
                    for (const auto& h : req.targetHits) {
                        const double p = (h.surfacePt - targetFeat.location).dot(idealNorm);
                        minProj = std::min(minProj, p);
                        maxProj = std::max(maxProj, p);
                    }
                    res.actualErrorMm = maxProj - minProj;
                }
                else {
                    res.actualErrorMm = spanMm * std::sin(angleErrRad);
                }
            }
            else {
                res.actualErrorMm = spanMm * std::sin(angleErrRad);
            }

            res.hasAngularError = true;
            res.angularErrorDeg = angleErrRad * RAD_TO_DEG;
            res.evaluatedSpanMm = spanMm;
        }
        else if (res.canonicalType == "PARALLELISM") {
            if (!req.hasDatumFeature) {
                res.errorMessage = "Parallelism requires a valid datumFeatureId.";
                return res;
            }
            const MeasuredFeature& datumFeat = req.datumFeature;
            if (targetFeat.kind == FeatureKind::Sphere3D || datumFeat.kind == FeatureKind::Sphere3D ||
                targetFeat.primaryVector.norm() <= 1e-9 || datumFeat.primaryVector.norm() <= 1e-9) {
                res.errorMessage = "Parallelism requires oriented features (planes, cylinders, circles, slots, or lines).";
                return res;
            }

            const Eigen::Vector3d datVec = datumFeat.primaryVector.normalized();
            const Eigen::Vector3d tgtVec = targetFeat.primaryVector.normalized();
            const double dotVal = std::clamp(std::abs(tgtVec.dot(datVec)), 0.0, 1.0);
            const bool targetIsPlane = (targetFeat.kind == FeatureKind::Plane3D);
            const bool datumIsPlane = (datumFeat.kind == FeatureKind::Plane3D);
            const double angleErrRad = (targetIsPlane == datumIsPlane)
                ? std::acos(dotVal)
                : std::asin(dotVal);

            const double spanMm = computeEvaluatedSpanMm(targetFeat, req.targetHits);
            if (targetIsPlane && datumIsPlane && req.targetHits.size() >= 3) {
                double minProj = std::numeric_limits<double>::max();
                double maxProj = std::numeric_limits<double>::lowest();
                for (const auto& h : req.targetHits) {
                    const double p = (h.surfacePt - targetFeat.location).dot(datVec);
                    minProj = std::min(minProj, p);
                    maxProj = std::max(maxProj, p);
                }
                res.actualErrorMm = maxProj - minProj;
            }
            else {
                res.actualErrorMm = spanMm * std::sin(angleErrRad);
            }

            res.hasAngularError = true;
            res.angularErrorDeg = angleErrRad * RAD_TO_DEG;
            res.evaluatedSpanMm = spanMm;
        }
        else if (res.canonicalType == "CONCENTRICITY") {
            if (!req.hasDatumFeature) {
                res.errorMessage = "Concentricity requires a valid datumFeatureId.";
                return res;
            }
            const MeasuredFeature& datumFeat = req.datumFeature;
            double maxRadialMm = 0.0;
            if (datumFeat.kind == FeatureKind::Sphere3D || datumFeat.primaryVector.norm() <= 1e-9) {
                maxRadialMm = (targetFeat.location - datumFeat.location).norm();
            }
            else {
                const Eigen::Vector3d datAxis = datumFeat.primaryVector.normalized();
                auto radialDistToDatumAxis = [&](const Eigen::Vector3d& pt) -> double {
                    const Eigen::Vector3d diff = pt - datumFeat.location;
                    return (diff - (diff.dot(datAxis)) * datAxis).norm();
                };

                maxRadialMm = radialDistToDatumAxis(targetFeat.location);

                // For 3D cylinders, evaluate coaxiality at both ends of the axis to capture tilt
                if (targetFeat.kind == FeatureKind::Cylinder3D && targetFeat.primaryVector.norm() > 1e-9) {
                    const Eigen::Vector3d tgtAxis = targetFeat.primaryVector.normalized();
                    const double halfLen = 0.5 * computeEvaluatedSpanMm(targetFeat, req.targetHits);
                    const double rEnd1 = radialDistToDatumAxis(targetFeat.location - halfLen * tgtAxis);
                    const double rEnd2 = radialDistToDatumAxis(targetFeat.location + halfLen * tgtAxis);
                    maxRadialMm = std::max({ maxRadialMm, rEnd1, rEnd2 });
                }
            }
            res.actualErrorMm = 2.0 * maxRadialMm;
            res.hasRadialEccentricity = true;
            res.radialEccentricityMm = maxRadialMm;
        }
        else {
            res.errorMessage = "Unsupported calloutType: " + res.canonicalType;
            return res;
        }

        res.passed = (res.actualErrorMm <= res.totalAllowedToleranceMm + 1e-7) && !res.sizeOutOfTolerance;
        res.success = true;
        return res;
    }

} // namespace OpenCMM
