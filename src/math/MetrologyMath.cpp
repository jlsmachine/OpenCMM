// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later
#include "math/MetrologyMath.h"

#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Pnt.hxx>
// Add these includes at the top of src/math/MetrologyMath.cpp:
#include <BRepGProp_Face.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <gp_Vec.hxx>

#include <Eigen/SVD>
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRep_Builder.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>

namespace OpenCMM {

    namespace {
        constexpr double RAD_TO_DEG = 180.0 / 3.14159265358979323846;
    }

    WorkplaneFrame WorkplaneFrame::fromStandard(StandardWorkplane wp) {
        WorkplaneFrame frame;
        frame.origin = Eigen::Vector3d::Zero();
        switch (wp) {
        case StandardWorkplane::YZ_PlusX:
            frame.uAxis = Eigen::Vector3d::UnitY();
            frame.vAxis = Eigen::Vector3d::UnitZ();
            frame.wAxis = Eigen::Vector3d::UnitX();
            break;
        case StandardWorkplane::ZX_PlusY:
            frame.uAxis = Eigen::Vector3d::UnitZ();
            frame.vAxis = Eigen::Vector3d::UnitX();
            frame.wAxis = Eigen::Vector3d::UnitY();
            break;
        case StandardWorkplane::XY_PlusZ:
        case StandardWorkplane::CustomPlane:
        default:
            frame.uAxis = Eigen::Vector3d::UnitX();
            frame.vAxis = Eigen::Vector3d::UnitY();
            frame.wAxis = Eigen::Vector3d::UnitZ();
            break;
        }
        return frame;
    }

    WorkplaneFrame WorkplaneFrame::fromPlane(const Eigen::Vector3d& centroid, const Eigen::Vector3d& normal) {
        WorkplaneFrame frame;
        frame.origin = centroid;
        frame.wAxis = normal.normalized();

        Eigen::Vector3d ref = (std::abs(frame.wAxis.z()) < 0.9)
            ? Eigen::Vector3d::UnitZ()
            : Eigen::Vector3d::UnitX();

        frame.uAxis = ref.cross(frame.wAxis).normalized();
        frame.vAxis = frame.wAxis.cross(frame.uAxis).normalized();
        return frame;
    }

    SphereFitResult MetrologyMath::fitSphereLeastSquares(
        const std::vector<Eigen::Vector3d>& hits,
        double probeRadiusMm,
        ProbeCompMode compMode) {

        SphereFitResult res;
        const size_t n = hits.size();
        if (n < 4) return res;

        Eigen::MatrixXd A(n, 4);
        Eigen::VectorXd b(n);

        for (size_t i = 0; i < n; ++i) {
            const auto& p = hits[i];
            A(i, 0) = 2.0 * p.x();
            A(i, 1) = 2.0 * p.y();
            A(i, 2) = 2.0 * p.z();
            A(i, 3) = 1.0;
            b(i) = p.squaredNorm();
        }

        Eigen::Vector4d x = A.colPivHouseholderQr().solve(b);
        Eigen::Vector3d center(x(0), x(1), x(2));
        double rSquared = x(3) + center.squaredNorm();
        if (rSquared <= 1e-9) return res;

        double rawRadius = std::sqrt(rSquared);

        // Gauss-Newton algebraic refinement
        for (int iter = 0; iter < 15; ++iter) {
            Eigen::MatrixXd J(n, 4);
            Eigen::VectorXd r(n);
            for (size_t i = 0; i < n; ++i) {
                Eigen::Vector3d diff = hits[i] - center;
                double dist = diff.norm();
                if (dist < 1e-9) return res;
                r(i) = dist - rawRadius;
                J(i, 0) = -diff.x() / dist;
                J(i, 1) = -diff.y() / dist;
                J(i, 2) = -diff.z() / dist;
                J(i, 3) = -1.0;
            }
            Eigen::Vector4d delta = J.colPivHouseholderQr().solve(-r);
            center += delta.head<3>();
            rawRadius += delta(3);
            if (delta.norm() < 1e-9) break;
        }

        double minR = std::numeric_limits<double>::max();
        double maxR = std::numeric_limits<double>::lowest();
        for (const auto& p : hits) {
            double d = (p - center).norm();
            minR = std::min(minR, d);
            maxR = std::max(maxR, d);
        }

        double finalRadius = rawRadius;
        if (compMode == ProbeCompMode::External) {
            finalRadius = rawRadius - probeRadiusMm;
        }
        else if (compMode == ProbeCompMode::Internal) {
            finalRadius = rawRadius + probeRadiusMm;
        }

        if (finalRadius <= 0.0) return res;

        res.center = center;
        res.radius = finalRadius;
        res.formError = maxR - minR;
        res.success = true;
        return res;
    }

    ProbeCalibrationResult MetrologyMath::calibrateProbeOnMasterBall(
        const std::vector<Eigen::Vector3d>& hits,
        double certifiedBallDiameterMm) {

        ProbeCalibrationResult cal;
        if (hits.size() < 5 || certifiedBallDiameterMm <= 0.0) return cal;

        SphereFitResult centerPathSphere = fitSphereLeastSquares(hits, 0.0, ProbeCompMode::Uncompensated);
        if (!centerPathSphere.success) return cal;

        const double certifiedRadius = 0.5 * certifiedBallDiameterMm;
        const double effRadius = centerPathSphere.radius - certifiedRadius;
        if (effRadius <= 0.05) return cal;

        cal.certifiedDiameter = certifiedBallDiameterMm;
        cal.effectiveRadius = effRadius;
        cal.formError = centerPathSphere.formError;
        cal.masterBallCenter = centerPathSphere.center;
        cal.success = true;
        return cal;
    }

    PlaneFitResult MetrologyMath::fitPlaneLeastSquares(
        const std::vector<Eigen::Vector3d>& hits,
        double probeRadiusMm,
        ProbeCompMode compMode,
        const Eigen::Vector3d* approachRefPoint) {

        PlaneFitResult res;
        const size_t n = hits.size();
        if (n < 3) return res;

        Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
        for (const auto& p : hits) centroid += p;
        centroid /= static_cast<double>(n);

        Eigen::MatrixXd centered(n, 3);
        for (size_t i = 0; i < n; ++i) {
            centered.row(i) = (hits[i] - centroid).transpose();
        }

        Eigen::JacobiSVD<Eigen::MatrixXd> svd(centered, Eigen::ComputeThinV);
        if (svd.singularValues()(1) < 1e-7) return res;

        Eigen::Vector3d normal = svd.matrixV().col(2).normalized();

        if (approachRefPoint) {
            Eigen::Vector3d toRef = *approachRefPoint - centroid;
            if (toRef.norm() > 1e-3 && normal.dot(toRef) < 0.0) {
                normal = -normal;
            }
        }
        else if (normal.z() < 0.0) {
            normal = -normal;
        }

        double minDist = std::numeric_limits<double>::max();
        double maxDist = std::numeric_limits<double>::lowest();
        for (const auto& p : hits) {
            double d = (p - centroid).dot(normal);
            minDist = std::min(minDist, d);
            maxDist = std::max(maxDist, d);
        }

        if (compMode == ProbeCompMode::External) {
            centroid -= normal * probeRadiusMm;
        }
        else if (compMode == ProbeCompMode::Internal) {
            centroid += normal * probeRadiusMm;
        }

        res.centroid = centroid;
        res.normal = normal;
        res.flatness = maxDist - minDist;
        res.success = true;
        return res;
    }

    Circle2DFitResult MetrologyMath::fitCircle2DLeastSquares(
        const std::vector<Eigen::Vector3d>& hits,
        const WorkplaneFrame& workplane,
        double probeRadiusMm,
        ProbeCompMode compMode) {

        Circle2DFitResult res;
        const size_t n = hits.size();
        if (n < 3) return res;

        Eigen::MatrixXd A(n, 3);
        Eigen::VectorXd b(n);
        double wSum = 0.0;

        std::vector<Eigen::Vector2d> pts2D(n);
        for (size_t i = 0; i < n; ++i) {
            Eigen::Vector3d rel = hits[i] - workplane.origin;
            double u = rel.dot(workplane.uAxis);
            double v = rel.dot(workplane.vAxis);
            wSum += rel.dot(workplane.wAxis);
            pts2D[i] = Eigen::Vector2d(u, v);

            A(i, 0) = 2.0 * u;
            A(i, 1) = 2.0 * v;
            A(i, 2) = 1.0;
            b(i) = u * u + v * v;
        }

        Eigen::Vector3d x = A.colPivHouseholderQr().solve(b);
        Eigen::Vector2d c2d(x(0), x(1));
        double rSq = x(2) + c2d.squaredNorm();
        if (rSq <= 1e-9) return res;

        double rawRadius = std::sqrt(rSq);

        for (int iter = 0; iter < 15; ++iter) {
            Eigen::MatrixXd J(n, 3);
            Eigen::VectorXd r(n);
            for (size_t i = 0; i < n; ++i) {
                Eigen::Vector2d diff = pts2D[i] - c2d;
                double dist = diff.norm();
                if (dist < 1e-9) return res;
                r(i) = dist - rawRadius;
                J(i, 0) = -diff.x() / dist;
                J(i, 1) = -diff.y() / dist;
                J(i, 2) = -1.0;
            }
            Eigen::Vector3d delta = J.colPivHouseholderQr().solve(-r);
            c2d += delta.head<2>();
            rawRadius += delta(2);
            if (delta.norm() < 1e-9) break;
        }

        double minR = std::numeric_limits<double>::max();
        double maxR = std::numeric_limits<double>::lowest();
        for (const auto& p : pts2D) {
            double d = (p - c2d).norm();
            minR = std::min(minR, d);
            maxR = std::max(maxR, d);
        }

        double finalRadius = rawRadius;
        if (compMode == ProbeCompMode::External) {
            finalRadius = rawRadius - probeRadiusMm;
        }
        else if (compMode == ProbeCompMode::Internal) {
            finalRadius = rawRadius + probeRadiusMm;
        }
        if (finalRadius <= 0.0) return res;

        double wMean = wSum / static_cast<double>(n);
        res.center = workplane.origin
            + c2d.x() * workplane.uAxis
            + c2d.y() * workplane.vAxis
            + wMean * workplane.wAxis;
        res.planeNormal = workplane.wAxis;
        res.radius = finalRadius;
        res.circularity = maxR - minR;
        res.success = true;
        return res;
    }

    Line2DFitResult MetrologyMath::fitLine2DLeastSquares(
        const std::vector<Eigen::Vector3d>& hits,
        const WorkplaneFrame& workplane,
        double probeRadiusMm,
        ProbeCompMode compMode,
        const Eigen::Vector3d* approachRefPoint) {

        Line2DFitResult res;
        const size_t n = hits.size();
        if (n < 2) return res;

        std::vector<Eigen::Vector2d> pts2D(n);
        Eigen::Vector2d mean2D = Eigen::Vector2d::Zero();
        double wSum = 0.0;

        for (size_t i = 0; i < n; ++i) {
            Eigen::Vector3d rel = hits[i] - workplane.origin;
            pts2D[i] = Eigen::Vector2d(rel.dot(workplane.uAxis), rel.dot(workplane.vAxis));
            mean2D += pts2D[i];
            wSum += rel.dot(workplane.wAxis);
        }
        mean2D /= static_cast<double>(n);
        double wMean = wSum / static_cast<double>(n);

        Eigen::MatrixXd centered(n, 2);
        for (size_t i = 0; i < n; ++i) {
            centered.row(i) = (pts2D[i] - mean2D).transpose();
        }

        Eigen::JacobiSVD<Eigen::MatrixXd> svd(centered, Eigen::ComputeThinV);
        if (svd.singularValues()(0) < 1e-7) return res;

        Eigen::Vector2d dir2D = svd.matrixV().col(0).normalized();
        Eigen::Vector2d firstToLast = pts2D.back() - pts2D.front();
        if (firstToLast.dot(dir2D) < 0.0) {
            dir2D = -dir2D;
        }

        Eigen::Vector2d norm2D(-dir2D.y(), dir2D.x());
        if (approachRefPoint) {
            Eigen::Vector3d relRef = *approachRefPoint - workplane.origin;
            Eigen::Vector2d ref2D(relRef.dot(workplane.uAxis), relRef.dot(workplane.vAxis));
            if ((ref2D - mean2D).dot(norm2D) < 0.0) {
                norm2D = -norm2D;
            }
        }

        double minD = std::numeric_limits<double>::max();
        double maxD = std::numeric_limits<double>::lowest();
        for (const auto& p : pts2D) {
            double d = (p - mean2D).dot(norm2D);
            minD = std::min(minD, d);
            maxD = std::max(maxD, d);
        }

        if (compMode == ProbeCompMode::External) {
            mean2D -= norm2D * probeRadiusMm;
        }
        else if (compMode == ProbeCompMode::Internal) {
            mean2D += norm2D * probeRadiusMm;
        }

        res.centroid = workplane.origin
            + mean2D.x() * workplane.uAxis
            + mean2D.y() * workplane.vAxis
            + wMean * workplane.wAxis;
        res.direction = (dir2D.x() * workplane.uAxis + dir2D.y() * workplane.vAxis).normalized();
        res.edgeNormal = (norm2D.x() * workplane.uAxis + norm2D.y() * workplane.vAxis).normalized();
        res.straightness = maxD - minD;
        res.success = true;
        return res;
    }

    Slot2DFitResult MetrologyMath::fitObroundSlot2D(
        const std::vector<Eigen::Vector3d>& pts,
        const Eigen::Vector3d& planeNormal) {

        Slot2DFitResult res;
        if (pts.size() < 5 || !planeNormal.allFinite() || planeNormal.norm() < 1e-9) return res;

        Eigen::Vector3d n = planeNormal.normalized();
        const Eigen::Vector3d ref = (std::abs(n.x()) < 0.85)
            ? Eigen::Vector3d(1.0, 0.0, 0.0)
            : Eigen::Vector3d(0.0, 1.0, 0.0);
        Eigen::Vector3d uAx = n.cross(ref).normalized();
        Eigen::Vector3d vAx = n.cross(uAx).normalized();

        Eigen::Vector3d mean3D = Eigen::Vector3d::Zero();
        for (const auto& p : pts) {
            if (!p.allFinite()) return res;
            mean3D += p;
        }
        mean3D /= static_cast<double>(pts.size());
        const double meanW = mean3D.dot(n);

        std::vector<Eigen::Vector2d> uv(pts.size());
        Eigen::Vector2d mean2D = Eigen::Vector2d::Zero();
        for (size_t i = 0; i < pts.size(); ++i) {
            uv[i] = Eigen::Vector2d(pts[i].dot(uAx), pts[i].dot(vAx));
            mean2D += uv[i];
        }
        mean2D /= static_cast<double>(pts.size());

        Eigen::Matrix2d cov2 = Eigen::Matrix2d::Zero();
        for (const auto& q : uv) {
            const Eigen::Vector2d d = q - mean2D;
            cov2 += d * d.transpose();
        }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig2(cov2);
        if (eig2.info() != Eigen::Success) return res;
        Eigen::Vector2d dir2 = eig2.eigenvectors().col(1).normalized();
        double theta = std::atan2(dir2.y(), dir2.x());

        auto evalSlotCost = [&](double cx, double cy, double ang, double spineS, double& outMeanR, double& outForm) -> double {
            const double c = std::cos(ang);
            const double s = std::sin(ang);
            const double halfS = 0.5 * std::max(0.0, spineS);

            std::vector<double> dists(uv.size());
            double sumR = 0.0;
            for (size_t i = 0; i < uv.size(); ++i) {
                const double dx = uv[i].x() - cx;
                const double dy = uv[i].y() - cy;
                const double para = dx * c + dy * s;
                const double perp = -dx * s + dy * c;
                const double excessPara = std::max(0.0, std::abs(para) - halfS);
                const double d = std::sqrt(excessPara * excessPara + perp * perp);
                dists[i] = d;
                sumR += d;
            }
            outMeanR = sumR / static_cast<double>(uv.size());
            double sse = 0.0;
            double minD = std::numeric_limits<double>::max();
            double maxD = std::numeric_limits<double>::lowest();
            for (double d : dists) {
                const double e = d - outMeanR;
                sse += e * e;
                minD = std::min(minD, d);
                maxD = std::max(maxD, d);
            }
            outForm = std::max(0.0, maxD - minD);
            return sse;
        };

        double bestCx = mean2D.x();
        double bestCy = mean2D.y();
        double bestTheta = theta;
        double bestSpine = 0.0;
        double bestR = 0.0;
        double bestForm = 0.0;
        double bestCost = std::numeric_limits<double>::max();

        // Seed from both PCA axes (theta and theta + pi/2) to avoid 90-degree local minima
        const double seedAngles[2] = { theta, theta + 1.5707963267948966 };
        for (double seedAng : seedAngles) {
            double minPara = std::numeric_limits<double>::max();
            double maxPara = std::numeric_limits<double>::lowest();
            double minPerp = std::numeric_limits<double>::max();
            double maxPerp = std::numeric_limits<double>::lowest();
            const double c0 = std::cos(seedAng);
            const double s0 = std::sin(seedAng);
            for (const auto& q : uv) {
                const Eigen::Vector2d d = q - mean2D;
                const double para = d.x() * c0 + d.y() * s0;
                const double perp = -d.x() * s0 + d.y() * c0;
                minPara = std::min(minPara, para);
                maxPara = std::max(maxPara, para);
                minPerp = std::min(minPerp, perp);
                maxPerp = std::max(maxPerp, perp);
            }

            double cx = mean2D.x() + 0.5 * (minPara + maxPara) * c0 - 0.5 * (minPerp + maxPerp) * s0;
            double cy = mean2D.y() + 0.5 * (minPara + maxPara) * s0 + 0.5 * (minPerp + maxPerp) * c0;
            double ang = seedAng;
            const double span = std::max({ 1.0, maxPara - minPara, maxPerp - minPerp });
            double spine = std::max(0.0, (maxPara - minPara) - (maxPerp - minPerp));
            double rCur = 0.5 * (maxPerp - minPerp);
            double fCur = 0.0;
            double costCur = evalSlotCost(cx, cy, ang, spine, rCur, fCur);

            double stepPos = std::max(0.25, 0.05 * span);
            double stepAng = 0.08;
            double stepSpine = std::max(0.25, 0.08 * span);

            for (int iter = 0; iter < 120; ++iter) {
                bool improved = false;
                const double deltas[8][4] = {
                    { stepPos, 0, 0, 0 }, { -stepPos, 0, 0, 0 },
                    { 0, stepPos, 0, 0 }, { 0, -stepPos, 0, 0 },
                    { 0, 0, stepAng, 0 }, { 0, 0, -stepAng, 0 },
                    { 0, 0, 0, stepSpine }, { 0, 0, 0, -stepSpine }
                };

                for (const auto& dl : deltas) {
                    const double trialSpine = std::max(0.0, spine + dl[3]);
                    double rVal = 0.0, fVal = 0.0;
                    const double cVal = evalSlotCost(cx + dl[0], cy + dl[1], ang + dl[2], trialSpine, rVal, fVal);
                    if (cVal < costCur - 1e-12) {
                        costCur = cVal;
                        cx += dl[0];
                        cy += dl[1];
                        ang += dl[2];
                        spine = trialSpine;
                        rCur = rVal;
                        fCur = fVal;
                        improved = true;
                    }
                }

                if (!improved) {
                    stepPos *= 0.5;
                    stepAng *= 0.5;
                    stepSpine *= 0.5;
                    if (stepPos < 1e-5 && stepAng < 1e-6 && stepSpine < 1e-5) break;
                }
            }

            if (costCur < bestCost && rCur > 1e-4) {
                bestCost = costCur;
                bestCx = cx;
                bestCy = cy;
                bestTheta = ang;
                bestSpine = spine;
                bestR = rCur;
                bestForm = fCur;
            }
        }

        res.success = (bestR > 1e-4);
        res.normal = n;
        res.center = bestCx * uAx + bestCy * vAx + meanW * n;
        res.majorAxis = (std::cos(bestTheta) * uAx + std::sin(bestTheta) * vAx).normalized();
        if (res.majorAxis.x() < -1e-4 || (std::abs(res.majorAxis.x()) <= 1e-4 && res.majorAxis.y() < 0.0)) {
            res.majorAxis = -res.majorAxis;
        }
        res.rubyRadius = bestR;
        res.spineLength = bestSpine;
        res.formError = bestForm;
        return res;
    }

    FeatureRelationResult MetrologyMath::computeFeatureRelation(
        const MeasuredFeature& featA,
        const MeasuredFeature& featB,
        const WorkplaneFrame& workplane) {

        FeatureRelationResult rel;
        rel.deltaXYZ = featB.location - featA.location;
        rel.distance3D = rel.deltaXYZ.norm();

        double du = rel.deltaXYZ.dot(workplane.uAxis);
        double dv = rel.deltaXYZ.dot(workplane.vAxis);
        rel.distance2D = std::hypot(du, dv);

        if (featA.kind == FeatureKind::Plane3D) {
            rel.normalDistance = std::abs(rel.deltaXYZ.dot(featA.primaryVector.normalized()));
        }
        else if (featA.kind == FeatureKind::Line2D) {
            rel.normalDistance = std::abs(rel.deltaXYZ.dot(featA.secondaryVector.normalized()));
        }
        else {
            rel.normalDistance = rel.distance2D;
        }

        double dotVal = std::clamp(
            featA.primaryVector.normalized().dot(featB.primaryVector.normalized()),
            -1.0, 1.0
        );
        rel.angleDegrees = std::acos(std::abs(dotVal)) * RAD_TO_DEG;

        if (featA.kind == FeatureKind::Line2D && featB.kind == FeatureKind::Line2D) {
            Eigen::Vector2d pA(
                (featA.location - workplane.origin).dot(workplane.uAxis),
                (featA.location - workplane.origin).dot(workplane.vAxis)
            );
            Eigen::Vector2d dA(
                featA.primaryVector.dot(workplane.uAxis),
                featA.primaryVector.dot(workplane.vAxis)
            );
            Eigen::Vector2d pB(
                (featB.location - workplane.origin).dot(workplane.uAxis),
                (featB.location - workplane.origin).dot(workplane.vAxis)
            );
            Eigen::Vector2d dB(
                featB.primaryVector.dot(workplane.uAxis),
                featB.primaryVector.dot(workplane.vAxis)
            );

            double det = dA.x() * (-dB.y()) - dA.y() * (-dB.x());
            if (std::abs(det) > 1e-6) {
                Eigen::Vector2d rhs = pB - pA;
                double t = (rhs.x() * (-dB.y()) - rhs.y() * (-dB.x())) / det;
                Eigen::Vector2d inter2D = pA + t * dA;
                double wAvg = 0.5 * (
                    (featA.location - workplane.origin).dot(workplane.wAxis) +
                    (featB.location - workplane.origin).dot(workplane.wAxis)
                    );
                rel.hasIntersection = true;
                rel.intersectionPoint = workplane.origin
                    + inter2D.x() * workplane.uAxis
                    + inter2D.y() * workplane.vAxis
                    + wAvg * workplane.wAxis;
            }
        }

        rel.success = true;
        return rel;
    }

    Alignment321Result MetrologyMath::compute321Alignment(
        const MeasuredFeature& levelPlane,
        const MeasuredFeature& rotateFeat,
        const MeasuredFeature& originFeat) {

        Alignment321Result res;
        if (levelPlane.kind != FeatureKind::Plane3D) {
            return res;
        }

        Eigen::Vector3d zAxis = levelPlane.primaryVector.normalized();
        Eigen::Vector3d rawX = Eigen::Vector3d::UnitX();

        if (rotateFeat.kind == FeatureKind::Line2D) {
            rawX = rotateFeat.primaryVector;
        }
        else if (rotateFeat.kind == FeatureKind::Plane3D) {
            // Secondary Datum is a side plane (e.g., front or side wall):
            // The intersection line of Primary Plane (Z) and Secondary Plane runs along zAxis.cross(nB)
            Eigen::Vector3d nB = rotateFeat.primaryVector.normalized();
            Eigen::Vector3d edgeDir = nB.cross(zAxis);
            if (edgeDir.norm() > 1e-4) {
                // Keep +X pointing in the positive world X/Y hemisphere by default
                if (edgeDir.x() < -1e-4 || (std::abs(edgeDir.x()) <= 1e-4 && edgeDir.y() < 0.0)) {
                    edgeDir = -edgeDir;
                }
                rawX = edgeDir;
            }
        }
        else {
            Eigen::Vector3d diff = rotateFeat.location - originFeat.location;
            if (diff.norm() > 1e-4) {
                rawX = diff;
            }
        }

        // Project rawX onto the primary plane
        rawX = rawX - (rawX.dot(zAxis)) * zAxis;
        if (rawX.norm() < 1e-6) {
            return res;
        }
        Eigen::Vector3d xAxis = rawX.normalized();
        Eigen::Vector3d yAxis = zAxis.cross(xAxis).normalized();

        // Compute true 3-2-1 datum origin:
        // Start from originFeat.location, project Z onto Primary Datum Plane (levelPlane),
        // and if rotateFeat/originFeat are Planes, intersect the three datum planes!
        Eigen::Vector3d origin = originFeat.location;
        if (rotateFeat.kind == FeatureKind::Plane3D && originFeat.kind == FeatureKind::Plane3D) {
            // Solve 3-plane intersection:
            // nA . P = nA . pA
            // nB . P = nB . pB
            // nC . P = nC . pC
            Eigen::Matrix3d M;
            M.row(0) = zAxis.transpose();
            M.row(1) = rotateFeat.primaryVector.normalized().transpose();
            M.row(2) = originFeat.primaryVector.normalized().transpose();
            if (std::abs(M.determinant()) > 1e-5) {
                Eigen::Vector3d rhs(
                    zAxis.dot(levelPlane.location),
                    M.row(1).dot(rotateFeat.location),
                    M.row(2).dot(originFeat.location)
                );
                origin = M.colPivHouseholderQr().solve(rhs);
            }
            else {
                origin = origin - ((origin - levelPlane.location).dot(zAxis)) * zAxis;
            }
        }
        else {
            // Project originFeat (e.g. Bore center or point) onto Primary Datum Plane (Z = 0 on Datum A)
            origin = origin - ((origin - levelPlane.location).dot(zAxis)) * zAxis;
        }

        Eigen::Matrix3d R;
        R.row(0) = xAxis.transpose();
        R.row(1) = yAxis.transpose();
        R.row(2) = zAxis.transpose();

        res.transformationMatrix.setIdentity();
        res.transformationMatrix.block<3, 3>(0, 0) = R;
        res.transformationMatrix.block<3, 1>(0, 3) = -R * origin;
        res.success = true;
        return res;
    }
    CylinderFitResult MetrologyMath::fitCylinderLeastSquares(
        const std::vector<Eigen::Vector3d>& hits,
        double probeRadius,
        ProbeCompMode compMode,
        const Eigen::Vector3d* initialAxisHint
    ) {
        CylinderFitResult res;
        const size_t n = hits.size();
        if (n < 5) return res;

        Eigen::Vector3d meanPt = Eigen::Vector3d::Zero();
        for (const auto& h : hits) {
            if (!h.allFinite()) return res;
            meanPt += h;
        }
        meanPt /= static_cast<double>(n);

        // Build PCA eigenvectors as candidate initial cylinder axes
        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
        for (const auto& h : hits) {
            Eigen::Vector3d diff = h - meanPt;
            cov += diff * diff.transpose();
        }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
        if (eig.info() != Eigen::Success) return res;

        std::vector<Eigen::Vector3d> candidateAxes;
        candidateAxes.reserve(4);
        if (initialAxisHint && initialAxisHint->allFinite() && initialAxisHint->norm() > 1e-6) {
            candidateAxes.push_back(initialAxisHint->normalized());
        }
        // Try largest (tall cylinder), smallest (short/wide bore), and middle eigenvectors
        candidateAxes.push_back(eig.eigenvectors().col(2).normalized());
        candidateAxes.push_back(eig.eigenvectors().col(0).normalized());
        candidateAxes.push_back(eig.eigenvectors().col(1).normalized());

        auto makeOrthonormalBasis = [](const Eigen::Vector3d& axis, Eigen::Vector3d& u, Eigen::Vector3d& v) {
            Eigen::Vector3d ref = (std::abs(axis.z()) < 0.9)
                ? Eigen::Vector3d::UnitZ()
                : Eigen::Vector3d::UnitX();
            u = ref.cross(axis).normalized();
            v = axis.cross(u).normalized();
        };

        auto evalCost = [&](const Eigen::Vector3d& p0, const Eigen::Vector3d& axis, double radius) -> double {
            double sumSq = 0.0;
            for (const auto& p : hits) {
                Eigen::Vector3d d = p - p0;
                Eigen::Vector3d radial = d - d.dot(axis) * axis;
                double err = radial.norm() - radius;
                sumSq += err * err;
            }
            return 0.5 * sumSq;
        };

        bool foundAny = false;
        double bestCost = std::numeric_limits<double>::max();
        Eigen::Vector3d bestP0 = meanPt;
        Eigen::Vector3d bestAxis = Eigen::Vector3d::UnitZ();
        double bestRawRadius = 0.0;

        for (const auto& seedAxis : candidateAxes) {
            Eigen::Vector3d axis = seedAxis.normalized();
            Eigen::Vector3d u0, v0;
            makeOrthonormalBasis(axis, u0, v0);

            // Initial center & radius via 2D algebraic circle fit in plane perpendicular to seed axis
            Eigen::MatrixXd A(n, 3);
            Eigen::VectorXd b(n);
            for (size_t i = 0; i < n; ++i) {
                Eigen::Vector3d rel = hits[i] - meanPt;
                double x = rel.dot(u0);
                double y = rel.dot(v0);
                A(i, 0) = 2.0 * x;
                A(i, 1) = 2.0 * y;
                A(i, 2) = 1.0;
                b(i) = x * x + y * y;
            }
            Eigen::Vector3d sol = A.colPivHouseholderQr().solve(b);
            Eigen::Vector3d p0 = meanPt;
            double radius = 0.0;
            double rSq = sol(2) + sol(0) * sol(0) + sol(1) * sol(1);
            if (sol.allFinite() && rSq > 1e-9) {
                p0 = meanPt + sol(0) * u0 + sol(1) * v0;
                radius = std::sqrt(rSq);
            }
            else {
                double sumR = 0.0;
                for (const auto& p : hits) {
                    Eigen::Vector3d d = p - meanPt;
                    sumR += (d - d.dot(axis) * axis).norm();
                }
                radius = sumR / static_cast<double>(n);
            }
            if (!std::isfinite(radius) || radius <= 1e-6) continue;

            // Minimal 5-DOF Levenberg-Marquardt refinement: [dp_u, dp_v, d_alpha, d_beta, dR]
            double lambda = 1e-3;
            double curCost = evalCost(p0, axis, radius);

            for (int iter = 0; iter < 50; ++iter) {
                // Constrain p0 to the plane through meanPt perpendicular to axis (removes axial gauge DOF)
                p0 -= (p0 - meanPt).dot(axis) * axis;

                Eigen::Vector3d u, v;
                makeOrthonormalBasis(axis, u, v);

                Eigen::MatrixXd J = Eigen::MatrixXd::Zero(n, 5);
                Eigen::VectorXd F(n);

                for (size_t i = 0; i < n; ++i) {
                    Eigen::Vector3d d = hits[i] - p0;
                    double x = d.dot(u);
                    double y = d.dot(v);
                    double z = d.dot(axis);
                    double r_i = std::hypot(x, y);
                    F(i) = r_i - radius;

                    if (r_i > 1e-9) {
                        const double invR = 1.0 / r_i;
                        J(i, 0) = -x * invR;       // d(r)/d(dp_u)
                        J(i, 1) = -y * invR;       // d(r)/d(dp_v)
                        J(i, 2) = -x * z * invR;   // d(r)/d(d_alpha)
                        J(i, 3) = -y * z * invR;   // d(r)/d(d_beta)
                        J(i, 4) = -1.0;            // d(F)/d(dR)
                    }
                }

                Eigen::Matrix<double, 5, 5> H = J.transpose() * J;
                Eigen::Matrix<double, 5, 1> g = J.transpose() * F;

                bool accepted = false;
                for (int lmTry = 0; lmTry < 10; ++lmTry) {
                    Eigen::Matrix<double, 5, 5> H_damped = H;
                    for (int k = 0; k < 5; ++k) {
                        H_damped(k, k) += lambda * std::max(1.0, H(k, k));
                    }

                    Eigen::Matrix<double, 5, 1> delta = H_damped.ldlt().solve(-g);
                    if (!delta.allFinite()) {
                        lambda *= 10.0;
                        continue;
                    }

                    Eigen::Vector3d p0Try = p0 + delta(0) * u + delta(1) * v;
                    Eigen::Vector3d axisRaw = axis + delta(2) * u + delta(3) * v;
                    double axisNorm = axisRaw.norm();
                    double rTry = radius + delta(4);
                    if (axisNorm < 1e-9 || rTry <= 1e-6 || !std::isfinite(rTry)) {
                        lambda *= 10.0;
                        continue;
                    }
                    Eigen::Vector3d axisTry = axisRaw / axisNorm;

                    double tryCost = evalCost(p0Try, axisTry, rTry);
                    if (tryCost < curCost) {
                        p0 = p0Try;
                        axis = axisTry;
                        radius = rTry;
                        curCost = tryCost;
                        lambda = std::max(1e-9, lambda * 0.3);
                        accepted = true;
                        if (delta.norm() < 1e-9) {
                            iter = 50; // Converged
                        }
                        break;
                    }
                    else {
                        lambda = std::min(1e9, lambda * 5.0);
                    }
                }

                if (!accepted && lambda >= 1e8) break;
            }

            if (std::isfinite(curCost) && std::isfinite(radius) && radius > 1e-6 && curCost < bestCost) {
                bestCost = curCost;
                bestP0 = p0;
                bestAxis = axis;
                bestRawRadius = radius;
                foundAny = true;
            }
        }

        if (!foundAny) return res;

        // Apply stylus probe radius compensation after fitting probe-center cylinder
        double finalRadius = bestRawRadius;
        if (compMode == ProbeCompMode::External) {
            finalRadius = bestRawRadius - probeRadius;
        }
        else if (compMode == ProbeCompMode::Internal) {
            finalRadius = bestRawRadius + probeRadius;
        }
        if (!std::isfinite(finalRadius) || finalRadius <= 0.0) return res;

        // Canonicalize axis orientation
        if (initialAxisHint && initialAxisHint->allFinite() && initialAxisHint->norm() > 1e-6) {
            if (bestAxis.dot(initialAxisHint->normalized()) < 0.0) {
                bestAxis = -bestAxis;
            }
        }
        else {
            if (bestAxis.z() < -1e-6 ||
                (std::abs(bestAxis.z()) <= 1e-6 && bestAxis.y() < -1e-6) ||
                (std::abs(bestAxis.z()) <= 1e-6 && std::abs(bestAxis.y()) <= 1e-6 && bestAxis.x() < 0.0)) {
                bestAxis = -bestAxis;
            }
        }

        // Center p0 at the axial midpoint of the hits and compute form error
        double minZ = std::numeric_limits<double>::max();
        double maxZ = std::numeric_limits<double>::lowest();
        double minR = std::numeric_limits<double>::max();
        double maxR = std::numeric_limits<double>::lowest();
        double sqSum = 0.0;

        for (const auto& p : hits) {
            Eigen::Vector3d d = p - bestP0;
            double zProj = d.dot(bestAxis);
            minZ = std::min(minZ, zProj);
            maxZ = std::max(maxZ, zProj);
            double r = (d - zProj * bestAxis).norm();
            minR = std::min(minR, r);
            maxR = std::max(maxR, r);
            double err = r - bestRawRadius;
            sqSum += err * err;
        }

        bestP0 += 0.5 * (minZ + maxZ) * bestAxis;

        res.success = true;
        res.center = bestP0;
        res.axis = bestAxis;
        res.radius = finalRadius;
        res.diameter = finalRadius * 2.0;
        res.cylindricity = maxR - minR;
        res.rmsError = std::sqrt(sqSum / static_cast<double>(n));
        return res;
    }


    Eigen::Vector3d MetrologyMath::transformPoint(
        const Eigen::Vector3d& pt,
        const Eigen::Matrix4d& trsfMatrix) {
        Eigen::Vector4d h(pt.x(), pt.y(), pt.z(), 1.0);
        return (trsfMatrix * h).head<3>();
    }

    DeviationResult MetrologyMath::computePointToCadDeviation(
        const Eigen::Vector3d& point,
        const TopoDS_Shape& cadShape,
        double probeRadiusMm,
        ProbeCompMode compMode) {

        DeviationResult res;
        if (cadShape.IsNull()) return res;

        gp_Pnt pIn(point.x(), point.y(), point.z());
        BRepBuilderAPI_MakeVertex mkVert(pIn);

        BRepExtrema_DistShapeShape dister(mkVert.Vertex(), cadShape);
        if (!dister.IsDone() || dister.NbSolution() == 0) {
            return res;
        }

        gp_Pnt pCad = dister.PointOnShape2(1);
        res.nearestCadPoint = Eigen::Vector3d(pCad.X(), pCad.Y(), pCad.Z());
        res.measuredPoint = point;

        Eigen::Vector3d vDelta = res.measuredPoint - res.nearestCadPoint;
        double rawDist = vDelta.norm();

        Eigen::Vector3d normal(0.0, 0.0, 1.0);
        if (rawDist > 1e-9) {
            normal = vDelta / rawDist;
        }

        // Extract true outward CAD face normal if the nearest support is a Face
        TopoDS_Shape support = dister.SupportOnShape2(1);
        if (!support.IsNull() && support.ShapeType() == TopAbs_FACE) {
            Standard_Real u = 0.0, v = 0.0;
            dister.ParOnFaceS2(1, u, v);
            TopoDS_Face face = TopoDS::Face(support);
            BRepGProp_Face prop(face);
            gp_Pnt surfPt;
            gp_Vec surfNorm;
            prop.Normal(u, v, surfPt, surfNorm);
            if (surfNorm.Magnitude() > 1e-9) {
                surfNorm.Normalize();
                normal = Eigen::Vector3d(surfNorm.X(), surfNorm.Y(), surfNorm.Z());
            }
        }

        res.surfaceNormal = normal;

        // Project delta onto outward surface normal
        double signedCenterDist = vDelta.dot(normal);

        // Compensate for probe tip radius along the surface normal
        double compOffset = 0.0;
        if (compMode == ProbeCompMode::External) {
            compOffset = probeRadiusMm;
        }
        else if (compMode == ProbeCompMode::Internal) {
            compOffset = -probeRadiusMm;
        }

        res.signedDeviationMm = signedCenterDist - compOffset;
        res.success = true;
        return res;
    }

    CollisionCheckResult MetrologyMath::checkProbeCollision(
        const Eigen::Vector3d& probePosition,
        const ProbeStemGeometry& probeGeom,
        const TopoDS_Shape& cadShape,
        double safetyWarningThresholdMm,
        double collisionThresholdMm) {

        CollisionCheckResult result;
        if (cadShape.IsNull() || !probePosition.allFinite()) {
            result.minDistanceMm = 1e9;
            return result;
        }

        const double rTip = std::max(0.1, probeGeom.tipRadiusMm);
        const bool hasStem = (probeGeom.stemRadiusMm > 0.05 && probeGeom.stemLengthMm > 0.1);
        Eigen::Vector3d stemDir = (probeGeom.stemAxisDir.allFinite() && probeGeom.stemAxisDir.norm() > 1e-6)
            ? probeGeom.stemAxisDir.normalized()
            : Eigen::Vector3d::UnitZ();

        // 1. Broad-Phase Bounding Box Pre-Check (covers ruby tip and optional stylus shank)
        Bnd_Box cadBox;
        BRepBndLib::Add(cadShape, cadBox);
        if (cadBox.IsVoid()) {
            return result;
        }

        double cxmin, cymin, czmin, cxmax, cymax, czmax;
        cadBox.Get(cxmin, cymin, czmin, cxmax, cymax, czmax);

        Eigen::Vector3d pMin = probePosition - Eigen::Vector3d::Constant(rTip);
        Eigen::Vector3d pMax = probePosition + Eigen::Vector3d::Constant(rTip);
        if (hasStem) {
            const Eigen::Vector3d stemEnd = probePosition + stemDir * (rTip * 0.8 + probeGeom.stemLengthMm);
            const Eigen::Vector3d stemPad = Eigen::Vector3d::Constant(probeGeom.stemRadiusMm);
            pMin = pMin.cwiseMin(stemEnd - stemPad);
            pMax = pMax.cwiseMax(stemEnd + stemPad);
        }

        double dx = std::max({ 0.0, cxmin - pMax.x(), pMin.x() - cxmax });
        double dy = std::max({ 0.0, cymin - pMax.y(), pMin.y() - cymax });
        double dz = std::max({ 0.0, czmin - pMax.z(), pMin.z() - czmax });
        double approxDist = std::hypot(dx, std::hypot(dy, dz));

        if (approxDist > safetyWarningThresholdMm) {
            result.minDistanceMm = approxDist;
            return result; // Safely outside warning envelope
        }

        // 2. Narrow-Phase Exact Distance Check (Ruby Sphere + Optional Stylus Shank vs. CAD Shape)
        try {
            double minDist = 1e9;
            bool stemIsClosest = false;

            TopoDS_Shape probeSphere = BRepPrimAPI_MakeSphere(
                gp_Pnt(probePosition.x(), probePosition.y(), probePosition.z()),
                rTip
            ).Shape();

            BRepExtrema_DistShapeShape tipExtrema(probeSphere, cadShape);
            if (tipExtrema.IsDone() && tipExtrema.NbSolution() > 0) {
                minDist = tipExtrema.Value();
            }

            if (hasStem) {
                const Eigen::Vector3d stemBase = probePosition + stemDir * (rTip * 0.8);
                gp_Ax2 stemAx(
                    gp_Pnt(stemBase.x(), stemBase.y(), stemBase.z()),
                    gp_Dir(stemDir.x(), stemDir.y(), stemDir.z())
                );
                TopoDS_Shape stemCyl = BRepPrimAPI_MakeCylinder(
                    stemAx,
                    probeGeom.stemRadiusMm,
                    probeGeom.stemLengthMm
                ).Shape();

                BRepExtrema_DistShapeShape stemExtrema(stemCyl, cadShape);
                if (stemExtrema.IsDone() && stemExtrema.NbSolution() > 0) {
                    double stemDist = stemExtrema.Value();
                    if (stemDist < minDist) {
                        minDist = stemDist;
                        stemIsClosest = true;
                    }
                }
            }

            if (minDist < 1e8) {
                result.minDistanceMm = minDist;
                auto formatMm = [](double v) {
                    std::ostringstream oss;
                    oss << std::fixed << std::setprecision(3) << v;
                    return oss.str();
                };

                if (result.minDistanceMm <= collisionThresholdMm) {
                    result.collision = true;
                    result.message = std::string(stemIsClosest
                        ? "COLLISION DETECTED (Stylus Shank)! Clearance: "
                        : "COLLISION DETECTED! Probe clearance: ")
                        + formatMm(result.minDistanceMm) + " mm";
                }
                else if (result.minDistanceMm <= safetyWarningThresholdMm) {
                    result.warningProximity = true;
                    result.message = std::string(stemIsClosest
                        ? "Proximity Warning (Stylus Shank): "
                        : "Proximity Warning: Probe is ")
                        + formatMm(result.minDistanceMm) + " mm from CAD surface";
                }
            }
        }
        catch (...) {
            // Preserve safe default result if OCCT geometry query fails
        }

        return result;
    }

    CollisionCheckResult MetrologyMath::checkProbeCollision(
        const Eigen::Vector3d& probePosition,
        double probeRadiusMm,
        const TopoDS_Shape& cadShape,
        double safetyWarningThresholdMm,
        double collisionThresholdMm) {

        ProbeStemGeometry geom;
        geom.tipRadiusMm = probeRadiusMm;
        return checkProbeCollision(
            probePosition,
            geom,
            cadShape,
            safetyWarningThresholdMm,
            collisionThresholdMm
        );
    }

} // namespace OpenCMM