// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later

#include "cad/ReverseEngineeringExporter.h"
#include "core/FilePathSecurity.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRep_Builder.hxx>
#include <STEPControl_Writer.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QTextStream>
#include <algorithm>
#include <cmath>

namespace OpenCMM {

    QJsonObject ReverseEngineeringResult::toJson() const {
        if (!success) {
            return QJsonObject{
                { "success", false },
                { "error", error }
            };
        }
        if (mode == "DXF_2D_PROFILE") {
            return QJsonObject{
                { "success", true },
                { "mode", mode },
                { "filePath", outputFilePath },
                { "circlesExported", circlesExported },
                { "linesExported", linesExported },
                { "pointsExported", pointsExported }
            };
        }
        return QJsonObject{
            { "success", true },
            { "mode", mode },
            { "filePath", outputFilePath },
            { "primitivesBuilt", primitivesBuilt },
            { "holesCut", holesCut }
        };
    }

    ReverseEngineeringResult ReverseEngineeringExporter::exportPart(const ReverseEngineeringInput& input) {
        ReverseEngineeringResult res;
        if (input.solvedFeatures.empty() && input.recordedHits.empty()) {
            res.error = "No solved features or recorded probe hits available to reconstruct.";
            return res;
        }

        const QString mode = input.mode.trimmed().toUpper();
        QString filePath = input.filePath.trimmed();
        const double userThicknessMm = std::max(1.0, input.thicknessMm);
        const double edgeMarginMm = std::max(0.0, input.edgeMarginMm);
        const bool applyPcs = input.usePcsCoordinates && input.isPartAligned;

        if (filePath.isEmpty()) {
            res.error = "Output filePath is required.";
            return res;
        }

        const bool isDxfMode = (mode == "DXF_2D_PROFILE" || filePath.endsWith(".dxf", Qt::CaseInsensitive));
        if (isDxfMode && !filePath.endsWith(".dxf", Qt::CaseInsensitive)) {
            filePath += ".dxf";
        }
        else if (!isDxfMode && !filePath.endsWith(".step", Qt::CaseInsensitive) && !filePath.endsWith(".stp", Qt::CaseInsensitive)) {
            filePath += ".step";
        }

        QString pathErr;
        if (!validateSafeLocalFilePath(filePath, isDxfMode ? QStringList{ ".dxf" } : QStringList{ ".step", ".stp" }, pathErr)) {
            res.error = pathErr;
            return res;
        }

        const QFileInfo fi(filePath);
        if (!fi.dir().exists()) {
            QDir().mkpath(fi.dir().absolutePath());
        }

        Eigen::Matrix3d rotPcs = Eigen::Matrix3d::Identity();
        if (applyPcs) {
            rotPcs = input.pcsMatrix.block<3, 3>(0, 0);
        }

        auto xformPt = [&](const Eigen::Vector3d& p) -> Eigen::Vector3d {
            return applyPcs ? MetrologyMath::transformPoint(p, input.pcsMatrix) : p;
        };
        auto xformVec = [&](const Eigen::Vector3d& v) -> Eigen::Vector3d {
            Eigen::Vector3d r = rotPcs * v;
            if (r.norm() > 1e-9) r.normalize();
            return r;
        };

        // ---------------------------------------------------------------------
        // MODE 1: 2D DXF SKETCH EXPORT
        // ---------------------------------------------------------------------
        if (isDxfMode) {
            QFile dxfFile(filePath);
            if (!dxfFile.open(QIODevice::WriteOnly | QIODevice::Text)) {
                res.error = "Failed to open DXF file for writing: " + filePath;
                return res;
            }

            const double scale = (input.unitSystem == UnitSystem::Millimeters) ? 1.0 : (1.0 / 25.4);
            const int dxfInsUnits = (input.unitSystem == UnitSystem::Millimeters) ? 4 : 1;
            QTextStream out(&dxfFile);
            out.setRealNumberNotation(QTextStream::FixedNotation);
            out.setRealNumberPrecision(6);

            out << "0\nSECTION\n2\nHEADER\n"
                << "9\n$INSUNITS\n70\n" << dxfInsUnits << "\n"
                << "0\nENDSEC\n"
                << "0\nSECTION\n2\nENTITIES\n";

            auto normDeg = [](double deg) {
                double d = std::fmod(deg, 360.0);
                return (d < 0.0) ? (d + 360.0) : d;
            };

            for (const auto& mf : input.solvedFeatures) {
                const Eigen::Vector3d loc = xformPt(mf.location);
                const Eigen::Vector3d vec = xformVec(mf.primaryVector);

                if ((mf.kind == FeatureKind::Circle2D || mf.kind == FeatureKind::Cylinder3D || mf.kind == FeatureKind::Sphere3D)
                    && mf.diameter > 1e-4) {
                    const double rad = (mf.diameter * 0.5) * scale;
                    out << "0\nCIRCLE\n8\nSOLVED_HOLES\n"
                        << "10\n" << (loc.x() * scale) << "\n"
                        << "20\n" << (loc.y() * scale) << "\n"
                        << "30\n" << (loc.z() * scale) << "\n"
                        << "40\n" << rad << "\n";
                    ++res.circlesExported;
                }
                else if (mf.kind == FeatureKind::Slot2D && mf.diameter > 1e-4) {
                    const double r = 0.5 * mf.diameter;
                    const double spineLen = std::max(0.0, mf.length - mf.diameter);
                    if (spineLen <= 1e-4) {
                        out << "0\nCIRCLE\n8\nSOLVED_SLOTS\n"
                            << "10\n" << (loc.x() * scale) << "\n"
                            << "20\n" << (loc.y() * scale) << "\n"
                            << "30\n" << (loc.z() * scale) << "\n"
                            << "40\n" << (r * scale) << "\n";
                        ++res.circlesExported;
                    }
                    else {
                        Eigen::Vector3d maj = xformVec(mf.secondaryVector);
                        maj.z() = 0.0;
                        if (maj.norm() < 1e-6) maj = Eigen::Vector3d(1.0, 0.0, 0.0);
                        else maj.normalize();
                        const Eigen::Vector3d perp(-maj.y(), maj.x(), 0.0);

                        const Eigen::Vector3d c1 = loc - 0.5 * spineLen * maj;
                        const Eigen::Vector3d c2 = loc + 0.5 * spineLen * maj;
                        const Eigen::Vector3d p1Top = c1 + r * perp;
                        const Eigen::Vector3d p2Top = c2 + r * perp;
                        const Eigen::Vector3d p1Bot = c1 - r * perp;
                        const Eigen::Vector3d p2Bot = c2 - r * perp;

                        out << "0\nLINE\n8\nSOLVED_SLOTS\n"
                            << "10\n" << (p1Top.x() * scale) << "\n20\n" << (p1Top.y() * scale) << "\n30\n" << (loc.z() * scale) << "\n"
                            << "11\n" << (p2Top.x() * scale) << "\n21\n" << (p2Top.y() * scale) << "\n31\n" << (loc.z() * scale) << "\n";
                        out << "0\nLINE\n8\nSOLVED_SLOTS\n"
                            << "10\n" << (p1Bot.x() * scale) << "\n20\n" << (p1Bot.y() * scale) << "\n30\n" << (loc.z() * scale) << "\n"
                            << "11\n" << (p2Bot.x() * scale) << "\n21\n" << (p2Bot.y() * scale) << "\n31\n" << (loc.z() * scale) << "\n";

                        const double majDeg = std::atan2(maj.y(), maj.x()) * (180.0 / 3.14159265358979323846);
                        out << "0\nARC\n8\nSOLVED_SLOTS\n"
                            << "10\n" << (c2.x() * scale) << "\n20\n" << (c2.y() * scale) << "\n30\n" << (loc.z() * scale) << "\n"
                            << "40\n" << (r * scale) << "\n"
                            << "50\n" << normDeg(majDeg - 90.0) << "\n"
                            << "51\n" << normDeg(majDeg + 90.0) << "\n";
                        out << "0\nARC\n8\nSOLVED_SLOTS\n"
                            << "10\n" << (c1.x() * scale) << "\n20\n" << (c1.y() * scale) << "\n30\n" << (loc.z() * scale) << "\n"
                            << "40\n" << (r * scale) << "\n"
                            << "50\n" << normDeg(majDeg + 90.0) << "\n"
                            << "51\n" << normDeg(majDeg + 270.0) << "\n";
                        res.linesExported += 4;
                    }
                }
                else if (mf.kind == FeatureKind::Line2D || (mf.kind == FeatureKind::Plane3D && std::abs(vec.z()) <= 0.85)) {
                    Eigen::Vector3d edgeDir = (mf.kind == FeatureKind::Plane3D)
                        ? Eigen::Vector3d(-vec.y(), vec.x(), 0.0)
                        : Eigen::Vector3d(vec.x(), vec.y(), 0.0);
                    if (edgeDir.norm() > 1e-6) {
                        edgeDir.normalize();
                        double halfLen = 25.0;
                        auto hitIt = input.featureDmisHits.find(mf.id);
                        if (hitIt != input.featureDmisHits.end() && hitIt->second.size() >= 2) {
                            double minP = 1e18, maxP = -1e18;
                            for (const auto& h : hitIt->second) {
                                const double proj = (xformPt(h.surfacePt) - loc).dot(edgeDir);
                                minP = std::min(minP, proj);
                                maxP = std::max(maxP, proj);
                            }
                            if (maxP > minP + 1.0) halfLen = 0.5 * (maxP - minP);
                        }
                        const Eigen::Vector3d p1 = loc - edgeDir * halfLen;
                        const Eigen::Vector3d p2 = loc + edgeDir * halfLen;
                        out << "0\nLINE\n8\nSOLVED_EDGES\n"
                            << "10\n" << (p1.x() * scale) << "\n"
                            << "20\n" << (p1.y() * scale) << "\n"
                            << "30\n" << (p1.z() * scale) << "\n"
                            << "11\n" << (p2.x() * scale) << "\n"
                            << "21\n" << (p2.y() * scale) << "\n"
                            << "31\n" << (p2.z() * scale) << "\n";
                        ++res.linesExported;
                    }
                }

                auto hitIt = input.featureDmisHits.find(mf.id);
                if (hitIt != input.featureDmisHits.end()) {
                    for (const auto& h : hitIt->second) {
                        const Eigen::Vector3d sp = xformPt(h.surfacePt);
                        out << "0\nPOINT\n8\nPROBE_HITS\n"
                            << "10\n" << (sp.x() * scale) << "\n"
                            << "20\n" << (sp.y() * scale) << "\n"
                            << "30\n" << (sp.z() * scale) << "\n";
                        ++res.pointsExported;
                    }
                }
            }

            for (const auto& rawPt : input.recordedHits) {
                const Eigen::Vector3d sp = xformPt(rawPt);
                out << "0\nPOINT\n8\nACTIVE_BUFFER_HITS\n"
                    << "10\n" << (sp.x() * scale) << "\n"
                    << "20\n" << (sp.y() * scale) << "\n"
                    << "30\n" << (sp.z() * scale) << "\n";
                ++res.pointsExported;
            }

            out << "0\nENDSEC\n0\nEOF\n";
            dxfFile.close();

            res.success = true;
            res.mode = "DXF_2D_PROFILE";
            res.outputFilePath = filePath;
            return res;
        }

        // ---------------------------------------------------------------------
        // MODE 2 & 3: 3D STEP RECONSTRUCTION
        // ---------------------------------------------------------------------
        TopoDS_Shape resultShape;
        try {
            if (mode == "PRISMATIC_SOLID") {
                double minX = 1e18, minY = 1e18, minZ = 1e18;
                double maxX = -1e18, maxY = -1e18, maxZ = -1e18;
                bool hasTopPlaneZ = false;
                double topPlaneZ = 0.0;

                auto expandBbox = [&](const Eigen::Vector3d& pt, double rad) {
                    minX = std::min(minX, pt.x() - rad);
                    maxX = std::max(maxX, pt.x() + rad);
                    minY = std::min(minY, pt.y() - rad);
                    maxY = std::max(maxY, pt.y() + rad);
                    minZ = std::min(minZ, pt.z());
                    maxZ = std::max(maxZ, pt.z());
                };

                bool hasWestWall = false, hasEastWall = false, hasSouthWall = false, hasNorthWall = false;
                double westX = 0.0, eastX = 0.0, southY = 0.0, northY = 0.0;

                for (const auto& mf : input.solvedFeatures) {
                    const Eigen::Vector3d loc = xformPt(mf.location);
                    const double r = (mf.diameter > 0.0) ? (std::max(mf.diameter, mf.length) * 0.5) : 0.0;
                    expandBbox(loc, r);

                    if (mf.kind == FeatureKind::Plane3D) {
                        const Eigen::Vector3d n = xformVec(mf.primaryVector);
                        if (std::abs(n.z()) > 0.85) {
                            if (!hasTopPlaneZ || loc.z() > topPlaneZ) {
                                topPlaneZ = loc.z();
                                hasTopPlaneZ = true;
                            }
                        }
                        else if (std::abs(n.x()) > 0.85) {
                            if (!hasWestWall || loc.x() < westX) { westX = loc.x(); hasWestWall = true; }
                            if (!hasEastWall || loc.x() > eastX) { eastX = loc.x(); hasEastWall = true; }
                        }
                        else if (std::abs(n.y()) > 0.85) {
                            if (!hasSouthWall || loc.y() < southY) { southY = loc.y(); hasSouthWall = true; }
                            if (!hasNorthWall || loc.y() > northY) { northY = loc.y(); hasNorthWall = true; }
                        }
                    }

                    auto hitIt = input.featureDmisHits.find(mf.id);
                    if (hitIt != input.featureDmisHits.end()) {
                        for (const auto& h : hitIt->second) {
                            expandBbox(xformPt(h.surfacePt), 0.0);
                        }
                    }
                }

                for (const auto& rawPt : input.recordedHits) {
                    expandBbox(xformPt(rawPt), 0.0);
                }

                if (minX > maxX) {
                    minX = -50.0; maxX = 50.0;
                    minY = -50.0; maxY = 50.0;
                    minZ = 0.0;   maxZ = userThicknessMm;
                }

                const double x0 = (hasWestWall && hasEastWall && (eastX - westX > 5.0)) ? westX : (minX - edgeMarginMm);
                const double x1 = (hasWestWall && hasEastWall && (eastX - westX > 5.0)) ? eastX : (maxX + edgeMarginMm);
                const double y0 = (hasSouthWall && hasNorthWall && (northY - southY > 5.0)) ? southY : (minY - edgeMarginMm);
                const double y1 = (hasSouthWall && hasNorthWall && (northY - southY > 5.0)) ? northY : (maxY + edgeMarginMm);

                const double zTop = hasTopPlaneZ ? topPlaneZ : maxZ;
                const double zBot = zTop - userThicknessMm;

                const double dx = std::max(5.0, x1 - x0);
                const double dy = std::max(5.0, y1 - y0);
                const double dz = std::max(1.0, zTop - zBot);

                TopoDS_Shape baseStock = BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, zBot), dx, dy, dz).Shape();

                for (const auto& mf : input.solvedFeatures) {
                    const Eigen::Vector3d loc = xformPt(mf.location);
                    if ((mf.kind == FeatureKind::Circle2D || mf.kind == FeatureKind::Cylinder3D) && mf.diameter > 0.2) {
                        const double rad = mf.diameter * 0.5;
                        Eigen::Vector3d axis = xformVec(mf.primaryVector);
                        if (axis.norm() < 1e-6) axis = Eigen::Vector3d(0.0, 0.0, 1.0);

                        const double cutLen = (dx + dy + dz) * 2.0;
                        const Eigen::Vector3d startPt = loc - axis * (cutLen * 0.5);
                        gp_Ax2 cylAx(
                            gp_Pnt(startPt.x(), startPt.y(), startPt.z()),
                            gp_Dir(axis.x(), axis.y(), axis.z())
                        );
                        TopoDS_Shape toolCyl = BRepPrimAPI_MakeCylinder(cylAx, rad, cutLen).Shape();

                        BRepAlgoAPI_Cut cutter(baseStock, toolCyl);
                        if (cutter.IsDone() && !cutter.Shape().IsNull()) {
                            baseStock = cutter.Shape();
                            ++res.holesCut;
                        }
                    }
                    else if (mf.kind == FeatureKind::Slot2D && mf.diameter > 0.2) {
                        const double r = 0.5 * mf.diameter;
                        const double spineLen = std::max(0.0, mf.length - mf.diameter);
                        gp_Dir nDir(0.0, 0.0, 1.0);
                        gp_Pnt cCenter(loc.x(), loc.y(), zBot - 5.0);

                        if (spineLen <= 1e-4) {
                            TopoDS_Shape toolCyl = BRepPrimAPI_MakeCylinder(gp_Ax2(cCenter, nDir), r, dz + 10.0).Shape();
                            BRepAlgoAPI_Cut cutter(baseStock, toolCyl);
                            if (cutter.IsDone() && !cutter.Shape().IsNull()) {
                                baseStock = cutter.Shape();
                                ++res.holesCut;
                            }
                        }
                        else {
                            Eigen::Vector3d secVec = xformVec(mf.secondaryVector);
                            Eigen::Vector3d tEigen(secVec.x(), secVec.y(), 0.0);
                            if (tEigen.norm() < 1e-6) tEigen = Eigen::Vector3d(1.0, 0.0, 0.0);
                            else tEigen.normalize();

                            gp_Dir tDir(tEigen.x(), tEigen.y(), 0.0);
                            gp_Dir wDir = nDir.Crossed(tDir);

                            const gp_Vec halfSpine = gp_Vec(tDir).Multiplied(0.5 * spineLen);
                            const gp_Vec radSide = gp_Vec(wDir).Multiplied(r);
                            const gp_Pnt c1 = cCenter.Translated(-halfSpine);
                            const gp_Pnt c2 = cCenter.Translated(halfSpine);

                            TopoDS_Edge eTop = BRepBuilderAPI_MakeEdge(c1.Translated(radSide), c2.Translated(radSide));
                            TopoDS_Edge eArc2 = BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(c2, nDir, tDir), r), c2.Translated(-radSide), c2.Translated(radSide));
                            TopoDS_Edge eBot = BRepBuilderAPI_MakeEdge(c2.Translated(-radSide), c1.Translated(-radSide));
                            TopoDS_Edge eArc1 = BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(c1, nDir, tDir), r), c1.Translated(radSide), c1.Translated(-radSide));

                            BRepBuilderAPI_MakeWire wm;
                            wm.Add(eTop); wm.Add(eArc2); wm.Add(eBot); wm.Add(eArc1);
                            if (wm.IsDone()) {
                                TopoDS_Face slotFace = BRepBuilderAPI_MakeFace(wm.Wire(), Standard_True);
                                TopoDS_Shape slotPrism = BRepPrimAPI_MakePrism(slotFace, gp_Vec(0.0, 0.0, dz + 10.0)).Shape();
                                BRepAlgoAPI_Cut cutter(baseStock, slotPrism);
                                if (cutter.IsDone() && !cutter.Shape().IsNull()) {
                                    baseStock = cutter.Shape();
                                    ++res.holesCut;
                                }
                            }
                        }
                    }
                }

                resultShape = baseStock;
                res.primitivesBuilt = 1 + res.holesCut;
                res.mode = "PRISMATIC_SOLID";
            }
            else {
                BRep_Builder builder;
                TopoDS_Compound comp;
                builder.MakeCompound(comp);

                for (const auto& mf : input.solvedFeatures) {
                    const Eigen::Vector3d locEig = xformPt(mf.location);
                    Eigen::Vector3d vec = xformVec(mf.primaryVector);
                    if (vec.norm() < 1e-6) vec = Eigen::Vector3d(0.0, 0.0, 1.0);

                    const gp_Pnt loc(locEig.x(), locEig.y(), locEig.z());
                    const gp_Dir dir(vec.x(), vec.y(), vec.z());

                    if (mf.kind == FeatureKind::Plane3D) {
                        gp_Pln pln(loc, dir);
                        TopoDS_Face face = BRepBuilderAPI_MakeFace(pln, -35.0, 35.0, -35.0, 35.0);
                        if (!face.IsNull()) {
                            builder.Add(comp, face);
                            ++res.primitivesBuilt;
                        }
                    }
                    else if ((mf.kind == FeatureKind::Circle2D || mf.kind == FeatureKind::Cylinder3D) && mf.diameter > 0.1) {
                        const double rad = mf.diameter * 0.5;
                        const double partH = (mf.kind == FeatureKind::Cylinder3D && mf.length > 1.0)
                            ? mf.length
                            : std::max(2.0, userThicknessMm);
                        const gp_Pnt basePt(
                            loc.X() - dir.X() * partH * 0.5,
                            loc.Y() - dir.Y() * partH * 0.5,
                            loc.Z() - dir.Z() * partH * 0.5
                        );
                        gp_Ax2 ax(basePt, dir);
                        TopoDS_Shape cyl = BRepPrimAPI_MakeCylinder(ax, rad, partH).Shape();
                        if (!cyl.IsNull()) {
                            builder.Add(comp, cyl);
                            ++res.primitivesBuilt;
                        }
                    }
                    else if (mf.kind == FeatureKind::Slot2D && mf.diameter > 0.1) {
                        const double r = 0.5 * mf.diameter;
                        const double spineLen = std::max(0.0, mf.length - mf.diameter);
                        const double partH = std::max(2.0, userThicknessMm);
                        const gp_Pnt basePt(
                            loc.X() - dir.X() * partH * 0.5,
                            loc.Y() - dir.Y() * partH * 0.5,
                            loc.Z() - dir.Z() * partH * 0.5
                        );
                        if (spineLen <= 1e-4) {
                            TopoDS_Shape cyl = BRepPrimAPI_MakeCylinder(gp_Ax2(basePt, dir), r, partH).Shape();
                            if (!cyl.IsNull()) {
                                builder.Add(comp, cyl);
                                ++res.primitivesBuilt;
                            }
                        }
                        else {
                            Eigen::Vector3d tEig = xformVec(mf.secondaryVector);
                            tEig = tEig - tEig.dot(vec) * vec;
                            if (tEig.norm() < 1e-6) {
                                Eigen::Vector3d ref = (std::abs(vec.x()) < 0.9) ? Eigen::Vector3d::UnitX() : Eigen::Vector3d::UnitY();
                                tEig = ref.cross(vec);
                            }
                            tEig.normalize();
                            gp_Dir tDir(tEig.x(), tEig.y(), tEig.z());
                            gp_Dir wDir = dir.Crossed(tDir);

                            const gp_Vec halfSpine = gp_Vec(tDir).Multiplied(0.5 * spineLen);
                            const gp_Vec radSide = gp_Vec(wDir).Multiplied(r);
                            const gp_Pnt c1 = basePt.Translated(-halfSpine);
                            const gp_Pnt c2 = basePt.Translated(halfSpine);

                            TopoDS_Edge eTop = BRepBuilderAPI_MakeEdge(c1.Translated(radSide), c2.Translated(radSide));
                            TopoDS_Edge eArc2 = BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(c2, dir, tDir), r), c2.Translated(-radSide), c2.Translated(radSide));
                            TopoDS_Edge eBot = BRepBuilderAPI_MakeEdge(c2.Translated(-radSide), c1.Translated(-radSide));
                            TopoDS_Edge eArc1 = BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(c1, dir, tDir), r), c1.Translated(radSide), c1.Translated(-radSide));

                            BRepBuilderAPI_MakeWire wm;
                            wm.Add(eTop); wm.Add(eArc2); wm.Add(eBot); wm.Add(eArc1);
                            if (wm.IsDone()) {
                                TopoDS_Face slotFace = BRepBuilderAPI_MakeFace(wm.Wire(), Standard_True);
                                TopoDS_Shape slotPrism = BRepPrimAPI_MakePrism(slotFace, gp_Vec(dir).Multiplied(partH)).Shape();
                                if (!slotPrism.IsNull()) {
                                    builder.Add(comp, slotPrism);
                                    ++res.primitivesBuilt;
                                }
                            }
                        }
                    }
                    else if (mf.kind == FeatureKind::Sphere3D && mf.diameter > 0.1) {
                        TopoDS_Shape sph = BRepPrimAPI_MakeSphere(loc, mf.diameter * 0.5).Shape();
                        if (!sph.IsNull()) {
                            builder.Add(comp, sph);
                            ++res.primitivesBuilt;
                        }
                    }
                    else if (mf.kind == FeatureKind::Line2D) {
                        const double halfLen = 25.0;
                        const gp_Pnt p1(loc.X() - dir.X() * halfLen, loc.Y() - dir.Y() * halfLen, loc.Z() - dir.Z() * halfLen);
                        const gp_Pnt p2(loc.X() + dir.X() * halfLen, loc.Y() + dir.Y() * halfLen, loc.Z() + dir.Z() * halfLen);
                        TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(p1, p2);
                        if (!edge.IsNull()) {
                            builder.Add(comp, edge);
                            ++res.primitivesBuilt;
                        }
                    }
                }
                resultShape = comp;
                res.mode = "PRIMITIVES_COMPOUND";
            }
        }
        catch (const Standard_Failure& e) {
            res.error = QString("OpenCASCADE B-Rep construction failed: %1")
                .arg(e.GetMessageString() ? e.GetMessageString() : "unknown error");
            return res;
        }
        catch (const std::exception& e) {
            res.error = QString("3D reconstruction failed: %1").arg(e.what());
            return res;
        }

        if (resultShape.IsNull()) {
            res.error = "Failed to construct valid 3D B-Rep geometry from current features.";
            return res;
        }

        STEPControl_Writer writer;
        writer.Transfer(resultShape, STEPControl_AsIs);
        const IFSelect_ReturnStatus status = writer.Write(filePath.toUtf8().constData());
        if (status != IFSelect_RetDone) {
            res.error = "OpenCASCADE STEPControl_Writer failed to write: " + filePath;
            return res;
        }

        res.success = true;
        res.outputFilePath = filePath;
        return res;
    }

} // namespace OpenCMM
