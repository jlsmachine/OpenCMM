// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later

#include "ui/MainWindow.h"
#include "ui/OcctViewport.h"
#include "core/GdtEvaluator.h"
#include "core/ProjectSerializer.h"
#include "cad/ReverseEngineeringExporter.h"
#include "export/InspectionReportExporter.h"

#include <QBrush>
#include <QColor>
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMessageBox>
#include <QStatusBar>
#include <algorithm>
#include <cmath>

#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <GProp_GProps.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <Precision.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Sphere.hxx>

namespace OpenCMM {

    void MainWindow::tryLoadMcpPlugin() {
        const QString appDir = QCoreApplication::applicationDirPath();
        const QStringList candidatePaths = {
            QDir(appDir).filePath("plugins/opencmm_mcp.dll"),
            QDir(appDir).filePath("opencmm_mcp.dll")
        };

        for (const QString& path : candidatePaths) {
            if (!QFile::exists(path)) continue;

            m_mcpPluginLoader = new QPluginLoader(path, this);
            QObject* pluginInstance = m_mcpPluginLoader->instance();
            if (pluginInstance) {
                m_mcpPlugin = qobject_cast<IMcpServerPlugin*>(pluginInstance);
                if (m_mcpPlugin && m_mcpPlugin->startServer(this, 8765)) {
                    logCollisionEvent(
                        QString("MCP Server Module active on 127.0.0.1:%1").arg(m_mcpPlugin->serverPort()).toStdString(),
                        false, false
                    );
                    return;
                }
            }
            m_mcpPlugin = nullptr;
            delete m_mcpPluginLoader;
            m_mcpPluginLoader = nullptr;
        }

        // If opencmm_mcp.dll is not installed, OpenCMM runs in strict ITAR / offline mode
        logCollisionEvent("ITAR Compliance Mode: MCP Server plugin not installed (Zero external AI endpoints).", false, false);
    }

    void MainWindow::stopMcpPlugin() {
        if (m_mcpPlugin) {
            if (m_mcpPlugin->isRunning()) {
                m_mcpPlugin->stopServer();
            }
            m_mcpPlugin = nullptr;
        }
        if (m_mcpPluginLoader) {
            m_mcpPluginLoader->unload();
            delete m_mcpPluginLoader;
            m_mcpPluginLoader = nullptr;
        }
    }

    QJsonObject MainWindow::getMachineStatusJson() {
        return QJsonObject{
            { "droMm", QJsonObject{
                { "x", m_lastPosition.x },
                { "y", m_lastPosition.y },
                { "z", m_lastPosition.z }
            } },
            { "units", (m_unitSystem == UnitSystem::Millimeters) ? "mm" : "in" },
            { "stylusEffectiveRadiusMm", m_effectiveProbeRadius },
            { "isProbeCalibrated", m_isProbeCalibrated },
            { "isPartAligned321", m_isPartAligned },
            { "isDmisProgramActive", m_isDmisProgramActive }
        };
    }

    QJsonArray MainWindow::getSolvedFeaturesJson() {
        QJsonArray arr;
        for (const auto& mf : m_solvedFeatures) {
            arr.append(QJsonObject{
                { "id", mf.id },
                { "name", QString::fromStdString(mf.name) },
                { "diameterMm", mf.diameter },
                { "formErrorMm", mf.formError },
                { "locationMm", QJsonArray{ mf.location.x(), mf.location.y(), mf.location.z() } }
                });
        }
        return arr;
    }

    QJsonArray MainWindow::getPlannedDmisFeaturesJson() {
        QJsonArray arr;
        for (size_t i = 0; i < m_dmisProgram.features.size(); ++i) {
            const auto& df = m_dmisProgram.features[i];
            arr.append(QJsonObject{
                { "index", static_cast<int>(i) },
                { "label", QString::fromStdString(df.label) },
                { "featureType", QString::fromStdString(df.featureType) },
                { "boundarySub", QString::fromStdString(df.boundarySub) },
                { "nominalDiameterMm", df.nominalDiameter },
                { "pointCount", static_cast<int>(df.points.size()) }
                });
        }
        return arr;
    }

    QJsonObject MainWindow::runPreFlightCheckJson() {
        int collisionErrors = 0;
        for (size_t i = 0; i < m_dmisProgram.features.size(); ++i) {
            if (!validateDmisFeaturePath(static_cast<int>(i))) {
                collisionErrors++;
            }
        }
        return QJsonObject{
            { "checkedFeatures", static_cast<int>(m_dmisProgram.features.size()) },
            { "collisionErrors", collisionErrors },
            { "passed", (collisionErrors == 0) }
        };
    }

    QJsonObject MainWindow::createOfflineDmisFeatureJson(const QJsonObject& params) {
        using DmisFeatureT = typename decltype(m_dmisProgram.features)::value_type;
        using DmisPointT = typename decltype(DmisFeatureT::points)::value_type;

        const int nextNum = static_cast<int>(m_dmisProgram.features.size() + m_solvedFeatures.size()) + 1;
        const int faceIndex = params.contains("faceIndex") ? params.value("faceIndex").toInt(-1) : -1;

        DmisFeatureT df;
        df.label = params.value("label").toString(QString("MCP_FEAT_%1").arg(nextNum)).toStdString();
        df.refId = QString("10000000-0000-4000-8000-%1").arg(nextNum, 12, 10, QChar('0')).toStdString();
        df.featureType = params.value("featureType").toString("CIRCLE").toUpper().toStdString();
        df.boundarySub = params.value("boundarySub").toString("INNER").toUpper().toStdString();
        df.datumLetter = params.value("datumLetter").toString("").trimmed().toUpper().toStdString();
        if (!df.datumLetter.empty()) {
            m_dmisProgram.datumAlignment.has321Alignment = true;
        }

        df.nomX = params.value("nomX").toDouble(0.0);
        df.nomY = params.value("nomY").toDouble(0.0);
        df.nomZ = params.value("nomZ").toDouble(0.0);
        df.nomI = params.value("nomI").toDouble(0.0);
        df.nomJ = params.value("nomJ").toDouble(0.0);
        df.nomK = params.value("nomK").toDouble(1.0);
        df.nominalDiameter = params.value("nominalDiameter").toDouble(10.0);

        bool sampledFromCadUv = false;
        TopoDS_Face targetFace;

        // 1. If faceIndex is supplied, locate the exact TopoDS_Face on the loaded STEP model
        if (faceIndex >= 0 && m_viewport && m_viewport->hasCadModel()) {
            const TopoDS_Shape partShape = m_viewport->getCombinedCadShape();
            int curIdx = 0;
            for (TopExp_Explorer exp(partShape, TopAbs_FACE); exp.More(); exp.Next(), ++curIdx) {
                if (curIdx == faceIndex) {
                    targetFace = TopoDS::Face(exp.Current());
                    break;
                }
            }

            if (targetFace.IsNull()) {
                return QJsonObject{
                    { "success", false },
                    { "error", QString("faceIndex %1 is out of range (model has %2 faces).").arg(faceIndex).arg(curIdx) }
                };
            }

            BRepAdaptor_Surface surf(targetFace, true);
            const GeomAbs_SurfaceType geomType = surf.GetType();
            const bool isReversed = (targetFace.Orientation() == TopAbs_REVERSED);
            const double orientSign = isReversed ? -1.0 : 1.0;

            GProp_GProps props;
            BRepGProp::SurfaceProperties(targetFace, props);
            const gp_Pnt centroid = props.CentreOfMass();

            // Auto-populate featureType, boundarySub, and nominals from B-Rep geometry unless explicitly overridden
            if (geomType == GeomAbs_Plane) {
                if (!params.contains("featureType")) df.featureType = "PLANE";
                if (!params.contains("boundarySub")) df.boundarySub = "UNBND";
                const gp_Dir n = surf.Plane().Axis().Direction();
                if (!params.contains("nomX")) df.nomX = centroid.X();
                if (!params.contains("nomY")) df.nomY = centroid.Y();
                if (!params.contains("nomZ")) df.nomZ = centroid.Z();
                if (!params.contains("nomI")) df.nomI = n.X() * orientSign;
                if (!params.contains("nomJ")) df.nomJ = n.Y() * orientSign;
                if (!params.contains("nomK")) df.nomK = n.Z() * orientSign;
            }
            else if (geomType == GeomAbs_Cylinder) {
                if (!params.contains("featureType")) df.featureType = "CYLNDR";
                if (!params.contains("boundarySub")) df.boundarySub = isReversed ? "INNER" : "OUTER";
                const gp_Cylinder cyl = surf.Cylinder();
                const gp_Dir axis = cyl.Axis().Direction();
                const gp_Pnt loc = cyl.Location();
                const gp_Vec toCentroid(loc, centroid);
                const gp_Pnt axisCenter = loc.Translated(gp_Vec(axis).Multiplied(toCentroid.Dot(gp_Vec(axis))));

                if (!params.contains("nomX")) df.nomX = axisCenter.X();
                if (!params.contains("nomY")) df.nomY = axisCenter.Y();
                if (!params.contains("nomZ")) df.nomZ = axisCenter.Z();
                if (!params.contains("nomI")) df.nomI = axis.X();
                if (!params.contains("nomJ")) df.nomJ = axis.Y();
                if (!params.contains("nomK")) df.nomK = axis.Z();
                if (!params.contains("nominalDiameter")) df.nominalDiameter = cyl.Radius() * 2.0;
            }
            else if (geomType == GeomAbs_Sphere) {
                if (!params.contains("featureType")) df.featureType = "SPHERE";
                if (!params.contains("boundarySub")) df.boundarySub = isReversed ? "INNER" : "OUTER";
                const gp_Sphere sph = surf.Sphere();
                const gp_Pnt center = sph.Location();
                if (!params.contains("nomX")) df.nomX = center.X();
                if (!params.contains("nomY")) df.nomY = center.Y();
                if (!params.contains("nomZ")) df.nomZ = center.Z();
                if (!params.contains("nominalDiameter")) df.nominalDiameter = sph.Radius() * 2.0;
            }
        }

        const int defaultHits = (df.featureType == "CYLNDR") ? 6 : 4;
        const int hitCount = std::max(3, params.value("hitCount").toInt(defaultHits));

        // 2. Sample valid interior UV coordinates on targetFace using BRepTopAdaptor_FClass2d
        if (!targetFace.IsNull()) {
            double uMin = 0.0, uMax = 0.0, vMin = 0.0, vMax = 0.0;
            BRepTools::UVBounds(targetFace, uMin, uMax, vMin, vMax);

            const double uSpan = uMax - uMin;
            const double vSpan = vMax - vMin;

            if (uSpan > 1e-6 && vSpan > 1e-6) {
                BRepAdaptor_Surface surf(targetFace, true);
                BRepTopAdaptor_FClass2d classifier(targetFace, Precision::PConfusion());
                const bool isReversed = (targetFace.Orientation() == TopAbs_REVERSED);
                const GeomAbs_SurfaceType geomType = surf.GetType();

                auto tryAddUvHit = [&](double u, double v) -> bool {
                    if (classifier.Perform(gp_Pnt2d(u, v)) != TopAbs_IN) {
                        return false;
                    }
                    BRepLProp_SLProps slProps(surf, u, v, 1, 1e-6);
                    if (!slProps.IsNormalDefined()) {
                        return false;
                    }
                    const gp_Pnt pt = slProps.Value();
                    gp_Dir norm = slProps.Normal();
                    if (isReversed) {
                        norm.Reverse();
                    }

                    // Keep at least 1.5 mm separation between sampled points
                    for (const auto& existing : df.points) {
                        const double dist = std::hypot(pt.X() - existing.x, std::hypot(pt.Y() - existing.y, pt.Z() - existing.z));
                        if (dist < 1.5) {
                            return false;
                        }
                    }

                    DmisPointT tp{};
                    tp.x = pt.X(); tp.y = pt.Y(); tp.z = pt.Z();
                    tp.i = norm.X(); tp.j = norm.Y(); tp.k = norm.Z();
                    df.points.push_back(tp);
                    return true;
                    };

                // Structured multi-depth rings for cylinders/circles
                if (geomType == GeomAbs_Cylinder) {
                    const int rings = (df.featureType == "CYLNDR") ? 2 : 1;
                    const int ptsPerRing = std::max(3, (hitCount + rings - 1) / rings);

                    for (int r = 0; r < rings && static_cast<int>(df.points.size()) < hitCount; ++r) {
                        const double vFrac = (rings == 1) ? 0.5 : (0.28 + 0.44 * r);
                        const double vBase = vMin + vFrac * vSpan;
                        for (int i = 0; i < ptsPerRing && static_cast<int>(df.points.size()) < hitCount; ++i) {
                            const double uFrac = (i + 0.5) / static_cast<double>(ptsPerRing);
                            const double uBase = uMin + uFrac * uSpan;
                            if (!tryAddUvHit(uBase, vBase)) {
                                // Nudge along U/V if a cross-hole or pocket sits at (uBase, vBase)
                                for (int nudge = 1; nudge <= 5; ++nudge) {
                                    const double du = 0.04 * nudge * uSpan;
                                    if (tryAddUvHit(uBase + du, vBase) || tryAddUvHit(uBase - du, vBase)) {
                                        break;
                                    }
                                }
                            }
                        }
                    }
                }

                // Low-discrepancy Halton-style interior UV sweep for planes, spheres, or remaining hits
                const double uMargin = 0.12 * uSpan;
                const double vMargin = 0.12 * vSpan;
                const double uInner = uSpan - 2.0 * uMargin;
                const double vInner = vSpan - 2.0 * vMargin;

                for (int attempt = 0; attempt < 160 && static_cast<int>(df.points.size()) < hitCount; ++attempt) {
                    // Plastic constant R2 quasi-random sequence for even 2D surface coverage
                    const double fu = std::fmod(0.5 + attempt * 0.7548776662466927, 1.0);
                    const double fv = std::fmod(0.5 + attempt * 0.5698402909980532, 1.0);
                    const double u = uMin + uMargin + fu * uInner;
                    const double v = vMin + vMargin + fv * vInner;
                    tryAddUvHit(u, v);
                }

                sampledFromCadUv = !df.points.empty();
            }
        }

        // 3. Fallback to parametric ring generation if no faceIndex was given or UV sampling yielded 0 points
        Eigen::Vector3d n(df.nomI, df.nomJ, df.nomK);
        if (n.norm() < 1e-6) n = Eigen::Vector3d(0.0, 0.0, 1.0);
        n.normalize();
        df.nomI = n.x(); df.nomJ = n.y(); df.nomK = n.z();

        if (df.points.empty()) {
            const double radius = std::max(0.5, df.nominalDiameter * 0.5);
            Eigen::Vector3d ref = (std::abs(n.z()) < 0.9) ? Eigen::Vector3d::UnitZ() : Eigen::Vector3d::UnitX();
            Eigen::Vector3d u = n.cross(ref).normalized();
            Eigen::Vector3d v = n.cross(u).normalized();
            Eigen::Vector3d center(df.nomX, df.nomY, df.nomZ);

            if (df.featureType == "CYLNDR") {
                const int rings = 2;
                const int ptsPerRing = std::max(3, (hitCount + 1) / 2);
                for (int r = 0; r < rings; ++r) {
                    const double zOff = (r == 0) ? -2.0 : 2.0;
                    const Eigen::Vector3d ringCenter = center + zOff * n;
                    for (int i = 0; i < ptsPerRing; ++i) {
                        const double angle = (2.0 * 3.14159265358979323846 * i) / ptsPerRing;
                        const Eigen::Vector3d radial = std::cos(angle) * u + std::sin(angle) * v;
                        const Eigen::Vector3d pos = ringCenter + radius * radial;
                        const Eigen::Vector3d surfNorm = (df.boundarySub == "OUTER") ? radial : -radial;
                        DmisPointT pt{};
                        pt.x = pos.x(); pt.y = pos.y(); pt.z = pos.z();
                        pt.i = surfNorm.x(); pt.j = surfNorm.y(); pt.k = surfNorm.z();
                        df.points.push_back(pt);
                    }
                }
            }
            else if (df.featureType == "SPHERE") {
                // Non-coplanar Fibonacci hemisphere distribution (avoids singular equatorial ring)
                const double goldenAngle = 2.399963229728653;
                const int nPts = std::max(5, hitCount);
                for (int i = 0; i < nPts; ++i) {
                    const double theta = i * goldenAngle;
                    const double phi = std::acos(1.0 - 0.70 * (static_cast<double>(i) + 0.5) / nPts);
                    const Eigen::Vector3d dir = (std::sin(phi) * std::cos(theta)) * u
                        + (std::sin(phi) * std::sin(theta)) * v
                        + std::cos(phi) * n;
                    const Eigen::Vector3d pos = center + radius * dir;
                    const Eigen::Vector3d surfNorm = (df.boundarySub == "INNER") ? -dir : dir;
                    DmisPointT pt{};
                    pt.x = pos.x(); pt.y = pos.y(); pt.z = pos.z();
                    pt.i = surfNorm.x(); pt.j = surfNorm.y(); pt.k = surfNorm.z();
                    df.points.push_back(pt);
                }
            }
            else {
                for (int i = 0; i < hitCount; ++i) {
                    const double angle = (2.0 * 3.14159265358979323846 * i) / hitCount;
                    const Eigen::Vector3d radial = std::cos(angle) * u + std::sin(angle) * v;

                    DmisPointT pt{};
                    if (df.featureType == "CIRCLE") {
                        const Eigen::Vector3d pos = center + radius * radial;
                        const Eigen::Vector3d surfNorm = (df.boundarySub == "OUTER") ? radial : -radial;
                        pt.x = pos.x(); pt.y = pos.y(); pt.z = pos.z();
                        pt.i = surfNorm.x(); pt.j = surfNorm.y(); pt.k = surfNorm.z();
                    }
                    else {
                        const Eigen::Vector3d pos = center + (radius * 0.5) * radial;
                        pt.x = pos.x(); pt.y = pos.y(); pt.z = pos.z();
                        pt.i = n.x(); pt.j = n.y(); pt.k = n.z();
                    }
                    df.points.push_back(pt);
                }
            }
        }

        m_dmisProgram.valid = true;
        m_dmisProgram.stylusDiameterMm = m_effectiveProbeRadius * 2.0;
        m_dmisProgram.features.push_back(df);

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";
        const QString datSuffix = df.datumLetter.empty()
            ? QString()
            : QString(" [DAT %1]").arg(QString::fromStdString(df.datumLetter));
        const QString featTitle = QString("%1 (%2)%3")
            .arg(QString::fromStdString(df.label), QString::fromStdString(df.featureType), datSuffix);
        const double nomVal = (df.featureType == "CIRCLE" || df.featureType == "CYLNDR" || df.featureType == "SPHERE")
            ? df.nominalDiameter : 0.0;

        const double plusTol = params.value("plusToleranceMm").toDouble(m_defaultTolMm);
        const double minusTol = params.value("minusToleranceMm").toDouble(m_defaultTolMm);

        auto* item = new QTreeWidgetItem(m_featureTree, {
            featTitle,
            QString("%1%2").arg(toDisplayUnit(nomVal, m_unitSystem), 0, 'f', decimals).arg(unitStr),
            "--",
            QString("±%1").arg(toDisplayUnit(plusTol, m_unitSystem), 0, 'f', decimals),
            QString("PLANNED (0/%1 pts)").arg(df.points.size())
            });
        item->setForeground(4, QBrush(QColor("#e5c07b")));
        item->setData(0, ROLE_PLUS_TOL_MM, plusTol);
        item->setData(0, ROLE_MINUS_TOL_MM, minusTol);
        m_plannedDmisTreeItems.push_back(item);

        const int newIdx = static_cast<int>(m_dmisProgram.features.size()) - 1;
        if (!m_isDmisProgramActive || m_activeDmisFeatureIdx < 0) {
            m_isDmisProgramActive = true;
            startDmisGuidedFeature(newIdx);
        }

        const bool pathSafe = validateDmisFeaturePath(newIdx);

        if (m_autoRunDmisBtnHome) m_autoRunDmisBtnHome->setEnabled(true);
        if (m_autoRunDmisBtnCad)  m_autoRunDmisBtnCad->setEnabled(true);
        statusBar()->showMessage(
            QString("MCP queued feature '%1' (%2 pts, %3) — Pre-Flight: %4")
            .arg(QString::fromStdString(df.label))
            .arg(df.points.size())
            .arg(sampledFromCadUv ? QString("CAD Face #%1 UV").arg(faceIndex) : "Parametric")
            .arg(pathSafe ? "SAFE" : "COLLISION WARNING")
        );

        return QJsonObject{
            { "success", true },
            { "featureIndex", newIdx },
            { "faceIndex", faceIndex },
            { "sampledFromCadUv", sampledFromCadUv },
            { "featureType", QString::fromStdString(df.featureType) },
            { "boundarySub", QString::fromStdString(df.boundarySub) },
            { "datumLetter", QString::fromStdString(df.datumLetter) },
            { "nominalDiameter", df.nominalDiameter },
            { "pointCount", static_cast<int>(df.points.size()) },
            { "preFlightPathSafe", pathSafe }
        };
    }

    void MainWindow::onToggleMcpServerClicked() {
        if (!m_mcpPlugin) return;

        if (m_mcpPlugin->isRunning()) {
            m_mcpPlugin->stopServer();
            logCollisionEvent("MCP Server stopped by user (Local AI endpoint closed).", false, false);
            statusBar()->showMessage("MCP Server stopped — local AI endpoint closed.");
        }
        else {
            if (m_mcpPlugin->startServer(this, 8765)) {
                logCollisionEvent(
                    QString("MCP Server started on 127.0.0.1:%1").arg(m_mcpPlugin->serverPort()).toStdString(),
                    false, false
                );
                statusBar()->showMessage(QString("MCP Server listening on 127.0.0.1:%1").arg(m_mcpPlugin->serverPort()));
            }
            else {
                QMessageBox::warning(this, "MCP Server Error",
                    "Could not bind MCP Server to 127.0.0.1:8765. Verify that the port is not in use.");
            }
        }
        updateMcpButtonStyle();
    }

    void MainWindow::updateMcpButtonStyle() {
        if (!m_mcpStatusBtn || !m_mcpPlugin) return;

        const bool running = m_mcpPlugin->isRunning();
        m_mcpStatusBtn->setChecked(running);
        m_mcpStatusBtn->setText(running
            ? QString("🤖\nMCP :%1").arg(m_mcpPlugin->serverPort())
            : "🤖\nMCP: OFF");
        m_mcpStatusBtn->setToolTip(running
            ? QString("MCP Server active on 127.0.0.1:%1 — Click to disable external AI connection").arg(m_mcpPlugin->serverPort())
            : "MCP Server stopped — Click to start listening on 127.0.0.1:8765");

        if (running) {
            m_mcpStatusBtn->setStyleSheet(
                "QPushButton { background-color: #1e4620; color: #98c379; border: 1px solid #98c379; "
                "border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }"
                "QPushButton:hover { background-color: #276749; color: #ffffff; border: 1px solid #98c379; }"
            );
        }
        else {
            m_mcpStatusBtn->setStyleSheet(
                "QPushButton { background-color: #282c34; color: #e5c07b; border: 1px solid #e5c07b; "
                "border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }"
                "QPushButton:hover { background-color: #3e4451; color: #ffffff; border: 1px solid #e5c07b; }"
            );
        }
    }

    QJsonObject MainWindow::getCadFacesJson(const QJsonObject& filter) {
        if (!m_viewport || !m_viewport->hasCadModel()) {
            return QJsonObject{
                { "success", false },
                { "error", "No STEP CAD part model is currently loaded." },
                { "faces", QJsonArray{} }
            };
        }

        const TopoDS_Shape partShape = m_viewport->getCombinedCadShape();
        if (partShape.IsNull()) {
            return QJsonObject{
                { "success", false },
                { "error", "Combined CAD shape is empty." },
                { "faces", QJsonArray{} }
            };
        }

        const QString typeFilter = filter.value("surfaceType").toString("ALL").trimmed().toUpper();
        const int maxFaces = std::max(1, filter.value("maxFaces").toInt(100));

        QJsonArray facesArray;
        int faceIndex = 0;
        int matchedCount = 0;

        for (TopExp_Explorer exp(partShape, TopAbs_FACE); exp.More(); exp.Next(), ++faceIndex) {
            const TopoDS_Face face = TopoDS::Face(exp.Current());
            BRepAdaptor_Surface surf(face, true);
            const GeomAbs_SurfaceType geomType = surf.GetType();

            QString dmisType = "OTHER";
            if (geomType == GeomAbs_Plane)         dmisType = "PLANE";
            else if (geomType == GeomAbs_Cylinder) dmisType = "CYLNDR";
            else if (geomType == GeomAbs_Sphere)   dmisType = "SPHERE";
            else if (geomType == GeomAbs_Cone)     dmisType = "CONE";

            if (typeFilter != "ALL" && !typeFilter.isEmpty() && dmisType != typeFilter) {
                continue;
            }

            GProp_GProps props;
            BRepGProp::SurfaceProperties(face, props);
            const gp_Pnt centroid = props.CentreOfMass();
            const double areaMm2 = props.Mass();

            const bool isReversed = (face.Orientation() == TopAbs_REVERSED);
            const double orientSign = isReversed ? -1.0 : 1.0;

            QJsonObject faceObj;
            faceObj["faceIndex"] = faceIndex;
            faceObj["surfaceType"] = dmisType;
            faceObj["areaMm2"] = std::round(areaMm2 * 100.0) / 100.0;
            faceObj["centroid"] = QJsonObject{
                { "x", std::round(centroid.X() * 10000.0) / 10000.0 },
                { "y", std::round(centroid.Y() * 10000.0) / 10000.0 },
                { "z", std::round(centroid.Z() * 10000.0) / 10000.0 }
            };

            if (geomType == GeomAbs_Plane) {
                const gp_Pln pln = surf.Plane();
                const gp_Dir n = pln.Axis().Direction();
                faceObj["boundarySub"] = "UNBND";
                faceObj["normal"] = QJsonObject{
                    { "i", std::round(n.X() * orientSign * 10000.0) / 10000.0 },
                    { "j", std::round(n.Y() * orientSign * 10000.0) / 10000.0 },
                    { "k", std::round(n.Z() * orientSign * 10000.0) / 10000.0 }
                };
            }
            else if (geomType == GeomAbs_Cylinder) {
                const gp_Cylinder cyl = surf.Cylinder();
                const gp_Dir axis = cyl.Axis().Direction();
                const gp_Pnt loc = cyl.Location();

                const gp_Vec toCentroid(loc, centroid);
                const double axialProj = toCentroid.Dot(gp_Vec(axis));
                const gp_Pnt axisCenter = loc.Translated(gp_Vec(axis).Multiplied(axialProj));

                faceObj["boundarySub"] = isReversed ? "INNER" : "OUTER";
                faceObj["nominalDiameter"] = std::round(cyl.Radius() * 2.0 * 10000.0) / 10000.0;
                faceObj["axisCenter"] = QJsonObject{
                    { "x", std::round(axisCenter.X() * 10000.0) / 10000.0 },
                    { "y", std::round(axisCenter.Y() * 10000.0) / 10000.0 },
                    { "z", std::round(axisCenter.Z() * 10000.0) / 10000.0 }
                };
                faceObj["axis"] = QJsonObject{
                    { "i", std::round(axis.X() * 10000.0) / 10000.0 },
                    { "j", std::round(axis.Y() * 10000.0) / 10000.0 },
                    { "k", std::round(axis.Z() * 10000.0) / 10000.0 }
                };
            }
            else if (geomType == GeomAbs_Sphere) {
                const gp_Sphere sph = surf.Sphere();
                const gp_Pnt center = sph.Location();
                faceObj["boundarySub"] = isReversed ? "INNER" : "OUTER";
                faceObj["nominalDiameter"] = std::round(sph.Radius() * 2.0 * 10000.0) / 10000.0;
                faceObj["sphereCenter"] = QJsonObject{
                    { "x", std::round(center.X() * 10000.0) / 10000.0 },
                    { "y", std::round(center.Y() * 10000.0) / 10000.0 },
                    { "z", std::round(center.Z() * 10000.0) / 10000.0 }
                };
            }
            else if (geomType == GeomAbs_Cone) {
                const gp_Cone cone = surf.Cone();
                const gp_Dir axis = cone.Axis().Direction();
                faceObj["boundarySub"] = isReversed ? "INNER" : "OUTER";
                faceObj["semiAngleDeg"] = std::round((cone.SemiAngle() * 180.0 / 3.14159265358979323846) * 1000.0) / 1000.0;
                faceObj["axis"] = QJsonObject{
                    { "i", std::round(axis.X() * 10000.0) / 10000.0 },
                    { "j", std::round(axis.Y() * 10000.0) / 10000.0 },
                    { "k", std::round(axis.Z() * 10000.0) / 10000.0 }
                };
            }

            facesArray.append(faceObj);
            if (++matchedCount >= maxFaces) {
                break;
            }
        }

        return QJsonObject{
            { "success", true },
            { "totalFacesScanned", faceIndex },
            { "returnedFacesCount", matchedCount },
            { "faces", facesArray }
        };
    }

    QJsonObject MainWindow::runDmisPlaybackJson(const QJsonObject& params) {
        const QString action = params.value("action").toString("start").trimmed().toLower();

        if (m_dmisProgram.features.empty()) {
            return QJsonObject{
                { "success", false },
                { "error", "No DMIS features are loaded or queued for playback." }
            };
        }

        if (action == "stop") {
            stopDmisAutoRun();
            statusBar()->showMessage("MCP stopped DMIS simulation playback.");
            return QJsonObject{
                { "success", true },
                { "state", "stopped" }
            };
        }
        else if (action == "reset") {
            stopDmisAutoRun();
            finishFeatureBuffer();
            m_isDmisProgramActive = true;
            startDmisGuidedFeature(0, false);
            statusBar()->showMessage("MCP reset DMIS simulation playback to Feature #1.");
            return QJsonObject{
                { "success", true },
                { "state", "reset" }
            };
        }

        const QJsonObject preFlight = runPreFlightCheckJson();
        if (!m_isDmisProgramActive || m_activeDmisFeatureIdx < 0 ||
            m_activeDmisFeatureIdx >= static_cast<int>(m_dmisProgram.features.size())) {
            m_isDmisProgramActive = true;
            startDmisGuidedFeature(0, false);
        }

        if (!m_dmisPlaybackTimer || !m_dmisPlaybackTimer->isActive()) {
            onToggleAutoRunDmisClicked();
        }

        return QJsonObject{
            { "success", true },
            { "state", "running" },
            { "featureCount", static_cast<int>(m_dmisProgram.features.size()) },
            { "preFlightSummary", preFlight }
        };
    }


    QJsonObject MainWindow::exportInspectionFileJson(const QJsonObject& params) {
        const QString fmt = params.value("format").toString("dmis").trimmed().toLower();
        QString partName = params.value("partName").toString("JLS-PART-001").trimmed();
        if (partName.isEmpty()) partName = "JLS-PART-001";

        if (m_solvedFeatures.empty() && m_dmisProgram.features.empty()) {
            return QJsonObject{
                { "success", false },
                { "error", "No solved or planned features exist to export." }
            };
        }

        QString ext = ".dmis";
        if (fmt == "pdf") ext = ".pdf";
        else if (fmt == "qif") ext = ".qif";
        else if (fmt == "csv") ext = ".csv";
        else if (fmt == "html") ext = ".html";
        else if (fmt != "dmis") {
            return QJsonObject{
                { "success", false },
                { "error", "Unsupported format '" + fmt + "'. Use dmis, qif, pdf, csv, or html." }
            };
        }

        QString filePath = params.value("filePath").toString().trimmed();
        if (filePath.isEmpty()) {
            QDir exportDir(QCoreApplication::applicationDirPath());
            if (!exportDir.exists("exports")) {
                exportDir.mkpath("exports");
            }
            exportDir.cd("exports");
            filePath = exportDir.filePath(partName + ext);
        }
        else if (!filePath.endsWith(ext, Qt::CaseInsensitive)) {
            filePath += ext;
        }

        ExportResult expRes;
        if (fmt == "dmis") {
            expRes = InspectionReportExporter::exportDmis(filePath, buildDmisExportContext(partName));
        }
        else {
            const auto rows = collectInspectionReportRows();
            if (fmt == "qif") {
                expRes = InspectionReportExporter::exportQif(filePath, partName, rows);
            }
            else if (fmt == "pdf") {
                ReportMetadata meta;
                meta.partName = partName;
                meta.templateStyle = params.value("templateStyle").toString("standard").trimmed().toLower();
                meta.customerName = params.value("customerName").toString("AeroCorp Industries").trimmed();
                meta.poNumber = params.value("poNumber").toString("PO-48920").trimmed();
                meta.inspectorName = params.value("inspectorName").toString("Jason Sample (Quality Manager)").trimmed();
                meta.batchNumber = params.value("batchNumber").toString("LOT-2026-05").trimmed();
                meta.effectiveProbeRadiusMm = m_effectiveProbeRadius;
                meta.includeCertificateBanner = true;
                expRes = InspectionReportExporter::exportPdf(filePath, meta, rows);
            }
            else if (fmt == "csv") {
                expRes = InspectionReportExporter::exportCsv(filePath, rows);
            }
            else {
                ReportMetadata meta;
                meta.partName = partName;
                meta.effectiveProbeRadiusMm = m_effectiveProbeRadius;
                expRes = InspectionReportExporter::exportHtml(filePath, meta, rows);
            }
        }

        if (!expRes.success) {
            return QJsonObject{ { "success", false }, { "error", expRes.error } };
        }

        statusBar()->showMessage("MCP exported " + fmt.toUpper() + " file to: " + expRes.filePath);

        return QJsonObject{
            { "success", true },
            { "format", fmt },
            { "partName", partName },
            { "filePath", expRes.filePath },
            { "solvedFeatureCount", static_cast<int>(m_solvedFeatures.size()) },
            { "plannedFeatureCount", static_cast<int>(m_dmisProgram.features.size()) }
        };
    }

    QJsonObject MainWindow::solve321AlignmentJson(const QJsonObject& params) {
        if (m_solvedFeatures.empty()) {
            return QJsonObject{
                { "success", false },
                { "error", "No solved features exist to establish a 3-2-1 coordinate alignment." }
            };
        }

        // If explicit feature IDs/indices are provided, assign them as Datums A, B, and C
        if (params.contains("datumAFeatureId") && params.contains("datumBFeatureId") && params.contains("datumCFeatureId")) {
            const int idA = params.value("datumAFeatureId").toInt();
            const int idB = params.value("datumBFeatureId").toInt();
            const int idC = params.value("datumCFeatureId").toInt();

            assignFeatureAsDatum(idA, "A", false);
            assignFeatureAsDatum(idB, "B", false);
            assignFeatureAsDatum(idC, "C", false);
        }

        const bool solved = tryAutoSolve321Alignment(false);
        if (!solved) {
            return QJsonObject{
                { "success", false },
                { "error", "Could not solve 3-2-1 alignment. Ensure Datums A, B, and C are assigned and geometrically valid." }
            };
        }

        return QJsonObject{
            { "success", true },
            { "isPartAligned321", m_isPartAligned },
            { "datumAFeatureId", m_datumAFeatureId },
            { "datumBFeatureId", m_datumBFeatureId },
            { "datumCFeatureId", m_datumCFeatureId }
        };
    }

    QJsonObject MainWindow::evaluateGdtCalloutJson(const QJsonObject& params) {
        if (m_solvedFeatures.empty()) {
            return QJsonObject{
                { "success", false },
                { "error", "No solved features are available to evaluate." }
            };
        }

        const int targetId = params.value("targetFeatureId").toInt(-1);
        const int datumId = params.value("datumFeatureId").toInt(m_datumAFeatureId);

        const MeasuredFeature* targetFeat = nullptr;
        const MeasuredFeature* datumFeat = nullptr;
        for (const auto& mf : m_solvedFeatures) {
            if (mf.id == targetId) targetFeat = &mf;
            if (mf.id == datumId)  datumFeat = &mf;
        }
        if (!targetFeat) {
            targetFeat = &m_solvedFeatures.back();
        }

        GdtCalloutRequest req;
        req.calloutType = params.value("calloutType").toString("POSITION").trimmed().toStdString();
        req.targetFeature = *targetFeat;
        if (datumFeat) {
            req.hasDatumFeature = true;
            req.datumFeature = *datumFeat;
        }
        if (m_featureDmisHits.count(targetFeat->id)) {
            req.targetHits = m_featureDmisHits[targetFeat->id];
        }
        req.toleranceMm = std::max(0.0001, params.value("toleranceMm").toDouble(m_defaultTolMm * 2.0));
        req.materialCondition = params.value("materialCondition").toString("RFS").trimmed().toStdString();
        req.axesMode = params.value("axesMode").toString("XY").trimmed().toStdString();
        req.isInternalBore = params.value("isInternalBore").toBool(true);
        req.nominalSizeMm = params.value("nominalSizeMm").toDouble(targetFeat->diameter);
        req.sizePlusTolMm = params.value("sizePlusTolMm").toDouble(m_defaultTolMm);
        req.sizeMinusTolMm = params.value("sizeMinusTolMm").toDouble(m_defaultTolMm);

        for (int i = 0; i < m_featureTree->topLevelItemCount(); ++i) {
            QTreeWidgetItem* top = m_featureTree->topLevelItem(i);
            if (top && top->data(0, ROLE_FEATURE_ID).isValid() && top->data(0, ROLE_FEATURE_ID).toInt() == targetFeat->id) {
                if (!params.contains("nominalSizeMm") && top->data(0, ROLE_NOMINAL_MM).isValid()) {
                    const double treeNom = top->data(0, ROLE_NOMINAL_MM).toDouble();
                    if (treeNom > 0.0) req.nominalSizeMm = treeNom;
                }
                if (!params.contains("sizePlusTolMm") && top->data(0, ROLE_PLUS_TOL_MM).isValid()) {
                    req.sizePlusTolMm = top->data(0, ROLE_PLUS_TOL_MM).toDouble();
                }
                if (!params.contains("sizeMinusTolMm") && top->data(0, ROLE_MINUS_TOL_MM).isValid()) {
                    req.sizeMinusTolMm = top->data(0, ROLE_MINUS_TOL_MM).toDouble();
                }
                break;
            }
        }

        if (params.contains("basicX")) { req.hasBasicX = true; req.basicX = params.value("basicX").toDouble(); }
        if (params.contains("basicY")) { req.hasBasicY = true; req.basicY = params.value("basicY").toDouble(); }
        if (params.contains("basicZ")) { req.hasBasicZ = true; req.basicZ = params.value("basicZ").toDouble(); }
        req.isPartAligned = m_isPartAligned;
        req.pcsMatrix = m_pcsMatrix;

        const GdtCalloutResult res = GdtEvaluator::evaluate(req);
        if (!res.success) {
            return QJsonObject{
                { "success", false },
                { "error", QString::fromStdString(res.errorMessage) }
            };
        }

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";
        const QString calloutType = QString::fromStdString(res.canonicalType);
        const QString matCond = QString::fromStdString(res.materialCondition);
        const QString axesMode = QString::fromStdString(res.axesMode);

        QString fcfText;
        QString titlePrefix;
        QJsonObject detailsJson;
        const QString datLabel = datumFeat
            ? (m_featureDatumLetters.count(datumFeat->id) ? m_featureDatumLetters[datumFeat->id] : QString::fromStdString(datumFeat->name))
            : QString("MCS");

        if (calloutType == "POSITION") {
            const QString mcTag = (matCond == "MMC") ? " (M)" : (matCond == "LMC" ? " (L)" : "");
            const QString datRefs = m_isPartAligned ? " | A | B | C" : " | MCS";
            fcfText = QString("⊕ Ø%1%2%3")
                .arg(toDisplayUnit(res.geometricToleranceMm, m_unitSystem), 0, 'f', decimals)
                .arg(mcTag, datRefs);
            titlePrefix = QString("⊕ True Pos [%1]").arg(QString::fromStdString(targetFeat->name));

            detailsJson["basicMm"] = QJsonArray{ res.basicPcsMm.x(), res.basicPcsMm.y(), res.basicPcsMm.z() };
            detailsJson["actualPcsMm"] = QJsonArray{ res.actualPcsMm.x(), res.actualPcsMm.y(), res.actualPcsMm.z() };
            detailsJson["deltaMm"] = QJsonArray{ res.deltaMm.x(), res.deltaMm.y(), res.deltaMm.z() };
            detailsJson["radialOffsetMm"] = res.radialOffsetMm;
            detailsJson["bonusToleranceMm"] = res.bonusToleranceMm;
            detailsJson["sizeOutOfTolerance"] = res.sizeOutOfTolerance;
            detailsJson["axesMode"] = axesMode;
        }
        else if (calloutType == "PERPENDICULARITY") {
            fcfText = QString("⊥ %1 | %2")
                .arg(toDisplayUnit(res.geometricToleranceMm, m_unitSystem), 0, 'f', decimals)
                .arg(datLabel);
            titlePrefix = QString("⊥ Perp [%1 → %2]").arg(QString::fromStdString(targetFeat->name), datLabel);
            detailsJson["angularErrorDeg"] = res.angularErrorDeg;
            detailsJson["evaluatedSpanMm"] = res.evaluatedSpanMm;
        }
        else if (calloutType == "PARALLELISM") {
            fcfText = QString("∥ %1 | %2")
                .arg(toDisplayUnit(res.geometricToleranceMm, m_unitSystem), 0, 'f', decimals)
                .arg(datLabel);
            titlePrefix = QString("∥ Parallel [%1 → %2]").arg(QString::fromStdString(targetFeat->name), datLabel);
            detailsJson["angularErrorDeg"] = res.angularErrorDeg;
            detailsJson["evaluatedSpanMm"] = res.evaluatedSpanMm;
        }
        else {
            fcfText = QString("◎ Ø%1 | %2")
                .arg(toDisplayUnit(res.geometricToleranceMm, m_unitSystem), 0, 'f', decimals)
                .arg(datLabel);
            titlePrefix = QString("◎ Concentricity [%1 → %2]").arg(QString::fromStdString(targetFeat->name), datLabel);
            detailsJson["radialEccentricityMm"] = res.radialEccentricityMm;
        }

        playSolveChime(res.passed);

        auto* gdtItem = new QTreeWidgetItem(m_featureTree, { titlePrefix, "", "", "", "" });
        applyEvaluationToTreeItem(gdtItem, res.actualErrorMm, true, 0.0, res.totalAllowedToleranceMm, res.totalAllowedToleranceMm);
        if (res.sizeOutOfTolerance && res.actualErrorMm <= res.totalAllowedToleranceMm + 1e-7) {
            gdtItem->setText(4, "FAIL (SIZE OUT OF TOL)");
            gdtItem->setForeground(4, QBrush(QColor("#e06c75")));
        }
        gdtItem->setText(1, fcfText);

        if (res.bonusToleranceMm > 1e-6) {
            gdtItem->setText(3, QString("Ø%1 (+%2 Bonus)")
                .arg(toDisplayUnit(res.totalAllowedToleranceMm, m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(res.bonusToleranceMm, m_unitSystem), 0, 'f', decimals));
        }
        else {
            gdtItem->setText(3, QString("%1%2")
                .arg((calloutType == "POSITION" || calloutType == "CONCENTRICITY") ? "Ø" : "")
                .arg(toDisplayUnit(res.totalAllowedToleranceMm, m_unitSystem), 0, 'f', decimals));
        }

        if (calloutType == "POSITION") {
            new QTreeWidgetItem(gdtItem, {
                "Basic Target (X, Y, Z)",
                QString("(%1, %2, %3)%4")
                    .arg(toDisplayUnit(res.basicPcsMm.x(), m_unitSystem), 0, 'f', decimals)
                    .arg(toDisplayUnit(res.basicPcsMm.y(), m_unitSystem), 0, 'f', decimals)
                    .arg(toDisplayUnit(res.basicPcsMm.z(), m_unitSystem), 0, 'f', decimals)
                    .arg(unitStr),
                QString("(%1, %2, %3)%4")
                    .arg(toDisplayUnit(res.actualPcsMm.x(), m_unitSystem), 0, 'f', decimals)
                    .arg(toDisplayUnit(res.actualPcsMm.y(), m_unitSystem), 0, 'f', decimals)
                    .arg(toDisplayUnit(res.actualPcsMm.z(), m_unitSystem), 0, 'f', decimals)
                    .arg(unitStr),
                "--",
                m_isPartAligned ? "PCS" : "MCS"
                });

            QStringList deltaParts;
            if (axesMode.contains("X")) deltaParts << QString("dX=%1").arg(toDisplayUnit(res.deltaMm.x(), m_unitSystem), 0, 'f', decimals);
            if (axesMode.contains("Y")) deltaParts << QString("dY=%1").arg(toDisplayUnit(res.deltaMm.y(), m_unitSystem), 0, 'f', decimals);
            if (axesMode.contains("Z")) deltaParts << QString("dZ=%1").arg(toDisplayUnit(res.deltaMm.z(), m_unitSystem), 0, 'f', decimals);
            deltaParts << QString("R=%1%2").arg(toDisplayUnit(res.radialOffsetMm, m_unitSystem), 0, 'f', decimals).arg(unitStr);

            new QTreeWidgetItem(gdtItem, {
                "Delta (" + axesMode + ", Radial)",
                "--",
                deltaParts.join(", "),
                "--",
                res.sizeOutOfTolerance ? "SIZE FAIL" : "OFFSET"
                });
        }
        else if (res.hasAngularError) {
            new QTreeWidgetItem(gdtItem, {
                "3D Angular Tilt / Span",
                "--",
                QString("%1° over %2%3")
                    .arg(res.angularErrorDeg, 0, 'f', 4)
                    .arg(toDisplayUnit(res.evaluatedSpanMm, m_unitSystem), 0, 'f', decimals)
                    .arg(unitStr),
                "--",
                "ORIENT"
                });
        }

        gdtItem->setExpanded(true);
        statusBar()->showMessage(QString("Evaluated %1 — Actual: %2%3 vs Allowed: %4%3 (%5)")
            .arg(titlePrefix)
            .arg(toDisplayUnit(res.actualErrorMm, m_unitSystem), 0, 'f', decimals)
            .arg(unitStr)
            .arg(toDisplayUnit(res.totalAllowedToleranceMm, m_unitSystem), 0, 'f', decimals)
            .arg(res.passed ? "PASS" : "FAIL"));

        return QJsonObject{
            { "success", true },
            { "calloutType", calloutType },
            { "featureControlFrame", fcfText },
            { "actualErrorMm", res.actualErrorMm },
            { "geometricToleranceMm", res.geometricToleranceMm },
            { "bonusToleranceMm", res.bonusToleranceMm },
            { "totalAllowedToleranceMm", res.totalAllowedToleranceMm },
            { "passed", res.passed },
            { "details", detailsJson }
        };
    }

    QJsonObject MainWindow::reverseEngineerPartJson(const QJsonObject& params) {
        ReverseEngineeringInput req;
        req.mode = params.value("mode").toString("PRISMATIC_SOLID").trimmed().toUpper();
        req.filePath = params.value("filePath").toString().trimmed();
        req.thicknessMm = std::max(1.0, params.value("thicknessMm").toDouble(15.0));
        req.edgeMarginMm = std::max(0.0, params.value("edgeMarginMm").toDouble(10.0));
        req.usePcsCoordinates = params.value("usePcsCoordinates").toBool(m_isPartAligned);
        req.isPartAligned = m_isPartAligned;
        req.pcsMatrix = m_pcsMatrix;
        req.unitSystem = m_unitSystem;
        req.solvedFeatures = m_solvedFeatures;
        req.featureDmisHits = m_featureDmisHits;
        req.recordedHits = m_recordedHits;

        const bool loadIntoViewport = params.value("loadIntoViewport").toBool(true);
        const ReverseEngineeringResult res = ReverseEngineeringExporter::exportPart(req);
        if (!res.success) {
            return QJsonObject{ { "success", false }, { "error", res.error } };
        }

        if (res.mode == "DXF_2D_PROFILE") {
            statusBar()->showMessage(QString("Exported 2D DXF (%1 circles, %2 lines, %3 points) -> %4")
                .arg(res.circlesExported).arg(res.linesExported).arg(res.pointsExported).arg(res.outputFilePath));
            return res.toJson();
        }

        if (loadIntoViewport && m_viewport) {
            m_viewport->loadStepFile(res.outputFilePath);
            m_loadedStepFilePath = res.outputFilePath;
        }
        statusBar()->showMessage(QString("Reverse Engineered %1 (%2 bored features cut) -> %3")
            .arg(res.mode).arg(res.holesCut).arg(res.outputFilePath));

        QJsonObject out = res.toJson();
        out["loadedIntoViewport"] = loadIntoViewport;
        return out;
    }

    QJsonObject MainWindow::saveProjectJson(const QJsonObject& params) {
        const QString rawFilePath = params.value("filePath").toString().trimmed();

        QJsonObject root;
        root["format"] = "OpenCMM_Project";
        root["version"] = "1.0";
        root["savedAt"] = QDateTime::currentDateTime().toString(Qt::ISODate);
        root["units"] = (m_unitSystem == UnitSystem::Millimeters) ? "mm" : "in";
        root["defaultTolMm"] = m_defaultTolMm;
        root["loadedStepFilePath"] = m_loadedStepFilePath;
        root["machinePackagePath"] = m_machinePackagePath;
        root["featureCounter"] = m_featureCounter;

        // 1. Stylus Calibration & Probe Library State
        QJsonObject solvedProbeMapObj;
        for (const auto& kv : m_solvedFeatureProbeIds) {
            solvedProbeMapObj[QString::number(kv.first)] = kv.second;
        }
        QJsonObject plannedProbeMapObj;
        for (const auto& kv : m_plannedFeatureProbeIds) {
            plannedProbeMapObj[QString::fromStdString(kv.first)] = kv.second;
        }
        root["probeCalibration"] = QJsonObject{
            { "activeProbeId", m_activeProbeId },
            { "isProbeCalibrated", m_isProbeCalibrated },
            { "certifiedBallDiameterMm", m_certifiedBallDiameterMm },
            { "effectiveProbeRadiusMm", m_effectiveProbeRadius },
            { "lastProbeLobingMm", m_lastProbeLobingMm },
            { "stemRadiusMm", m_activeProbeStemRadiusMm },
            { "stemLengthMm", m_activeProbeStemLengthMm },
            { "tipOffsetMm", QJsonArray{ m_activeProbeOffsetMm.x(), m_activeProbeOffsetMm.y(), m_activeProbeOffsetMm.z() } },
            { "solvedFeatureProbeIds", solvedProbeMapObj },
            { "plannedFeatureProbeIds", plannedProbeMapObj }
        };

        // 2. 3-2-1 Alignment & Workplane State
        QJsonArray pcsArr;
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                pcsArr.append(m_pcsMatrix(r, c));
            }
        }
        root["alignment321"] = QJsonObject{
            { "isPartAligned", m_isPartAligned },
            { "alignBtnChecked", (m_alignStatusBtn && m_alignStatusBtn->isChecked()) },
            { "datumAFeatureId", m_datumAFeatureId },
            { "datumBFeatureId", m_datumBFeatureId },
            { "datumCFeatureId", m_datumCFeatureId },
            { "pcsMatrixRowMajor", pcsArr },
            { "hasCustomPlane", m_hasCustomPlane },
            { "customPlaneOrigin", QJsonArray{
                m_lastFittedPlaneFrame.origin.x(),
                m_lastFittedPlaneFrame.origin.y(),
                m_lastFittedPlaneFrame.origin.z()
            } },
            { "customPlaneNormal", QJsonArray{
                m_lastFittedPlaneFrame.wAxis.x(),
                m_lastFittedPlaneFrame.wAxis.y(),
                m_lastFittedPlaneFrame.wAxis.z()
            } }
        };

        // 3. Solved Metrology Features
        QJsonArray solvedArr;
        for (const auto& mf : m_solvedFeatures) {
            QJsonObject fObj;
            fObj["id"] = mf.id;
            fObj["name"] = QString::fromStdString(mf.name);
            fObj["kind"] = static_cast<int>(mf.kind);
            fObj["location"] = QJsonArray{ mf.location.x(), mf.location.y(), mf.location.z() };
            fObj["primaryVector"] = QJsonArray{ mf.primaryVector.x(), mf.primaryVector.y(), mf.primaryVector.z() };
            fObj["secondaryVector"] = QJsonArray{ mf.secondaryVector.x(), mf.secondaryVector.y(), mf.secondaryVector.z() };
            fObj["diameter"] = mf.diameter;
            fObj["formError"] = mf.formError;
            fObj["length"] = mf.length;
            fObj["refId"] = m_featureRefIds.count(mf.id) ? m_featureRefIds[mf.id] : QString();
            fObj["datumLetter"] = m_featureDatumLetters.count(mf.id) ? m_featureDatumLetters[mf.id] : QString();

            QJsonArray hitsArr;
            if (m_featureDmisHits.count(mf.id)) {
                for (const auto& h : m_featureDmisHits[mf.id]) {
                    hitsArr.append(QJsonObject{
                        { "sx", h.surfacePt.x() },{ "sy", h.surfacePt.y() },{ "sz", h.surfacePt.z() },
                        { "nx", h.normalVec.x() },{ "ny", h.normalVec.y() },{ "nz", h.normalVec.z() }
                        });
                }
            }
            fObj["dmisHits"] = hitsArr;
            solvedArr.append(fObj);
        }
        root["solvedFeatures"] = solvedArr;

        // 4. Planned DMIS Program Queue & Guided State
        QJsonArray dmisFeatArr;
        for (const auto& df : m_dmisProgram.features) {
            QJsonObject dfObj;
            dfObj["label"] = QString::fromStdString(df.label);
            dfObj["refId"] = QString::fromStdString(df.refId);
            dfObj["featureType"] = QString::fromStdString(df.featureType);
            dfObj["boundarySub"] = QString::fromStdString(df.boundarySub);
            dfObj["datumLetter"] = QString::fromStdString(df.datumLetter);
            dfObj["nomX"] = df.nomX;
            dfObj["nomY"] = df.nomY;
            dfObj["nomZ"] = df.nomZ;
            dfObj["nomI"] = df.nomI;
            dfObj["nomJ"] = df.nomJ;
            dfObj["nomK"] = df.nomK;
            dfObj["nominalDiameter"] = df.nominalDiameter;

            QJsonArray ptsArr;
            for (const auto& pt : df.points) {
                ptsArr.append(QJsonObject{
                    { "x", pt.x },{ "y", pt.y },{ "z", pt.z },
                    { "i", pt.i },{ "j", pt.j },{ "k", pt.k }
                    });
            }
            dfObj["points"] = ptsArr;
            dmisFeatArr.append(dfObj);
        }

        root["dmisProgram"] = QJsonObject{
            { "valid", m_dmisProgram.valid },
            { "stylusDiameterMm", m_dmisProgram.stylusDiameterMm },
            { "clearanceZMm", m_dmisProgram.clearanceZMm },
            { "has321Alignment", m_dmisProgram.datumAlignment.has321Alignment },
            { "isDmisProgramActive", m_isDmisProgramActive },
            { "activeDmisFeatureIdx", m_activeDmisFeatureIdx },
            { "activeDmisFeatureName", m_activeDmisFeatureName },
            { "activeDmisRefId", m_activeDmisRefId },
            { "features", dmisFeatArr }
        };

        // 5. Full Inspection Feature Tree Hierarchy (preserves GD&T rows, Relations, Custom Tols, Planned Items)
        QJsonArray treeItemsArr;
        for (int i = 0; i < m_featureTree->topLevelItemCount(); ++i) {
            QTreeWidgetItem* top = m_featureTree->topLevelItem(i);
            if (!top || top == m_activePointsGroup) continue;

            QJsonObject tObj;
            tObj["col0"] = top->text(0);
            tObj["col1"] = top->text(1);
            tObj["col2"] = top->text(2);
            tObj["col3"] = top->text(3);
            tObj["col4"] = top->text(4);
            tObj["col4Color"] = top->foreground(4).color().name();
            tObj["expanded"] = top->isExpanded();

            if (top->data(0, ROLE_FEATURE_ID).isValid()) {
                tObj["roleFeatureId"] = top->data(0, ROLE_FEATURE_ID).toInt();
            }
            if (top->data(0, ROLE_ACTUAL_MM).isValid()) {
                tObj["roleActualMm"] = top->data(0, ROLE_ACTUAL_MM).toDouble();
                tObj["roleHasNominal"] = top->data(0, ROLE_HAS_NOMINAL).toBool();
                tObj["roleNominalMm"] = top->data(0, ROLE_NOMINAL_MM).toDouble();
                tObj["rolePlusTolMm"] = top->data(0, ROLE_PLUS_TOL_MM).toDouble();
                tObj["roleMinusTolMm"] = top->data(0, ROLE_MINUS_TOL_MM).toDouble();
            }

            int plannedIdx = -1;
            for (size_t p = 0; p < m_plannedDmisTreeItems.size(); ++p) {
                if (m_plannedDmisTreeItems[p] == top) {
                    plannedIdx = static_cast<int>(p);
                    break;
                }
            }
            tObj["plannedDmisIdx"] = plannedIdx;
            tObj["isActiveDmisItem"] = (top == m_activeDmisTreeItem);

            QJsonArray childrenArr;
            for (int c = 0; c < top->childCount(); ++c) {
                QTreeWidgetItem* ch = top->child(c);
                QJsonObject cObj;
                cObj["col0"] = ch->text(0);
                cObj["col1"] = ch->text(1);
                cObj["col2"] = ch->text(2);
                cObj["col3"] = ch->text(3);
                cObj["col4"] = ch->text(4);
                cObj["col4Color"] = ch->foreground(4).color().name();
                if (ch->data(0, ROLE_ACTUAL_MM).isValid()) {
                    cObj["roleActualMm"] = ch->data(0, ROLE_ACTUAL_MM).toDouble();
                    cObj["roleHasNominal"] = ch->data(0, ROLE_HAS_NOMINAL).toBool();
                    cObj["roleNominalMm"] = ch->data(0, ROLE_NOMINAL_MM).toDouble();
                    cObj["rolePlusTolMm"] = ch->data(0, ROLE_PLUS_TOL_MM).toDouble();
                    cObj["roleMinusTolMm"] = ch->data(0, ROLE_MINUS_TOL_MM).toDouble();
                }
                childrenArr.append(cObj);
            }
            tObj["children"] = childrenArr;
            treeItemsArr.append(tObj);
        }
        root["treeItems"] = treeItemsArr;

        // 6. Active Unsolved Probe Hit Buffer
        QJsonArray activeBufferArr;
        for (size_t i = 0; i < m_recordedHits.size(); ++i) {
            const Eigen::Vector3d& h = m_recordedHits[i];
            Eigen::Vector3d sp = h;
            Eigen::Vector3d nv(0.0, 0.0, 1.0);
            if (i < m_recordedDmisHits.size()) {
                sp = m_recordedDmisHits[i].surfacePt;
                nv = m_recordedDmisHits[i].normalVec;
            }
            activeBufferArr.append(QJsonObject{
                { "rx", h.x() },{ "ry", h.y() },{ "rz", h.z() },
                { "sx", sp.x() },{ "sy", sp.y() },{ "sz", sp.z() },
                { "nx", nv.x() },{ "ny", nv.y() },{ "nz", nv.z() }
                });
        }
        root["activeProbeBuffer"] = activeBufferArr;

        const ProjectIoResult ioRes = ProjectSerializer::writeProjectFile(rawFilePath, root);
        if (!ioRes.success) {
            return QJsonObject{
                { "success", false },
                { "error", ioRes.error }
            };
        }

        statusBar()->showMessage(QString("Saved OpenCMM Workspace Project (%1 solved features) -> %2")
            .arg(m_solvedFeatures.size())
            .arg(ioRes.filePath));

        return QJsonObject{
            { "success", true },
            { "filePath", ioRes.filePath },
            { "solvedFeaturesCount", static_cast<int>(m_solvedFeatures.size()) },
            { "plannedFeaturesCount", static_cast<int>(m_dmisProgram.features.size()) },
            { "activeBufferHitsCount", static_cast<int>(m_recordedHits.size()) }
        };
    }

    QJsonObject MainWindow::loadProjectJson(const QJsonObject& params) {
        const ProjectIoResult ioRes = ProjectSerializer::readProjectFile(params.value("filePath").toString());
        if (!ioRes.success) {
            return QJsonObject{
                { "success", false },
                { "error", ioRes.error }
            };
        }
        const QString filePath = ioRes.filePath;
        const QJsonObject& root = ioRes.document;

        stopDmisAutoRun();
        finishFeatureBuffer();

        // Clear current workspace state
        m_solvedFeatures.clear();
        m_featureDmisHits.clear();
        m_featureRefIds.clear();
        m_featureDatumLetters.clear();
        m_solvedFeatureProbeIds.clear();
        m_plannedFeatureProbeIds.clear();
        m_plannedDmisTreeItems.clear();
        m_activeDmisTreeItem = nullptr;
        m_hasArmedCadNominal = false;
        m_loadedStepFilePath.clear();
        m_dmisProgram = DmisProgramData{};

        for (int i = m_featureTree->topLevelItemCount() - 1; i >= 0; --i) {
            QTreeWidgetItem* top = m_featureTree->topLevelItem(i);
            if (top != m_activePointsGroup) {
                delete m_featureTree->takeTopLevelItem(i);
            }
        }

        if (m_viewport) {
            m_viewport->clearCadModels();
            m_viewport->clearFittedFeatures();
            m_viewport->clearHitMarkers();
            m_viewport->clearProgramTargetMarkers();
            m_viewport->clearPcsTriadVisual();
        }

        // 1. Units & Tolerances
        const QString savedUnitStr = root.value("units").toString("mm");
        const UnitSystem targetUnits = (savedUnitStr == "in") ? UnitSystem::Inches : UnitSystem::Millimeters;
        if (targetUnits != m_unitSystem) {
            onUnitToggled();
        }
        m_defaultTolMm = root.value("defaultTolMm").toDouble(m_defaultTolMm);
        m_featureCounter = std::max(1, root.value("featureCounter").toInt(1));

        // 2. Restore STEP Model if path exists
        const QString stepPath = root.value("loadedStepFilePath").toString().trimmed();
        if (!stepPath.isEmpty() && QFile::exists(stepPath) && m_viewport) {
            m_viewport->loadStepFile(stepPath);
            m_loadedStepFilePath = stepPath;
        }

        // 3. Stylus Calibration & Probe Library State
        const QJsonObject calObj = root.value("probeCalibration").toObject();
        if (!calObj.isEmpty()) {
            const QString savedProbeId = calObj.value("activeProbeId").toString();
            if (!savedProbeId.isEmpty() && findProbeById(savedProbeId)) {
                setActiveProbeById(savedProbeId, false);
            }
            m_isProbeCalibrated = calObj.value("isProbeCalibrated").toBool(false);
            m_certifiedBallDiameterMm = calObj.value("certifiedBallDiameterMm").toDouble(25.4);
            m_effectiveProbeRadius = calObj.value("effectiveProbeRadiusMm").toDouble(1.5);
            m_lastProbeLobingMm = calObj.value("lastProbeLobingMm").toDouble(0.0);
            if (calObj.contains("stemRadiusMm")) {
                m_activeProbeStemRadiusMm = std::max(0.2, calObj.value("stemRadiusMm").toDouble(m_activeProbeStemRadiusMm));
            }
            if (calObj.contains("stemLengthMm")) {
                m_activeProbeStemLengthMm = std::max(2.0, calObj.value("stemLengthMm").toDouble(m_activeProbeStemLengthMm));
            }
            const QJsonArray offArr = calObj.value("tipOffsetMm").toArray();
            if (offArr.size() == 3) {
                m_activeProbeOffsetMm = Eigen::Vector3d(offArr[0].toDouble(), offArr[1].toDouble(), offArr[2].toDouble());
            }
            const QJsonObject solvedMap = calObj.value("solvedFeatureProbeIds").toObject();
            for (auto it = solvedMap.begin(); it != solvedMap.end(); ++it) {
                bool ok = false;
                const int fid = it.key().toInt(&ok);
                if (ok) m_solvedFeatureProbeIds[fid] = it.value().toString();
            }
            const QJsonObject plannedMap = calObj.value("plannedFeatureProbeIds").toObject();
            for (auto it = plannedMap.begin(); it != plannedMap.end(); ++it) {
                m_plannedFeatureProbeIds[it.key().toStdString()] = it.value().toString();
            }
            updateProbeStatusDisplay();
        }

        // 4. Restore 3-2-1 Alignment & Custom Workplane
        const QJsonObject alignObj = root.value("alignment321").toObject();
        m_isPartAligned = alignObj.value("isPartAligned").toBool(false);
        m_datumAFeatureId = alignObj.value("datumAFeatureId").toInt(-1);
        m_datumBFeatureId = alignObj.value("datumBFeatureId").toInt(-1);
        m_datumCFeatureId = alignObj.value("datumCFeatureId").toInt(-1);

        const QJsonArray pcsArr = alignObj.value("pcsMatrixRowMajor").toArray();
        if (pcsArr.size() == 16) {
            for (int r = 0; r < 4; ++r) {
                for (int c = 0; c < 4; ++c) {
                    m_pcsMatrix(r, c) = pcsArr[r * 4 + c].toDouble();
                }
            }
        }
        else {
            m_pcsMatrix = Eigen::Matrix4d::Identity();
        }

        if (m_alignStatusBtn) {
            const bool checked = m_isPartAligned && alignObj.value("alignBtnChecked").toBool(true);
            m_alignStatusBtn->setChecked(checked);
            if (checked) {
                m_alignStatusBtn->setText("🌐\nPCS (A-B-C)");
                m_alignStatusBtn->setStyleSheet(
                    "QPushButton { background-color: #1e4620; color: #98c379; border: 1px solid #98c379; "
                    "border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }");
            }
            else {
                m_alignStatusBtn->setText("🌐\nCoord: MCS");
                m_alignStatusBtn->setStyleSheet(
                    "QPushButton { background-color: #3a3f4b; color: #e5c07b; border: 1px solid #e5c07b; "
                    "border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }");
            }
        }

        if (m_isPartAligned && m_viewport) {
            m_viewport->setPcsTriadVisual(m_pcsMatrix, 45.0);
        }

        m_hasCustomPlane = alignObj.value("hasCustomPlane").toBool(false);
        if (m_hasCustomPlane) {
            const QJsonArray orig = alignObj.value("customPlaneOrigin").toArray();
            const QJsonArray norm = alignObj.value("customPlaneNormal").toArray();
            if (orig.size() == 3 && norm.size() == 3) {
                m_lastFittedPlaneFrame = WorkplaneFrame::fromPlane(
                    Eigen::Vector3d(orig[0].toDouble(), orig[1].toDouble(), orig[2].toDouble()),
                    Eigen::Vector3d(norm[0].toDouble(), norm[1].toDouble(), norm[2].toDouble())
                );
            }
        }

        // 5. Restore Solved Metrology Features & 3D Viewport Visuals
        const QJsonArray solvedArr = root.value("solvedFeatures").toArray();
        for (const QJsonValue& val : solvedArr) {
            const QJsonObject fObj = val.toObject();
            MeasuredFeature mf;
            mf.id = fObj.value("id").toInt();
            mf.name = fObj.value("name").toString().toStdString();
            const int rawKind = fObj.value("kind").toInt(0);
            mf.kind = (rawKind >= static_cast<int>(FeatureKind::Plane3D) && rawKind <= static_cast<int>(FeatureKind::Slot2D))
                ? static_cast<FeatureKind>(rawKind)
                : FeatureKind::Circle2D;

            const QJsonArray loc = fObj.value("location").toArray();
            const QJsonArray pv = fObj.value("primaryVector").toArray();
            const QJsonArray sv = fObj.value("secondaryVector").toArray();
            if (loc.size() == 3) mf.location = Eigen::Vector3d(loc[0].toDouble(), loc[1].toDouble(), loc[2].toDouble());
            if (pv.size() == 3)  mf.primaryVector = Eigen::Vector3d(pv[0].toDouble(), pv[1].toDouble(), pv[2].toDouble());
            if (sv.size() == 3)  mf.secondaryVector = Eigen::Vector3d(sv[0].toDouble(), sv[1].toDouble(), sv[2].toDouble());

            mf.diameter = fObj.value("diameter").toDouble(0.0);
            mf.formError = fObj.value("formError").toDouble(0.0);
            mf.length = fObj.value("length").toDouble(0.0);

            const QString refId = fObj.value("refId").toString();
            if (!refId.isEmpty()) m_featureRefIds[mf.id] = refId;

            const QString datLet = fObj.value("datumLetter").toString();
            if (!datLet.isEmpty()) m_featureDatumLetters[mf.id] = datLet;

            std::vector<DmisRecordedHit> dmisHits;
            const QJsonArray hitsArr = fObj.value("dmisHits").toArray();
            for (const QJsonValue& hVal : hitsArr) {
                const QJsonObject hObj = hVal.toObject();
                DmisRecordedHit dh;
                dh.surfacePt = Eigen::Vector3d(hObj.value("sx").toDouble(), hObj.value("sy").toDouble(), hObj.value("sz").toDouble());
                dh.normalVec = Eigen::Vector3d(hObj.value("nx").toDouble(), hObj.value("ny").toDouble(), hObj.value("nz").toDouble());
                dmisHits.push_back(dh);
                if (m_viewport) {
                    m_viewport->addHitPointMarker(dh.surfacePt.x(), dh.surfacePt.y(), dh.surfacePt.z());
                }
            }
            if (m_viewport && !dmisHits.empty()) {
                m_viewport->commitActiveHitMarkers();
            }

            m_featureDmisHits[mf.id] = dmisHits;
            m_solvedFeatures.push_back(mf);
            m_featureCounter = std::max(m_featureCounter, mf.id + 1);

            if (m_viewport) {
                if (mf.kind == FeatureKind::Plane3D) {
                    m_viewport->addFittedPlaneVisual(mf.id,
                        mf.location.x(), mf.location.y(), mf.location.z(),
                        mf.primaryVector.x(), mf.primaryVector.y(), mf.primaryVector.z());
                }
                else if (mf.kind == FeatureKind::Sphere3D) {
                    m_viewport->addFittedSphereVisual(mf.id,
                        mf.location.x(), mf.location.y(), mf.location.z(),
                        mf.diameter * 0.5);
                }
                else if (mf.kind == FeatureKind::Circle2D) {
                    m_viewport->addFittedCircleVisual(mf.id,
                        mf.location.x(), mf.location.y(), mf.location.z(),
                        mf.primaryVector.x(), mf.primaryVector.y(), mf.primaryVector.z(),
                        mf.diameter * 0.5);
                }
                else if (mf.kind == FeatureKind::Cylinder3D) {
                    m_viewport->addFittedCylinderVisual(mf.id,
                        mf.location.x(), mf.location.y(), mf.location.z(),
                        mf.primaryVector.x(), mf.primaryVector.y(), mf.primaryVector.z(),
                        mf.diameter * 0.5, std::max(4.0, mf.length));
                }
                else if (mf.kind == FeatureKind::Slot2D) {
                    m_viewport->addFittedSlotVisual(mf.id,
                        mf.location.x(), mf.location.y(), mf.location.z(),
                        mf.primaryVector.x(), mf.primaryVector.y(), mf.primaryVector.z(),
                        mf.secondaryVector.x(), mf.secondaryVector.y(), mf.secondaryVector.z(),
                        mf.diameter, std::max(mf.diameter, mf.length));
                }
                else if (mf.kind == FeatureKind::Line2D) {
                    double tMin = -20.0, tMax = 20.0;
                    if (dmisHits.size() >= 2) {
                        for (size_t i = 0; i < dmisHits.size(); ++i) {
                            const double t = (dmisHits[i].surfacePt - mf.location).dot(mf.primaryVector);
                            if (i == 0 || t < tMin) tMin = t;
                            if (i == 0 || t > tMax) tMax = t;
                        }
                    }
                    const Eigen::Vector3d p1 = mf.location + tMin * mf.primaryVector;
                    const Eigen::Vector3d p2 = mf.location + tMax * mf.primaryVector;
                    m_viewport->addFittedLineVisual(mf.id, p1.x(), p1.y(), p1.z(), p2.x(), p2.y(), p2.z());
                }
            }
        }

        // 6. Restore Planned DMIS Program Queue
        const QJsonObject dmisObj = root.value("dmisProgram").toObject();
        m_dmisProgram.valid = dmisObj.value("valid").toBool(false);
        m_dmisProgram.stylusDiameterMm = dmisObj.value("stylusDiameterMm").toDouble(m_effectiveProbeRadius * 2.0);
        m_dmisProgram.clearanceZMm = dmisObj.value("clearanceZMm").toDouble(100.0);
        m_dmisProgram.datumAlignment.has321Alignment = dmisObj.value("has321Alignment").toBool(false);
        m_isDmisProgramActive = dmisObj.value("isDmisProgramActive").toBool(false);
        m_activeDmisFeatureIdx = dmisObj.value("activeDmisFeatureIdx").toInt(-1);
        m_activeDmisFeatureName = dmisObj.value("activeDmisFeatureName").toString();
        m_activeDmisRefId = dmisObj.value("activeDmisRefId").toString();

        using DmisFeatureT = typename decltype(m_dmisProgram.features)::value_type;
        using DmisPointT = typename decltype(DmisFeatureT::points)::value_type;

        const QJsonArray dmisFeatArr = dmisObj.value("features").toArray();
        for (const QJsonValue& dfVal : dmisFeatArr) {
            const QJsonObject dfObj = dfVal.toObject();
            DmisFeatureT df;
            df.label = dfObj.value("label").toString().toStdString();
            df.refId = dfObj.value("refId").toString().toStdString();
            df.featureType = dfObj.value("featureType").toString().toStdString();
            df.boundarySub = dfObj.value("boundarySub").toString().toStdString();
            df.datumLetter = dfObj.value("datumLetter").toString().toStdString();
            df.nomX = dfObj.value("nomX").toDouble(0.0);
            df.nomY = dfObj.value("nomY").toDouble(0.0);
            df.nomZ = dfObj.value("nomZ").toDouble(0.0);
            df.nomI = dfObj.value("nomI").toDouble(0.0);
            df.nomJ = dfObj.value("nomJ").toDouble(0.0);
            df.nomK = dfObj.value("nomK").toDouble(1.0);
            df.nominalDiameter = dfObj.value("nominalDiameter").toDouble(0.0);

            const QJsonArray ptsArr = dfObj.value("points").toArray();
            for (const QJsonValue& pVal : ptsArr) {
                const QJsonObject pObj = pVal.toObject();
                DmisPointT pt{};
                pt.x = pObj.value("x").toDouble();
                pt.y = pObj.value("y").toDouble();
                pt.z = pObj.value("z").toDouble();
                pt.i = pObj.value("i").toDouble();
                pt.j = pObj.value("j").toDouble();
                pt.k = pObj.value("k").toDouble();
                df.points.push_back(pt);
            }
            m_dmisProgram.features.push_back(df);
        }

        m_plannedDmisTreeItems.assign(m_dmisProgram.features.size(), nullptr);

        // 7. Restore Inspection Feature Tree Items
        const QJsonArray treeItemsArr = root.value("treeItems").toArray();
        for (const QJsonValue& tVal : treeItemsArr) {
            const QJsonObject tObj = tVal.toObject();
            auto* top = new QTreeWidgetItem(m_featureTree, {
                tObj.value("col0").toString(),
                tObj.value("col1").toString(),
                tObj.value("col2").toString(),
                tObj.value("col3").toString(),
                tObj.value("col4").toString()
                });

            const QString col4Hex = tObj.value("col4Color").toString();
            if (!col4Hex.isEmpty()) {
                top->setForeground(4, QBrush(QColor(col4Hex)));
            }

            if (tObj.contains("roleFeatureId")) {
                top->setData(0, ROLE_FEATURE_ID, tObj.value("roleFeatureId").toInt());
            }
            if (tObj.contains("roleActualMm")) {
                applyEvaluationToTreeItem(
                    top,
                    tObj.value("roleActualMm").toDouble(),
                    tObj.value("roleHasNominal").toBool(true),
                    tObj.value("roleNominalMm").toDouble(),
                    tObj.value("rolePlusTolMm").toDouble(m_defaultTolMm),
                    tObj.value("roleMinusTolMm").toDouble(m_defaultTolMm)
                );
                // Preserve custom FCF text in Column 1 (e.g. GD&T callouts)
                top->setText(1, tObj.value("col1").toString());
                top->setText(3, tObj.value("col3").toString());
            }

            const int pIdx = tObj.value("plannedDmisIdx").toInt(-1);
            if (pIdx >= 0 && pIdx < static_cast<int>(m_plannedDmisTreeItems.size())) {
                m_plannedDmisTreeItems[pIdx] = top;
            }
            if (tObj.value("isActiveDmisItem").toBool(false)) {
                m_activeDmisTreeItem = top;
            }

            const QJsonArray childrenArr = tObj.value("children").toArray();
            for (const QJsonValue& cVal : childrenArr) {
                const QJsonObject cObj = cVal.toObject();
                auto* ch = new QTreeWidgetItem(top, {
                    cObj.value("col0").toString(),
                    cObj.value("col1").toString(),
                    cObj.value("col2").toString(),
                    cObj.value("col3").toString(),
                    cObj.value("col4").toString()
                    });
                const QString chCol4Hex = cObj.value("col4Color").toString();
                if (!chCol4Hex.isEmpty()) {
                    ch->setForeground(4, QBrush(QColor(chCol4Hex)));
                }
                if (cObj.contains("roleActualMm")) {
                    applyEvaluationToTreeItem(
                        ch,
                        cObj.value("roleActualMm").toDouble(),
                        cObj.value("roleHasNominal").toBool(true),
                        cObj.value("roleNominalMm").toDouble(),
                        cObj.value("rolePlusTolMm").toDouble(m_defaultTolMm),
                        cObj.value("roleMinusTolMm").toDouble(m_defaultTolMm)
                    );
                }
            }
            top->setExpanded(tObj.value("expanded").toBool(true));
        }

        // 8. Restore Active Unsolved Probe Hit Buffer
        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";
        const QJsonArray activeBufferArr = root.value("activeProbeBuffer").toArray();
        for (int i = 0; i < activeBufferArr.size(); ++i) {
            const QJsonObject bObj = activeBufferArr[i].toObject();
            const Eigen::Vector3d rPt(bObj.value("rx").toDouble(), bObj.value("ry").toDouble(), bObj.value("rz").toDouble());
            const Eigen::Vector3d sPt(bObj.value("sx").toDouble(), bObj.value("sy").toDouble(), bObj.value("sz").toDouble());
            const Eigen::Vector3d nVec(bObj.value("nx").toDouble(), bObj.value("ny").toDouble(), bObj.value("nz").toDouble());

            m_recordedHits.push_back(rPt);
            m_recordedDmisHits.push_back({ sPt, nVec });

            auto* hitItem = new QTreeWidgetItem(m_activePointsGroup, {
                QString("Hit #%1").arg(i + 1),
                "--",
                QString("(%1, %2, %3)%4")
                    .arg(toDisplayUnit(rPt.x(), m_unitSystem), 0, 'f', decimals)
                    .arg(toDisplayUnit(rPt.y(), m_unitSystem), 0, 'f', decimals)
                    .arg(toDisplayUnit(rPt.z(), m_unitSystem), 0, 'f', decimals)
                    .arg(unitStr),
                "--",
                "RECORDED"
                });
            hitItem->setForeground(4, QBrush(QColor("#61afef")));

            if (m_viewport) {
                m_viewport->addHitPointMarker(rPt.x(), rPt.y(), rPt.z());
            }
        }

        const int bufCount = static_cast<int>(m_recordedHits.size());
        m_hitCountLabel->setText(QString("Active Feature Hits: %1").arg(bufCount));
        if (m_activePointsGroup) {
            m_activePointsGroup->setText(2, QString("%1 pts").arg(bufCount));
            m_activePointsGroup->setExpanded(true);
        }

        updateDroDisplay();

        if (m_isDmisProgramActive && m_activeDmisFeatureIdx >= 0 &&
            m_activeDmisFeatureIdx < static_cast<int>(m_dmisProgram.features.size())) {
            updateDmisTargetVisuals();
            updateManualPromptBanner();
        }
        else {
            updateManualPromptBanner();
        }

        playSolveChime(true);
        statusBar()->showMessage(QString("Loaded OpenCMM Workspace Project (%1 solved features, %2 buffer hits) <- %3")
            .arg(m_solvedFeatures.size())
            .arg(m_recordedHits.size())
            .arg(filePath));

        return QJsonObject{
            { "success", true },
            { "filePath", filePath },
            { "solvedFeaturesLoaded", static_cast<int>(m_solvedFeatures.size()) },
            { "plannedFeaturesLoaded", static_cast<int>(m_dmisProgram.features.size()) },
            { "activeBufferHitsLoaded", static_cast<int>(m_recordedHits.size()) }
        };
    }

} // namespace OpenCMM
