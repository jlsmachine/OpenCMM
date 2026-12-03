// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later

#include "ui/MainWindow.h"
#include "ui/OcctViewport.h"

#include <QBrush>
#include <QCheckBox>
#include <QColor>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QStatusBar>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

namespace OpenCMM {

    void MainWindow::onCreateOfflineFeatureClicked() {
        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";
        const double toDisp = (m_unitSystem == UnitSystem::Millimeters) ? 1.0 : (1.0 / 25.4);
        const double toMm = (m_unitSystem == UnitSystem::Millimeters) ? 1.0 : 25.4;

        QDialog dlg(this);
        dlg.setWindowTitle("Create Offline Inspection Feature (DMIS Path Generator)");
        dlg.setMinimumWidth(480);

        auto* mainLayout = new QVBoxLayout(&dlg);
        auto* form = new QFormLayout();
        form->setSpacing(8);

        const int nextNum = static_cast<int>(m_dmisProgram.features.size() + m_solvedFeatures.size()) + 1;
        auto* labelEdit = new QLineEdit(QString("FEAT_%1").arg(nextNum), &dlg);

        auto* typeCombo = new QComboBox(&dlg);
        typeCombo->addItem("3D Cylinder (FEAT/CYLNDR)", "CYLNDR");
        typeCombo->addItem("2D Circle (FEAT/CIRCLE)", "CIRCLE");
        typeCombo->addItem("3D Plane (FEAT/PLANE)", "PLANE");
        typeCombo->addItem("3D Sphere (FEAT/SPHERE)", "SPHERE");
        typeCombo->addItem("2D Line (FEAT/LINE)", "LINE");

        auto* boundCombo = new QComboBox(&dlg);
        boundCombo->addItem("Internal Bore / Cavity (INNER)", "INNER");
        boundCombo->addItem("External Boss / Stud (OUTER)", "OUTER");
        boundCombo->addItem("Unbounded / Surface (UNBND)", "UNBND");

        auto* datumCombo = new QComboBox(&dlg);
        datumCombo->addItem("None (Inspection Feature Only)", "");
        datumCombo->addItem("Primary Datum A (Level +Z)", "A");
        datumCombo->addItem("Secondary Datum B (Rotate +X)", "B");
        datumCombo->addItem("Tertiary Datum C (Origin)", "C");

        auto* probeCombo = new QComboBox(&dlg);
        int activeProbeIdx = 0;
        const auto& allProbes = m_probeLibrary.probes();
        for (size_t i = 0; i < allProbes.size(); ++i) {
            const auto& p = allProbes[i];
            probeCombo->addItem(
                QString("%1 (R_eff: %2 mm)").arg(p.name).arg(p.effectiveRadiusMm, 0, 'f', 4),
                p.id
            );
            if (p.id == m_activeProbeId) activeProbeIdx = static_cast<int>(i);
        }
        probeCombo->setCurrentIndex(activeProbeIdx);

        auto makeCoordSpin = [&](double valMm) {
            auto* s = new QDoubleSpinBox(&dlg);
            s->setRange(-10000.0, 10000.0);
            s->setDecimals(decimals);
            s->setSuffix(unitStr);
            s->setValue(valMm * toDisp);
            return s;
            };

        auto makeVecSpin = [&](double val) {
            auto* s = new QDoubleSpinBox(&dlg);
            s->setRange(-1.0, 1.0);
            s->setSingleStep(0.1);
            s->setDecimals(5);
            s->setValue(val);
            return s;
            };

        auto* nomXSpin = makeCoordSpin(0.0);
        auto* nomYSpin = makeCoordSpin(0.0);
        auto* nomZSpin = makeCoordSpin(0.0);

        auto* nomISpin = makeVecSpin(0.0);
        auto* nomJSpin = makeVecSpin(0.0);
        auto* nomKSpin = makeVecSpin(1.0);

        auto* diamSpin = makeCoordSpin(20.0);
        diamSpin->setRange(0.1 * toDisp, 5000.0 * toDisp);

        auto* depthSpanSpin = makeCoordSpin(12.0);
        depthSpanSpin->setRange(-2000.0 * toDisp, 2000.0 * toDisp);
        depthSpanSpin->setToolTip("For Cylinders: axial depth span (negative = down into bore). For Planes/Lines: sampling spread/length.");

        auto* ptsPerRingSpin = new QSpinBox(&dlg);
        ptsPerRingSpin->setRange(2, 36);
        ptsPerRingSpin->setValue(4);

        auto* numRingsSpin = new QSpinBox(&dlg);
        numRingsSpin->setRange(1, 10);
        numRingsSpin->setValue(2);

        auto* useCadUvCheck = new QCheckBox("Sample touch points directly from selected 3D CAD face UV", &dlg);
        const bool hasCadFace = (m_viewport && m_viewport->hasSelectedCadFace());
        useCadUvCheck->setEnabled(hasCadFace);
        useCadUvCheck->setChecked(hasCadFace);

        auto* modeCombo = new QComboBox(&dlg);
        modeCombo->addItem("Add to Planned DMIS Program Queue (Offline Path)", 0);
        modeCombo->addItem("Simulate & Solve Immediately", 1);

        auto populateFromCadFace = [&]() {
            if (!m_viewport || !m_viewport->hasSelectedCadFace()) return;
            const CadFaceInfo& fi = m_viewport->lastSelectedFace();
            const QString st = QString::fromStdString(fi.surfaceType);

            nomXSpin->setValue(fi.centerOrCentroid.X() * toDisp);
            nomYSpin->setValue(fi.centerOrCentroid.Y() * toDisp);
            nomZSpin->setValue(fi.centerOrCentroid.Z() * toDisp);
            nomISpin->setValue(fi.normalOrAxis.X());
            nomJSpin->setValue(fi.normalOrAxis.Y());
            nomKSpin->setValue(fi.normalOrAxis.Z());

            if (st.contains("Cylinder")) {
                typeCombo->setCurrentIndex(0);
                boundCombo->setCurrentIndex(fi.isInternal ? 0 : 1);
                diamSpin->setValue(fi.nominalDiameter * toDisp);
                numRingsSpin->setValue(3);
                ptsPerRingSpin->setValue(4);
                labelEdit->setText(QString("CYL_%1").arg(nextNum));
            }
            else if (st.contains("Plane")) {
                typeCombo->setCurrentIndex(2);
                boundCombo->setCurrentIndex(2);
                numRingsSpin->setValue(1);
                ptsPerRingSpin->setValue(4);
                labelEdit->setText(QString("PLN_%1").arg(nextNum));
            }
            else if (st.contains("Sphere")) {
                typeCombo->setCurrentIndex(3);
                boundCombo->setCurrentIndex(fi.isInternal ? 0 : 1);
                diamSpin->setValue(fi.nominalDiameter * toDisp);
                numRingsSpin->setValue(1);
                ptsPerRingSpin->setValue(6);
                labelEdit->setText(QString("SPH_%1").arg(nextNum));
            }
            };

        if (hasCadFace) {
            populateFromCadFace();
        }

        connect(typeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), &dlg, [&](int idx) {
            const QString fType = typeCombo->itemData(idx).toString();
            const bool isCyl = (fType == "CYLNDR");
            const bool hasDiam = (fType == "CYLNDR" || fType == "CIRCLE" || fType == "SPHERE");
            diamSpin->setEnabled(hasDiam);
            numRingsSpin->setEnabled(isCyl);
            if (!isCyl) numRingsSpin->setValue(1);
            else if (numRingsSpin->value() < 2) numRingsSpin->setValue(2);
            });

        form->addRow("Feature Label:", labelEdit);
        form->addRow("Feature Type:", typeCombo);
        form->addRow("Boundary Subtype:", boundCombo);
        form->addRow("Assign Datum:", datumCombo);
        form->addRow("Stylus / Probe:", probeCombo);
        form->addRow("Nominal Center X:", nomXSpin);
        form->addRow("Nominal Center Y:", nomYSpin);
        form->addRow("Nominal Center Z:", nomZSpin);
        form->addRow("Axis / Normal I:", nomISpin);
        form->addRow("Axis / Normal J:", nomJSpin);
        form->addRow("Axis / Normal K:", nomKSpin);
        form->addRow("Nominal Ø:", diamSpin);
        form->addRow("Axial Depth / Span:", depthSpanSpin);
        form->addRow("Points per Ring:", ptsPerRingSpin);
        form->addRow("Depth Rings (Cyl):", numRingsSpin);
        form->addRow("", useCadUvCheck);
        form->addRow("Action:", modeCombo);

        mainLayout->addLayout(form);

        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
        connect(buttons, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
        mainLayout->addWidget(buttons);

        if (dlg.exec() != QDialog::Accepted) return;

        using DmisFeatureT = typename decltype(m_dmisProgram.features)::value_type;
        DmisFeatureT df;
        using DmisPointT = typename decltype(df.points)::value_type;

        df.label = labelEdit->text().trimmed().isEmpty()
            ? QString("FEAT_%1").arg(nextNum).toStdString()
            : labelEdit->text().trimmed().toStdString();
        df.refId = QString("10000000-0000-4000-8000-%1").arg(nextNum, 12, 10, QChar('0')).toStdString();
        df.featureType = typeCombo->currentData().toString().toStdString();
        df.boundarySub = boundCombo->currentData().toString().toStdString();
        df.datumLetter = datumCombo->currentData().toString().toStdString();

        const QString chosenProbeId = probeCombo->currentData().toString();
        if (!chosenProbeId.isEmpty()) {
            m_plannedFeatureProbeIds[df.refId] = chosenProbeId;
            setActiveProbeById(chosenProbeId, false);
        }

        df.nomX = nomXSpin->value() * toMm;
        df.nomY = nomYSpin->value() * toMm;
        df.nomZ = nomZSpin->value() * toMm;

        Eigen::Vector3d axisVec(nomISpin->value(), nomJSpin->value(), nomKSpin->value());
        if (axisVec.norm() < 1e-6) axisVec = Eigen::Vector3d::UnitZ();
        axisVec.normalize();
        df.nomI = axisVec.x();
        df.nomJ = axisVec.y();
        df.nomK = axisVec.z();
        df.nominalDiameter = diamSpin->value() * toMm;

        const double spanMm = depthSpanSpin->value() * toMm;
        const int ptsPerRing = ptsPerRingSpin->value();
        const int numRings = (df.featureType == "CYLNDR") ? std::max(2, numRingsSpin->value()) : 1;
        const bool isInternal = (df.boundarySub == "INNER");

        if (useCadUvCheck->isChecked() && m_viewport && m_viewport->hasSelectedCadFace()) {
            std::vector<CadSurfaceHit> uvHits = m_viewport->sampleSelectedCadFace(ptsPerRing);
            for (const auto& h : uvHits) {
                DmisPointT tp;
                tp.x = h.surfacePoint.X();
                tp.y = h.surfacePoint.Y();
                tp.z = h.surfacePoint.Z();
                tp.i = h.surfaceNormal.X();
                tp.j = h.surfaceNormal.Y();
                tp.k = h.surfaceNormal.Z();
                df.points.push_back(tp);
            }
        }

        if (df.points.empty()) {
            const Eigen::Vector3d center(df.nomX, df.nomY, df.nomZ);
            WorkplaneFrame frame = WorkplaneFrame::fromPlane(center, axisVec);
            const double radius = 0.5 * df.nominalDiameter;

            auto appendPt = [&](const Eigen::Vector3d& p, const Eigen::Vector3d& n) {
                DmisPointT tp;
                tp.x = p.x();
                tp.y = p.y();
                tp.z = p.z();
                tp.i = n.x();
                tp.j = n.y();
                tp.k = n.z();
                df.points.push_back(tp);
                };

            if (df.featureType == "CYLNDR" || df.featureType == "CIRCLE") {
                for (int r = 0; r < numRings; ++r) {
                    const double axialOffset = (numRings > 1)
                        ? (spanMm * (static_cast<double>(r) / (numRings - 1)))
                        : 0.0;
                    const Eigen::Vector3d ringCenter = center + axialOffset * axisVec;

                    for (int i = 0; i < ptsPerRing; ++i) {
                        const double theta = (2.0 * 3.14159265358979323846 * i) / ptsPerRing;
                        const Eigen::Vector3d radialOut = std::cos(theta) * frame.uAxis + std::sin(theta) * frame.vAxis;
                        const Eigen::Vector3d surfPt = ringCenter + radius * radialOut;
                        const Eigen::Vector3d surfNorm = isInternal ? -radialOut : radialOut;
                        appendPt(surfPt, surfNorm);
                    }
                }
            }
            else if (df.featureType == "PLANE") {
                const double spread = std::max(5.0, std::abs(spanMm));
                for (int i = 0; i < ptsPerRing; ++i) {
                    const double theta = (2.0 * 3.14159265358979323846 * i) / ptsPerRing + 0.25;
                    const Eigen::Vector3d surfPt = center + spread * (std::cos(theta) * frame.uAxis + std::sin(theta) * frame.vAxis);
                    appendPt(surfPt, axisVec);
                }
            }
            else if (df.featureType == "SPHERE") {
                const double goldenAngle = 2.399963229728653;
                for (int i = 0; i < ptsPerRing; ++i) {
                    const double theta = i * goldenAngle;
                    const double phi = std::acos(1.0 - 0.65 * (i + 0.5) / ptsPerRing);
                    const Eigen::Vector3d localDir =
                        std::sin(phi) * std::cos(theta) * frame.uAxis +
                        std::sin(phi) * std::sin(theta) * frame.vAxis +
                        std::cos(phi) * frame.wAxis;
                    const Eigen::Vector3d surfPt = center + radius * localDir;
                    const Eigen::Vector3d surfNorm = isInternal ? -localDir : localDir;
                    appendPt(surfPt, surfNorm);
                }
            }
            else if (df.featureType == "LINE") {
                const double len = std::max(5.0, std::abs(spanMm));
                for (int i = 0; i < ptsPerRing; ++i) {
                    const double t = (ptsPerRing > 1) ? (-0.5 + static_cast<double>(i) / (ptsPerRing - 1)) : 0.0;
                    const Eigen::Vector3d surfPt = center + (t * len) * frame.uAxis;
                    appendPt(surfPt, axisVec);
                }
            }
        }

        if (modeCombo->currentData().toInt() == 1) {
            finishFeatureBuffer();
            m_hasArmedCadNominal = true;
            m_armedCadDiameterMm = df.nominalDiameter;
            m_armedCadLocationMm = Eigen::Vector3d(df.nomX, df.nomY, df.nomZ);
            m_armedCadNormalMm = axisVec;
            m_armedCadIsInternal = isInternal;
            m_activeDmisFeatureName = QString("%1 (%2)").arg(QString::fromStdString(df.label), QString::fromStdString(df.featureType));
            m_activeDmisRefId = QString::fromStdString(df.refId);

            if (m_compModeCombo) {
                if (df.featureType == "CYLNDR" || df.featureType == "CIRCLE" || df.featureType == "SPHERE") {
                    m_compModeCombo->setCurrentIndex(isInternal ? 1 : 0);
                }
                else {
                    m_compModeCombo->setCurrentIndex(0);
                }
            }

            m_suppressDmisStepAdvance = true;
            for (const auto& pt : df.points) {
                CadSurfaceHit simHit;
                simHit.success = true;
                simHit.surfacePoint = gp_Pnt(pt.x, pt.y, pt.z);
                simHit.surfaceNormal = gp_Dir(pt.i, pt.j, pt.k);
                onCadSurfaceProbed(simHit);
            }
            m_suppressDmisStepAdvance = false;

            if (df.featureType == "CYLNDR") onFitCylinderClicked();
            else if (df.featureType == "CIRCLE") onFitCircleClicked();
            else if (df.featureType == "PLANE") onFitPlaneClicked();
            else if (df.featureType == "SPHERE") onFitSphereClicked();
            else if (df.featureType == "LINE") onFitLineClicked();

            if (!df.datumLetter.empty() && !m_solvedFeatures.empty()) {
                assignFeatureAsDatum(m_solvedFeatures.back().id, QString::fromStdString(df.datumLetter), true);
            }
            return;
        }

        m_dmisProgram.valid = true;
        m_dmisProgram.stylusDiameterMm = m_effectiveProbeRadius * 2.0;
        if (!df.datumLetter.empty()) {
            m_dmisProgram.datumAlignment.has321Alignment = true;
        }
        const int numPts = static_cast<int>(df.points.size());
        m_dmisProgram.features.push_back(df);

        const QString datSuffix = df.datumLetter.empty()
            ? QString()
            : QString(" [DAT %1]").arg(QString::fromStdString(df.datumLetter));
        const QString featTitle = QString("%1 (%2)%3")
            .arg(QString::fromStdString(df.label), QString::fromStdString(df.featureType), datSuffix);
        const double nomVal = (df.featureType == "CIRCLE" || df.featureType == "CYLNDR" || df.featureType == "SPHERE")
            ? df.nominalDiameter : 0.0;

        auto* item = new QTreeWidgetItem(m_featureTree, {
            featTitle,
            QString("%1%2").arg(toDisplayUnit(nomVal, m_unitSystem), 0, 'f', decimals).arg(unitStr),
            "--",
            QString("±%1").arg(toDisplayUnit(m_defaultTolMm, m_unitSystem), 0, 'f', decimals),
            QString("PLANNED (0/%1 pts)").arg(numPts)
            });
        item->setForeground(4, QBrush(QColor("#e5c07b")));
        m_plannedDmisTreeItems.push_back(item);

        const int newIdx = static_cast<int>(m_dmisProgram.features.size()) - 1;
        if (!m_isDmisProgramActive) {
            m_isDmisProgramActive = true;
            startDmisGuidedFeature(newIdx);
        }
        else {
            statusBar()->showMessage(QString("Queued offline feature '%1' (%2 touch points) — click 'Run DMIS' or 'Save DMIS' anytime.")
                .arg(featTitle)
                .arg(numPts));
        }
    }


    void MainWindow::onLoadDmisProgramClicked() {
        stopDmisAutoRun();

        QString filePath = QFileDialog::getOpenFileName(
            this,
            "Load DMIS 5.3 Inspection Program",
            QString(),
            "DMIS 5.3 Programs (*.dmis *.dmi *.dms *.txt);;All Files (*.*)"
        );
        if (filePath.isEmpty()) return;

        DmisProgramData prog = DMIS53Parser::parseDmisProgramFile(filePath.toStdString());
        if (!prog.valid || prog.features.empty()) {
            QMessageBox::warning(
                this,
                "DMIS 5.3 Load Error",
                QString("Could not parse executable features from:\n%1\n\nDetails: %2")
                .arg(filePath, QString::fromStdString(prog.errorMessage))
            );
            return;
        }

        finishFeatureBuffer();
        m_solvedFeatures.clear();
        m_featureDmisHits.clear();
        m_featureRefIds.clear();
        m_featureDatumLetters.clear();
        m_datumAFeatureId = -1;
        m_datumBFeatureId = -1;
        m_datumCFeatureId = -1;
        m_isPartAligned = false;
        m_pcsMatrix = Eigen::Matrix4d::Identity();
        if (m_viewport) {
            m_viewport->clearPcsTriadVisual();
        }
        m_featureCounter = 1;
        m_plannedDmisTreeItems.clear();
        m_activeDmisTreeItem = nullptr;

        for (int i = m_featureTree->topLevelItemCount() - 1; i >= 0; --i) {
            QTreeWidgetItem* top = m_featureTree->topLevelItem(i);
            if (top != m_activePointsGroup) {
                delete m_featureTree->takeTopLevelItem(i);
            }
        }
        if (m_viewport) {
            m_viewport->clearFittedFeatures();
            m_viewport->clearHitMarkers();
            m_viewport->clearProgramTargetMarkers();
        }

        if (prog.stylusDiameterMm > 0.1) {
            m_effectiveProbeRadius = 0.5 * prog.stylusDiameterMm;
            updateProbeStatusDisplay();
        }

        m_dmisProgram = prog;
        m_isDmisProgramActive = true;

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";

        for (size_t i = 0; i < m_dmisProgram.features.size(); ++i) {
            const auto& df = m_dmisProgram.features[i];
            const QString datSuffix = df.datumLetter.empty()
                ? QString()
                : QString(" [DAT %1]").arg(QString::fromStdString(df.datumLetter));
            const QString featTitle = QString("%1 (%2)%3")
                .arg(QString::fromStdString(df.label), QString::fromStdString(df.featureType), datSuffix);
            const double nomVal = (df.featureType == "CIRCLE" || df.featureType == "CYLNDR" || df.featureType == "CYL" || df.featureType == "SPHERE")
                ? df.nominalDiameter : 0.0;

            auto* item = new QTreeWidgetItem(m_featureTree, {
                featTitle,
                QString("%1%2").arg(toDisplayUnit(nomVal, m_unitSystem), 0, 'f', decimals).arg(unitStr),
                "--",
                QString("±%1").arg(toDisplayUnit(m_defaultTolMm, m_unitSystem), 0, 'f', decimals),
                QString("PLANNED (0/%1 pts)").arg(df.points.size())
                });
            item->setForeground(4, QBrush(QColor("#e5c07b")));
            m_plannedDmisTreeItems.push_back(item);
        }

        startDmisGuidedFeature(0);
    }

    void MainWindow::startDmisGuidedFeature(int featureIndex, bool interactive) {
        if (!m_isDmisProgramActive || featureIndex < 0 || featureIndex >= static_cast<int>(m_dmisProgram.features.size())) {
            m_isDmisProgramActive = false;
            m_activeDmisFeatureIdx = -1;
            m_activeDmisTreeItem = nullptr;
            m_activeDmisFeatureName.clear();
            m_activeDmisRefId.clear();
            stopDmisAutoRun();
            if (m_viewport) {
                m_viewport->clearProgramTargetMarkers();
            }
            updateManualPromptBanner();
            playSolveChime(true);
            statusBar()->showMessage(QString("Guided Inspection Complete — All %1 features measured and evaluated!")
                .arg(m_dmisProgram.features.size()));
            return;
        }

        m_activeDmisFeatureIdx = featureIndex;
        const auto& df = m_dmisProgram.features[featureIndex];
        if (m_plannedFeatureProbeIds.count(df.refId)) {
            const QString reqProbeId = m_plannedFeatureProbeIds[df.refId];
            if (!reqProbeId.isEmpty() && reqProbeId != m_activeProbeId) {
                if (const StylusProbeDef* rp = findProbeById(reqProbeId)) {
                    if (interactive && (!m_dmisPlaybackTimer || !m_dmisPlaybackTimer->isActive())) {
                        QMessageBox::information(
                            this,
                            "Tool / Stylus Change Required",
                            QString("Feature '%1' requires stylus:\n\n"
                                "  • %2 (Tool #%3, Tip Ø%4 mm)\n\n"
                                "Please mount this stylus on the CMM probe head before continuing.")
                            .arg(QString::fromStdString(df.label))
                            .arg(rp->name)
                            .arg(rp->toolNumber)
                            .arg(rp->nominalTipDiameterMm, 0, 'f', 2)
                        );
                    }
                    setActiveProbeById(reqProbeId, true);
                }
            }
        }
        m_activeDmisTreeItem = (featureIndex < static_cast<int>(m_plannedDmisTreeItems.size()))
            ? m_plannedDmisTreeItems[featureIndex] : nullptr;
        m_activeDmisFeatureName = QString("%1 (%2)")
            .arg(QString::fromStdString(df.label), QString::fromStdString(df.featureType));
        m_activeDmisRefId = QString::fromStdString(df.refId);

        if (m_activeDmisTreeItem) {
            m_featureTree->setCurrentItem(m_activeDmisTreeItem);
            m_activeDmisTreeItem->setText(4, QString("ACTIVE (0/%1 pts)").arg(df.points.size()));
            m_activeDmisTreeItem->setForeground(4, QBrush(QColor("#61afef")));
        }

        m_hasArmedCadNominal = true;
        m_armedCadDiameterMm = df.nominalDiameter;
        m_armedCadLocationMm = Eigen::Vector3d(df.nomX, df.nomY, df.nomZ);
        m_armedCadNormalMm = Eigen::Vector3d(df.nomI, df.nomJ, df.nomK).normalized();

        const bool isInternal = (df.boundarySub == "INNER" || df.boundarySub == "BORE");
        m_armedCadIsInternal = isInternal;
        if (m_compModeCombo) {
            if (df.featureType == "CIRCLE" || df.featureType == "CYLNDR" || df.featureType == "CYL" || df.featureType == "SPHERE") {
                m_compModeCombo->setCurrentIndex(isInternal ? 1 : 0);
            }
            else {
                m_compModeCombo->setCurrentIndex(0);
            }
        }

        if (m_workplaneCombo && (df.featureType == "CIRCLE" || df.featureType == "CYLNDR" || df.featureType == "CYL" || df.featureType == "PLANE" || df.featureType == "LINE")) {
            const double ax = std::abs(m_armedCadNormalMm.x());
            const double ay = std::abs(m_armedCadNormalMm.y());
            const double az = std::abs(m_armedCadNormalMm.z());
            if (az >= 0.999) m_workplaneCombo->setCurrentIndex(0);
            else if (ax >= 0.999) m_workplaneCombo->setCurrentIndex(1);
            else if (ay >= 0.999) m_workplaneCombo->setCurrentIndex(2);
            else {
                m_lastFittedPlaneFrame = WorkplaneFrame::fromPlane(m_armedCadLocationMm, m_armedCadNormalMm);
                m_hasCustomPlane = true;
                m_workplaneCombo->setCurrentIndex(3);
            }
        }

        updateDmisTargetVisuals();
        updateManualPromptBanner();
    }

    void MainWindow::updateDmisTargetVisuals() {
        if (!m_isDmisProgramActive || m_activeDmisFeatureIdx < 0 ||
            m_activeDmisFeatureIdx >= static_cast<int>(m_dmisProgram.features.size())) {
            return;
        }

        const auto& df = m_dmisProgram.features[m_activeDmisFeatureIdx];
        const int activePtIdx = static_cast<int>(m_recordedHits.size());

        std::vector<gp_Pnt> surfPts;
        std::vector<gp_Dir> surfNorms;
        for (const auto& pt : df.points) {
            surfPts.emplace_back(pt.x, pt.y, pt.z);
            const double len = std::hypot(pt.i, std::hypot(pt.j, pt.k));
            if (len > 1e-9) {
                surfNorms.emplace_back(pt.i / len, pt.j / len, pt.k / len);
            }
            else {
                surfNorms.emplace_back(0.0, 0.0, 1.0);
            }
        }

        if (m_viewport) {
            const double rProbe = (currentCompMode() == ProbeCompMode::Uncompensated) ? 0.0 : m_effectiveProbeRadius;
            m_viewport->setProgramTargetMarkers(surfPts, surfNorms, activePtIdx, rProbe);
        }

        if (activePtIdx < static_cast<int>(df.points.size())) {
            const auto& tgt = df.points[activePtIdx];
            const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 3 : 4;
            const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? "mm" : "in";
            statusBar()->showMessage(QString("[DMIS Feature %1/%2: %3] Touch Gold Target Pt #%4/%5 at (%6, %7, %8) %9 — or click 'Simulate Hit' / 'Run DMIS'")
                .arg(m_activeDmisFeatureIdx + 1)
                .arg(m_dmisProgram.features.size())
                .arg(QString::fromStdString(df.label))
                .arg(activePtIdx + 1)
                .arg(df.points.size())
                .arg(toDisplayUnit(tgt.x, m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(tgt.y, m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(tgt.z, m_unitSystem), 0, 'f', decimals)
                .arg(unitStr));
        }
        updateManualPromptBanner();
        focusViewportOnActiveTarget();
    }

    void MainWindow::stopDmisAutoRun() {
        if (m_dmisPlaybackTimer && m_dmisPlaybackTimer->isActive()) {
            m_dmisPlaybackTimer->stop();
        }
        m_playbackPhase = 0;
        m_playbackSubStep = 0;
        if (m_autoRunDmisBtnHome) m_autoRunDmisBtnHome->setText("▶\nRun DMIS");
        if (m_autoRunDmisBtnCad) m_autoRunDmisBtnCad->setText("▶\nRun DMIS");
    }

    void MainWindow::onToggleAutoRunDmisClicked() {
        if (m_dmisPlaybackTimer && m_dmisPlaybackTimer->isActive()) {
            stopDmisAutoRun();
            statusBar()->showMessage("Paused DMIS 5.3 offline trajectory playback.");
            return;
        }

        if (!m_isDmisProgramActive || m_dmisProgram.features.empty()) {
            onLoadDmisProgramClicked();
            if (!m_isDmisProgramActive || m_dmisProgram.features.empty()) {
                return;
            }
        }

        m_playbackPhase = 0;
        m_playbackSubStep = 0;
        m_playbackStartPos = Eigen::Vector3d(m_lastPosition.x, m_lastPosition.y, m_lastPosition.z);

        if (m_autoRunDmisBtnHome) m_autoRunDmisBtnHome->setText("⏹\nStop DMIS");
        if (m_autoRunDmisBtnCad) m_autoRunDmisBtnCad->setText("⏹\nStop DMIS");

        m_dmisPlaybackTimer->start();
    }

    void MainWindow::onDmisPlaybackTick() {
        if (!m_isDmisProgramActive || m_activeDmisFeatureIdx < 0 ||
            m_activeDmisFeatureIdx >= static_cast<int>(m_dmisProgram.features.size())) {
            stopDmisAutoRun();
            return;
        }

        const auto& df = m_dmisProgram.features[m_activeDmisFeatureIdx];
        const int ptIdx = static_cast<int>(m_recordedHits.size());
        if (ptIdx >= static_cast<int>(df.points.size())) {
            stopDmisAutoRun();
            return;
        }

        const auto& tgt = df.points[ptIdx];
        const Eigen::Vector3d surfPt(tgt.x, tgt.y, tgt.z);
        Eigen::Vector3d surfNorm(tgt.i, tgt.j, tgt.k);
        if (surfNorm.norm() > 1e-9) surfNorm.normalize();
        else surfNorm = Eigen::Vector3d::UnitZ();

        const double rProbe = (currentCompMode() == ProbeCompMode::Uncompensated) ? 0.0 : m_effectiveProbeRadius;
        const Eigen::Vector3d touchPos = surfPt + surfNorm * rProbe;
        const Eigen::Vector3d standoffPos = surfPt + surfNorm * (rProbe + 18.0);

        // Use program clearance Z or default to 25mm above highest point
        const double zClear = std::max(m_dmisProgram.clearanceZMm, std::max(standoffPos.z(), m_lastPosition.z) + 25.0);

        // Phase 0: Retract to clearance plane, traverse to feature standoff, descend
        if (m_playbackPhase == 0) {
            const int totalSteps = (ptIdx == 0) ? 14 : 8;
            if (m_playbackSubStep == 0) {
                m_playbackStartPos = Eigen::Vector3d(m_lastPosition.x, m_lastPosition.y, m_lastPosition.z);
            }
            m_playbackSubStep++;
            const double t = std::clamp(static_cast<double>(m_playbackSubStep) / totalSteps, 0.0, 1.0);

            // 3-Stage Arc/Bridge trajectory for inter-feature safety
            Eigen::Vector3d interp;
            if (ptIdx == 0) {
                // First point in feature: retract up to Z clear, move XY, descend to standoff
                if (t < 0.33) {
                    double subT = t / 0.33;
                    interp = m_playbackStartPos + subT * (Eigen::Vector3d(m_playbackStartPos.x(), m_playbackStartPos.y(), zClear) - m_playbackStartPos);
                }
                else if (t < 0.66) {
                    double subT = (t - 0.33) / 0.33;
                    Eigen::Vector3d startUp(m_playbackStartPos.x(), m_playbackStartPos.y(), zClear);
                    Eigen::Vector3d endUp(standoffPos.x(), standoffPos.y(), zClear);
                    interp = startUp + subT * (endUp - startUp);
                }
                else {
                    double subT = (t - 0.66) / 0.34;
                    Eigen::Vector3d endUp(standoffPos.x(), standoffPos.y(), zClear);
                    interp = endUp + subT * (standoffPos - endUp);
                }
            }
            else {
                interp = m_playbackStartPos + t * (standoffPos - m_playbackStartPos);
            }

            onPositionUpdated({ interp.x(), interp.y(), interp.z() });

            if (m_playbackSubStep >= totalSteps) {
                m_playbackPhase = 1;
                m_playbackSubStep = 0;
                m_playbackStartPos = standoffPos;
            }
        }
        // Phase 1: Controlled feed move from standoff to surface touch point
        else if (m_playbackPhase == 1) {
            const int totalSteps = 6;
            m_playbackSubStep++;
            const double t = std::clamp(static_cast<double>(m_playbackSubStep) / totalSteps, 0.0, 1.0);
            const Eigen::Vector3d interp = standoffPos + t * (touchPos - standoffPos);
            onPositionUpdated({ interp.x(), interp.y(), interp.z() });

            if (m_playbackSubStep >= totalSteps) {
                m_playbackPhase = 2;
                m_playbackSubStep = 0;
                m_playbackStartPos = touchPos;
                m_playbackEndPos = standoffPos;

                CadSurfaceHit simHit;
                simHit.success = true;
                simHit.surfacePoint = gp_Pnt(surfPt.x(), surfPt.y(), surfPt.z());
                simHit.surfaceNormal = gp_Dir(surfNorm.x(), surfNorm.y(), surfNorm.z());
                onCadSurfaceProbed(simHit);
            }
        }
        // Phase 2: Retract back to standoff along normal vector
        else if (m_playbackPhase == 2) {
            const int totalSteps = 5;
            m_playbackSubStep++;
            const double t = std::clamp(static_cast<double>(m_playbackSubStep) / totalSteps, 0.0, 1.0);
            const Eigen::Vector3d interp = m_playbackStartPos + t * (m_playbackEndPos - m_playbackStartPos);
            onPositionUpdated({ interp.x(), interp.y(), interp.z() });

            if (m_playbackSubStep >= totalSteps) {
                m_playbackPhase = 0;
                m_playbackSubStep = 0;
            }
        }
    }


    bool MainWindow::validateDmisFeaturePath(int featureIndex) {
        if (!m_isDmisProgramActive || featureIndex < 0 || featureIndex >= static_cast<int>(m_dmisProgram.features.size())) {
            return true;
        }
        const auto& df = m_dmisProgram.features[featureIndex];
        if (!m_viewport || !m_viewport->hasCadModel()) return true;

        TopoDS_Shape cadShape = m_viewport->getCombinedCadShape();
        bool pathValid = true;

        for (size_t i = 0; i < df.points.size(); ++i) {
            const auto& pt = df.points[i];
            Eigen::Vector3d surfPt(pt.x, pt.y, pt.z);
            Eigen::Vector3d surfNorm(pt.i, pt.j, pt.k);
            if (surfNorm.norm() > 1e-9) surfNorm.normalize();

            double featProbeRad = m_effectiveProbeRadius;
            double featStemLen = m_activeProbeStemLengthMm;
            double featStemRad = m_activeProbeStemRadiusMm;
            if (m_plannedFeatureProbeIds.count(df.refId)) {
                if (const StylusProbeDef* sp = findProbeById(m_plannedFeatureProbeIds[df.refId])) {
                    featProbeRad = sp->effectiveRadiusMm;
                    featStemLen = sp->stemLengthMm;
                    featStemRad = sp->stemDiameterMm * 0.5;
                }
            }
            Eigen::Vector3d standoffPos = surfPt + surfNorm * (featProbeRad + 18.0);
            ProbeStemGeometry preflightGeom;
            preflightGeom.tipRadiusMm = featProbeRad;
            preflightGeom.stemRadiusMm = featStemRad;
            preflightGeom.stemLengthMm = featStemLen;
            preflightGeom.stemAxisDir = Eigen::Vector3d::UnitZ();

            CollisionCheckResult check = MetrologyMath::checkProbeCollision(
                standoffPos,
                preflightGeom,
                cadShape,
                10.0, // safetyWarningThresholdMm
                1.5   // collisionThresholdMm
            );

            if (check.collision || check.warningProximity) {
                QString warningMsg = QString("Pre-flight Path Warning [Feature %1, Pt #%2]: %3")
                    .arg(QString::fromStdString(df.label))
                    .arg(i + 1)
                    .arg(QString::fromStdString(check.message));

                logCollisionEvent(warningMsg.toStdString(), check.collision, check.warningProximity);
                if (check.collision) pathValid = false;
            }
        }

        return pathValid;
    }
   
    void MainWindow::onRunDmisPreFlightCheckClicked() {
        if (!m_isDmisProgramActive || m_dmisProgram.features.empty()) {
            QMessageBox::information(this, "No DMIS Program Loaded", "Please load or generate a DMIS inspection program first.");
            return;
        }

        int totalErrors = 0;
        for (size_t i = 0; i < m_dmisProgram.features.size(); ++i) {
            if (!validateDmisFeaturePath(static_cast<int>(i))) {
                totalErrors++;
            }
        }

        if (totalErrors == 0) {
            playSolveChime(true);
            QMessageBox::information(this, "Pre-Flight Check Passed",
                QString("All %1 planned DMIS inspection features passed CAD collision and clearance checks successfully.").arg(m_dmisProgram.features.size()));
            statusBar()->setStyleSheet("background-color: #28a745; color: white; font-weight: bold;");
            statusBar()->showMessage("Pre-Flight Check Passed: All toolpaths safe.");
        }
        else {
            playSolveChime(false);
            QMessageBox::warning(this, "Pre-Flight Warnings Found",
                QString("Pre-flight check completed with %1 collision error(s). Check the Collision & Clearance Log for details.").arg(totalErrors));
            statusBar()->setStyleSheet("background-color: #b91c1c; color: white; font-weight: bold;");
            statusBar()->showMessage(QString("Pre-Flight Failed: %1 path collision(s) detected.").arg(totalErrors));
        }
    }


    void MainWindow::setupManualPromptBanner(QWidget* parentContainer) {
        m_manualPromptBanner = new QFrame(parentContainer);
        m_manualPromptBanner->setObjectName("ManualPromptBanner");
        // Prevent the banner from forcing MainWindow wider than the display
        m_manualPromptBanner->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
        m_manualPromptBanner->setMinimumWidth(200);
        m_manualPromptBanner->setStyleSheet(
            "QFrame#ManualPromptBanner { background-color: #161b22; border-bottom: 2px solid #eab308; padding: 4px 8px; }"
            "QPushButton { background-color: #21262d; color: #e6edf3; border: 1px solid #30363d; "
            "border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }"
            "QPushButton:hover { background-color: #30363d; border: 1px solid #58a6ff; }"
            "QPushButton:disabled { color: #484f58; border-color: #21262d; }"
        );

        auto* mainLay = new QVBoxLayout(m_manualPromptBanner);
        mainLay->setContentsMargins(4, 4, 4, 4);
        mainLay->setSpacing(4);

        // Top Row: Step Badge + Primary Operator Instruction + Control Buttons
        auto* topRow = new QHBoxLayout();
        topRow->setSpacing(6);

        m_promptStepBadge = new QLabel("STEP 1 / 1", m_manualPromptBanner);
        m_promptStepBadge->setStyleSheet(
            "background-color: #eab308; color: #0f172a; border-radius: 4px; "
            "padding: 3px 6px; font-size: 11px; font-weight: bold;"
        );
        topRow->addWidget(m_promptStepBadge, 0);

        m_promptInstructionLbl = new QLabel("Ready for Guided Manual Probing", m_manualPromptBanner);
        m_promptInstructionLbl->setStyleSheet("color: #ffffff; font-size: 14px; font-weight: bold;");
        m_promptInstructionLbl->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
        m_promptInstructionLbl->setMinimumWidth(120);
        topRow->addWidget(m_promptInstructionLbl, 1);

        QSettings settings("JLS Machine", "OpenCMM");
        m_autoCameraFocusEnabled = settings.value("guided_auto_camera", true).toBool();

        m_promptAutoCameraBtn = new QPushButton(
            m_autoCameraFocusEnabled ? "🎥 Auto-Zoom: ON" : "🎥 Auto-Zoom: OFF",
            m_manualPromptBanner
        );
        m_promptAutoCameraBtn->setCheckable(true);
        m_promptAutoCameraBtn->setChecked(m_autoCameraFocusEnabled);
        m_promptAutoCameraBtn->setToolTip("Automatically orbit and zoom the 3D camera to face the active probe target");
        auto updateAutoCamBtnStyle = [this]() {
            if (!m_promptAutoCameraBtn) return;
            m_promptAutoCameraBtn->setText(m_autoCameraFocusEnabled ? "🎥 Auto-Zoom: ON" : "🎥 Auto-Zoom: OFF");
            m_promptAutoCameraBtn->setStyleSheet(m_autoCameraFocusEnabled
                ? "QPushButton { background-color: #1e3a8a; color: #93c5fd; border: 1px solid #3b82f6; }"
                "QPushButton:hover { background-color: #1d4ed8; color: #ffffff; }"
                : "QPushButton { background-color: #21262d; color: #8b949e; border: 1px solid #30363d; }"
                "QPushButton:hover { background-color: #30363d; color: #ffffff; }");
            };
        updateAutoCamBtnStyle();

        connect(m_promptAutoCameraBtn, &QPushButton::clicked, this, [this, updateAutoCamBtnStyle](bool checked) {
            m_autoCameraFocusEnabled = checked;
            QSettings s("JLS Machine", "OpenCMM");
            s.setValue("guided_auto_camera", m_autoCameraFocusEnabled);
            updateAutoCamBtnStyle();
            if (m_autoCameraFocusEnabled) {
                focusViewportOnActiveTarget();
            }
            });
        topRow->addWidget(m_promptAutoCameraBtn, 0);

        auto* simHitBtn = new QPushButton("⚡ Sim Hit", m_manualPromptBanner);
        simHitBtn->setStyleSheet(
            "QPushButton { background-color: #78350f; color: #fde68a; border: 1px solid #f59e0b; }"
            "QPushButton:hover { background-color: #92400e; color: #ffffff; }"
        );
        connect(simHitBtn, &QPushButton::clicked, this, &MainWindow::onSimulateHitClicked);
        topRow->addWidget(simHitBtn, 0);

        m_promptUndoBtn = new QPushButton("↩ Undo", m_manualPromptBanner);
        m_promptUndoBtn->setToolTip("Remove the last recorded probe hit (Ctrl+Z)");
        connect(m_promptUndoBtn, &QPushButton::clicked, this, &MainWindow::onUndoLastProbeHitClicked);
        topRow->addWidget(m_promptUndoBtn, 0);

        m_promptSolveNowBtn = new QPushButton("✓ Solve Early", m_manualPromptBanner);
        m_promptSolveNowBtn->setToolTip("Fit and solve the current feature immediately using the hits collected so far");
        m_promptSolveNowBtn->setStyleSheet(
            "QPushButton { background-color: #14532d; color: #86efac; border: 1px solid #22c55e; }"
            "QPushButton:hover { background-color: #166534; color: #ffffff; }"
            "QPushButton:disabled { background-color: #161b22; color: #484f58; border-color: #21262d; }"
        );
        connect(m_promptSolveNowBtn, &QPushButton::clicked, this, &MainWindow::onForceSolveActiveDmisFeatureClicked);
        topRow->addWidget(m_promptSolveNowBtn, 0);

        auto* prevFeatBtn = new QPushButton("◀", m_manualPromptBanner);
        prevFeatBtn->setToolTip("Previous Feature");
        connect(prevFeatBtn, &QPushButton::clicked, this, [this]() { onSkipDmisFeatureClicked(-1); });
        topRow->addWidget(prevFeatBtn, 0);

        auto* nextFeatBtn = new QPushButton("▶", m_manualPromptBanner);
        nextFeatBtn->setToolTip("Skip to Next Feature");
        connect(nextFeatBtn, &QPushButton::clicked, this, [this]() { onSkipDmisFeatureClicked(1); });
        topRow->addWidget(nextFeatBtn, 0);

        auto* closeGuideBtn = new QPushButton("✕ Exit", m_manualPromptBanner);
        closeGuideBtn->setStyleSheet(
            "QPushButton { background-color: #450a0a; color: #fca5a5; border: 1px solid #ef4444; }"
            "QPushButton:hover { background-color: #7f1d1d; color: #ffffff; }"
        );
        connect(closeGuideBtn, &QPushButton::clicked, this, [this]() {
            stopDmisAutoRun();
            m_isDmisProgramActive = false;
            m_activeDmisFeatureIdx = -1;
            if (m_viewport) m_viewport->clearProgramTargetMarkers();
            if (m_manualPromptBanner) m_manualPromptBanner->hide();
            statusBar()->showMessage("Exited Guided Manual Probing mode.");
            });
        topRow->addWidget(closeGuideBtn, 0);

        mainLay->addLayout(topRow);

        // Bottom Row: Nominal / Surface Instruction + Live Delta XYZ Bullseye Readout
        auto* botRow = new QHBoxLayout();
        botRow->setSpacing(8);

        m_promptSubDetailLbl = new QLabel("", m_manualPromptBanner);
        m_promptSubDetailLbl->setStyleSheet("color: #94a3b8; font-size: 11px; font-weight: bold;");
        m_promptSubDetailLbl->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
        m_promptSubDetailLbl->setMinimumWidth(120);
        botRow->addWidget(m_promptSubDetailLbl, 1);

        m_promptDeltaLbl = new QLabel("Move CMM probe toward Gold Bullseye Target...", m_manualPromptBanner);
        m_promptDeltaLbl->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
        m_promptDeltaLbl->setMinimumWidth(260);
        m_promptDeltaLbl->setStyleSheet(
            "background-color: #0d0f12; color: #61afef; border: 1px solid #30363d; border-radius: 4px; "
            "padding: 3px 8px; font-family: 'Consolas', monospace; font-size: 12px; font-weight: bold;"
        );
        botRow->addWidget(m_promptDeltaLbl, 1);

        mainLay->addLayout(botRow);
        m_manualPromptBanner->hide();
    }

    void MainWindow::updateManualPromptBanner() {
        if (!m_manualPromptBanner) return;

        if (!m_isDmisProgramActive || m_activeDmisFeatureIdx < 0 ||
            m_activeDmisFeatureIdx >= static_cast<int>(m_dmisProgram.features.size())) {
            m_manualPromptBanner->hide();
            return;
        }

        m_manualPromptBanner->show();

        const auto& df = m_dmisProgram.features[m_activeDmisFeatureIdx];
        const int totalFeats = static_cast<int>(m_dmisProgram.features.size());
        const int curHitIdx = static_cast<int>(m_recordedHits.size());
        const int totalHits = static_cast<int>(df.points.size());

        const QString datTag = df.datumLetter.empty()
            ? QString()
            : QString("  [DATUM %1]").arg(QString::fromStdString(df.datumLetter));

        m_promptStepBadge->setText(QString("FEATURE %1 OF %2%3")
            .arg(m_activeDmisFeatureIdx + 1)
            .arg(totalFeats)
            .arg(datTag));

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 3 : 4;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? "mm" : "in";

        QString actionVerb = "Probe Surface";
        int minRequiredHits = 3;
        if (df.featureType == "PLANE") {
            actionVerb = "Probe Flat Plane";
            minRequiredHits = 3;
        }
        else if (df.featureType == "CYLNDR" || df.featureType == "CYL") {
            actionVerb = (df.boundarySub == "OUTER") ? "Probe External Cylinder Boss" : "Probe Internal Bore Cylinder";
            minRequiredHits = 5;
        }
        else if (df.featureType == "CIRCLE") {
            actionVerb = (df.boundarySub == "OUTER") ? "Probe External Boss Circle" : "Probe Internal Bore Circle";
            minRequiredHits = 3;
        }
        else if (df.featureType == "SPHERE") {
            actionVerb = (df.boundarySub == "INNER") ? "Probe Spherical Cavity" : "Probe External Sphere";
            minRequiredHits = 4;
        }
        else if (df.featureType == "LINE") {
            actionVerb = "Probe Straight Edge Line";
            minRequiredHits = 2;
        }

        const QString diamInfo = (df.nominalDiameter > 0.0 &&
            (df.featureType == "CYLNDR" || df.featureType == "CYL" || df.featureType == "CIRCLE" || df.featureType == "SPHERE"))
            ? QString(" (Nom Ø%1 %2)").arg(toDisplayUnit(df.nominalDiameter, m_unitSystem), 0, 'f', decimals).arg(unitStr)
            : QString();

        m_promptInstructionLbl->setText(QString("%1: %2%3  —  Touch Point #%4 of %5")
            .arg(actionVerb)
            .arg(QString::fromStdString(df.label))
            .arg(diamInfo)
            .arg(std::min(curHitIdx + 1, std::max(1, totalHits)))
            .arg(totalHits));

        if (curHitIdx < totalHits) {
            const auto& tgt = df.points[curHitIdx];
            const QString compStr = (currentCompMode() == ProbeCompMode::Internal)
                ? "Internal (+R)"
                : (currentCompMode() == ProbeCompMode::External ? "External (-R)" : "Uncompensated");

            m_promptSubDetailLbl->setText(QString(
                "Target #%1 Nominals: (X: %2, Y: %3, Z: %4 %5)   •   Surface Normal: (%6, %7, %8)   •   Tip Comp: %9"
            )
                .arg(curHitIdx + 1)
                .arg(toDisplayUnit(tgt.x, m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(tgt.y, m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(tgt.z, m_unitSystem), 0, 'f', decimals)
                .arg(unitStr)
                .arg(tgt.i, 0, 'f', 3)
                .arg(tgt.j, 0, 'f', 3)
                .arg(tgt.k, 0, 'f', 3)
                .arg(compStr));
        }

        if (m_promptUndoBtn) {
            m_promptUndoBtn->setEnabled(curHitIdx > 0);
        }
        if (m_promptSolveNowBtn) {
            m_promptSolveNowBtn->setEnabled(curHitIdx >= minRequiredHits);
        }
    }

    void MainWindow::onStartManualGuidedInspectionClicked() {
        stopDmisAutoRun();

        using DmisFeatureT = typename decltype(m_dmisProgram.features)::value_type;
        using DmisPointT = typename decltype(DmisFeatureT::points)::value_type;

        // 1. If the user created features on the CAD model (Auto-Probe CAD / solved features)
        //    and hasn't built a separate DMIS queue yet, convert solved features into the guided program!
        if (m_dmisProgram.features.empty() && !m_solvedFeatures.empty()) {
            m_dmisProgram.valid = true;
            m_dmisProgram.stylusDiameterMm = m_effectiveProbeRadius * 2.0;

            for (const auto& mf : m_solvedFeatures) {
                DmisFeatureT df;
                QString cleanName = QString::fromStdString(mf.name);
                cleanName.remove(" [DAT A]");
                cleanName.remove(" [DAT B]");
                cleanName.remove(" [DAT C]");
                df.label = cleanName.trimmed().toStdString();
                df.refId = m_featureRefIds.count(mf.id)
                    ? m_featureRefIds[mf.id].toStdString()
                    : QString("10000000-0000-4000-8000-%1").arg(mf.id, 12, 10, QChar('0')).toStdString();

                if (m_featureDatumLetters.count(mf.id)) {
                    df.datumLetter = m_featureDatumLetters[mf.id].toStdString();
                    m_dmisProgram.datumAlignment.has321Alignment = true;
                }

                if (mf.kind == FeatureKind::Plane3D) {
                    df.featureType = "PLANE";
                    df.boundarySub = "UNBND";
                }
                else if (mf.kind == FeatureKind::Sphere3D) {
                    df.featureType = "SPHERE";
                    df.boundarySub = "OUTER";
                }
                else if (mf.kind == FeatureKind::Line2D) {
                    df.featureType = "LINE";
                    df.boundarySub = "UNBND";
                }
                else {
                    const auto& recordedPts = m_featureDmisHits[mf.id];
                    df.featureType = (recordedPts.size() >= 5) ? "CYLNDR" : "CIRCLE";
                    df.boundarySub = "INNER";
                }

                df.nomX = mf.location.x();
                df.nomY = mf.location.y();
                df.nomZ = mf.location.z();
                df.nomI = mf.primaryVector.x();
                df.nomJ = mf.primaryVector.y();
                df.nomK = mf.primaryVector.z();
                df.nominalDiameter = mf.diameter;

                const auto& hits = m_featureDmisHits[mf.id];
                for (const auto& h : hits) {
                    DmisPointT pt{};
                    pt.x = h.surfacePt.x();
                    pt.y = h.surfacePt.y();
                    pt.z = h.surfacePt.z();
                    pt.i = h.normalVec.x();
                    pt.j = h.normalVec.y();
                    pt.k = h.normalVec.z();
                    df.points.push_back(pt);
                }

                if (!df.points.empty()) {
                    m_dmisProgram.features.push_back(df);
                }
            }
        }

        if (m_dmisProgram.features.empty()) {
            QMessageBox::information(
                this,
                "No Programmed Features Found",
                "To start Guided Manual Probing:\n\n"
                "1. Click faces on your 3D STEP model and click 'Auto-Probe CAD' (or '➕ Create Feature') to define the features you want to measure, OR\n"
                "2. Click '📂 Load DMIS' to open an existing inspection program.\n\n"
                "Then click '🧭 Start Guided Part Probe (F6)' to measure the physical part step-by-step."
            );
            return;
        }

        // 2. Reset previous actuals & tree items so the operator measures a clean part from Feature #1
        finishFeatureBuffer();
        m_solvedFeatures.clear();
        m_featureDmisHits.clear();
        m_featureRefIds.clear();
        m_featureDatumLetters.clear();
        m_datumAFeatureId = -1;
        m_datumBFeatureId = -1;
        m_datumCFeatureId = -1;
        m_isPartAligned = false;
        m_pcsMatrix = Eigen::Matrix4d::Identity();
        m_featureCounter = 1;
        m_plannedDmisTreeItems.clear();
        m_activeDmisTreeItem = nullptr;

        for (int i = m_featureTree->topLevelItemCount() - 1; i >= 0; --i) {
            QTreeWidgetItem* top = m_featureTree->topLevelItem(i);
            if (top != m_activePointsGroup) {
                delete m_featureTree->takeTopLevelItem(i);
            }
        }

        if (m_viewport) {
            m_viewport->clearFittedFeatures();
            m_viewport->clearHitMarkers();
            m_viewport->clearProgramTargetMarkers();
            m_viewport->clearPcsTriadVisual();
        }

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";

        for (size_t i = 0; i < m_dmisProgram.features.size(); ++i) {
            const auto& df = m_dmisProgram.features[i];
            const QString datSuffix = df.datumLetter.empty()
                ? QString()
                : QString(" [DAT %1]").arg(QString::fromStdString(df.datumLetter));
            const QString featTitle = QString("%1 (%2)%3")
                .arg(QString::fromStdString(df.label), QString::fromStdString(df.featureType), datSuffix);
            const double nomVal = (df.featureType == "CIRCLE" || df.featureType == "CYLNDR" || df.featureType == "CYL" || df.featureType == "SPHERE")
                ? df.nominalDiameter : 0.0;

            auto* item = new QTreeWidgetItem(m_featureTree, {
                featTitle,
                QString("%1%2").arg(toDisplayUnit(nomVal, m_unitSystem), 0, 'f', decimals).arg(unitStr),
                "--",
                QString("±%1").arg(toDisplayUnit(m_defaultTolMm, m_unitSystem), 0, 'f', decimals),
                QString("PLANNED (0/%1 pts)").arg(df.points.size())
                });
            item->setForeground(4, QBrush(QColor("#e5c07b")));
            m_plannedDmisTreeItems.push_back(item);
        }

        m_isDmisProgramActive = true;
        startDmisGuidedFeature(0);
        onPositionUpdated(m_lastPosition);
    }

    void MainWindow::onUndoLastProbeHitClicked() {
        if (m_recordedHits.empty()) {
            statusBar()->showMessage("No recorded probe hits in the active buffer to undo.");
            return;
        }

        m_recordedHits.pop_back();
        if (!m_recordedDmisHits.empty()) {
            m_recordedDmisHits.pop_back();
        }

        if (m_activePointsGroup && m_activePointsGroup->childCount() > 0) {
            delete m_activePointsGroup->takeChild(m_activePointsGroup->childCount() - 1);
        }

        const int count = static_cast<int>(m_recordedHits.size());
        m_hitCountLabel->setText(QString("Active Feature Hits: %1").arg(count));
        if (m_activePointsGroup) {
            m_activePointsGroup->setText(2, QString("%1 pts").arg(count));
        }

        if (m_viewport) {
            m_viewport->clearHitMarkers();
            for (const auto& pt : m_recordedHits) {
                m_viewport->addHitPointMarker(pt.x(), pt.y(), pt.z());
            }
        }

        if (m_isDmisProgramActive && m_activeDmisFeatureIdx >= 0 &&
            m_activeDmisFeatureIdx < static_cast<int>(m_dmisProgram.features.size())) {
            const auto& df = m_dmisProgram.features[m_activeDmisFeatureIdx];
            if (m_activeDmisTreeItem) {
                m_activeDmisTreeItem->setText(4, QString("MEASURING (%1/%2 pts)").arg(count).arg(df.points.size()));
            }
            updateDmisTargetVisuals();
            updateManualPromptBanner();
            onPositionUpdated(m_lastPosition);
        }

        statusBar()->showMessage(QString("Undid last probe hit — %1 hit(s) remaining in buffer.").arg(count));
    }

    void MainWindow::onForceSolveActiveDmisFeatureClicked() {
        if (!m_isDmisProgramActive || m_activeDmisFeatureIdx < 0 ||
            m_activeDmisFeatureIdx >= static_cast<int>(m_dmisProgram.features.size())) {
            return;
        }

        const auto& df = m_dmisProgram.features[m_activeDmisFeatureIdx];
        const int count = static_cast<int>(m_recordedHits.size());
        const std::string fType = df.featureType;

        if (fType == "PLANE" && count >= 3) onFitPlaneClicked();
        else if ((fType == "CYLNDR" || fType == "CYL") && count >= 5) onFitCylinderClicked();
        else if ((fType == "CIRCLE" || fType == "CYLNDR" || fType == "CYL") && count >= 3) onFitCircleClicked();
        else if (fType == "SPHERE" && count >= 4) onFitSphereClicked();
        else if (fType == "LINE" && count >= 2) onFitLineClicked();
        else {
            QMessageBox::information(this, "More Hits Needed",
                "Please record the minimum required points for this geometry type before solving.");
            return;
        }

        if (!df.datumLetter.empty() && !m_solvedFeatures.empty()) {
            assignFeatureAsDatum(
                m_solvedFeatures.back().id,
                QString::fromStdString(df.datumLetter),
                m_dmisProgram.datumAlignment.has321Alignment
            );
        }

        startDmisGuidedFeature(m_activeDmisFeatureIdx + 1);
    }

    void MainWindow::onSkipDmisFeatureClicked(int delta) {
        if (!m_isDmisProgramActive || m_dmisProgram.features.empty()) return;

        finishFeatureBuffer();
        if (m_activeDmisTreeItem && !m_activeDmisTreeItem->data(0, ROLE_FEATURE_ID).isValid()) {
            const auto& curDf = m_dmisProgram.features[m_activeDmisFeatureIdx];
            m_activeDmisTreeItem->setText(4, QString("SKIPPED (0/%1 pts)").arg(curDf.points.size()));
            m_activeDmisTreeItem->setForeground(4, QBrush(QColor("#7f848e")));
        }

        const int nextIdx = std::clamp(
            m_activeDmisFeatureIdx + delta,
            0,
            static_cast<int>(m_dmisProgram.features.size()) - 1
        );
        startDmisGuidedFeature(nextIdx);
        onPositionUpdated(m_lastPosition);
    }
    void MainWindow::focusViewportOnActiveTarget() {
        if (!m_autoCameraFocusEnabled || !m_viewport) return;
        if (!m_isDmisProgramActive || m_activeDmisFeatureIdx < 0 ||
            m_activeDmisFeatureIdx >= static_cast<int>(m_dmisProgram.features.size())) {
            return;
        }

        // Do not fight the camera during high-speed automated 30 FPS playback
        if (m_dmisPlaybackTimer && m_dmisPlaybackTimer->isActive()) {
            return;
        }

        const auto& df = m_dmisProgram.features[m_activeDmisFeatureIdx];
        const int activePtIdx = static_cast<int>(m_recordedHits.size());

        double targetX = df.nomX;
        double targetY = df.nomY;
        double targetZ = df.nomZ;
        double normI = df.nomI;
        double normJ = df.nomJ;
        double normK = df.nomK;

        if (activePtIdx >= 0 && activePtIdx < static_cast<int>(df.points.size())) {
            const auto& pt = df.points[activePtIdx];
            // Center framing slightly between the feature center and the active gold bullseye point
            targetX = 0.35 * df.nomX + 0.65 * pt.x;
            targetY = 0.35 * df.nomY + 0.65 * pt.y;
            targetZ = 0.35 * df.nomZ + 0.65 * pt.z;
            normI = pt.i;
            normJ = pt.j;
            normK = pt.k;
        }

        // Scale the zoom window proportionally to the feature diameter (with sensible bounds)
        const double baseSpan = (df.nominalDiameter > 1.0)
            ? std::clamp(df.nominalDiameter * 3.2, 75.0, 280.0)
            : 120.0;

        m_viewport->focusCameraOnTarget(targetX, targetY, targetZ, normI, normJ, normK, baseSpan);
    }

} // namespace OpenCMM
