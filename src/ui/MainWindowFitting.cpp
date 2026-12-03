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
#include <QHBoxLayout>
#include <QInputDialog>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QSpinBox>
#include <QStatusBar>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

namespace OpenCMM {

    void MainWindow::onTransformCadClicked() {
        if (!m_viewport || !m_viewport->hasCadModel()) {
            QMessageBox::information(this, "No STEP Model Loaded", "Please load a STEP model first.");
            return;
        }

        QDialog dlg(this);
        dlg.setWindowTitle("Orient & Position CAD Model on Granite");
        auto* layout = new QVBoxLayout(&dlg);
        auto* form = new QFormLayout();

        auto* dxSpin = new QDoubleSpinBox(&dlg); dxSpin->setRange(-5000.0, 5000.0); dxSpin->setDecimals(3); dxSpin->setSuffix(" mm");
        auto* dySpin = new QDoubleSpinBox(&dlg); dySpin->setRange(-5000.0, 5000.0); dySpin->setDecimals(3); dySpin->setSuffix(" mm");
        auto* dzSpin = new QDoubleSpinBox(&dlg); dzSpin->setRange(-5000.0, 5000.0); dzSpin->setDecimals(3); dzSpin->setSuffix(" mm");

        auto* rxSpin = new QDoubleSpinBox(&dlg); rxSpin->setRange(-360.0, 360.0); rxSpin->setDecimals(2); rxSpin->setSuffix("°");
        auto* rySpin = new QDoubleSpinBox(&dlg); rySpin->setRange(-360.0, 360.0); rySpin->setDecimals(2); rySpin->setSuffix("°");
        auto* rzSpin = new QDoubleSpinBox(&dlg); rzSpin->setRange(-360.0, 360.0); rzSpin->setDecimals(2); rzSpin->setSuffix("°");

        form->addRow("Translate dX:", dxSpin);
        form->addRow("Translate dY:", dySpin);
        form->addRow("Translate dZ:", dzSpin);
        form->addRow("Rotate rX:", rxSpin);
        form->addRow("Rotate rY:", rySpin);
        form->addRow("Rotate rZ:", rzSpin);
        layout->addLayout(form);

        auto* quickRow = new QHBoxLayout();
        auto* btnDrop = new QPushButton("Drop to Granite (Z=0)", &dlg);
        auto* btnCenter = new QPushButton("Center XY", &dlg);
        auto* btnOrigin = new QPushButton("Min Corner → (0,0,0)", &dlg);
        auto* btnAlignFace = new QPushButton("Level Selected Face +Z", &dlg);
        auto* btnReset = new QPushButton("Reset Transform", &dlg);

        quickRow->addWidget(btnDrop);
        quickRow->addWidget(btnCenter);
        quickRow->addWidget(btnOrigin);
        quickRow->addWidget(btnAlignFace);
        quickRow->addWidget(btnReset);
        layout->addLayout(quickRow);

        connect(btnDrop, &QPushButton::clicked, this, [this]() { m_viewport->dropCadModelsToGranite(0.0); });
        connect(btnCenter, &QPushButton::clicked, this, [this]() { m_viewport->centerCadModelsXY(0.0, 0.0); });
        connect(btnOrigin, &QPushButton::clicked, this, [this]() { m_viewport->snapCadMinCornerToOrigin(); });
        connect(btnAlignFace, &QPushButton::clicked, this, [this]() { m_viewport->alignSelectedFaceToZ(true); });
        connect(btnReset, &QPushButton::clicked, this, [this]() { m_viewport->resetCadModelsTransform(); });

        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Apply | QDialogButtonBox::Close, &dlg);
        connect(buttons->button(QDialogButtonBox::Apply), &QPushButton::clicked, this, [&]() {
            if (rxSpin->value() != 0.0 || rySpin->value() != 0.0 || rzSpin->value() != 0.0) {
                m_viewport->rotateCadModels(rxSpin->value(), rySpin->value(), rzSpin->value(), true);
                rxSpin->setValue(0.0); rySpin->setValue(0.0); rzSpin->setValue(0.0);
            }
            if (dxSpin->value() != 0.0 || dySpin->value() != 0.0 || dzSpin->value() != 0.0) {
                m_viewport->translateCadModels(dxSpin->value(), dySpin->value(), dzSpin->value());
                dxSpin->setValue(0.0); dySpin->setValue(0.0); dzSpin->setValue(0.0);
            }
            });
        connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
        layout->addWidget(buttons);

        dlg.exec();
    }

    void MainWindow::onCadFaceSelected(const CadFaceInfo& faceInfo) {
        if (!faceInfo.success) {
            m_hasArmedCadNominal = false;
            return;
        }

        m_hasArmedCadNominal = true;
        m_armedCadDiameterMm = faceInfo.nominalDiameter;
        m_armedCadLocationMm = Eigen::Vector3d(
            faceInfo.centerOrCentroid.X(),
            faceInfo.centerOrCentroid.Y(),
            faceInfo.centerOrCentroid.Z()
        );
        m_armedCadNormalMm = Eigen::Vector3d(
            faceInfo.normalOrAxis.X(),
            faceInfo.normalOrAxis.Y(),
            faceInfo.normalOrAxis.Z()
        ).normalized();
        m_armedCadIsInternal = faceInfo.isInternal;
        m_armedCadDescription = QString::fromStdString(faceInfo.surfaceType);

        if (m_compModeCombo) {
            if (faceInfo.nominalDiameter > 0.0) {
                m_compModeCombo->setCurrentIndex(faceInfo.isInternal ? 1 : 0);
            }
            else {
                m_compModeCombo->setCurrentIndex(0);
            }
        }

        if (m_workplaneCombo && (m_armedCadDescription.contains("Cylinder") || m_armedCadDescription.contains("Plane"))) {
            const double ax = std::abs(m_armedCadNormalMm.x());
            const double ay = std::abs(m_armedCadNormalMm.y());
            const double az = std::abs(m_armedCadNormalMm.z());
            if (az >= 0.999) {
                m_workplaneCombo->setCurrentIndex(0);
            }
            else if (ax >= 0.999) {
                m_workplaneCombo->setCurrentIndex(1);
            }
            else if (ay >= 0.999) {
                m_workplaneCombo->setCurrentIndex(2);
            }
            else {
                m_lastFittedPlaneFrame = WorkplaneFrame::fromPlane(m_armedCadLocationMm, m_armedCadNormalMm);
                m_hasCustomPlane = true;
                m_workplaneCombo->setCurrentIndex(3);
            }
        }

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";

        if (faceInfo.nominalDiameter > 0.0) {
            statusBar()->showMessage(QString("Selected CAD %1 — Nominal Ø: %2%3 (%4) | Ctrl+Click to probe or click 'Auto-Probe CAD'")
                .arg(m_armedCadDescription)
                .arg(toDisplayUnit(faceInfo.nominalDiameter, m_unitSystem), 0, 'f', decimals)
                .arg(unitStr)
                .arg(faceInfo.isInternal ? "Internal Bore" : "External Boss"));
        }
        else {
            statusBar()->showMessage(QString("Selected CAD %1 at (%2, %3, %4)%5 | Ctrl+Click to probe or click 'Auto-Probe CAD'")
                .arg(m_armedCadDescription)
                .arg(toDisplayUnit(m_armedCadLocationMm.x(), m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(m_armedCadLocationMm.y(), m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(m_armedCadLocationMm.z(), m_unitSystem), 0, 'f', decimals)
                .arg(unitStr));
        }
    }

    void MainWindow::onCadSurfaceProbed(const CadSurfaceHit& hit) {
        if (!hit.success) return;

        const Eigen::Vector3d surfPt(hit.surfacePoint.X(), hit.surfacePoint.Y(), hit.surfacePoint.Z());
        const Eigen::Vector3d surfNorm(hit.surfaceNormal.X(), hit.surfaceNormal.Y(), hit.surfaceNormal.Z());

        const double rProbe = (currentCompMode() == ProbeCompMode::Uncompensated) ? 0.0 : m_effectiveProbeRadius;
        const Eigen::Vector3d rubyCenter = surfPt + surfNorm * rProbe;

        m_lastApproachDir = -surfNorm;
        m_recordedDmisHits.push_back({ surfPt, surfNorm });

        Position3D rubyPos{ rubyCenter.x(), rubyCenter.y(), rubyCenter.z() };
        onProbeHit(rubyPos);

        if (m_activePointsGroup && m_activePointsGroup->childCount() > 0) {
            QTreeWidgetItem* lastItem = m_activePointsGroup->child(m_activePointsGroup->childCount() - 1);
            if (lastItem) {
                lastItem->setText(1, QString("N(%1, %2, %3)")
                    .arg(surfNorm.x(), 0, 'f', 3)
                    .arg(surfNorm.y(), 0, 'f', 3)
                    .arg(surfNorm.z(), 0, 'f', 3));
                lastItem->setText(4, "CAD PTMEAS");
            }
        }
    }

    void MainWindow::onAutoProbeCadFaceClicked() {
        if (!m_viewport || !m_viewport->hasCadModel()) {
            QMessageBox::information(this, "No STEP Model Loaded",
                "Please load a 3D STEP model first ('Load STEP' in the CAD & Deviation tab).");
            return;
        }
        if (!m_viewport->hasSelectedCadFace()) {
            QMessageBox::information(this, "Select a CAD Face",
                "Please left-click a face (Plane, Bore, Boss, or Sphere) on the 3D CAD model first, then click 'Auto-Probe CAD'.\n\n"
                "Tip: You can also hold Ctrl + Left-Click directly on any CAD surface to probe individual points.");
            return;
        }

        const CadFaceInfo& faceInfo = m_viewport->lastSelectedFace();
        const QString surfType = QString::fromStdString(faceInfo.surfaceType);

        int defaultPts = 4;
        if (surfType.contains("Cylinder") || surfType.contains("Sphere")) {
            defaultPts = 5;
        }

        std::vector<CadSurfaceHit> sampledHits = m_viewport->sampleSelectedCadFace(defaultPts);
        if (sampledHits.empty()) {
            QMessageBox::warning(this, "Sampling Failed",
                "Could not find valid interior UV sample points on the selected CAD face.");
            return;
        }

        finishFeatureBuffer();
        m_suppressDmisStepAdvance = true;

        for (const auto& hit : sampledHits) {
            onCadSurfaceProbed(hit);
        }

        m_suppressDmisStepAdvance = false;

        if (surfType.contains("Plane") && m_recordedHits.size() >= 3) {
            onFitPlaneClicked();
        }
        else if (surfType.contains("Cylinder") && m_recordedHits.size() >= 5) {
            onFitCylinderClicked();
        }
        else if (surfType.contains("Cylinder") && m_recordedHits.size() >= 3) {
            onFitCircleClicked();
        }
        else if (surfType.contains("Sphere") && m_recordedHits.size() >= 4) {
            onFitSphereClicked();
        }
        else {
            statusBar()->showMessage(QString("Sampled %1 points on %2 — click 'Surface Dev' or a Fit tool to evaluate.")
                .arg(sampledHits.size())
                .arg(surfType));
        }
    }


    void MainWindow::onAssignCadDatumClicked(const QString& datumLetter) {
        const size_t prevCount = m_solvedFeatures.size();

        if (m_viewport && m_viewport->hasCadModel() && m_viewport->hasSelectedCadFace()) {
            const CadFaceInfo& fi = m_viewport->lastSelectedFace();
            // Only block truly vertical side walls (where normal Z is nearly 0)
            if (datumLetter == "A" && fi.surfaceType == "PLANE" && std::abs(fi.normalOrAxis.Z()) < 0.05) {
                QMessageBox::warning(
                    this,
                    "Invalid Datum A Face",
                    "Datum A requires a horizontal leveling plane.\n\n"
                    "The currently selected face is a vertical side wall (normal is perpendicular to Z), which cannot level the Z axis."
                );
                return;
            }
            onAutoProbeCadFaceClicked();
            if (m_solvedFeatures.size() > prevCount) {
                assignFeatureAsDatum(m_solvedFeatures.back().id, datumLetter, true);
                return;
            }
        }

        QTreeWidgetItem* cur = m_featureTree->currentItem();
        while (cur && cur->parent() != nullptr) {
            cur = cur->parent();
        }
        if (cur && cur != m_activePointsGroup && cur->data(0, ROLE_FEATURE_ID).isValid()) {
            assignFeatureAsDatum(cur->data(0, ROLE_FEATURE_ID).toInt(), datumLetter, true);
            return;
        }

        if (!m_solvedFeatures.empty()) {
            assignFeatureAsDatum(m_solvedFeatures.back().id, datumLetter, true);
            return;
        }

        QMessageBox::information(
            this,
            "Specify Datum " + datumLetter,
            QString("To specify Datum %1:\n\n"
                "1. Left-click a valid face on the 3D CAD model and click 'Set Datum %1', OR\n"
                "2. Right-click any solved feature in the Inspection Feature Tree and choose 'Set as Datum %1'.")
            .arg(datumLetter)
        );
    }

    void MainWindow::assignFeatureAsDatum(int featureId, const QString& datumLetter, bool autoSolve321) {
        const QString letter = datumLetter.trimmed().toUpper();
        if (letter != "A" && letter != "B" && letter != "C") return;

        for (auto it = m_featureDatumLetters.begin(); it != m_featureDatumLetters.end(); ) {
            if (it->second == letter && it->first != featureId) {
                int oldId = it->first;
                it = m_featureDatumLetters.erase(it);
                for (int i = 0; i < m_featureTree->topLevelItemCount(); ++i) {
                    QTreeWidgetItem* top = m_featureTree->topLevelItem(i);
                    if (top && top->data(0, ROLE_FEATURE_ID).toInt() == oldId) {
                        QString t = top->text(0);
                        t.remove(QString(" [DAT %1]").arg(letter));
                        top->setText(0, t);
                    }
                }
            }
            else {
                ++it;
            }
        }

        m_featureDatumLetters[featureId] = letter;
        if (letter == "A") m_datumAFeatureId = featureId;
        else if (letter == "B") m_datumBFeatureId = featureId;
        else if (letter == "C") m_datumCFeatureId = featureId;

        const QString badge = QString(" [DAT %1]").arg(letter);
        for (auto& mf : m_solvedFeatures) {
            if (mf.id == featureId) {
                QString n = QString::fromStdString(mf.name);
                n.remove(" [DAT A]"); n.remove(" [DAT B]"); n.remove(" [DAT C]");
                n += badge;
                mf.name = n.toStdString();
            }
        }

        for (int i = 0; i < m_featureTree->topLevelItemCount(); ++i) {
            QTreeWidgetItem* top = m_featureTree->topLevelItem(i);
            if (top && top->data(0, ROLE_FEATURE_ID).isValid() && top->data(0, ROLE_FEATURE_ID).toInt() == featureId) {
                QString title = top->text(0);
                title.remove(" [DAT A]"); title.remove(" [DAT B]"); title.remove(" [DAT C]");
                title += badge;
                top->setText(0, title);
                break;
            }
        }

        statusBar()->showMessage(QString("Assigned Feature #%1 as Datum %2.").arg(featureId).arg(letter));

        if (autoSolve321 && m_datumAFeatureId > 0 && m_datumBFeatureId > 0 && m_datumCFeatureId > 0) {
            tryAutoSolve321Alignment(false);
        }
    }

    bool MainWindow::tryAutoSolve321Alignment(bool showFailureDialog) {
        const MeasuredFeature* featA = nullptr;
        const MeasuredFeature* featB = nullptr;
        const MeasuredFeature* featC = nullptr;

        for (const auto& mf : m_solvedFeatures) {
            if (mf.id == m_datumAFeatureId) featA = &mf;
            if (mf.id == m_datumBFeatureId) featB = &mf;
            if (mf.id == m_datumCFeatureId) featC = &mf;
        }

        if (!featA || !featB || !featC) {
            return false;
        }

        Alignment321Result alignRes = MetrologyMath::compute321Alignment(*featA, *featB, *featC);
        if (!alignRes.success) {
            if (showFailureDialog) {
                playSolveChime(false);
                QMessageBox::warning(this, "3-2-1 Alignment Notice",
                    "Could not compute an orthogonal 3-2-1 coordinate frame from Datums A, B, and C.\n"
                    "Ensure Datum A is a 3D Plane and Datums B & C define a non-collinear axis/origin.");
            }
            return false;
        }

        m_pcsMatrix = alignRes.transformationMatrix;
        m_isPartAligned = true;

        if (m_alignStatusBtn) {
            m_alignStatusBtn->setChecked(true);
            m_alignStatusBtn->setText("🌐\nPCS (A-B-C)");
            m_alignStatusBtn->setStyleSheet(
                "QPushButton { background-color: #1e4620; color: #98c379; border: 1px solid #98c379; "
                "border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }");
        }

        if (m_viewport) {
            m_viewport->setPcsTriadVisual(m_pcsMatrix, 45.0);
        }

        updateDroDisplay();
        playSolveChime(true);
        statusBar()->showMessage(QString("3-2-1 Part Coordinate System (PCS) Active — Aligned to Datums A (%1), B (%2), C (%3).")
            .arg(QString::fromStdString(featA->name))
            .arg(QString::fromStdString(featB->name))
            .arg(QString::fromStdString(featC->name)));
        return true;
    }


    void MainWindow::onFitPlaneClicked() {
        if (m_recordedHits.size() < 3) {
            QMessageBox::warning(this, "Insufficient Points", "At least 3 points are required to fit a 3D Plane.");
            return;
        }

        Eigen::Vector3d avgPos = Eigen::Vector3d::Zero();
        for (const auto& p : m_recordedHits) avgPos += p;
        avgPos /= static_cast<double>(m_recordedHits.size());

        Eigen::Vector3d refPt = avgPos + Eigen::Vector3d(0.0, 0.0, 25.0);
        if (!m_recordedDmisHits.empty()) {
            Eigen::Vector3d avgNorm = Eigen::Vector3d::Zero();
            for (const auto& dh : m_recordedDmisHits) avgNorm += dh.normalVec;
            if (avgNorm.norm() > 1e-6) {
                refPt = avgPos + avgNorm.normalized() * 25.0;
            }
        }
        else if (m_hasArmedCadNominal && m_armedCadNormalMm.norm() > 1e-6) {
            refPt = avgPos + m_armedCadNormalMm.normalized() * 25.0;
        }

        PlaneFitResult res = MetrologyMath::fitPlaneLeastSquares(
            m_recordedHits,
            m_effectiveProbeRadius,
            currentCompMode(),
            &refPt
        );

        if (!res.success) {
            playSolveChime(false);
            QMessageBox::critical(this, "Fit Failed", "Singular point distribution — could not solve 3D Plane.");
            return;
        }
        m_hasArmedCadNominal = false;

        m_lastFittedPlaneFrame = WorkplaneFrame::fromPlane(res.centroid, res.normal);
        m_hasCustomPlane = true;

        const int id = m_featureCounter++;
        const QString featName = (!m_activeDmisFeatureName.isEmpty() && m_activeDmisTreeItem)
            ? m_activeDmisFeatureName : QString("Plane #%1").arg(id);

        MeasuredFeature mf;
        mf.id = id;
        mf.name = featName.toStdString();
        mf.kind = FeatureKind::Plane3D;
        mf.location = res.centroid;
        mf.primaryVector = res.normal;
        mf.diameter = 0.0;
        mf.formError = res.flatness;
        m_featureDmisHits[id] = m_recordedDmisHits;
        if (!m_activeDmisRefId.isEmpty()) m_featureRefIds[id] = m_activeDmisRefId;
        m_solvedFeatures.push_back(mf);

        const bool passed = (res.flatness <= m_defaultTolMm);
        playSolveChime(passed);

        QTreeWidgetItem* planeItem = m_activeDmisTreeItem;
        if (planeItem) {
            planeItem->setText(0, featName);
            while (planeItem->childCount() > 0) delete planeItem->takeChild(0);
            m_activeDmisTreeItem = nullptr;
        }
        else {
            planeItem = new QTreeWidgetItem(m_featureTree, { featName, "", "", "", "" });
        }
        planeItem->setData(0, ROLE_FEATURE_ID, id);
        applyEvaluationToTreeItem(planeItem, res.flatness, true, 0.0, m_defaultTolMm, m_defaultTolMm);

        if (m_viewport) {
            m_viewport->addFittedPlaneVisual(id, res.centroid.x(), res.centroid.y(), res.centroid.z(),
                res.normal.x(), res.normal.y(), res.normal.z());
        }

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";

        new QTreeWidgetItem(planeItem, {
            "Centroid (X, Y, Z)", "--",
            QString("(%1, %2, %3)%4")
                .arg(toDisplayUnit(res.centroid.x(), m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(res.centroid.y(), m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(res.centroid.z(), m_unitSystem), 0, 'f', decimals)
                .arg(unitStr),
            "--", "INFO"
            });
        new QTreeWidgetItem(planeItem, {
            "Normal (I, J, K)", "--",
            QString("(%1, %2, %3)")
                .arg(res.normal.x(), 0, 'f', 5)
                .arg(res.normal.y(), 0, 'f', 5)
                .arg(res.normal.z(), 0, 'f', 5),
            "--", "INFO"
            });
        planeItem->setExpanded(true);

        finishFeatureBuffer();
        statusBar()->showMessage(QString("Solved %1 — Flatness: %2%3")
            .arg(featName)
            .arg(toDisplayUnit(res.flatness, m_unitSystem), 0, 'f', decimals)
            .arg(unitStr));
    }

    void MainWindow::onFitSphereClicked() {
        if (m_recordedHits.size() < 4) {
            QMessageBox::warning(this, "Insufficient Points", "At least 4 points are required to fit a 3D Sphere.");
            return;
        }

        SphereFitResult res = MetrologyMath::fitSphereLeastSquares(
            m_recordedHits,
            m_effectiveProbeRadius,
            currentCompMode()
        );

        if (!res.success) {
            playSolveChime(false);
            QMessageBox::critical(this, "Fit Failed", "Could not solve 3D Sphere from the recorded points.");
            return;
        }

        const double actualDiam = res.radius * 2.0;
        const bool hasNominal = (m_hasArmedCadNominal && m_armedCadDiameterMm > 0.0);
        const double nominalDiam = hasNominal ? m_armedCadDiameterMm : 0.0;
        m_hasArmedCadNominal = false;

        const int id = m_featureCounter++;
        const QString featName = (!m_activeDmisFeatureName.isEmpty() && m_activeDmisTreeItem)
            ? m_activeDmisFeatureName : QString("Sphere #%1").arg(id);

        MeasuredFeature mf;
        mf.id = id;
        mf.name = featName.toStdString();
        mf.kind = FeatureKind::Sphere3D;
        mf.location = res.center;
        mf.diameter = actualDiam;
        mf.formError = res.formError;
        m_featureDmisHits[id] = m_recordedDmisHits;
        if (!m_activeDmisRefId.isEmpty()) m_featureRefIds[id] = m_activeDmisRefId;
        m_solvedFeatures.push_back(mf);

        const bool passed = !hasNominal || (std::abs(actualDiam - nominalDiam) <= m_defaultTolMm);
        playSolveChime(passed);

        QTreeWidgetItem* sphereItem = m_activeDmisTreeItem;
        if (sphereItem) {
            sphereItem->setText(0, featName);
            while (sphereItem->childCount() > 0) delete sphereItem->takeChild(0);
            m_activeDmisTreeItem = nullptr;
        }
        else {
            sphereItem = new QTreeWidgetItem(m_featureTree, { featName, "", "", "", "" });
        }
        sphereItem->setData(0, ROLE_FEATURE_ID, id);
        applyEvaluationToTreeItem(sphereItem, actualDiam, hasNominal, nominalDiam, m_defaultTolMm, m_defaultTolMm);

        if (m_viewport) {
            m_viewport->addFittedSphereVisual(id, res.center.x(), res.center.y(), res.center.z(), res.radius);
        }

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";

        new QTreeWidgetItem(sphereItem, {
            "Center (X, Y, Z)", "--",
            QString("(%1, %2, %3)%4")
                .arg(toDisplayUnit(res.center.x(), m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(res.center.y(), m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(res.center.z(), m_unitSystem), 0, 'f', decimals)
                .arg(unitStr),
            "--", "INFO"
            });
        new QTreeWidgetItem(sphereItem, {
            "Sphericity / Form", "--",
            QString("%1%2").arg(toDisplayUnit(res.formError, m_unitSystem), 0, 'f', decimals).arg(unitStr),
            "--", "FORM"
            });
        sphereItem->setExpanded(true);

        finishFeatureBuffer();
        statusBar()->showMessage(QString("Solved %1 — Ø%2%3")
            .arg(featName)
            .arg(toDisplayUnit(actualDiam, m_unitSystem), 0, 'f', decimals)
            .arg(unitStr));
    }

    void MainWindow::onFitCircleClicked() {
        if (m_recordedHits.size() < 3) {
            QMessageBox::warning(this, "Insufficient Points", "At least 3 points are required to fit a 2D Circle.");
            return;
        }

        WorkplaneFrame wp = currentWorkplane();
        Circle2DFitResult res = MetrologyMath::fitCircle2DLeastSquares(
            m_recordedHits,
            wp,
            m_effectiveProbeRadius,
            currentCompMode()
        );

        if (!res.success) {
            playSolveChime(false);
            QMessageBox::critical(this, "Fit Failed", "Collinear points — could not solve 2D Circle.");
            return;
        }

        const double actualDiam = res.radius * 2.0;
        const bool hasNominal = (m_hasArmedCadNominal && m_armedCadDiameterMm > 0.0);
        const double nominalDiam = hasNominal ? m_armedCadDiameterMm : 0.0;
        m_hasArmedCadNominal = false;

        const int id = m_featureCounter++;
        const QString featName = (!m_activeDmisFeatureName.isEmpty() && m_activeDmisTreeItem)
            ? m_activeDmisFeatureName : QString("Circle #%1").arg(id);

        MeasuredFeature mf;
        mf.id = id;
        mf.name = featName.toStdString();
        mf.kind = FeatureKind::Circle2D;
        mf.location = res.center;
        mf.primaryVector = res.planeNormal;
        mf.diameter = actualDiam;
        mf.formError = res.circularity;
        m_featureDmisHits[id] = m_recordedDmisHits;
        if (!m_activeDmisRefId.isEmpty()) m_featureRefIds[id] = m_activeDmisRefId;
        m_solvedFeatures.push_back(mf);

        const bool passed = !hasNominal || (std::abs(actualDiam - nominalDiam) <= m_defaultTolMm);
        playSolveChime(passed);

        QTreeWidgetItem* circleItem = m_activeDmisTreeItem;
        if (circleItem) {
            circleItem->setText(0, featName);
            while (circleItem->childCount() > 0) delete circleItem->takeChild(0);
            m_activeDmisTreeItem = nullptr;
        }
        else {
            circleItem = new QTreeWidgetItem(m_featureTree, { featName, "", "", "", "" });
        }
        circleItem->setData(0, ROLE_FEATURE_ID, id);
        applyEvaluationToTreeItem(circleItem, actualDiam, hasNominal, nominalDiam, m_defaultTolMm, m_defaultTolMm);

        if (m_viewport) {
            m_viewport->addFittedCircleVisual(id, res.center.x(), res.center.y(), res.center.z(),
                res.planeNormal.x(), res.planeNormal.y(), res.planeNormal.z(),
                res.radius);
        }

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";

        new QTreeWidgetItem(circleItem, {
            "Center (X, Y, Z)", "--",
            QString("(%1, %2, %3)%4")
                .arg(toDisplayUnit(res.center.x(), m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(res.center.y(), m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(res.center.z(), m_unitSystem), 0, 'f', decimals)
                .arg(unitStr),
            "--", "INFO"
            });
        new QTreeWidgetItem(circleItem, {
            "Circularity", "--",
            QString("%1%2").arg(toDisplayUnit(res.circularity, m_unitSystem), 0, 'f', decimals).arg(unitStr),
            "--", "FORM"
            });
        circleItem->setExpanded(true);

        finishFeatureBuffer();
        statusBar()->showMessage(QString("Solved %1 — Ø%2%3")
            .arg(featName)
            .arg(toDisplayUnit(actualDiam, m_unitSystem), 0, 'f', decimals)
            .arg(unitStr));
    }


    void MainWindow::onFitSlotClicked() {
        if (m_recordedHits.size() < 5) {
            QMessageBox::warning(this, "Insufficient Points for 2D Slot",
                "Please record at least 5 probe hits (e.g., 2 on each parallel side wall and 1+ on each end cap) to solve a 2D Slot.");
            return;
        }

        WorkplaneFrame wp = currentWorkplane();
        const Slot2DFitResult fit = MetrologyMath::fitObroundSlot2D(m_recordedHits, wp.wAxis);
        if (!fit.success) {
            playSolveChime(false);
            QMessageBox::warning(this, "2D Slot Fit Failed",
                "Could not converge on an obround slot profile from the recorded points.");
            return;
        }

        const ProbeCompMode comp = currentCompMode();
        double compRadius = fit.rubyRadius;
        if (comp == ProbeCompMode::Internal) {
            compRadius = fit.rubyRadius + m_effectiveProbeRadius;
        }
        else if (comp == ProbeCompMode::External) {
            compRadius = fit.rubyRadius - m_effectiveProbeRadius;
            if (compRadius <= 1e-4) {
                playSolveChime(false);
                QMessageBox::warning(this, "Invalid External Probe Compensation",
                    "Solved probe-center radius is smaller than the active stylus radius — verify External vs Internal probe compensation.");
                return;
            }
        }

        const double slotWidth = compRadius * 2.0;
        const double slotLength = fit.spineLength + slotWidth;
        const bool hasNominal = (m_hasArmedCadNominal && m_armedCadDiameterMm > 0.0);
        const double nominalWidth = hasNominal ? m_armedCadDiameterMm : 0.0;
        m_hasArmedCadNominal = false;

        const int id = m_featureCounter++;
        const QString featName = (!m_activeDmisFeatureName.isEmpty() && m_activeDmisTreeItem)
            ? m_activeDmisFeatureName : QString("Slot #%1").arg(id);

        MeasuredFeature mf;
        mf.id = id;
        mf.name = featName.toStdString();
        mf.kind = FeatureKind::Slot2D;
        mf.location = fit.center;
        mf.primaryVector = fit.normal;
        mf.secondaryVector = fit.majorAxis;
        mf.diameter = slotWidth;
        mf.length = slotLength;
        mf.formError = fit.formError;
        m_featureDmisHits[id] = m_recordedDmisHits;
        if (!m_activeDmisRefId.isEmpty()) m_featureRefIds[id] = m_activeDmisRefId;
        m_solvedFeatures.push_back(mf);

        const bool passed = !hasNominal || (std::abs(slotWidth - nominalWidth) <= m_defaultTolMm);
        playSolveChime(passed);

        QTreeWidgetItem* slotItem = m_activeDmisTreeItem;
        if (slotItem) {
            slotItem->setText(0, featName);
            while (slotItem->childCount() > 0) delete slotItem->takeChild(0);
            m_activeDmisTreeItem = nullptr;
        }
        else {
            slotItem = new QTreeWidgetItem(m_featureTree, { featName, "", "", "", "" });
        }
        slotItem->setData(0, ROLE_FEATURE_ID, id);
        applyEvaluationToTreeItem(slotItem, slotWidth, hasNominal, nominalWidth, m_defaultTolMm, m_defaultTolMm);

        if (m_viewport) {
            m_viewport->addFittedSlotVisual(
                id,
                mf.location.x(), mf.location.y(), mf.location.z(),
                mf.primaryVector.x(), mf.primaryVector.y(), mf.primaryVector.z(),
                mf.secondaryVector.x(), mf.secondaryVector.y(), mf.secondaryVector.z(),
                slotWidth, slotLength
            );
        }

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";

        new QTreeWidgetItem(slotItem, {
            "Slot Total Length", "--",
            QString("%1%2").arg(toDisplayUnit(slotLength, m_unitSystem), 0, 'f', decimals).arg(unitStr),
            "--", "LENGTH"
            });
        new QTreeWidgetItem(slotItem, {
            "Center (X, Y, Z)", "--",
            QString("(%1, %2, %3)%4")
                .arg(toDisplayUnit(fit.center.x(), m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(fit.center.y(), m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(fit.center.z(), m_unitSystem), 0, 'f', decimals)
                .arg(unitStr),
            "--", "INFO"
            });
        new QTreeWidgetItem(slotItem, {
            "Major Axis (I, J, K)", "--",
            QString("(%1, %2, %3)")
                .arg(fit.majorAxis.x(), 0, 'f', 5)
                .arg(fit.majorAxis.y(), 0, 'f', 5)
                .arg(fit.majorAxis.z(), 0, 'f', 5),
            "--", "INFO"
            });
        new QTreeWidgetItem(slotItem, {
            "Profile Form Error", "--",
            QString("%1%2").arg(toDisplayUnit(fit.formError, m_unitSystem), 0, 'f', decimals).arg(unitStr),
            "--", "FORM"
            });
        slotItem->setExpanded(true);

        finishFeatureBuffer();
        statusBar()->showMessage(QString("Solved %1 — Width: %2%3 x Length: %4%3")
            .arg(featName)
            .arg(toDisplayUnit(slotWidth, m_unitSystem), 0, 'f', decimals)
            .arg(unitStr)
            .arg(toDisplayUnit(slotLength, m_unitSystem), 0, 'f', decimals));
    }

    void MainWindow::onFitLineClicked() {
        if (m_recordedHits.size() < 2) {
            QMessageBox::warning(this, "Insufficient Points", "At least 2 points are required to fit a 2D Line.");
            return;
        }

        WorkplaneFrame wp = currentWorkplane();
        Eigen::Vector3d avgPos = Eigen::Vector3d::Zero();
        for (const auto& p : m_recordedHits) avgPos += p;
        avgPos /= static_cast<double>(m_recordedHits.size());

        Eigen::Vector3d approachDir = (m_lastApproachDir.norm() > 1e-6)
            ? Eigen::Vector3d(-m_lastApproachDir.normalized())
            : wp.vAxis;
        if (!m_recordedDmisHits.empty()) {
            Eigen::Vector3d avgNorm = Eigen::Vector3d::Zero();
            for (const auto& dh : m_recordedDmisHits) avgNorm += dh.normalVec;
            if (avgNorm.norm() > 1e-6) {
                approachDir = avgNorm.normalized();
            }
        }
        const Eigen::Vector3d refPt = avgPos + approachDir * 25.0;

        Line2DFitResult res = MetrologyMath::fitLine2DLeastSquares(
            m_recordedHits,
            wp,
            m_effectiveProbeRadius,
            currentCompMode(),
            &refPt
        );

        if (!res.success) {
            playSolveChime(false);
            QMessageBox::critical(this, "Fit Failed", "Could not solve 2D Line from the recorded points.");
            return;
        }

        const int id = m_featureCounter++;
        const QString featName = (!m_activeDmisFeatureName.isEmpty() && m_activeDmisTreeItem)
            ? m_activeDmisFeatureName : QString("Line #%1").arg(id);

        MeasuredFeature mf;
        mf.id = id;
        mf.name = featName.toStdString();
        mf.kind = FeatureKind::Line2D;
        mf.location = res.centroid;
        mf.primaryVector = res.direction;
        mf.secondaryVector = res.edgeNormal;
        mf.diameter = 0.0;
        mf.formError = res.straightness;
        m_featureDmisHits[id] = m_recordedDmisHits;
        if (!m_activeDmisRefId.isEmpty()) m_featureRefIds[id] = m_activeDmisRefId;
        m_solvedFeatures.push_back(mf);

        const bool passed = (res.straightness <= m_defaultTolMm);
        playSolveChime(passed);

        QTreeWidgetItem* lineItem = m_activeDmisTreeItem;
        if (lineItem) {
            lineItem->setText(0, featName);
            while (lineItem->childCount() > 0) delete lineItem->takeChild(0);
            m_activeDmisTreeItem = nullptr;
        }
        else {
            lineItem = new QTreeWidgetItem(m_featureTree, { featName, "", "", "", "" });
        }
        lineItem->setData(0, ROLE_FEATURE_ID, id);
        applyEvaluationToTreeItem(lineItem, res.straightness, true, 0.0, m_defaultTolMm, m_defaultTolMm);

        if (m_viewport && m_recordedHits.size() >= 2) {
            double tMin = 0.0, tMax = 0.0;
            for (size_t i = 0; i < m_recordedHits.size(); ++i) {
                const double t = (m_recordedHits[i] - res.centroid).dot(res.direction);
                if (i == 0 || t < tMin) tMin = t;
                if (i == 0 || t > tMax) tMax = t;
            }
            const Eigen::Vector3d p1 = res.centroid + tMin * res.direction;
            const Eigen::Vector3d p2 = res.centroid + tMax * res.direction;
            m_viewport->addFittedLineVisual(id, p1.x(), p1.y(), p1.z(), p2.x(), p2.y(), p2.z());
        }

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";

        new QTreeWidgetItem(lineItem, {
            "Centroid (X, Y, Z)", "--",
            QString("(%1, %2, %3)%4")
                .arg(toDisplayUnit(res.centroid.x(), m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(res.centroid.y(), m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(res.centroid.z(), m_unitSystem), 0, 'f', decimals)
                .arg(unitStr),
            "--", "INFO"
            });
        new QTreeWidgetItem(lineItem, {
            "Direction (I, J, K)", "--",
            QString("(%1, %2, %3)")
                .arg(res.direction.x(), 0, 'f', 5)
                .arg(res.direction.y(), 0, 'f', 5)
                .arg(res.direction.z(), 0, 'f', 5),
            "--", "INFO"
            });
        lineItem->setExpanded(true);

        finishFeatureBuffer();
        statusBar()->showMessage(QString("Solved %1 — Straightness: %2%3")
            .arg(featName)
            .arg(toDisplayUnit(res.straightness, m_unitSystem), 0, 'f', decimals)
            .arg(unitStr));
    }

    void MainWindow::onFitCylinderClicked() {
        if (m_recordedHits.size() < 5) {
            QMessageBox::warning(this, "Insufficient Points", "At least 5 points across multiple depths are required to fit a 3D Cylinder.");
            return;
        }

        CylinderFitResult res = MetrologyMath::fitCylinderLeastSquares(
            m_recordedHits,
            m_effectiveProbeRadius,
            currentCompMode(),
            m_hasArmedCadNominal ? &m_armedCadNormalMm : nullptr
        );

        if (!res.success) {
            playSolveChime(false);
            QMessageBox::critical(this, "Fit Failed", "Could not solve 3D Cylinder from the recorded points.");
            return;
        }

        double minT = 1e18, maxT = -1e18;
        for (const auto& pt : m_recordedHits) {
            const double t = (pt - res.center).dot(res.axis);
            minT = std::min(minT, t);
            maxT = std::max(maxT, t);
        }
        const double cylHeight = std::max(4.0, maxT - minT);

        const double actualDiam = res.diameter;
        const bool hasNominal = (m_hasArmedCadNominal && m_armedCadDiameterMm > 0.0);
        const double nominalDiam = hasNominal ? m_armedCadDiameterMm : 0.0;
        m_hasArmedCadNominal = false;

        const int id = m_featureCounter++;
        const QString featName = (!m_activeDmisFeatureName.isEmpty() && m_activeDmisTreeItem)
            ? m_activeDmisFeatureName : QString("Cylinder #%1").arg(id);

        MeasuredFeature mf;
        mf.id = id;
        mf.name = featName.toStdString();
        mf.kind = FeatureKind::Cylinder3D;
        mf.location = res.center;
        mf.primaryVector = res.axis;
        mf.diameter = actualDiam;
        mf.length = cylHeight;
        mf.formError = res.cylindricity;
        m_featureDmisHits[id] = m_recordedDmisHits;
        if (!m_activeDmisRefId.isEmpty()) m_featureRefIds[id] = m_activeDmisRefId;
        m_solvedFeatures.push_back(mf);

        const bool passed = !hasNominal || (std::abs(actualDiam - nominalDiam) <= m_defaultTolMm);
        playSolveChime(passed);

        QTreeWidgetItem* cylItem = m_activeDmisTreeItem;
        if (cylItem) {
            cylItem->setText(0, featName);
            while (cylItem->childCount() > 0) delete cylItem->takeChild(0);
            m_activeDmisTreeItem = nullptr;
        }
        else {
            cylItem = new QTreeWidgetItem(m_featureTree, { featName, "", "", "", "" });
        }
        cylItem->setData(0, ROLE_FEATURE_ID, id);
        applyEvaluationToTreeItem(cylItem, actualDiam, hasNominal, nominalDiam, m_defaultTolMm, m_defaultTolMm);

        if (m_viewport) {
            m_viewport->addFittedCylinderVisual(
                id,
                res.center.x(), res.center.y(), res.center.z(),
                res.axis.x(), res.axis.y(), res.axis.z(),
                res.radius, cylHeight
            );
        }

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";

        new QTreeWidgetItem(cylItem, {
            "Axis Point (X, Y, Z)", "--",
            QString("(%1, %2, %3)%4")
                .arg(toDisplayUnit(res.center.x(), m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(res.center.y(), m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(res.center.z(), m_unitSystem), 0, 'f', decimals)
                .arg(unitStr),
            "--", "INFO"
            });
        new QTreeWidgetItem(cylItem, {
            "Axis Vector (I, J, K)", "--",
            QString("(%1, %2, %3)")
                .arg(res.axis.x(), 0, 'f', 5)
                .arg(res.axis.y(), 0, 'f', 5)
                .arg(res.axis.z(), 0, 'f', 5),
            "--", "INFO"
            });
        new QTreeWidgetItem(cylItem, {
            "Cylindricity / Form", "--",
            QString("%1%2").arg(toDisplayUnit(res.cylindricity, m_unitSystem), 0, 'f', decimals).arg(unitStr),
            "--", "FORM"
            });
        cylItem->setExpanded(true);

        finishFeatureBuffer();
        statusBar()->showMessage(QString("Solved %1 — Ø%2%3, Cylindricity: %4%3")
            .arg(featName)
            .arg(toDisplayUnit(actualDiam, m_unitSystem), 0, 'f', decimals)
            .arg(unitStr)
            .arg(toDisplayUnit(res.cylindricity, m_unitSystem), 0, 'f', decimals));
    }


    

    

    void MainWindow::onMeasureRelationClicked() {
        if (m_solvedFeatures.size() < 2) {
            QMessageBox::information(this, "Need At Least 2 Features",
                "Please fit at least two geometric features before computing a distance or angle relation.");
            return;
        }

        QDialog dlg(this);
        dlg.setWindowTitle("Compute Feature-to-Feature Relation");
        auto* form = new QFormLayout(&dlg);

        auto* comboA = new QComboBox(&dlg);
        auto* comboB = new QComboBox(&dlg);
        for (size_t i = 0; i < m_solvedFeatures.size(); ++i) {
            const QString label = QString::fromStdString(m_solvedFeatures[i].name);
            comboA->addItem(label, static_cast<int>(i));
            comboB->addItem(label, static_cast<int>(i));
        }
        comboA->setCurrentIndex(static_cast<int>(m_solvedFeatures.size()) - 2);
        comboB->setCurrentIndex(static_cast<int>(m_solvedFeatures.size()) - 1);

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";

        auto* hasNomCheck = new QCheckBox("Evaluate against nominal distance", &dlg);
        hasNomCheck->setChecked(true);

        auto* nomSpin = new QDoubleSpinBox(&dlg);
        nomSpin->setRange(0.0, 10000.0);
        nomSpin->setDecimals(decimals);
        nomSpin->setValue(toDisplayUnit(50.0, m_unitSystem));
        nomSpin->setSuffix(unitStr);

        auto* tolSpin = new QDoubleSpinBox(&dlg);
        tolSpin->setRange(0.0001, 100.0);
        tolSpin->setDecimals(decimals);
        tolSpin->setValue(toDisplayUnit(m_defaultTolMm, m_unitSystem));
        tolSpin->setSuffix(unitStr);

        form->addRow("Feature A:", comboA);
        form->addRow("Feature B:", comboB);
        form->addRow("", hasNomCheck);
        form->addRow("Nominal 2D Distance:", nomSpin);
        form->addRow("±Tolerance:", tolSpin);

        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
        connect(buttons, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
        form->addRow(buttons);

        if (dlg.exec() != QDialog::Accepted) return;

        const int idxA = comboA->currentData().toInt();
        const int idxB = comboB->currentData().toInt();
        if (idxA == idxB) {
            QMessageBox::warning(this, "Invalid Selection", "Please select two distinct features.");
            return;
        }

        const MeasuredFeature& featA = m_solvedFeatures[idxA];
        const MeasuredFeature& featB = m_solvedFeatures[idxB];
        FeatureRelationResult rel = MetrologyMath::computeFeatureRelation(featA, featB, currentWorkplane());

        if (!rel.success) {
            playSolveChime(false);
            QMessageBox::critical(this, "Relation Failed", "Could not compute geometric relation.");
            return;
        }

        const bool useNom = hasNomCheck->isChecked();
        const double scaleToMm = (m_unitSystem == UnitSystem::Millimeters) ? 1.0 : 25.4;
        const double nomMm = nomSpin->value() * scaleToMm;
        const double tolMm = tolSpin->value() * scaleToMm;

        const QString relTitle = QString("Dist [%1 → %2]")
            .arg(QString::fromStdString(featA.name), QString::fromStdString(featB.name));

        auto* relItem = new QTreeWidgetItem(m_featureTree, { relTitle, "", "", "", "" });
        applyEvaluationToTreeItem(relItem, rel.distance2D, useNom, nomMm, tolMm, tolMm);

        new QTreeWidgetItem(relItem, {
            "3D Center Distance", "--",
            QString("%1%2").arg(toDisplayUnit(rel.distance3D, m_unitSystem), 0, 'f', decimals).arg(unitStr),
            "--", "INFO"
            });
        new QTreeWidgetItem(relItem, {
            "3D Angle", "--",
            QString("%1°").arg(rel.angleDegrees, 0, 'f', 3),
            "--", "ANGLE"
            });
        new QTreeWidgetItem(relItem, {
            "Delta (dX, dY, dZ)", "--",
            QString("(%1, %2, %3)%4")
                .arg(toDisplayUnit(rel.deltaXYZ.x(), m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(rel.deltaXYZ.y(), m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(rel.deltaXYZ.z(), m_unitSystem), 0, 'f', decimals)
                .arg(unitStr),
            "--", "INFO"
            });
        relItem->setExpanded(true);

        const bool passed = !useNom || (std::abs(rel.distance2D - nomMm) <= tolMm);
        playSolveChime(passed);
        statusBar()->showMessage(QString("Computed %1: 2D = %2%3, Angle = %4°")
            .arg(relTitle)
            .arg(toDisplayUnit(rel.distance2D, m_unitSystem), 0, 'f', decimals)
            .arg(unitStr)
            .arg(rel.angleDegrees, 0, 'f', 3));
    }

    void MainWindow::onRun321AlignmentClicked() {
        if (m_solvedFeatures.size() < 3) {
            QMessageBox::information(this, "3-2-1 Datum Alignment",
                "Please solve at least 3 features first (e.g., Primary Plane, Secondary Line, Tertiary Point/Circle).");
            return;
        }

        QDialog dlg(this);
        dlg.setWindowTitle("3-2-1 Part Coordinate System (PCS) Alignment");
        auto* form = new QFormLayout(&dlg);

        auto* levelCombo = new QComboBox(&dlg);
        auto* rotateCombo = new QComboBox(&dlg);
        auto* originCombo = new QComboBox(&dlg);

        for (size_t i = 0; i < m_solvedFeatures.size(); ++i) {
            const QString label = QString::fromStdString(m_solvedFeatures[i].name);
            levelCombo->addItem(label, static_cast<int>(i));
            rotateCombo->addItem(label, static_cast<int>(i));
            originCombo->addItem(label, static_cast<int>(i));
        }

        levelCombo->setCurrentIndex(0);
        rotateCombo->setCurrentIndex(std::min<int>(1, static_cast<int>(m_solvedFeatures.size()) - 1));
        originCombo->setCurrentIndex(std::min<int>(2, static_cast<int>(m_solvedFeatures.size()) - 1));

        form->addRow("1. Primary Datum (Level +Z):", levelCombo);
        form->addRow("2. Secondary Datum (Rotate +X):", rotateCombo);
        form->addRow("3. Tertiary Datum (Origin 0,0,0):", originCombo);

        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
        connect(buttons, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
        form->addRow(buttons);

        if (dlg.exec() != QDialog::Accepted) return;

        const MeasuredFeature& levelFeat = m_solvedFeatures[levelCombo->currentData().toInt()];
        const MeasuredFeature& rotateFeat = m_solvedFeatures[rotateCombo->currentData().toInt()];
        const MeasuredFeature& originFeat = m_solvedFeatures[originCombo->currentData().toInt()];

        assignFeatureAsDatum(levelFeat.id, "A", false);
        assignFeatureAsDatum(rotateFeat.id, "B", false);
        assignFeatureAsDatum(originFeat.id, "C", false);

        if (!tryAutoSolve321Alignment(true)) {
            return;
        }
    }

    void MainWindow::onEditToleranceClicked() {
        QTreeWidgetItem* item = m_featureTree->currentItem();
        if (!item || item == m_activePointsGroup) {
            QMessageBox::information(this, "Select a Feature",
                "Please highlight a solved feature row in the Inspection Feature Tree to edit its nominal and tolerance.");
            return;
        }
        while (item->parent() != nullptr) {
            item = item->parent();
        }
        if (!item->data(0, ROLE_ACTUAL_MM).isValid()) {
            QMessageBox::information(this, "Not Evaluatable", "The selected row does not contain a primary measurement value.");
            return;
        }

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";
        const double scaleToMm = (m_unitSystem == UnitSystem::Millimeters) ? 1.0 : 25.4;

        const double actualMm = item->data(0, ROLE_ACTUAL_MM).toDouble();
        const double curNomMm = item->data(0, ROLE_NOMINAL_MM).toDouble();
        const double curPlusMm = item->data(0, ROLE_PLUS_TOL_MM).isValid() ? item->data(0, ROLE_PLUS_TOL_MM).toDouble() : m_defaultTolMm;
        const double curMinusMm = item->data(0, ROLE_MINUS_TOL_MM).isValid() ? item->data(0, ROLE_MINUS_TOL_MM).toDouble() : m_defaultTolMm;

        QDialog dlg(this);
        dlg.setWindowTitle("Edit Feature Nominal & Tolerance — " + item->text(0));
        auto* form = new QFormLayout(&dlg);

        auto* nomSpin = new QDoubleSpinBox(&dlg);
        nomSpin->setRange(-10000.0, 10000.0);
        nomSpin->setDecimals(decimals);
        nomSpin->setValue(toDisplayUnit(curNomMm, m_unitSystem));
        nomSpin->setSuffix(unitStr);

        auto* plusSpin = new QDoubleSpinBox(&dlg);
        plusSpin->setRange(0.0, 100.0);
        plusSpin->setDecimals(decimals);
        plusSpin->setValue(toDisplayUnit(curPlusMm, m_unitSystem));
        plusSpin->setSuffix(unitStr);

        auto* minusSpin = new QDoubleSpinBox(&dlg);
        minusSpin->setRange(0.0, 100.0);
        minusSpin->setDecimals(decimals);
        minusSpin->setValue(toDisplayUnit(curMinusMm, m_unitSystem));
        minusSpin->setSuffix(unitStr);

        form->addRow("Feature:", new QLabel(item->text(0), &dlg));
        form->addRow("Nominal Value:", nomSpin);
        form->addRow("+Tolerance:", plusSpin);
        form->addRow("-Tolerance:", minusSpin);

        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
        connect(buttons, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
        form->addRow(buttons);

        if (dlg.exec() != QDialog::Accepted) return;

        applyEvaluationToTreeItem(
            item,
            actualMm,
            true,
            nomSpin->value() * scaleToMm,
            plusSpin->value() * scaleToMm,
            minusSpin->value() * scaleToMm
        );
        statusBar()->showMessage("Updated nominal & tolerance for " + item->text(0));
    }

    void MainWindow::onClearPointsClicked() {
        finishFeatureBuffer();
        statusBar()->showMessage("Cleared active point buffer.");
    }

    void MainWindow::onEvaluateCadDeviationClicked() {
        if (m_recordedHits.empty()) {
            QMessageBox::information(this, "No Points in Buffer",
                "Please probe or simulate at least one hit before evaluating 3D CAD surface deviation.");
            return;
        }
        if (!m_viewport || !m_viewport->hasCadModel()) {
            QMessageBox::warning(this, "No STEP Model Loaded",
                "Please load a 3D STEP model ('Load STEP' in the CAD & Deviation tab) before running surface deviation.");
            return;
        }

        const TopoDS_Shape shape = m_viewport->getCombinedCadShape();
        double maxAbsDev = 0.0;

        const int id = m_featureCounter++;
        const QString groupName = QString("CAD Surface Dev #%1 (%2 pts)").arg(id).arg(m_recordedHits.size());
        auto* devGroup = new QTreeWidgetItem(m_featureTree, { groupName, "", "", "", "" });

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";

        for (size_t i = 0; i < m_recordedHits.size(); ++i) {
            DeviationResult dev = MetrologyMath::computePointToCadDeviation(
                m_recordedHits[i],
                shape,
                m_effectiveProbeRadius,
                currentCompMode()
            );
            if (!dev.success) continue;

            maxAbsDev = std::max(maxAbsDev, std::abs(dev.signedDeviationMm));
            auto* ptRow = new QTreeWidgetItem(devGroup, { QString("Pt #%1").arg(i + 1), "", "", "", "" });
            applyEvaluationToTreeItem(ptRow, dev.signedDeviationMm, true, 0.0, m_defaultTolMm, m_defaultTolMm);

            m_viewport->addDeviationPointMarker(
                dev.measuredPoint.x(),
                dev.measuredPoint.y(),
                dev.measuredPoint.z(),
                dev.signedDeviationMm,
                m_defaultTolMm
            );
        }

        applyEvaluationToTreeItem(devGroup, maxAbsDev, true, 0.0, m_defaultTolMm, m_defaultTolMm);
        devGroup->setExpanded(true);

        playSolveChime(maxAbsDev <= m_defaultTolMm);
        finishFeatureBuffer();
        statusBar()->showMessage(QString("Evaluated CAD Surface Deviation — Max |Dev|: %1%2")
            .arg(toDisplayUnit(maxAbsDev, m_unitSystem), 0, 'f', decimals)
            .arg(unitStr));
    }


    void MainWindow::onEvaluateGdtCalloutClicked() {
        if (m_solvedFeatures.empty()) {
            QMessageBox::information(
                this,
                "No Solved Features",
                "Please measure and solve at least one feature before evaluating a GD&T callout."
            );
            return;
        }

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";
        const double toDisp = (m_unitSystem == UnitSystem::Millimeters) ? 1.0 : (1.0 / 25.4);
        const double toMm = (m_unitSystem == UnitSystem::Millimeters) ? 1.0 : 25.4;

        QDialog dlg(this);
        dlg.setWindowTitle("ASME Y14.5 GD&T Callout Evaluator");
        dlg.setMinimumWidth(460);

        auto* mainLay = new QVBoxLayout(&dlg);
        auto* form = new QFormLayout();
        form->setSpacing(8);

        auto* calloutCombo = new QComboBox(&dlg);
        calloutCombo->addItem("⊕ True Position (Diametral Zone)", "POSITION");
        calloutCombo->addItem("⊥ Perpendicularity (Orientation to Datum)", "PERPENDICULARITY");
        calloutCombo->addItem("∥ Parallelism (Orientation to Datum)", "PARALLELISM");
        calloutCombo->addItem("◎ Concentricity / Coaxiality", "CONCENTRICITY");

        auto* targetCombo = new QComboBox(&dlg);
        auto* datumCombo = new QComboBox(&dlg);

        int defaultTargetIdx = static_cast<int>(m_solvedFeatures.size()) - 1;
        int defaultDatumIdx = 0;

        QTreeWidgetItem* curTree = m_featureTree->currentItem();
        while (curTree && curTree->parent() != nullptr) curTree = curTree->parent();
        const int selectedFeatId = (curTree && curTree->data(0, ROLE_FEATURE_ID).isValid())
            ? curTree->data(0, ROLE_FEATURE_ID).toInt()
            : -1;

        for (size_t i = 0; i < m_solvedFeatures.size(); ++i) {
            const auto& mf = m_solvedFeatures[i];
            const QString label = QString("#%1: %2").arg(mf.id).arg(QString::fromStdString(mf.name));
            targetCombo->addItem(label, mf.id);
            datumCombo->addItem(label, mf.id);

            if (mf.id == selectedFeatId) {
                defaultTargetIdx = static_cast<int>(i);
            }
            if (mf.id == m_datumAFeatureId) {
                defaultDatumIdx = static_cast<int>(i);
            }
        }
        targetCombo->setCurrentIndex(defaultTargetIdx);
        datumCombo->setCurrentIndex(defaultDatumIdx);

        auto* tolSpin = new QDoubleSpinBox(&dlg);
        tolSpin->setRange(0.0001, 500.0);
        tolSpin->setDecimals(decimals);
        tolSpin->setSuffix(unitStr);
        tolSpin->setValue(m_defaultTolMm * 2.0 * toDisp);

        auto* matCondCombo = new QComboBox(&dlg);
        matCondCombo->addItem("RFS — Regardless of Feature Size (No Bonus)", "RFS");
        matCondCombo->addItem("MMC (M) — Maximum Material Condition Bonus", "MMC");
        matCondCombo->addItem("LMC (L) — Least Material Condition Bonus", "LMC");

        auto* boreTypeCombo = new QComboBox(&dlg);
        boreTypeCombo->addItem("Internal Feature (Bore / Hole)", true);
        boreTypeCombo->addItem("External Feature (Boss / Pin)", false);

        auto* axesCombo = new QComboBox(&dlg);
        axesCombo->addItem("2D XY Plane (dX, dY)", "XY");
        axesCombo->addItem("2D YZ Plane (dY, dZ)", "YZ");
        axesCombo->addItem("2D ZX Plane (dZ, dX)", "ZX");
        axesCombo->addItem("3D Spherical (dX, dY, dZ)", "XYZ");

        auto makeBasicSpin = [&]() {
            auto* s = new QDoubleSpinBox(&dlg);
            s->setRange(-10000.0, 10000.0);
            s->setDecimals(decimals);
            s->setSuffix(unitStr);
            return s;
            };

        auto* basicXSpin = makeBasicSpin();
        auto* basicYSpin = makeBasicSpin();
        auto* basicZSpin = makeBasicSpin();

        auto syncDefaultsFromTarget = [&]() {
            const int tId = targetCombo->currentData().toInt();
            for (const auto& mf : m_solvedFeatures) {
                if (mf.id == tId) {
                    const Eigen::Vector3d loc = m_isPartAligned
                        ? MetrologyMath::transformPoint(mf.location, m_pcsMatrix)
                        : mf.location;
                    basicXSpin->setValue(loc.x() * toDisp);
                    basicYSpin->setValue(loc.y() * toDisp);
                    basicZSpin->setValue(loc.z() * toDisp);
                    break;
                }
            }
            };
        syncDefaultsFromTarget();

        auto updateFieldStates = [&]() {
            const QString cType = calloutCombo->currentData().toString();
            const bool isPos = (cType == "POSITION");
            datumCombo->setEnabled(!isPos);
            matCondCombo->setEnabled(isPos);
            boreTypeCombo->setEnabled(isPos && matCondCombo->currentData().toString() != "RFS");
            axesCombo->setEnabled(isPos);
            basicXSpin->setEnabled(isPos);
            basicYSpin->setEnabled(isPos);
            basicZSpin->setEnabled(isPos);
            };

        connect(calloutCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), &dlg, [&](int) { updateFieldStates(); });
        connect(matCondCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), &dlg, [&](int) { updateFieldStates(); });
        connect(targetCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), &dlg, [&](int) { syncDefaultsFromTarget(); });
        updateFieldStates();

        form->addRow("GD&T Characteristic:", calloutCombo);
        form->addRow("Target Feature:", targetCombo);
        form->addRow("Reference Datum Feature:", datumCombo);
        form->addRow("Geometric Tolerance Zone:", tolSpin);
        form->addRow("Material Condition:", matCondCombo);
        form->addRow("Feature Boundary:", boreTypeCombo);
        form->addRow("Position Axes:", axesCombo);
        form->addRow("Basic X Dimension:", basicXSpin);
        form->addRow("Basic Y Dimension:", basicYSpin);
        form->addRow("Basic Z Dimension:", basicZSpin);

        mainLay->addLayout(form);

        auto* btnBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
        connect(btnBox, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
        connect(btnBox, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
        mainLay->addWidget(btnBox);

        if (dlg.exec() != QDialog::Accepted) return;

        QJsonObject params{
            { "calloutType", calloutCombo->currentData().toString() },
            { "targetFeatureId", targetCombo->currentData().toInt() },
            { "datumFeatureId", datumCombo->currentData().toInt() },
            { "toleranceMm", tolSpin->value() * toMm },
            { "materialCondition", matCondCombo->currentData().toString() },
            { "isInternalBore", boreTypeCombo->currentData().toBool() },
            { "axesMode", axesCombo->currentData().toString() },
            { "basicX", basicXSpin->value() * toMm },
            { "basicY", basicYSpin->value() * toMm },
            { "basicZ", basicZSpin->value() * toMm }
        };

        evaluateGdtCalloutJson(params);
    }



    void MainWindow::onReverseEngineerPartClicked() {
        if (m_solvedFeatures.empty() && m_recordedHits.empty()) {
            QMessageBox::information(
                this,
                "No Probed Features",
                "Probe and solve at least one feature (planes, circles, cylinders, or lines) before running Reverse Engineering."
            );
            return;
        }

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 3 : 4;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";
        const double toDisp = (m_unitSystem == UnitSystem::Millimeters) ? 1.0 : (1.0 / 25.4);
        const double toMm = (m_unitSystem == UnitSystem::Millimeters) ? 1.0 : 25.4;

        QDialog dlg(this);
        dlg.setWindowTitle("Reverse Engineering & CAD Reconstruction Studio");
        dlg.setMinimumWidth(460);

        auto* mainLay = new QVBoxLayout(&dlg);
        auto* summaryLbl = new QLabel(
            QString("Solved Features Available: <b>%1</b> &nbsp;|&nbsp; Active Buffer Points: <b>%2</b>")
            .arg(m_solvedFeatures.size())
            .arg(m_recordedHits.size()),
            &dlg
        );
        summaryLbl->setStyleSheet("color: #86efac; font-size: 12px; padding: 4px 0;");
        mainLay->addWidget(summaryLbl);

        auto* form = new QFormLayout();
        form->setSpacing(8);

        auto* modeCombo = new QComboBox(&dlg);
        modeCombo->addItem("🧊 2.5D Prismatic Solid (.STEP — Stock Block + Boolean Bores)", "PRISMATIC_SOLID");
        modeCombo->addItem("📐 2D Profile Sketch (.DXF — Circles, Edges & Point Cloud for Fusion)", "DXF_2D_PROFILE");
        modeCombo->addItem("🧩 3D Solved Surface Compound (.STEP — Individual Fitted Primitives)", "PRIMITIVES_COMPOUND");

        auto* thicknessSpin = new QDoubleSpinBox(&dlg);
        thicknessSpin->setRange(0.5, 2000.0);
        thicknessSpin->setDecimals(decimals);
        thicknessSpin->setSuffix(unitStr);
        thicknessSpin->setValue(15.0 * toDisp);

        auto* marginSpin = new QDoubleSpinBox(&dlg);
        marginSpin->setRange(0.0, 500.0);
        marginSpin->setDecimals(decimals);
        marginSpin->setSuffix(unitStr);
        marginSpin->setValue(10.0 * toDisp);
        marginSpin->setToolTip("Margin added around the outer hole pattern if you did not probe all 4 outer perimeter walls");

        auto* loadInViewChk = new QCheckBox("Immediately load reconstructed 3D STEP model into viewport", &dlg);
        loadInViewChk->setChecked(true);

        auto* usePcsChk = new QCheckBox("Export DXF in active 3-2-1 Part Coordinate System (PCS)", &dlg);
        usePcsChk->setChecked(m_isPartAligned);
        usePcsChk->setEnabled(m_isPartAligned);

        connect(modeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), &dlg, [&](int) {
            const QString m = modeCombo->currentData().toString();
            const bool isDxf = (m == "DXF_2D_PROFILE");
            thicknessSpin->setEnabled(!isDxf);
            marginSpin->setEnabled(m == "PRISMATIC_SOLID");
            loadInViewChk->setEnabled(!isDxf);
            });

        form->addRow("Reconstruction Mode:", modeCombo);
        form->addRow("Part Z Thickness:", thicknessSpin);
        form->addRow("Outer Stock Margin:", marginSpin);
        form->addRow("", loadInViewChk);
        form->addRow("", usePcsChk);

        mainLay->addLayout(form);

        auto* btnBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
        btnBox->button(QDialogButtonBox::Ok)->setText("Generate & Save CAD...");
        connect(btnBox, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
        connect(btnBox, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
        mainLay->addWidget(btnBox);

        if (dlg.exec() != QDialog::Accepted) return;

        const QString selectedMode = modeCombo->currentData().toString();
        const bool isDxf = (selectedMode == "DXF_2D_PROFILE");

        const QString defaultFile = isDxf ? "reverse_engineered_profile.dxf" : "reverse_engineered_part.step";
        const QString filter = isDxf
            ? "AutoCAD 2D DXF Sketch (*.dxf)"
            : "STEP 3D CAD Model (*.step *.stp)";

        const QString savePath = QFileDialog::getSaveFileName(
            this,
            "Save Reverse-Engineered CAD Model",
            defaultFile,
            filter
        );
        if (savePath.isEmpty()) return;

        QJsonObject params{
            { "mode", selectedMode },
            { "filePath", savePath },
            { "thicknessMm", thicknessSpin->value() * toMm },
            { "edgeMarginMm", marginSpin->value() * toMm },
            { "loadIntoViewport", !isDxf && loadInViewChk->isChecked() },
            { "usePcsCoordinates", usePcsChk->isChecked() }
        };

        const QJsonObject res = reverseEngineerPartJson(params);
        if (!res.value("success").toBool()) {
            QMessageBox::warning(this, "Reverse Engineering Error", res.value("error").toString());
        }
    }


} // namespace OpenCMM
