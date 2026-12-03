// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later

#include "ui/ProbeLibraryDialog.h"
#include <QCheckBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QLinearGradient>
#include <QMessageBox>
#include <QPainter>
#include <QPolygonF>
#include <QPushButton>
#include <QRadialGradient>
#include <QSpinBox>
#include <QTreeWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

namespace OpenCMM {

    namespace {
        class StylusPreviewWidget : public QWidget {
        public:
            explicit StylusPreviewWidget(QWidget* parent = nullptr) : QWidget(parent) {
                setMinimumSize(290, 420);
                setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
            }

            void setPreviewParams(int toolNum, const QString& idStr,
                double nomDiamDisp, double effDiamDisp,
                double stemDiamDisp, double stemLenDisp,
                double offXDisp, double offYDisp, double offZDisp,
                bool calibrated, double lobingDisp,
                const QString& uStr, int dec) {
                m_toolNum = toolNum;
                m_idStr = idStr;
                m_nomDiam = std::max(0.01, nomDiamDisp);
                m_effDiam = std::max(0.01, effDiamDisp);
                m_stemDiam = std::max(0.01, stemDiamDisp);
                m_stemLen = std::max(0.1, stemLenDisp);
                m_offX = offXDisp;
                m_offY = offYDisp;
                m_offZ = offZDisp;
                m_calibrated = calibrated;
                m_lobing = lobingDisp;
                m_unitStr = uStr;
                m_decimals = dec;
                update();
            }

        protected:
            void paintEvent(QPaintEvent*) override {
                QPainter p(this);
                p.setRenderHint(QPainter::Antialiasing, true);
                p.setRenderHint(QPainter::TextAntialiasing, true);

                const int w = width();
                const int h = height();

                p.fillRect(rect(), QColor(13, 17, 23));

                p.setPen(QPen(QColor(30, 41, 59), 1));
                const int gridStep = 24;
                for (int x = gridStep; x < w; x += gridStep) p.drawLine(x, 0, x, h);
                for (int y = gridStep; y < h; y += gridStep) p.drawLine(0, y, w, y);

                p.setPen(QPen(QColor(59, 130, 246, 100), 1));
                p.drawRect(rect().adjusted(0, 0, -1, -1));

                p.setFont(QFont("Consolas", 10, QFont::Bold));
                p.setPen(QColor(226, 232, 240));
                p.drawText(10, 20, QString("T%1 — %2").arg(m_toolNum).arg(m_idStr));

                const QString badgeTxt = m_calibrated ? "CAL" : "NOMINAL";
                const QColor badgeCol = m_calibrated ? QColor(34, 197, 94) : QColor(234, 179, 8);
                QRect badgeRect(w - 78, 7, 68, 18);
                p.setPen(QPen(badgeCol, 1));
                p.setBrush(QColor(badgeCol.red(), badgeCol.green(), badgeCol.blue(), 40));
                p.drawRoundedRect(badgeRect, 3, 3);
                p.setFont(QFont("Segoe UI", 8, QFont::Bold));
                p.drawText(badgeRect, Qt::AlignCenter, badgeTxt);

                const double topMountY = 82.0;
                const double bottomLimitY = h - 78.0;
                const double availHeightPx = std::max(100.0, bottomLimitY - topMountY);

                const double maxGeomSpan = std::max({
                    m_stemLen + m_nomDiam * 0.5,
                    m_nomDiam * 2.2,
                    m_stemDiam * 2.2,
                    std::abs(m_offX) * 2.2 + m_nomDiam
                });
                const double pxPerUnit = std::clamp(availHeightPx / (maxGeomSpan * 1.15), 2.0, 45.0);

                const double stemLenPx = std::clamp(m_stemLen * pxPerUnit, 45.0, availHeightPx * 0.82);
                const double diamScale = std::max(pxPerUnit, 7.5);
                const double nomRadPx = std::clamp(0.5 * m_nomDiam * diamScale, 5.0, w * 0.28);
                const double effRadPx = std::clamp(0.5 * m_effDiam * diamScale, 5.0, w * 0.30);
                const double stemRadPx = std::clamp(0.5 * m_stemDiam * diamScale, 2.0, w * 0.25);

                const double cx = w * 0.52;
                const double tipCenterX = std::clamp(cx + m_offX * pxPerUnit, 65.0, w - 65.0);
                const double tipCenterY = topMountY + stemLenPx;

                p.setPen(QPen(QColor(100, 116, 139, 140), 1, Qt::DashDotLine));
                p.drawLine(QPointF(cx, 36.0), QPointF(cx, tipCenterY + nomRadPx + 18.0));

                const double moduleHalfW = std::max(stemRadPx + 18.0, 28.0);
                QRectF moduleRect(cx - moduleHalfW, 34.0, moduleHalfW * 2.0, 28.0);
                QLinearGradient modGrad(moduleRect.left(), 0, moduleRect.right(), 0);
                modGrad.setColorAt(0.0, QColor(51, 65, 85));
                modGrad.setColorAt(0.45, QColor(148, 163, 184));
                modGrad.setColorAt(1.0, QColor(30, 41, 59));
                p.setPen(QPen(QColor(100, 116, 139), 1));
                p.setBrush(modGrad);
                p.drawRoundedRect(moduleRect, 3, 3);

                const double chuckHalfW = std::max(stemRadPx + 8.0, 14.0);
                QPolygonF collarPoly;
                collarPoly << QPointF(cx - moduleHalfW * 0.75, 62.0)
                    << QPointF(cx + moduleHalfW * 0.75, 62.0)
                    << QPointF(cx + chuckHalfW, topMountY)
                    << QPointF(cx - chuckHalfW, topMountY);
                p.setBrush(modGrad);
                p.drawPolygon(collarPoly);

                QPolygonF stemPoly;
                stemPoly << QPointF(cx - stemRadPx, topMountY)
                    << QPointF(cx + stemRadPx, topMountY)
                    << QPointF(tipCenterX + stemRadPx, tipCenterY)
                    << QPointF(tipCenterX - stemRadPx, tipCenterY);

                QLinearGradient stemGrad(cx - stemRadPx, 0, cx + stemRadPx, 0);
                stemGrad.setColorAt(0.0, QColor(100, 116, 139));
                stemGrad.setColorAt(0.4, QColor(241, 245, 249));
                stemGrad.setColorAt(1.0, QColor(71, 85, 105));
                p.setPen(QPen(QColor(148, 163, 184), 1));
                p.setBrush(stemGrad);
                p.drawPolygon(stemPoly);

                QPointF rubyCenter(tipCenterX, tipCenterY);
                QRadialGradient rubyGrad(
                    rubyCenter - QPointF(nomRadPx * 0.35, nomRadPx * 0.35),
                    nomRadPx * 1.35
                );
                rubyGrad.setColorAt(0.0, QColor(255, 205, 215));
                rubyGrad.setColorAt(0.28, QColor(244, 63, 94));
                rubyGrad.setColorAt(0.75, QColor(190, 18, 60));
                rubyGrad.setColorAt(1.0, QColor(100, 10, 35));

                p.setPen(QPen(QColor(251, 113, 133), 1.2));
                p.setBrush(rubyGrad);
                p.drawEllipse(rubyCenter, nomRadPx, nomRadPx);

                if (m_calibrated || std::abs(m_effDiam - m_nomDiam) > 1e-5) {
                    QPen calPen(m_calibrated ? QColor(74, 222, 128) : QColor(56, 189, 248), 1.4, Qt::DashLine);
                    p.setPen(calPen);
                    p.setBrush(Qt::NoBrush);
                    p.drawEllipse(rubyCenter, effRadPx + 2.0, effRadPx + 2.0);
                }

                p.setPen(QPen(QColor(255, 255, 255, 180), 1));
                p.drawLine(QPointF(tipCenterX - 4.0, tipCenterY), QPointF(tipCenterX + 4.0, tipCenterY));
                p.drawLine(QPointF(tipCenterX, tipCenterY - 4.0), QPointF(tipCenterX, tipCenterY + 4.0));

                p.setFont(QFont("Consolas", 8, QFont::Bold));
                p.setPen(QPen(QColor(56, 189, 248), 1));

                const double dimX = 28.0;
                p.drawLine(QPointF(dimX - 4.0, topMountY), QPointF(cx - chuckHalfW - 4.0, topMountY));
                p.drawLine(QPointF(dimX - 4.0, tipCenterY), QPointF(tipCenterX - nomRadPx - 4.0, tipCenterY));
                p.drawLine(QPointF(dimX, topMountY), QPointF(dimX, tipCenterY));
                p.drawLine(QPointF(dimX, topMountY), QPointF(dimX - 3.0, topMountY + 6.0));
                p.drawLine(QPointF(dimX, topMountY), QPointF(dimX + 3.0, topMountY + 6.0));
                p.drawLine(QPointF(dimX, tipCenterY), QPointF(dimX - 3.0, tipCenterY - 6.0));
                p.drawLine(QPointF(dimX, tipCenterY), QPointF(dimX + 3.0, tipCenterY - 6.0));

                const double midStemY = 0.5 * (topMountY + tipCenterY);
                QRectF lenLblRect(4.0, midStemY - 10.0, 95.0, 18.0);
                p.fillRect(lenLblRect, QColor(13, 17, 23, 215));
                p.drawText(lenLblRect, Qt::AlignLeft | Qt::AlignVCenter,
                    QString("L=%1%2").arg(m_stemLen, 0, 'f', 1).arg(m_unitStr));

                const double stemCallY = topMountY + stemLenPx * 0.42;
                const double stemEdgeX = cx + (tipCenterX - cx) * 0.42 + stemRadPx;
                p.setPen(QPen(QColor(148, 163, 184), 1));
                p.drawLine(QPointF(stemEdgeX, stemCallY), QPointF(stemEdgeX + 18.0, stemCallY - 10.0));
                p.drawText(QPointF(stemEdgeX + 21.0, stemCallY - 7.0),
                    QString("Stem Ø%1").arg(m_stemDiam, 0, 'f', 2));

                p.setPen(QPen(QColor(251, 113, 133), 1));
                const double rubyEdgeX = tipCenterX + nomRadPx * 0.707;
                const double rubyEdgeY = tipCenterY + nomRadPx * 0.707;
                p.drawLine(QPointF(rubyEdgeX, rubyEdgeY), QPointF(rubyEdgeX + 16.0, rubyEdgeY + 12.0));
                p.drawText(QPointF(rubyEdgeX - 10.0, rubyEdgeY + 25.0),
                    QString("Tip Ø%1%2").arg(m_effDiam, 0, 'f', m_decimals).arg(m_unitStr));

                const double radialOverhang = 0.5 * (m_effDiam - m_stemDiam);
                const bool shankRisk = (radialOverhang <= 0.0001);

                QRectF footerRect(8.0, h - 52.0, w - 16.0, 44.0);
                const QColor footBorder = shankRisk ? QColor(239, 68, 68) : QColor(34, 197, 94);
                p.setPen(QPen(footBorder, 1));
                p.setBrush(QColor(footBorder.red(), footBorder.green(), footBorder.blue(), 28));
                p.drawRoundedRect(footerRect, 4, 4);

                p.setFont(QFont("Consolas", 8, QFont::Bold));
                p.setPen(shankRisk ? QColor(252, 165, 165) : QColor(134, 239, 172));
                const QString clearMsg = shankRisk
                    ? "⚠ SHANK ≥ TIP Ø: SIDE-WALL SHANKING RISK!"
                    : QString("Radial Wall Overhang: +%1%2").arg(radialOverhang, 0, 'f', m_decimals).arg(m_unitStr);
                p.drawText(footerRect.adjusted(8, 4, -8, -22), Qt::AlignLeft | Qt::AlignVCenter, clearMsg);

                p.setPen(QColor(148, 163, 184));
                p.drawText(footerRect.adjusted(8, 22, -8, -4), Qt::AlignLeft | Qt::AlignVCenter,
                    QString("Offset dXYZ: (%1, %2, %3)%4")
                    .arg(m_offX, 0, 'f', 2)
                    .arg(m_offY, 0, 'f', 2)
                    .arg(m_offZ, 0, 'f', 2)
                    .arg(m_unitStr));
            }

        private:
            int m_toolNum = 1;
            QString m_idStr = "T1";
            double m_nomDiam = 3.0;
            double m_effDiam = 3.0;
            double m_stemDiam = 2.0;
            double m_stemLen = 20.0;
            double m_offX = 0.0;
            double m_offY = 0.0;
            double m_offZ = 0.0;
            bool m_calibrated = false;
            double m_lobing = 0.0;
            QString m_unitStr = " mm";
            int m_decimals = 4;
        };
    } // namespace

    ProbeLibraryDialog::ProbeLibraryDialog(
        ProbeLibrary& library,
        UnitSystem unitSystem,
        bool darkMode,
        QWidget* parent)
        : QDialog(parent),
        m_library(library),
        m_unitSystem(unitSystem),
        m_isDarkMode(darkMode) {

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";
        const double toDisp = (m_unitSystem == UnitSystem::Millimeters) ? 1.0 : (1.0 / 25.4);
        const double toMm = (m_unitSystem == UnitSystem::Millimeters) ? 1.0 : 25.4;

        setWindowTitle("OpenCMM — Stylus & Probe Library Manager");
        resize(1120, 520);

        if (m_isDarkMode) {
            setStyleSheet(
                "QDialog { background-color: #1e2227; color: #e2e8f0; }"
                "QLabel { color: #e2e8f0; font-size: 12px; }"
                "QGroupBox { background-color: #181a1f; border: 1px solid #3a3f4b; border-radius: 4px; margin-top: 10px; padding-top: 12px; color: #61afef; font-weight: bold; }"
                "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }"
                "QTreeWidget { background-color: #181a1f; color: #e2e8f0; border: 1px solid #3a3f4b; border-radius: 4px; font-size: 12px; }"
                "QTreeWidget::item { padding: 4px 2px; }"
                "QTreeWidget::item:hover { background-color: #282c34; }"
                "QTreeWidget::item:selected { background-color: #2d5a88; color: #ffffff; }"
                "QHeaderView::section { background-color: #282c34; color: #abb2bf; padding: 5px 6px; border: 1px solid #3a3f4b; font-weight: bold; }"
                "QLineEdit, QSpinBox, QDoubleSpinBox { background-color: #0d0f12; color: #ffffff; border: 1px solid #3a3f4b; border-radius: 3px; padding: 4px 6px; font-family: 'Consolas', monospace; font-size: 12px; font-weight: bold; }"
                "QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus { border: 1px solid #61afef; }"
                "QCheckBox { color: #e2e8f0; font-weight: bold; spacing: 6px; }"
                "QPushButton { background-color: #282c34; color: #e2e8f0; border: 1px solid #3a3f4b; border-radius: 4px; padding: 5px 12px; font-weight: bold; }"
                "QPushButton:hover { background-color: #3e4451; border: 1px solid #61afef; color: #ffffff; }"
                "QPushButton:pressed { background-color: #181a1f; }"
            );
        }
        else {
            setStyleSheet(
                "QDialog { background-color: #f1f5f9; color: #1e293b; }"
                "QLabel { color: #1e293b; font-size: 12px; }"
                "QGroupBox { background-color: #ffffff; border: 1px solid #cbd5e1; border-radius: 4px; margin-top: 10px; padding-top: 12px; color: #0284c7; font-weight: bold; }"
                "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }"
                "QTreeWidget { background-color: #ffffff; color: #1e293b; border: 1px solid #cbd5e1; border-radius: 4px; font-size: 12px; }"
                "QTreeWidget::item { padding: 4px 2px; }"
                "QTreeWidget::item:selected { background-color: #0284c7; color: #ffffff; }"
                "QHeaderView::section { background-color: #e2e8f0; color: #334155; padding: 5px 6px; border: 1px solid #cbd5e1; font-weight: bold; }"
                "QLineEdit, QSpinBox, QDoubleSpinBox { background-color: #ffffff; color: #0f172a; border: 1px solid #94a3b8; border-radius: 3px; padding: 4px 6px; font-family: 'Consolas', monospace; font-size: 12px; font-weight: bold; }"
                "QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus { border: 1px solid #0284c7; }"
                "QCheckBox { color: #1e293b; font-weight: bold; spacing: 6px; }"
                "QPushButton { background-color: #ffffff; color: #334155; border: 1px solid #cbd5e1; border-radius: 4px; padding: 5px 12px; font-weight: bold; }"
                "QPushButton:hover { background-color: #e2e8f0; border: 1px solid #0284c7; color: #0f172a; }"
            );
        }

        auto* mainLay = new QHBoxLayout(this);

        // 1. Left Column: Configured Probes Table + Action Buttons
        auto* leftCol = new QVBoxLayout();
        leftCol->addWidget(new QLabel("<b>Configured Styli / Probes:</b>", this));

        auto* tree = new QTreeWidget(this);
        tree->setColumnCount(5);
        tree->setHeaderLabels({ "Tool #", "ID / Label", "Description", "Eff. Tip Ø", "Status" });
        tree->setRootIsDecorated(false);
        tree->header()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
        tree->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
        tree->header()->setSectionResizeMode(2, QHeaderView::Stretch);
        tree->header()->setSectionResizeMode(3, QHeaderView::ResizeToContents);
        tree->header()->setSectionResizeMode(4, QHeaderView::ResizeToContents);
        leftCol->addWidget(tree, 1);

        auto* listBtnRow = new QHBoxLayout();
        auto* btnNew = new QPushButton("➕ New Probe", this);
        auto* btnSetActive = new QPushButton("✓ Set as Active Probe", this);
        btnSetActive->setStyleSheet("background-color: #14532d; color: #86efac; font-weight: bold; padding: 5px 10px;");
        auto* btnDelete = new QPushButton("🗑 Delete", this);
        listBtnRow->addWidget(btnNew);
        listBtnRow->addWidget(btnSetActive);
        listBtnRow->addStretch(1);
        listBtnRow->addWidget(btnDelete);
        leftCol->addLayout(listBtnRow);

        mainLay->addLayout(leftCol, 3);

        // 2. Center Column: Live Graphical Probe Preview
        auto* previewGroup = new QGroupBox("LIVE STYLUS BLUEPRINT PREVIEW", this);
        auto* previewLay = new QVBoxLayout(previewGroup);
        previewLay->setContentsMargins(6, 10, 6, 6);
        auto* previewWidget = new StylusPreviewWidget(previewGroup);
        previewLay->addWidget(previewWidget, 1);
        mainLay->addWidget(previewGroup, 2);

        // 3. Right Column: Probe Geometry & Calibration Editor
        auto* rightGroup = new QGroupBox("STYLUS GEOMETRY && CALIBRATION", this);
        auto* form = new QFormLayout(rightGroup);
        form->setSpacing(8);

        auto* idEdit = new QLineEdit(this);
        auto* nameEdit = new QLineEdit(this);
        auto* toolNumSpin = new QSpinBox(this);
        toolNumSpin->setRange(1, 99);

        auto makeDimSpin = [&](double minV, double maxV, double step = 0.5) {
            auto* s = new QDoubleSpinBox(this);
            s->setRange(minV * toDisp, maxV * toDisp);
            s->setSingleStep(step * toDisp);
            s->setDecimals(decimals);
            s->setSuffix(unitStr);
            return s;
        };

        auto* nomDiamSpin = makeDimSpin(0.1, 100.0, 0.5);
        auto* effDiamSpin = makeDimSpin(0.1, 100.0, 0.5);
        auto* stemDiamSpin = makeDimSpin(0.1, 50.0, 0.25);
        auto* stemLenSpin = makeDimSpin(1.0, 500.0, 5.0);
        auto* offXSpin = makeDimSpin(-500.0, 500.0, 1.0);
        auto* offYSpin = makeDimSpin(-500.0, 500.0, 1.0);
        auto* offZSpin = makeDimSpin(-500.0, 500.0, 1.0);

        auto* calCheck = new QCheckBox("Mark as Master-Ball Calibrated", this);
        auto* lobingSpin = makeDimSpin(0.0, 10.0, 0.001);

        form->addRow("DMIS Sensor ID:", idEdit);
        form->addRow("Display Name:", nameEdit);
        form->addRow("Tool / Station #:", toolNumSpin);
        form->addRow("Nominal Ruby Ø:", nomDiamSpin);
        form->addRow("Effective Calibrated Ø:", effDiamSpin);
        form->addRow("Shank / Stem Ø:", stemDiamSpin);
        form->addRow("Stylus Length (L):", stemLenSpin);
        form->addRow("Tip Offset dX:", offXSpin);
        form->addRow("Tip Offset dY:", offYSpin);
        form->addRow("Tip Offset dZ:", offZSpin);
        form->addRow("", calCheck);
        form->addRow("Sphericity / Lobing:", lobingSpin);

        auto* btnSaveChanges = new QPushButton("💾 Save Changes to Selected Probe", rightGroup);
        btnSaveChanges->setStyleSheet("background-color: #1e3a8a; color: #93c5fd; font-weight: bold; padding: 6px;");
        form->addRow(btnSaveChanges);

        auto* btnCalibrateWizard = new QPushButton("🔴 Calibrate Active Probe on Master Ball...", rightGroup);
        btnCalibrateWizard->setStyleSheet("background-color: #5a32a3; color: #ffffff; font-weight: bold; padding: 6px;");
        form->addRow(btnCalibrateWizard);

        auto* closeBox = new QDialogButtonBox(QDialogButtonBox::Close, rightGroup);
        connect(closeBox, &QDialogButtonBox::rejected, this, &QDialog::accept);
        form->addRow(closeBox);

        mainLay->addWidget(rightGroup, 2);

        auto syncPreviewFromForm = [=]() {
            previewWidget->setPreviewParams(
                toolNumSpin->value(),
                idEdit->text().trimmed(),
                nomDiamSpin->value(),
                effDiamSpin->value(),
                stemDiamSpin->value(),
                stemLenSpin->value(),
                offXSpin->value(),
                offYSpin->value(),
                offZSpin->value(),
                calCheck->isChecked(),
                lobingSpin->value(),
                unitStr,
                decimals
            );
        };

        connect(idEdit, &QLineEdit::textChanged, this, [=](const QString&) { syncPreviewFromForm(); });
        connect(toolNumSpin, QOverload<int>::of(&QSpinBox::valueChanged), this, [=](int) { syncPreviewFromForm(); });
        connect(nomDiamSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [=](double val) {
            if (!calCheck->isChecked()) {
                effDiamSpin->blockSignals(true);
                effDiamSpin->setValue(val);
                effDiamSpin->blockSignals(false);
            }
            syncPreviewFromForm();
        });
        connect(effDiamSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [=](double) { syncPreviewFromForm(); });
        connect(stemDiamSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [=](double) { syncPreviewFromForm(); });
        connect(stemLenSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [=](double) { syncPreviewFromForm(); });
        connect(offXSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [=](double) { syncPreviewFromForm(); });
        connect(offYSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [=](double) { syncPreviewFromForm(); });
        connect(offZSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [=](double) { syncPreviewFromForm(); });
        connect(calCheck, &QCheckBox::toggled, this, [=](bool) { syncPreviewFromForm(); });
        connect(lobingSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [=](double) { syncPreviewFromForm(); });

        auto refreshTree = [this, tree, decimals, unitStr]() {
            tree->blockSignals(true);
            tree->clear();
            QTreeWidgetItem* activeItem = nullptr;

            for (const auto& p : m_library.probes()) {
                const bool isAct = (p.id == m_library.activeProbeId());
                const QString statusTxt = isAct
                    ? (p.isCalibrated ? "★ ACTIVE (CAL)" : "★ ACTIVE (NOM)")
                    : (p.isCalibrated ? "CALIBRATED" : "NOMINAL");

                auto* item = new QTreeWidgetItem(tree, {
                    QString("T%1").arg(p.toolNumber),
                    p.id,
                    p.name,
                    QString("%1%2").arg(toDisplayUnit(p.effectiveRadiusMm * 2.0, m_unitSystem), 0, 'f', decimals).arg(unitStr),
                    statusTxt
                });
                item->setData(0, Qt::UserRole, p.id);
                item->setForeground(4, QBrush(QColor(isAct ? "#4ade80" : (p.isCalibrated ? "#38bdf8" : "#e5c07b"))));
                if (isAct) activeItem = item;
            }
            tree->blockSignals(false);
            if (activeItem) {
                tree->setCurrentItem(activeItem);
            }
            else if (tree->topLevelItemCount() > 0) {
                tree->setCurrentItem(tree->topLevelItem(0));
            }
        };

        auto loadSelectedIntoForm = [this, tree, idEdit, nameEdit, toolNumSpin, nomDiamSpin, effDiamSpin,
            stemDiamSpin, stemLenSpin, offXSpin, offYSpin, offZSpin, calCheck, lobingSpin, toDisp, syncPreviewFromForm]() {
            QTreeWidgetItem* cur = tree->currentItem();
            if (!cur) return;
            const StylusProbeDef* p = m_library.findById(cur->data(0, Qt::UserRole).toString());
            if (!p) return;

            for (QWidget* w : std::initializer_list<QWidget*>{
                idEdit, toolNumSpin, nomDiamSpin, effDiamSpin, stemDiamSpin, stemLenSpin,
                offXSpin, offYSpin, offZSpin, calCheck, lobingSpin }) {
                w->blockSignals(true);
            }

            idEdit->setText(p->id);
            nameEdit->setText(p->name);
            toolNumSpin->setValue(p->toolNumber);
            nomDiamSpin->setValue(p->nominalTipDiameterMm * toDisp);
            effDiamSpin->setValue(p->effectiveRadiusMm * 2.0 * toDisp);
            stemDiamSpin->setValue(p->stemDiameterMm * toDisp);
            stemLenSpin->setValue(p->stemLengthMm * toDisp);
            offXSpin->setValue(p->tipOffsetMm.x() * toDisp);
            offYSpin->setValue(p->tipOffsetMm.y() * toDisp);
            offZSpin->setValue(p->tipOffsetMm.z() * toDisp);
            calCheck->setChecked(p->isCalibrated);
            lobingSpin->setValue(p->sphericityLobingMm * toDisp);

            for (QWidget* w : std::initializer_list<QWidget*>{
                idEdit, toolNumSpin, nomDiamSpin, effDiamSpin, stemDiamSpin, stemLenSpin,
                offXSpin, offYSpin, offZSpin, calCheck, lobingSpin }) {
                w->blockSignals(false);
            }

            syncPreviewFromForm();
        };

        connect(tree, &QTreeWidget::currentItemChanged, this, [=](QTreeWidgetItem*, QTreeWidgetItem*) {
            loadSelectedIntoForm();
        });

        connect(btnSaveChanges, &QPushButton::clicked, this, [=]() {
            QTreeWidgetItem* cur = tree->currentItem();
            if (!cur) return;
            const QString origId = cur->data(0, Qt::UserRole).toString();
            StylusProbeDef* p = m_library.findByIdMutable(origId);
            if (!p) return;

            QString newId = idEdit->text().trimmed().replace(' ', '_');
            if (newId.isEmpty()) newId = origId;

            if (newId != origId && m_library.findById(newId) != nullptr) {
                QMessageBox::warning(this, "Duplicate Probe ID",
                    QString("A stylus with DMIS Sensor ID '%1' already exists. Choose a unique ID.").arg(newId));
                return;
            }

            const bool wasActive = (m_library.activeProbeId() == origId);
            p->id = newId;
            p->name = nameEdit->text().trimmed().isEmpty() ? newId : nameEdit->text().trimmed();
            p->toolNumber = toolNumSpin->value();
            p->nominalTipDiameterMm = nomDiamSpin->value() * toMm;
            p->effectiveRadiusMm = (effDiamSpin->value() * toMm) * 0.5;
            p->stemDiameterMm = stemDiamSpin->value() * toMm;
            p->stemLengthMm = stemLenSpin->value() * toMm;
            p->tipOffsetMm = Eigen::Vector3d(
                offXSpin->value() * toMm,
                offYSpin->value() * toMm,
                offZSpin->value() * toMm
            );
            p->isCalibrated = calCheck->isChecked();
            p->sphericityLobingMm = lobingSpin->value() * toMm;

            if (newId != origId) {
                if (wasActive) m_library.setActiveProbeId(newId);
                emit probeRenamed(origId, newId);
            }

            emit activeProbeSelected(m_library.activeProbeId(), false);
            refreshTree();
            syncPreviewFromForm();
            emit statusMessageRequested("Saved updates to stylus '" + p->name + "'.");
        });

        connect(btnNew, &QPushButton::clicked, this, [=]() {
            m_library.createUniqueNewProbe();
            m_library.save();
            emit libraryChanged();
            refreshTree();
            tree->setCurrentItem(tree->topLevelItem(tree->topLevelItemCount() - 1));
        });

        connect(btnSetActive, &QPushButton::clicked, this, [=]() {
            QTreeWidgetItem* cur = tree->currentItem();
            if (!cur) return;
            const QString pid = cur->data(0, Qt::UserRole).toString();
            emit activeProbeSelected(pid, true);
            refreshTree();
        });

        connect(btnDelete, &QPushButton::clicked, this, [=]() {
            if (m_library.probes().size() <= 1) {
                QMessageBox::warning(this, "Cannot Delete Last Probe", "At least one stylus must remain in the Probe Library.");
                return;
            }
            QTreeWidgetItem* cur = tree->currentItem();
            if (!cur) return;
            const QString pid = cur->data(0, Qt::UserRole).toString();
            const bool deletingActive = (m_library.activeProbeId() == pid);

            if (!m_library.removeProbeById(pid)) return;
            if (deletingActive) {
                emit activeProbeSelected(m_library.activeProbeId(), true);
            }
            else {
                m_library.save();
                emit libraryChanged();
            }
            refreshTree();
        });

        connect(btnCalibrateWizard, &QPushButton::clicked, this, [=]() {
            QTreeWidgetItem* cur = tree->currentItem();
            if (cur) {
                m_requestedCalProbeId = cur->data(0, Qt::UserRole).toString();
                emit activeProbeSelected(m_requestedCalProbeId, false);
            }
            m_calibrateRequested = true;
            accept();
        });

        refreshTree();
        loadSelectedIntoForm();
    }

} // namespace OpenCMM
