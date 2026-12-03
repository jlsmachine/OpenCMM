// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifdef _WIN32
#include <windows.h>
#endif

#include "ui/MainWindow.h"
#include "ui/OcctViewport.h"
#include "ui/SettingsDialog.h"
#include "ui/CalibrationWidget.h"
#include "ui/ProbeLibraryDialog.h"
#include "core/AppSettings.h"
#include "export/InspectionReportExporter.h"

#include <QApplication>
#include <QBrush>
#include <QColor>
#include <QComboBox>
#include <QDateTime>
#include <QDesktopServices>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDockWidget>
#include <QFileDialog>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QPushButton>
#include <QScrollArea>
#include <QSerialPortInfo>
#include <QSettings>
#include <QShortcut>
#include <QStatusBar>
#include <QTextEdit>
#include <QToolBar>
#include <QUrl>
#include <QVBoxLayout>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <set>
#include <thread>

namespace OpenCMM {

    MainWindow::MainWindow(QWidget* parent)
        : QMainWindow(parent),
        m_controller(new PicoSerialController(this)) {

        setWindowTitle("OpenCMM - Precision Coordinate Metrology Studio");
        resize(1680, 960);

        // --- 1. Load QSettings Persistence FIRST so m_isDarkMode is known ---
        QString savedMachinePath, savedPort;
        int savedBaud = 115200;
        Eigen::Vector3d savedScale(0.001, 0.001, 0.001);
        Eigen::Vector3i savedSign(1, 1, 1);

        AppSettings::loadSettings(
            savedMachinePath, savedPort, savedBaud,
            savedScale, savedSign,
            m_unitSystem, m_defaultTolMm, m_audioEnabled,
            m_isDarkMode
        );

        // --- 2. Setup UI components with the active theme ---
        // --- 2. Load Probe Library and Setup UI components ---
        setupUi();
        loadProbeLibrary();
        

        if (!savedMachinePath.isEmpty() && m_viewport) {
            if (m_viewport->loadMachinePackage(savedMachinePath)) {
                m_machinePackagePath = savedMachinePath;
                const auto& cfg = m_viewport->machineConfig();
                if (m_controller) {
                    m_controller->setAxisCalibration(cfg.scaleMm, cfg.sign);
                }
            }
        }
        else if (m_controller) {
            m_controller->setAxisCalibration(savedScale, savedSign);
        }

        if (!savedPort.isEmpty()) {
            m_currentPortName = savedPort;
        }

        if (m_unitSystem == UnitSystem::Inches) {
            for (auto* lbl : m_unitLabels) {
                if (lbl) lbl->setText("in");
            }
        }
        updateDroDisplay();
        updateProbeStatusDisplay();

        m_dmisPlaybackTimer = new QTimer(this);
        m_dmisPlaybackTimer->setInterval(35);
        connect(m_dmisPlaybackTimer, &QTimer::timeout, this, &MainWindow::onDmisPlaybackTick);

        connect(m_controller, &PicoSerialController::positionUpdated,
            this, [this](const Position3D& rawPos) {
                Position3D tipPos{
                    rawPos.x - m_activeProbeOffsetMm.x(),
                    rawPos.y - m_activeProbeOffsetMm.y(),
                    rawPos.z - m_activeProbeOffsetMm.z()
                };
                onPositionUpdated(tipPos);
            });
        connect(m_controller, &PicoSerialController::probeTriggered,
            this, [this](const Position3D& rawHit) {
                Position3D tipHit{
                    rawHit.x - m_activeProbeOffsetMm.x(),
                    rawHit.y - m_activeProbeOffsetMm.y(),
                    rawHit.z - m_activeProbeOffsetMm.z()
                };
                onProbeHit(tipHit);
            });
        connect(m_controller, &PicoSerialController::connectionStatusChanged,
            this, &MainWindow::onConnectionChanged);

        updateProbeStatusDisplay();

        // --- 3. Apply saved theme immediately on startup ---
        onThemeToggled(m_isDarkMode);

        // --- 4. Restore window geometry and dock pin states ---
        QSettings settings("JLS Machine", "OpenCMM");
        if (settings.contains("windowState")) {
            restoreState(settings.value("windowState").toByteArray());
        }
        if (settings.value("maximized", false).toBool()) {
            if (screen()) {
                setGeometry(screen()->availableGeometry());
            }
            showMaximized();
        }
        else if (settings.contains("geometry")) {
            restoreGeometry(settings.value("geometry").toByteArray());
            if (screen()) {
                const QRect avail = screen()->availableGeometry();
                if (height() > avail.height() || width() > avail.width()) {
                    setGeometry(avail);
                }
            }
        }
        else {
            resize(1280, 800);
        }

        if (m_droDock) {
            setDockPinned(m_droDock, settings.value("pinned_LiveDroDock", true).toBool());
        }
        if (m_treeDock) {
            setDockPinned(m_treeDock, settings.value("pinned_FeatureTreeDock", true).toBool());
        }
        if (m_collisionDock) {
            setDockPinned(m_collisionDock, settings.value("pinned_CollisionLogDock", false).toBool());
        }
    }

    void MainWindow::closeEvent(QCloseEvent* event) {
        stopMcpPlugin();

        QSettings settings("JLS Machine", "OpenCMM");
        settings.setValue("geometry", saveGeometry());
        settings.setValue("windowState", saveState());
        settings.setValue("maximized", isMaximized());

        if (m_droDock && m_dockPinned.count(m_droDock)) {
            settings.setValue("pinned_LiveDroDock", m_dockPinned[m_droDock]);
        }
        if (m_treeDock && m_dockPinned.count(m_treeDock)) {
            settings.setValue("pinned_FeatureTreeDock", m_dockPinned[m_treeDock]);
        }
        if (m_collisionDock && m_dockPinned.count(m_collisionDock)) {
            settings.setValue("pinned_CollisionLogDock", m_dockPinned[m_collisionDock]);
        }
        settings.sync();

        QMainWindow::closeEvent(event);
    }

    MainWindow::~MainWindow() {
        stopMcpPlugin();
    }

    void MainWindow::setupUi() {

        const QString tooltipStyle =
            "QToolTip { "
            "background-color: #1e293b; "
            "color: #f8fafc; "
            "border: 1px solid #61afef; "
            "border-radius: 4px; "
            "padding: 4px 8px; "
            "font-size: 11px; "
            "font-weight: bold; "
            "}";

        if (qApp) {
            qApp->setStyleSheet(tooltipStyle);
        }

        setStyleSheet(
            "QMainWindow { background-color: #1e2227; color: #e0e0e0; }"
            "QDockWidget { color: #ffffff; font-weight: bold; }"
            "QDockWidget::title { background: #282c34; padding: 6px; border: 1px solid #3a3f4b; }"
            "QGroupBox { border: 1px solid #3a3f4b; border-radius: 4px; margin-top: 10px; padding-top: 12px; color: #abb2bf; font-weight: bold; }"
            "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }"
            + tooltipStyle
        );

        // Keep the entire left column dedicated to the left docks so the bottom
        // collision dock only sits underneath the central 3D viewport
        setCorner(Qt::TopLeftCorner, Qt::LeftDockWidgetArea);
        setCorner(Qt::BottomLeftCorner, Qt::LeftDockWidgetArea);

        setupToolbar();
        setupAutoHideBars();
        setupDroDock();
        setupFeatureTreeDock();
        setupCollisionLogDock();

        auto* centralContainer = new QWidget(this);
        auto* centralLayout = new QVBoxLayout(centralContainer);
        centralLayout->setContentsMargins(0, 0, 0, 0);
        centralLayout->setSpacing(0);

        setupManualPromptBanner(centralContainer);
        centralLayout->addWidget(m_manualPromptBanner, 0);

        m_viewport = new OcctViewport(centralContainer);
        m_viewport->setMinimumSize(200, 150);
        m_viewport->installEventFilter(this);
        m_viewport->setFaceSelectedCallback([this](const CadFaceInfo& faceInfo) {
            onCadFaceSelected(faceInfo);
            });
        m_viewport->setSurfaceHitCallback([this](const CadSurfaceHit& hit) {
            onCadSurfaceProbed(hit);
            });

        centralLayout->addWidget(m_viewport, 1);
        setCentralWidget(centralContainer);

        m_viewport->setTheme(m_isDarkMode);
        tryLoadMcpPlugin();
        loadRibbonCustomization();
        applyKeyboardShortcuts();
        if (auto* ribbonTabs = findChild<QTabWidget*>()) {
            ribbonTabs->setMinimumWidth(400);
            ribbonTabs->setMinimumHeight(124);
            ribbonTabs->setMaximumHeight(128);
            ribbonTabs->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);

            if (auto* parentBar = ribbonTabs->parentWidget()) {
                if (parentBar != this) {
                    parentBar->setMinimumHeight(128);
                    parentBar->setMaximumHeight(134);
                }
            }

            // Wrap long ribbon button labels onto 2 lines (preserving the top icon/emoji line)
            const auto ribbonBtns = ribbonTabs->findChildren<QAbstractButton*>();
            for (QAbstractButton* btn : ribbonBtns) {
                if (btn->property("isQatWidget").toBool()) continue;
                const QString fullTxt = btn->text().trimmed();

                QStringList lines = fullTxt.split('\n');
                QString& labelLine = lines.last();
                if (labelLine.length() > 9 && labelLine.contains(' ')) {
                    const int mid = labelLine.length() / 2;
                    int bestSpace = -1;
                    int bestDist = 999;
                    for (int i = 0; i < labelLine.length(); ++i) {
                        if (labelLine[i] == ' ') {
                            const int dist = std::abs(i - mid);
                            if (dist < bestDist) {
                                bestDist = dist;
                                bestSpace = i;
                            }
                        }
                    }
                    if (bestSpace > 0) {
                        labelLine[bestSpace] = '\n';
                        btn->setText(lines.join('\n'));
                    }
                }
                btn->setMinimumSize(74, 56);
                btn->setMaximumHeight(58);
            }

            // Ensure bottom section labels ("SYSTEM & HARDWARE", "MACHINE DRO", etc.) never clip vertically
            const auto ribbonLabels = ribbonTabs->findChildren<QLabel*>();
            for (QLabel* lbl : ribbonLabels) {
                lbl->setMinimumHeight(16);
            }

            // Give the Virtual Target dropdown enough width for "Master Ball Ø25.4mm"
            const auto combos = ribbonTabs->findChildren<QComboBox*>();
            for (QComboBox* cb : combos) {
                if (cb->minimumWidth() < 155) {
                    cb->setMinimumWidth(155);
                }
            }
        }
        statusBar()->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
        statusBar()->setMinimumWidth(200);
        statusBar()->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
        statusBar()->setMinimumWidth(200);
        statusBar()->setStyleSheet("background-color: #007acc; color: white; font-weight: bold;");
        statusBar()->showMessage("Ready - Click 'Settings...' to configure hardware/units, or probe features to begin inspection.");
    }


    void MainWindow::setupDroDock() {
        m_droDock = new QDockWidget("LIVE CMM DRO & PROBE STATUS", this);
        m_droDock->setObjectName("LiveDroDock");

        auto* scrollArea = new QScrollArea(m_droDock);
        scrollArea->setWidgetResizable(true);
        scrollArea->setFrameShape(QFrame::NoFrame);
        scrollArea->setStyleSheet("QScrollArea { background: transparent; border: none; }");

        m_droContainer = new QWidget(scrollArea);
        m_droContainer->setStyleSheet(m_isDarkMode ? "background-color: #181a1f;" : "background-color: #f8fafc;");
        auto* layout = new QVBoxLayout(m_droContainer);
        layout->setContentsMargins(4, 4, 4, 4);
        layout->setSpacing(4);

        auto* grid = new QGridLayout();
        grid->setContentsMargins(0, 0, 0, 0);
        grid->setSpacing(2);

        const char* axisNames[3] = { "X", "Y", "Z" };
        const char* axisColors[3] = { "#e06c75", "#98c379", "#61afef" };
        QLabel** droPtrs[3] = { &m_droX, &m_droY, &m_droZ };

        for (int i = 0; i < 3; ++i) {
            auto* axisLbl = new QLabel(axisNames[i], m_droContainer);
            axisLbl->setStyleSheet(QString("color: %1; font-size: 22px; font-weight: bold; font-family: 'Consolas', monospace;").arg(axisColors[i]));

            *droPtrs[i] = new QLabel("   0.0000", m_droContainer);
            (*droPtrs[i])->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
            (*droPtrs[i])->setStyleSheet("color: #0f172a; background-color: #ffffff; border: 1px solid #94a3b8; border-radius: 4px; padding: 3px 6px; font-size: 22px; font-weight: bold; font-family: 'Consolas', monospace; min-width: 150px;");

            m_unitLabels[i] = new QLabel("mm", m_droContainer);
            m_unitLabels[i]->setStyleSheet("color: #64748b; font-size: 13px; font-weight: bold;");

            grid->addWidget(axisLbl, i, 0);
            grid->addWidget(*droPtrs[i], i, 1);
            grid->addWidget(m_unitLabels[i], i, 2);
        }

        layout->addLayout(grid);

        m_hitCountLabel = new QLabel("Active Feature Hits: 0", m_droContainer);
        m_hitCountLabel->setStyleSheet("color: #cbd5e1; font-size: 12px; font-weight: bold; padding: 2px 4px;");
        layout->addWidget(m_hitCountLabel);

        auto* startGuidedBtn = new QPushButton("🧭 Start Guided Part Probe (F6)", m_droContainer);
        startGuidedBtn->setCursor(Qt::PointingHandCursor);
        startGuidedBtn->setToolTip("Walk through all programmed features step-by-step with your manual probe");
        startGuidedBtn->setStyleSheet(
            "QPushButton { background-color: #1e4620; color: #98c379; border: 1px solid #98c379; "
            "border-radius: 4px; padding: 6px 10px; font-size: 12px; font-weight: bold; }"
            "QPushButton:hover { background-color: #276749; color: #ffffff; }"
        );
        connect(startGuidedBtn, &QPushButton::clicked, this, &MainWindow::onStartManualGuidedInspectionClicked);
        layout->addWidget(startGuidedBtn);

        auto* probeGroup = new QGroupBox("ACTIVE PROBE & CALIBRATION", m_droContainer);
        auto* probeLayout = new QVBoxLayout(probeGroup);
        probeLayout->setContentsMargins(6, 6, 6, 6);
        probeLayout->setSpacing(4);

        auto* probeSelectRow = new QHBoxLayout();
        probeSelectRow->setSpacing(4);

        m_activeProbeDroCombo = new QComboBox(probeGroup);
        m_activeProbeDroCombo->setToolTip("Select the active CMM stylus tip from your Probe Library");
        m_activeProbeDroCombo->setStyleSheet(
            "QComboBox { background-color: #0d0f12; color: #38bdf8; border: 1px solid #3a3f4b; "
            "border-radius: 3px; padding: 3px 6px; font-size: 11px; font-weight: bold; }"
            "QComboBox QAbstractItemView { background-color: #181a1f; color: #ffffff; selection-background-color: #2d5a88; }"
        );
        connect(m_activeProbeDroCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int idx) {
            if (!m_activeProbeDroCombo || idx < 0) return;
            const QString pid = m_activeProbeDroCombo->itemData(idx).toString();
            if (!pid.isEmpty() && pid != m_activeProbeId) {
                setActiveProbeById(pid, true);
            }
            });
        probeSelectRow->addWidget(m_activeProbeDroCombo, 1);

        auto* mgrBtn = new QPushButton("🔧 Library...", probeGroup);
        mgrBtn->setCursor(Qt::PointingHandCursor);
        mgrBtn->setToolTip("Open Probe & Stylus Library Manager — Create, edit, and calibrate styli");
        mgrBtn->setStyleSheet(
            "QPushButton { background-color: #282c34; color: #e5c07b; border: 1px solid #e5c07b; "
            "border-radius: 3px; padding: 3px 8px; font-size: 11px; font-weight: bold; }"
            "QPushButton:hover { background-color: #3e4451; color: #ffffff; }"
        );
        connect(mgrBtn, &QPushButton::clicked, this, &MainWindow::onManageProbeLibraryClicked);
        probeSelectRow->addWidget(mgrBtn, 0);

        probeLayout->addLayout(probeSelectRow);

        m_probeStatusBadge = new QLabel("UNINITIALIZED (Nominal Default)", probeGroup);
        m_probeDiamLabel = new QLabel("Effective Tip Ø: 3.0000 mm", probeGroup);
        m_probeRadLabel = new QLabel("Effective Radius (R_eff): 1.5000 mm", probeGroup);
        m_probeLobingLabel = new QLabel("Sphericity / Lobing: --", probeGroup);
        m_probeStemInfoLabel = new QLabel("Stem: Ø2.0 x 20.0 mm | Offset: (0, 0, 0)", probeGroup);

        const QString probeMetricStyle = m_isDarkMode
            ? "color: #e2e8f0; font-size: 12px; font-weight: bold; font-family: 'Consolas', monospace;"
            : "color: #1e293b; font-size: 12px; font-weight: bold; font-family: 'Consolas', monospace;";
        m_probeDiamLabel->setStyleSheet(probeMetricStyle);
        m_probeRadLabel->setStyleSheet(probeMetricStyle);
        m_probeLobingLabel->setStyleSheet(probeMetricStyle);
        m_probeStemInfoLabel->setStyleSheet("color: #94a3b8; font-size: 11px; font-family: 'Consolas', monospace;");

        probeLayout->addWidget(m_probeStatusBadge);
        probeLayout->addWidget(m_probeDiamLabel);
        probeLayout->addWidget(m_probeRadLabel);
        probeLayout->addWidget(m_probeLobingLabel);
        probeLayout->addWidget(m_probeStemInfoLabel);
        layout->addWidget(probeGroup);
        layout->addStretch();

        syncProbeSelectors();

        scrollArea->setWidget(m_droContainer);
        m_droDock->setWidget(scrollArea);
        addDockWidget(Qt::LeftDockWidgetArea, m_droDock);
        attachPinTitleBar(m_droDock, Qt::LeftDockWidgetArea, true);
    }

    void MainWindow::setupFeatureTreeDock() {
        m_treeDock = new QDockWidget("INSPECTION FEATURE TREE", this);
        m_treeDock->setObjectName("FeatureTreeDock");
        m_treeDock->setMinimumHeight(250); // <--- Prevent vertical squishing
        m_treeContainer = new QWidget(m_treeDock);
        m_treeContainer->setStyleSheet(m_isDarkMode ? "background-color: #181a1f;" : "background-color: #f8fafc;");
        auto* dockLayout = new QVBoxLayout(m_treeContainer);
        dockLayout->setContentsMargins(4, 4, 4, 4);

        auto* treeActionRow = new QHBoxLayout();
        treeActionRow->setContentsMargins(0, 0, 0, 2);
        treeActionRow->setSpacing(6);

        auto* gdtBtn = new QPushButton("⊕ GD&T Callout (Ctrl+G)", m_treeContainer);
        gdtBtn->setCursor(Qt::PointingHandCursor);
        gdtBtn->setToolTip("Evaluate True Position (⊕), Perpendicularity (⊥), Parallelism (∥), or Concentricity (◎)");
        gdtBtn->setStyleSheet(
            "QPushButton { background-color: #1e3a8a; color: #93c5fd; border: 1px solid #3b82f6; "
            "border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }"
            "QPushButton:hover { background-color: #1d4ed8; color: #ffffff; }"
        );
        connect(gdtBtn, &QPushButton::clicked, this, &MainWindow::onEvaluateGdtCalloutClicked);
        treeActionRow->addWidget(gdtBtn);

        auto* editTolQuickBtn = new QPushButton("± Edit Tol...", m_treeContainer);
        editTolQuickBtn->setCursor(Qt::PointingHandCursor);
        editTolQuickBtn->setStyleSheet(
            "QPushButton { background-color: #2d3748; color: #e5c07b; border: 1px solid #e5c07b; "
            "border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }"
            "QPushButton:hover { background-color: #4a5568; color: #ffffff; }"
        );
        connect(editTolQuickBtn, &QPushButton::clicked, this, &MainWindow::onEditToleranceClicked);
        treeActionRow->addWidget(editTolQuickBtn);
        treeActionRow->addStretch(1);

        auto* revEngBtn = new QPushButton("🧊 Reverse Eng (Ctrl+R)", m_treeContainer);
        revEngBtn->setCursor(Qt::PointingHandCursor);
        revEngBtn->setToolTip("Reconstruct a 3D STEP solid or 2D DXF sketch from your probed features and points");
        revEngBtn->setStyleSheet(
            "QPushButton { background-color: #14532d; color: #86efac; border: 1px solid #22c55e; "
            "border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }"
            "QPushButton:hover { background-color: #166534; color: #ffffff; }"
        );
        connect(revEngBtn, &QPushButton::clicked, this, &MainWindow::onReverseEngineerPartClicked);
        treeActionRow->addWidget(revEngBtn);

        

        dockLayout->addLayout(treeActionRow);

        m_featureTree = new QTreeWidget(m_treeContainer);
        m_featureTree->setMinimumHeight(180); // <--- Guarantee tree view space
        m_featureTree->setColumnCount(5);
        m_featureTree->setHeaderLabels({ "Feature / Parameter", "Nominal", "Actual", "±Tol", "Dev / Status" });

        m_featureTree->setContextMenuPolicy(Qt::CustomContextMenu);
        connect(m_featureTree, &QTreeWidget::customContextMenuRequested,
            this, &MainWindow::onFeatureTreeContextMenuRequested);

        auto* deleteKeyShortcut = new QShortcut(QKeySequence::Delete, m_featureTree);
        connect(deleteKeyShortcut, &QShortcut::activated, this, &MainWindow::onDeleteSelectedFeature);

        auto* backspaceKeyShortcut = new QShortcut(QKeySequence(Qt::Key_Backspace), m_featureTree);
        connect(backspaceKeyShortcut, &QShortcut::activated, this, &MainWindow::onDeleteSelectedFeature);

        m_activePointsGroup = new QTreeWidgetItem(m_featureTree, { "Active Probe Buffer", "", "0 pts", "", "READY" });
        m_activePointsGroup->setExpanded(true);

        dockLayout->addWidget(m_featureTree);
        m_treeDock->setWidget(m_treeContainer);
        addDockWidget(Qt::LeftDockWidgetArea, m_treeDock);
        attachPinTitleBar(m_treeDock, Qt::LeftDockWidgetArea, true);

        connect(m_featureTree, &QTreeWidget::currentItemChanged, this,
            [this](QTreeWidgetItem* current, QTreeWidgetItem* /*previous*/) {
                if (!m_viewport) return;
                QTreeWidgetItem* top = current;
                while (top && top->parent() != nullptr) {
                    top = top->parent();
                }
                if (top && top->data(0, ROLE_FEATURE_ID).isValid()) {
                    m_viewport->highlightFittedFeature(top->data(0, ROLE_FEATURE_ID).toInt());
                }
                else {
                    m_viewport->highlightFittedFeature(-1);
                }
            });
    }

    void MainWindow::setupCollisionLogDock() {
        m_collisionDock = new QDockWidget("COLLISION & CLEARANCE LOG", this);
        m_collisionDock->setObjectName("CollisionLogDock");
        m_collisionDock->setAllowedAreas(Qt::BottomDockWidgetArea | Qt::TopDockWidgetArea);
        m_collisionDock->setMaximumHeight(120);

        m_collisionContainer = new QWidget(m_collisionDock);
        m_collisionContainer->setStyleSheet(m_isDarkMode ? "background-color: #181a1f;" : "background-color: #f8fafc;");
        auto* layout = new QVBoxLayout(m_collisionContainer);
        layout->setContentsMargins(4, 2, 4, 2);
        layout->setSpacing(2);

        m_collisionLogText = new QTextEdit(m_collisionContainer);
        m_collisionLogText->setReadOnly(true);
        m_collisionLogText->setMinimumHeight(35); // Reduced from 45
        m_collisionLogText->setStyleSheet(
            "QTextEdit { background-color: #0d0f12; color: #98c379; border: 1px solid #3a3f4b; font-family: 'Consolas', monospace; font-size: 11px; }"
        );
        layout->addWidget(m_collisionLogText);

        auto* btnRow = new QHBoxLayout();
        auto* clearLogBtn = new QPushButton("Clear Log", m_collisionContainer);
        connect(clearLogBtn, &QPushButton::clicked, this, [this]() {
            if (m_collisionLogText) m_collisionLogText->clear();
            });
        btnRow->addStretch(1);
        btnRow->addWidget(clearLogBtn);
        layout->addLayout(btnRow);

        m_collisionDock->setWidget(m_collisionContainer);
        addDockWidget(Qt::BottomDockWidgetArea, m_collisionDock);

        attachPinTitleBar(m_collisionDock, Qt::BottomDockWidgetArea, false);
    }

    void MainWindow::evaluateProbeCollisionSafety(const Eigen::Vector3d& pos) {
        if (!m_viewport || !m_viewport->hasCadModel()) return;

        TopoDS_Shape cadShape = m_viewport->getCombinedCadShape();
        ProbeStemGeometry probeGeom;
        probeGeom.tipRadiusMm = m_effectiveProbeRadius;
        probeGeom.stemRadiusMm = m_activeProbeStemRadiusMm;
        probeGeom.stemLengthMm = m_activeProbeStemLengthMm;
        probeGeom.stemAxisDir = Eigen::Vector3d::UnitZ();

        CollisionCheckResult colRes = MetrologyMath::checkProbeCollision(
            pos,
            probeGeom,
            cadShape,
            10.0, // safetyWarningThresholdMm
            1.5   // collisionThresholdMm
        );

        if (colRes.collision) {
            if (m_dmisPlaybackTimer && m_dmisPlaybackTimer->isActive()) {
                stopDmisAutoRun();
            }
            m_viewport->setProbeCollisionState(true, false);
            statusBar()->setStyleSheet("background-color: #b91c1c; color: white; font-weight: bold;");
            statusBar()->showMessage(QString::fromStdString(colRes.message));

            if (!m_lastCollisionState) {
                playSolveChime(false);
                logCollisionEvent(colRes.message, true, false);
                m_lastCollisionState = true;
            }
        }
        else if (colRes.warningProximity) {
            m_lastCollisionState = false;
            m_viewport->setProbeCollisionState(false, true);
            statusBar()->setStyleSheet("background-color: #d97706; color: white; font-weight: bold;");
            statusBar()->showMessage(QString::fromStdString(colRes.message));

            if (!m_lastWarningState) {
                logCollisionEvent(colRes.message, false, true);
                m_lastWarningState = true;
            }
        }
        else {
            if (m_lastCollisionState || m_lastWarningState) {
                logCollisionEvent("Probe returned to safe clearance zone.", false, false);
            }
            m_lastCollisionState = false;
            m_lastWarningState = false;
            m_viewport->setProbeCollisionState(false, false);
            statusBar()->setStyleSheet(m_isDarkMode
                ? "background-color: #007acc; color: white; font-weight: bold;"
                : "background-color: #0284c7; color: white; font-weight: bold;");
        }
    }

    void MainWindow::logCollisionEvent(const std::string& message, bool isCollision, bool isWarning) {
        if (!m_collisionLogText) return;

        if ((isCollision || isWarning) && m_collisionDock) {
            m_collisionDock->show();
            m_collisionDock->raise();
            syncAutoHideTabForDock(m_collisionDock);
        }

        const QString timestamp = QDateTime::currentDateTime().toString("hh:mm:ss.zzz");
        QString color = "#98c379";
        QString tag = "[CLEAR]";

        if (isCollision) {
            color = "#e06c75";
            tag = "[COLLISION]";
        }
        else if (isWarning) {
            color = "#e5c07b";
            tag = "[PROXIMITY WARNING]";
        }

        const QString htmlEntry = QString("<span style='color: #7f848e;'>[%1]</span> <span style='color: %2; font-weight: bold;'>%3</span> <span style='color: #abb2bf;'>%4</span>")
            .arg(timestamp, color, tag, QString::fromStdString(message));

        m_collisionLogText->append(htmlEntry);
    }

    void MainWindow::onOpenSettingsClicked() {
        SettingsDialog dlg(this);

        dlg.setCurrentUnitSystem(m_unitSystem);
        dlg.setDefaultToleranceMm(m_defaultTolMm);
        dlg.setAudioChimesEnabled(m_audioEnabled);
        dlg.setDarkModeEnabled(m_isDarkMode);
        dlg.setSelectedMachinePath(m_machinePackagePath);

        if (m_controller) {
            const auto& cfg = m_viewport ? m_viewport->machineConfig() : MachinePostConfig{};
            dlg.setAxisCalibration(cfg.scaleMm, cfg.sign);
        }

        QStringList ports;
        const auto availablePorts = QSerialPortInfo::availablePorts();
        for (const QSerialPortInfo& info : availablePorts) {
            ports.append(info.portName());
        }
        if (m_currentPortName.isEmpty() && !ports.isEmpty()) {
            m_currentPortName = ports.first();
        }
        dlg.setAvailableSerialPorts(ports, m_currentPortName);

        connect(&dlg, &SettingsDialog::resetWindowLayoutRequested, this, &MainWindow::resetWindowLayout);

        connect(&dlg, &SettingsDialog::machinePackageLoaded, this, [this, &dlg](const QString& path) {
            if (m_viewport && m_viewport->loadMachinePackage(path)) {
                m_machinePackagePath = path;
                const auto& cfg = m_viewport->machineConfig();

                if (m_controller) {
                    m_controller->setAxisCalibration(cfg.scaleMm, cfg.sign);
                }
                dlg.setAxisCalibration(cfg.scaleMm, cfg.sign);

                const QString mName = QString::fromStdString(cfg.machineName);
                const QString mMfg = QString::fromStdString(cfg.manufacturer);
                setWindowTitle(QString("OpenCMM - %1 (%2)").arg(mName, mMfg));
                statusBar()->showMessage(QString("Loaded Machine Post: %1 (%2)").arg(mName, path));
            }
            else {
                QMessageBox::warning(&dlg, "Machine Package Load Failed", "Could not parse the selected package.");
            }
            });

        connect(&dlg, &SettingsDialog::machinePackageReset, this, [this]() {
            m_machinePackagePath.clear();
            if (m_viewport) {
                m_viewport->resetDefaultMachine();
                if (m_controller) {
                    const auto& cfg = m_viewport->machineConfig();
                    m_controller->setAxisCalibration(cfg.scaleMm, cfg.sign);
                }
            }
            setWindowTitle("OpenCMM - Precision Coordinate Metrology Studio");
            statusBar()->showMessage("Reset Digital Twin to Default Moving-Bridge CMM.");
            });

        connect(&dlg, &SettingsDialog::factoryResetRequested, this, [this]() {
            AppSettings::resetToDefaults();

            m_machinePackagePath.clear();
            m_currentPortName.clear();
            m_defaultTolMm = 0.025;
            m_audioEnabled = true;
            m_isDarkMode = true;

            m_isProbeCalibrated = false;
            m_certifiedBallDiameterMm = 25.4000;
            m_effectiveProbeRadius = 1.5000;
            m_lastProbeLobingMm = 0.0;

            if (m_unitSystem != UnitSystem::Millimeters) {
                onUnitToggled();
            }

            if (m_viewport) {
                m_viewport->resetDefaultMachine();
            }

            if (m_controller) {
                m_controller->setAxisCalibration(Eigen::Vector3d(0.001, 0.001, 0.001), Eigen::Vector3i(1, 1, 1));
            }

            onThemeToggled(true);
            updateDroDisplay();
            updateProbeStatusDisplay();

            setWindowTitle("OpenCMM - Precision Coordinate Metrology Studio");
            statusBar()->showMessage("Restored all OpenCMM settings to factory defaults.");
            });

        connect(&dlg, &SettingsDialog::serialPortConnectRequested, this, [this](const QString& portName, int baudRate) {
            if (!portName.isEmpty() && m_controller) {
                m_currentPortName = portName;
                m_controller->connectToPort(portName, baudRate);
            }
            });

        if (m_controller) {
            connect(m_controller, &ICmmController::rawLineReceived, &dlg, &SettingsDialog::appendSerialLog);
            connect(m_controller, &ICmmController::rawCountsUpdated, &dlg, &SettingsDialog::updateRawDiagnostics);
            connect(&dlg, &SettingsDialog::sendSerialCommandRequested, m_controller, &ICmmController::sendRawCommand);
        }

        // Run the modal dialog AFTER all signals are connected
        if (dlg.exec() != QDialog::Accepted) return;

        onThemeToggled(dlg.isDarkModeEnabled());

        m_defaultTolMm = dlg.getDefaultToleranceMm();
        m_audioEnabled = dlg.areAudioChimesEnabled();
        m_machinePackagePath = dlg.getSelectedMachinePath();
        m_isDarkMode = dlg.isDarkModeEnabled();

        if (m_controller) {
            m_controller->setAxisCalibration(dlg.getAxisScale(), dlg.getAxisSign());
        }

        UnitSystem newUnits = dlg.getSelectedUnitSystem();
        if (newUnits != m_unitSystem) {
            onUnitToggled();
        }

        AppSettings::saveSettings(
            m_machinePackagePath,
            m_currentPortName,
            115200,
            dlg.getAxisScale(),
            dlg.getAxisSign(),
            m_unitSystem,
            m_defaultTolMm,
            m_audioEnabled,
            m_isDarkMode
        );
        statusBar()->showMessage("Settings updated and saved successfully.");
    }

    void MainWindow::playHitChime() const {
        if (!m_audioEnabled) return;
#ifdef _WIN32
        static std::atomic<int64_t> lastHitMs{ 0 };
        const int64_t nowMs = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        int64_t prev = lastHitMs.load(std::memory_order_relaxed);
        if (nowMs - prev < 80 || !lastHitMs.compare_exchange_strong(prev, nowMs)) return;
        std::thread([]() { Beep(1250, 35); }).detach();
#endif
    }

    void MainWindow::playSolveChime(bool passed) const {
        if (!m_audioEnabled) return;
#ifdef _WIN32
        static std::atomic<int64_t> lastSolveMs{ 0 };
        const int64_t nowMs = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        int64_t prev = lastSolveMs.load(std::memory_order_relaxed);
        if (nowMs - prev < 180 || !lastSolveMs.compare_exchange_strong(prev, nowMs)) return;
        std::thread([passed]() {
            if (passed) { Beep(980, 40); Beep(1480, 65); }
            else { Beep(420, 90); Beep(340, 120); }
            }).detach();
#endif
    }

    void MainWindow::applyEvaluationToTreeItem(QTreeWidgetItem* item, double actualMm, bool hasNominal, double nominalMm, double plusTolMm, double minusTolMm) {
        if (!item) return;
        item->setData(0, ROLE_ACTUAL_MM, actualMm);
        item->setData(0, ROLE_HAS_NOMINAL, hasNominal);
        item->setData(0, ROLE_NOMINAL_MM, nominalMm);
        item->setData(0, ROLE_PLUS_TOL_MM, plusTolMm);
        item->setData(0, ROLE_MINUS_TOL_MM, minusTolMm);

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";

        item->setText(2, QString("%1%2").arg(toDisplayUnit(actualMm, m_unitSystem), 0, 'f', decimals).arg(unitStr));

        if (!hasNominal) {
            item->setText(1, "--");
            item->setText(3, "--");
            item->setText(4, "MEASURED");
            item->setForeground(4, QBrush(QColor("#61afef")));
            return;
        }

        const double devMm = actualMm - nominalMm;
        const bool passed = (devMm <= plusTolMm + 1e-7) && (devMm >= -minusTolMm - 1e-7);

        item->setText(1, QString("%1%2").arg(toDisplayUnit(nominalMm, m_unitSystem), 0, 'f', decimals).arg(unitStr));
        item->setText(3, QString("±%1").arg(toDisplayUnit(plusTolMm, m_unitSystem), 0, 'f', decimals));

        const double dispDev = toDisplayUnit(devMm, m_unitSystem);
        const QString signPrefix = (dispDev >= 0.0) ? "+" : "";
        const QString statusTag = passed ? "PASS" : "FAIL";

        item->setText(4, QString("%1%2 (%3)").arg(signPrefix).arg(dispDev, 0, 'f', decimals).arg(statusTag));
        item->setForeground(4, QBrush(QColor(passed ? "#98c379" : "#e06c75")));
    }

    ProbeCompMode MainWindow::currentCompMode() const {
        if (!m_compModeCombo) return ProbeCompMode::External;
        return static_cast<ProbeCompMode>(m_compModeCombo->currentData().toInt());
    }

    WorkplaneFrame MainWindow::currentWorkplane() const {
        if (!m_workplaneCombo) return WorkplaneFrame::fromStandard(StandardWorkplane::XY_PlusZ);
        auto wp = static_cast<StandardWorkplane>(m_workplaneCombo->currentData().toInt());
        if (wp == StandardWorkplane::CustomPlane && m_hasCustomPlane) {
            return m_lastFittedPlaneFrame;
        }
        return WorkplaneFrame::fromStandard(wp);
    }

    void MainWindow::updateProbeStatusDisplay() {
        if (!m_probeStatusBadge || !m_probeDiamLabel || !m_probeRadLabel || !m_probeLobingLabel) {
            return;
        }

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";

        if (m_isProbeCalibrated) {
            m_probeStatusBadge->setText("CALIBRATED ON MASTER BALL");
            m_probeStatusBadge->setStyleSheet("color: #98c379; font-size: 12px; font-weight: bold;");
            m_probeLobingLabel->setText(QString("Sphericity / Lobing: %1%2").arg(toDisplayUnit(m_lastProbeLobingMm, m_unitSystem), 0, 'f', decimals).arg(unitStr));
        }
        else {
            m_probeStatusBadge->setText("DEFAULT NOMINAL (Uncalibrated)");
            m_probeStatusBadge->setStyleSheet("color: #e5c07b; font-size: 12px; font-weight: bold;");
            m_probeLobingLabel->setText("Sphericity / Lobing: --");
        }

        m_probeDiamLabel->setText(QString("Effective Tip Ø: %1%2").arg(toDisplayUnit(m_effectiveProbeRadius * 2.0, m_unitSystem), 0, 'f', decimals).arg(unitStr));
        m_probeRadLabel->setText(QString("Effective Radius (R_eff): %1%2").arg(toDisplayUnit(m_effectiveProbeRadius, m_unitSystem), 0, 'f', decimals).arg(unitStr));
        
        const QString probeMetricStyle = m_isDarkMode
            ? "color: #e2e8f0; font-size: 12px; font-weight: bold; font-family: 'Consolas', monospace;"
            : "color: #1e293b; font-size: 12px; font-weight: bold; font-family: 'Consolas', monospace;";
        if (m_probeDiamLabel) m_probeDiamLabel->setStyleSheet(probeMetricStyle);
        if (m_probeRadLabel) m_probeRadLabel->setStyleSheet(probeMetricStyle);
        if (m_probeLobingLabel) m_probeLobingLabel->setStyleSheet(probeMetricStyle);

        if (m_probeStemInfoLabel) {
            const StylusProbeDef* ap = findProbeById(m_activeProbeId);
            if (ap) {
                m_probeStemInfoLabel->setText(QString("T%1 Stem: Ø%2x%3%4 | dXYZ:(%5,%6,%7)")
                    .arg(ap->toolNumber)
                    .arg(toDisplayUnit(ap->stemDiameterMm, m_unitSystem), 0, 'f', 1)
                    .arg(toDisplayUnit(ap->stemLengthMm, m_unitSystem), 0, 'f', 1)
                    .arg(unitStr)
                    .arg(toDisplayUnit(ap->tipOffsetMm.x(), m_unitSystem), 0, 'f', 2)
                    .arg(toDisplayUnit(ap->tipOffsetMm.y(), m_unitSystem), 0, 'f', 2)
                    .arg(toDisplayUnit(ap->tipOffsetMm.z(), m_unitSystem), 0, 'f', 2));
            }
        }
    }

    void MainWindow::onConnectionChanged(bool connected, const QString& message) {
        if (connected) {
            if (m_settingsBtn) {
                m_settingsBtn->setText("⚙\nConnected");
                m_settingsBtn->setStyleSheet("QPushButton { background-color: #1e3a29; color: #98c379; border: 1px solid #98c379; border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }");
            }
            statusBar()->setStyleSheet("background-color: #28a745; color: white; font-weight: bold;");
        }
        else {
            if (m_settingsBtn) {
                m_settingsBtn->setText("⚙\nSettings...");
                m_settingsBtn->setStyleSheet("QPushButton { background-color: #282c34; color: #61afef; border: 1px solid #61afef; border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }");
            }
            statusBar()->setStyleSheet("background-color: #007acc; color: white; font-weight: bold;");
        }
        statusBar()->showMessage(message);
    }

    void MainWindow::onZeroAxesClicked() {
        m_controller->zeroAxes();
        m_lastPosition = { 0.0, 0.0, 0.0 };
        updateDroDisplay();
        if (m_viewport) {
            m_viewport->updateProbePosition(0.0, 0.0, 0.0);
        }
        statusBar()->showMessage("Axes zeroed at current machine position.");
    }

    void MainWindow::onUnitToggled() {
        if (m_unitSystem == UnitSystem::Millimeters) {
            m_unitSystem = UnitSystem::Inches;
            for (auto* lbl : m_unitLabels) { if (lbl) lbl->setText("in"); }
        }
        else {
            m_unitSystem = UnitSystem::Millimeters;
            for (auto* lbl : m_unitLabels) { if (lbl) lbl->setText("mm"); }
        }
        updateDroDisplay();
        updateProbeStatusDisplay();

        auto refreshEvalItem = [this](QTreeWidgetItem* item) {
            if (!item || !item->data(0, ROLE_ACTUAL_MM).isValid()) return;
            const QString col0 = item->text(0);
            const bool isGdtCallout =
                col0.startsWith(QStringLiteral("⊕")) ||
                col0.startsWith(QStringLiteral("⊥")) ||
                col0.startsWith(QStringLiteral("∥")) ||
                col0.startsWith(QStringLiteral("◎"));
            const QString savedFcfCol1 = item->text(1);
            const QString savedTolCol3 = item->text(3);
            const QString savedStatusCol4 = item->text(4);

            applyEvaluationToTreeItem(
                item,
                item->data(0, ROLE_ACTUAL_MM).toDouble(),
                item->data(0, ROLE_HAS_NOMINAL).toBool(),
                item->data(0, ROLE_NOMINAL_MM).toDouble(),
                item->data(0, ROLE_PLUS_TOL_MM).toDouble(),
                item->data(0, ROLE_MINUS_TOL_MM).toDouble()
            );

            if (isGdtCallout) {
                item->setText(1, savedFcfCol1);
                item->setText(3, savedTolCol3);
                if (savedStatusCol4.contains("SIZE OUT OF TOL")) {
                    item->setText(4, savedStatusCol4);
                    item->setForeground(4, QBrush(QColor("#e06c75")));
                }
            }
        };

        for (int i = 0; i < m_featureTree->topLevelItemCount(); ++i) {
            QTreeWidgetItem* item = m_featureTree->topLevelItem(i);
            if (!item || item == m_activePointsGroup) continue;
            refreshEvalItem(item);
            for (int c = 0; c < item->childCount(); ++c) {
                refreshEvalItem(item->child(c));
            }
        }
    }

    void MainWindow::onLoadStepClicked() {
        QString filePath = QFileDialog::getOpenFileName(this, "Load STEP CAD Model", QString(), "STEP Files (*.stp *.step *.STP *.STEP)");
        if (!filePath.isEmpty() && m_viewport) {
            m_viewport->loadStepFile(filePath);
            m_loadedStepFilePath = filePath;
            statusBar()->showMessage("Loaded STEP model: " + filePath);
        }
    }


    void MainWindow::onPositionUpdated(const Position3D& pos) {
        const Eigen::Vector3d moveDelta(
            pos.x - m_lastPosition.x,
            pos.y - m_lastPosition.y,
            pos.z - m_lastPosition.z
        );
        if (moveDelta.norm() > 0.5) {
            m_lastApproachDir = moveDelta.normalized();
        }
        m_lastPosition = pos;
        updateDroDisplay();
        if (m_viewport) { m_viewport->updateProbePosition(pos.x, pos.y, pos.z); }

        evaluateProbeCollisionSafety(Eigen::Vector3d(pos.x, pos.y, pos.z));

        if (m_isDmisProgramActive && (!m_dmisPlaybackTimer || !m_dmisPlaybackTimer->isActive()) &&
            m_activeDmisFeatureIdx >= 0 && m_activeDmisFeatureIdx < static_cast<int>(m_dmisProgram.features.size())) {
            const auto& df = m_dmisProgram.features[m_activeDmisFeatureIdx];
            const int ptIdx = static_cast<int>(m_recordedHits.size());
            if (ptIdx < static_cast<int>(df.points.size())) {
                const auto& tgt = df.points[ptIdx];
                const double rProbe = (currentCompMode() == ProbeCompMode::Uncompensated) ? 0.0 : m_effectiveProbeRadius;
                const Eigen::Vector3d targetRuby(
                    tgt.x + tgt.i * rProbe,
                    tgt.y + tgt.j * rProbe,
                    tgt.z + tgt.k * rProbe
                );
                const Eigen::Vector3d delta = targetRuby - Eigen::Vector3d(pos.x, pos.y, pos.z);
                const double distMm = delta.norm();
                const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 3 : 4;
                const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? "mm" : "in";

                statusBar()->showMessage(QString("[DMIS %1 — Pt #%2/%3] Guide to Target: dX=%4  dY=%5  dZ=%6 %7  (3D Dist: %8 %7)")
                    .arg(QString::fromStdString(df.label))
                    .arg(ptIdx + 1)
                    .arg(df.points.size())
                    .arg(toDisplayUnit(delta.x(), m_unitSystem), 0, 'f', decimals)
                    .arg(toDisplayUnit(delta.y(), m_unitSystem), 0, 'f', decimals)
                    .arg(toDisplayUnit(delta.z(), m_unitSystem), 0, 'f', decimals)
                    .arg(unitStr)
                    .arg(toDisplayUnit(distMm, m_unitSystem), 0, 'f', decimals));

                if (m_promptDeltaLbl && m_manualPromptBanner && m_manualPromptBanner->isVisible()) {
                    QString proxColor = "#61afef"; // Blue (> 10 mm)
                    QString proxTag = "APPROACH TARGET";
                    if (distMm <= 1.5) {
                        proxColor = "#4ade80"; // Bright Green (<= 1.5 mm)
                        proxTag = "ON TARGET — TOUCH PART NOW";
                    }
                    else if (distMm <= 10.0) {
                        proxColor = "#fbbf24"; // Gold/Amber (<= 10 mm)
                        proxTag = "NEAR TARGET";
                    }

                    m_promptDeltaLbl->setStyleSheet(QString(
                        "background-color: #0d0f12; color: %1; border: 1px solid %1; border-radius: 4px; "
                        "padding: 4px 10px; font-family: 'Consolas', monospace; font-size: 14px; font-weight: bold;"
                    ).arg(proxColor));

                    m_promptDeltaLbl->setText(QString(
                        "[%1]   dX: %2   dY: %3   dZ: %4 %5   |   3D Dist: %6 %5"
                    )
                        .arg(proxTag)
                        .arg(toDisplayUnit(delta.x(), m_unitSystem), 7, 'f', decimals)
                        .arg(toDisplayUnit(delta.y(), m_unitSystem), 7, 'f', decimals)
                        .arg(toDisplayUnit(delta.z(), m_unitSystem), 7, 'f', decimals)
                        .arg(unitStr)
                        .arg(toDisplayUnit(distMm, m_unitSystem), 6, 'f', decimals));
                }
            }
        }
    }

    void MainWindow::updateDroDisplay() {
        Eigen::Vector3d pos(m_lastPosition.x, m_lastPosition.y, m_lastPosition.z);
        if (m_isPartAligned && m_alignStatusBtn && m_alignStatusBtn->isChecked()) {
            pos = MetrologyMath::transformPoint(pos, m_pcsMatrix);
        }
        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        m_droX->setText(QString::number(toDisplayUnit(pos.x(), m_unitSystem), 'f', decimals));
        m_droY->setText(QString::number(toDisplayUnit(pos.y(), m_unitSystem), 'f', decimals));
        m_droZ->setText(QString::number(toDisplayUnit(pos.z(), m_unitSystem), 'f', decimals));
    }

    void MainWindow::onProbeHit(const Position3D& hitPos) {
        playHitChime();
        m_lastPosition = hitPos;
        updateDroDisplay();
        const Eigen::Vector3d hitVec(hitPos.x, hitPos.y, hitPos.z);
        m_recordedHits.push_back(hitVec);

        if (m_recordedDmisHits.size() < m_recordedHits.size()) {
            const double rProbe = (currentCompMode() == ProbeCompMode::Uncompensated) ? 0.0 : m_effectiveProbeRadius;
            Eigen::Vector3d hitNorm = (m_lastApproachDir.norm() > 1e-6)
                ? Eigen::Vector3d(-m_lastApproachDir.normalized())
                : Eigen::Vector3d(0.0, 0.0, 1.0);
            Eigen::Vector3d surfContact = hitVec - hitNorm * rProbe;

            if (m_isDmisProgramActive && m_activeDmisFeatureIdx >= 0 &&
                m_activeDmisFeatureIdx < static_cast<int>(m_dmisProgram.features.size())) {
                const auto& df = m_dmisProgram.features[m_activeDmisFeatureIdx];
                const size_t idx = m_recordedHits.size() - 1;
                if (idx < df.points.size()) {
                    Eigen::Vector3d dfNorm(df.points[idx].i, df.points[idx].j, df.points[idx].k);
                    if (dfNorm.norm() > 1e-6) {
                        hitNorm = dfNorm.normalized();
                    }
                    surfContact = hitVec - hitNorm * rProbe;
                }
            }
            m_recordedDmisHits.push_back({ surfContact, hitNorm });
        }

        const int count = static_cast<int>(m_recordedHits.size());
        m_hitCountLabel->setText(QString("Active Feature Hits: %1").arg(count));
        m_activePointsGroup->setText(2, QString("%1 pts").arg(count));

        const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
        const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? " mm" : " in";

        auto* hitItem = new QTreeWidgetItem(m_activePointsGroup, {
            QString("Hit #%1").arg(count),
            "--",
            QString("(%1, %2, %3)%4")
                .arg(toDisplayUnit(hitPos.x, m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(hitPos.y, m_unitSystem), 0, 'f', decimals)
                .arg(toDisplayUnit(hitPos.z, m_unitSystem), 0, 'f', decimals)
                .arg(unitStr),
            "--",
            "RECORDED"
            });
        hitItem->setForeground(4, QBrush(QColor("#61afef")));
        m_activePointsGroup->setExpanded(true);

        if (m_viewport) {
            m_viewport->updateProbePosition(hitPos.x, hitPos.y, hitPos.z);
            m_viewport->addHitPointMarker(hitPos.x, hitPos.y, hitPos.z);
        }

        if (m_isDmisProgramActive && !m_suppressDmisStepAdvance &&
            m_activeDmisFeatureIdx >= 0 && m_activeDmisFeatureIdx < static_cast<int>(m_dmisProgram.features.size())) {
            const auto& df = m_dmisProgram.features[m_activeDmisFeatureIdx];
            const int targetCount = static_cast<int>(df.points.size());

            if (count < targetCount) {
                if (m_activeDmisTreeItem) {
                    m_activeDmisTreeItem->setText(4, QString("MEASURING (%1/%2 pts)").arg(count).arg(targetCount));
                }
                updateDmisTargetVisuals();
            }
            else if (count >= targetCount && targetCount > 0) {
                const std::string fType = df.featureType;
                if (fType == "PLANE" && count >= 3) {
                    onFitPlaneClicked();
                }
                else if ((fType == "CYLNDR" || fType == "CYL") && count >= 5) {
                    onFitCylinderClicked();
                }
                else if ((fType == "CIRCLE" || fType == "CYLNDR" || fType == "CYL") && count >= 3) {
                    onFitCircleClicked();
                }
                else if (fType == "SPHERE" && count >= 4) {
                    onFitSphereClicked();
                }
                else if (fType == "LINE" && count >= 2) {
                    onFitLineClicked();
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
        }
    }

    void MainWindow::finishFeatureBuffer() {
        m_recordedHits.clear();
        m_recordedDmisHits.clear();
        m_hitCountLabel->setText("Active Feature Hits: 0");
        while (m_activePointsGroup->childCount() > 0) {
            delete m_activePointsGroup->takeChild(0);
        }
        m_activePointsGroup->setText(2, "0 pts");
        if (m_viewport) { m_viewport->commitActiveHitMarkers(); }
    }


    std::vector<ReportRow> MainWindow::collectInspectionReportRows() const {
        std::vector<ReportRow> rows;
        if (!m_featureTree) return rows;

        rows.reserve(static_cast<size_t>(m_featureTree->topLevelItemCount()));
        for (int i = 0; i < m_featureTree->topLevelItemCount(); ++i) {
            QTreeWidgetItem* top = m_featureTree->topLevelItem(i);
            if (!top || top == m_activePointsGroup) continue;

            ReportRow row;
            row.featureId = top->data(0, ROLE_FEATURE_ID).isValid() ? top->data(0, ROLE_FEATURE_ID).toInt() : -1;
            if (row.featureId >= 0) {
                auto it = m_featureRefIds.find(row.featureId);
                if (it != m_featureRefIds.end()) {
                    row.refId = it->second;
                }
            }
            row.col0 = top->text(0);
            row.col1 = top->text(1);
            row.col2 = top->text(2);
            row.col3 = top->text(3);
            row.col4 = top->text(4);
            row.nominalMm = top->data(0, ROLE_NOMINAL_MM).isValid() ? top->data(0, ROLE_NOMINAL_MM).toDouble() : 0.0;
            row.actualMm = top->data(0, ROLE_ACTUAL_MM).isValid() ? top->data(0, ROLE_ACTUAL_MM).toDouble() : 0.0;
            row.plusTolMm = top->data(0, ROLE_PLUS_TOL_MM).isValid() ? top->data(0, ROLE_PLUS_TOL_MM).toDouble() : m_defaultTolMm;
            row.minusTolMm = top->data(0, ROLE_MINUS_TOL_MM).isValid() ? top->data(0, ROLE_MINUS_TOL_MM).toDouble() : m_defaultTolMm;

            for (int c = 0; c < top->childCount(); ++c) {
                QTreeWidgetItem* child = top->child(c);
                if (!child) continue;
                row.children.push_back(ReportChildRow{
                    child->text(0), child->text(1), child->text(2), child->text(3), child->text(4)
                });
            }
            rows.push_back(std::move(row));
        }
        return rows;
    }

    DmisExportContext MainWindow::buildDmisExportContext(const QString& partName) const {
        DmisExportContext ctx;
        ctx.partName = partName;
        ctx.zClearMm = 100.0;
        double xmin = 0, ymin = 0, zmin = 0, xmax = 0, ymax = 0, zmax = 0;
        if (m_viewport && m_viewport->getCadBoundingBox(xmin, ymin, zmin, xmax, ymax, zmax)) {
            ctx.zClearMm = zmax + 25.0;
        }
        ctx.effectiveProbeRadiusMm = m_effectiveProbeRadius;
        ctx.activeProbeId = m_activeProbeId;
        ctx.probes = m_probeLibrary.probes();
        ctx.solvedFeatures = m_solvedFeatures;
        ctx.featureDmisHits = m_featureDmisHits;
        ctx.featureRefIds = m_featureRefIds;
        ctx.featureDatumLetters = m_featureDatumLetters;
        ctx.dmisProgram = m_dmisProgram;
        for (size_t i = 0; i < m_plannedDmisTreeItems.size(); ++i) {
            if (m_plannedDmisTreeItems[i] && m_plannedDmisTreeItems[i]->data(0, ROLE_FEATURE_ID).isValid()) {
                ctx.solvedPlannedIndices.insert(i);
            }
        }
        ctx.emit321Alignment = (m_datumAFeatureId > 0 && m_datumBFeatureId > 0 && m_datumCFeatureId > 0);
        return ctx;
    }

    bool MainWindow::writeDmisProgramToFile(const QString& filePath, const QString& partName, bool interactive) {
        const ExportResult res = InspectionReportExporter::exportDmis(filePath, buildDmisExportContext(partName));
        if (!res.success) {
            if (interactive) {
                QMessageBox::critical(this, "Export Error", res.error);
            }
            return false;
        }
        statusBar()->showMessage("Saved DMIS 5.3 Inspection Program to: " + res.filePath);
        return true;
    }

    void MainWindow::onExportDmisProgramClicked() {
        if (m_solvedFeatures.empty() && m_dmisProgram.features.empty()) {
            QMessageBox::information(
                this,
                "No Features to Export",
                "Please create at least one offline feature ('➕ Create Feature') or solve a feature before saving a DMIS 5.3 (.dmis) program."
            );
            return;
        }

        bool ok = false;
        QString partName = QInputDialog::getText(
            this,
            "Save DMIS 5.3 Inspection Program",
            "Enter Part / Job Number / Program Name:",
            QLineEdit::Normal,
            "JLS-PART-001",
            &ok
        );
        if (!ok) return;
        if (partName.trimmed().isEmpty()) partName = "JLS-PART-001";

        QString filePath = QFileDialog::getSaveFileName(
            this,
            "Save DMIS 5.3 Inspection Program (.dmis)",
            partName + ".dmis",
            "DMIS 5.3 Inspection Program (*.dmis);;All Files (*.*)"
        );
        if (filePath.isEmpty()) return;

        if (!filePath.endsWith(".dmis", Qt::CaseInsensitive)) {
            filePath += ".dmis";
        }

        writeDmisProgramToFile(filePath, partName);
    }

    void MainWindow::onExportReportClicked() {
        if (m_featureTree->topLevelItemCount() <= 1) {
            QMessageBox::information(this, "No Features to Export", "Please measure and solve at least one feature before exporting an inspection report or DMIS program.");
            return;
        }

        QDialog expDlg(this);
        expDlg.setWindowTitle("Export Inspection Report / DMIS 5.3 Program");
        expDlg.setMinimumWidth(420);

        auto* dlgLayout = new QVBoxLayout(&expDlg);
        auto* formLayout = new QFormLayout();
        formLayout->setSpacing(10);

        auto* partEdit = new QLineEdit("JLS-PART-001", &expDlg);
        auto* formatCombo = new QComboBox(&expDlg);
        formatCombo->addItem("PDF Printable Inspection Certificate (.pdf)", "pdf");
        formatCombo->addItem("DMIS 5.3 Inspection Program (.dmis)", "dmis");
        formatCombo->addItem("HTML Printable Inspection Report (.html)", "html");
        formatCombo->addItem("QIF 2.1 Quality Information Framework (.qif)", "qif");
        formatCombo->addItem("CSV Spreadsheet (.csv)", "csv");

        formLayout->addRow("Part / Job Number:", partEdit);
        formLayout->addRow("Export Format:", formatCombo);
        dlgLayout->addLayout(formLayout);

        auto* btnBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &expDlg);
        connect(btnBox, &QDialogButtonBox::accepted, &expDlg, &QDialog::accept);
        connect(btnBox, &QDialogButtonBox::rejected, &expDlg, &QDialog::reject);
        dlgLayout->addWidget(btnBox);

        if (expDlg.exec() != QDialog::Accepted) return;

        QString partName = partEdit->text().trimmed();
        if (partName.isEmpty()) partName = "JLS-PART-001";

        const QString fmt = formatCombo->currentData().toString();
        QString defaultFileName;
        QString filterStr;
        if (fmt == "pdf") {
            defaultFileName = partName + "_Inspection_Certificate.pdf";
            filterStr = "PDF Inspection Certificate (*.pdf);;All Files (*.*)";
        }
        else if (fmt == "dmis") {
            defaultFileName = partName + ".dmis";
            filterStr = "DMIS 5.3 Inspection Program (*.dmis);;All Files (*.*)";
        }
        else if (fmt == "qif") {
            defaultFileName = partName + "_Inspection.qif";
            filterStr = "QIF 2.1 Quality Information Framework (*.qif);;All Files (*.*)";
        }
        else if (fmt == "csv") {
            defaultFileName = partName + "_Inspection_Report.csv";
            filterStr = "CSV Spreadsheet (*.csv);;All Files (*.*)";
        }
        else {
            defaultFileName = partName + "_Inspection_Report.html";
            filterStr = "HTML Printable Inspection Report (*.html);;All Files (*.*)";
        }

        QString filePath = QFileDialog::getSaveFileName(this, "Save Exported File", defaultFileName, filterStr);
        if (filePath.isEmpty()) return;

        if (fmt == "pdf" && !filePath.endsWith(".pdf", Qt::CaseInsensitive)) filePath += ".pdf";
        else if (fmt == "dmis" && !filePath.endsWith(".dmis", Qt::CaseInsensitive)) filePath += ".dmis";
        else if (fmt == "qif" && !filePath.endsWith(".qif", Qt::CaseInsensitive)) filePath += ".qif";
        else if (fmt == "csv" && !filePath.endsWith(".csv", Qt::CaseInsensitive)) filePath += ".csv";
        else if (fmt == "html" && !filePath.endsWith(".html", Qt::CaseInsensitive)) filePath += ".html";

        if (fmt == "dmis") {
            writeDmisProgramToFile(filePath, partName, true);
            return;
        }

        const auto rows = collectInspectionReportRows();
        ReportMetadata meta;
        meta.partName = partName;
        meta.effectiveProbeRadiusMm = m_effectiveProbeRadius;
        meta.includeCertificateBanner = false;

        ExportResult res;
        if (fmt == "pdf") res = InspectionReportExporter::exportPdf(filePath, meta, rows);
        else if (fmt == "qif") res = InspectionReportExporter::exportQif(filePath, partName, rows);
        else if (fmt == "csv") res = InspectionReportExporter::exportCsv(filePath, rows);
        else res = InspectionReportExporter::exportHtml(filePath, meta, rows);

        if (!res.success) {
            QMessageBox::critical(this, "Export Error", res.error);
            return;
        }

        QDesktopServices::openUrl(QUrl::fromLocalFile(res.filePath));
        statusBar()->showMessage("Exported " + fmt.toUpper() + " Inspection Report to: " + res.filePath);
    }

    void MainWindow::onSimulateHitClicked() {
        if (m_isDmisProgramActive && m_activeDmisFeatureIdx >= 0 &&
            m_activeDmisFeatureIdx < static_cast<int>(m_dmisProgram.features.size())) {
            const auto& df = m_dmisProgram.features[m_activeDmisFeatureIdx];
            const int ptIdx = static_cast<int>(m_recordedHits.size());
            if (ptIdx < static_cast<int>(df.points.size())) {
                const auto& tgt = df.points[ptIdx];
                CadSurfaceHit simHit;
                simHit.success = true;
                simHit.surfacePoint = gp_Pnt(tgt.x, tgt.y, tgt.z);
                const double len = std::hypot(tgt.i, std::hypot(tgt.j, tgt.k));
                simHit.surfaceNormal = (len > 1e-9)
                    ? gp_Dir(tgt.i / len, tgt.j / len, tgt.k / len)
                    : gp_Dir(0.0, 0.0, 1.0);
                onCadSurfaceProbed(simHit);
                return;
            }
        }

        const int idx = static_cast<int>(m_recordedHits.size());
        const int mode = m_simTargetCombo ? m_simTargetCombo->currentData().toInt() : 0;
        const double rProbe = m_effectiveProbeRadius;

        Position3D simHit{ 0.0, 0.0, 0.0 };

        if (mode == 0) {
            const double R = 12.7000 + rProbe;
            const double goldenAngle = 2.399963229728653;
            const double theta = idx * goldenAngle;
            const double phi = std::acos(1.0 - 0.65 * ((idx % 12) + 0.5) / 12.0);
            simHit = {
                60.0 + R * std::sin(phi) * std::cos(theta),
                40.0 + R * std::sin(phi) * std::sin(theta),
                25.0 + R * std::cos(phi)
            };
        }
        else if (mode == 1) {
            const double R = 10.0000 - rProbe;
            const double angle = idx * (2.0 * 3.141592653589793 / 5.0) + 0.2;
            const double zLevel = 10.0 + (idx / 5) * 5.0;
            simHit = { 50.0 + R * std::cos(angle), 30.0 + R * std::sin(angle), zLevel };
        }
        else if (mode == 2) {
            const double R = 6.0000 - rProbe;
            const double angle = idx * (2.0 * 3.141592653589793 / 5.0) + 0.4;
            const double zLevel = 10.0 + (idx / 5) * 5.0;
            simHit = { 100.0 + R * std::cos(angle), 30.0 + R * std::sin(angle), zLevel };
        }
        else if (mode == 3) {
            const double xGrid[6] = { 15.0, 85.0, 85.0, 15.0, 50.0, 50.0 };
            const double yGrid[6] = { 10.0, 10.0, 55.0, 55.0, 30.0, 45.0 };
            simHit = { xGrid[idx % 6], yGrid[idx % 6], 20.0 + rProbe };
        }
        else if (mode == 4) {
            simHit = { 15.0 + idx * 20.0, -rProbe, 15.0 };
        }
        else if (mode == 5) {
            simHit = { -rProbe, 10.0 + idx * 15.0, 15.0 };
        }

        onProbeHit(simHit);
    }

    void MainWindow::onCalibrateProbeClicked() {
        if (m_recordedHits.size() < 4) {
            QMessageBox::warning(this, "Insufficient Points", "Please record at least 4 hits on the Master Ball before launching the calibration wizard.");
            return;
        }

        CalibrationWidget wizard(m_effectiveProbeRadius, m_certifiedBallDiameterMm, this);

        for (const auto& pt : m_recordedHits) {
            wizard.addCalibrationHit(pt);
        }

        if (wizard.exec() != QDialog::Accepted) return;

        m_effectiveProbeRadius = wizard.getEffectiveProbeRadius();
        m_lastProbeLobingMm = wizard.getSphericityError();
        m_certifiedBallDiameterMm = wizard.getCertifiedBallDiameter();
        m_isProbeCalibrated = true;

        if (StylusProbeDef* activeP = findProbeByIdMutable(m_activeProbeId)) {
            activeP->effectiveRadiusMm = m_effectiveProbeRadius;
            activeP->sphericityLobingMm = m_lastProbeLobingMm;
            activeP->isCalibrated = true;
            activeP->lastCalibratedDate = QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm");

            // Compute Master Ball center to track relative tip offsets across tools
            SphereFitResult sphFit = MetrologyMath::fitSphereLeastSquares(
                m_recordedHits, m_effectiveProbeRadius, ProbeCompMode::External);
            if (sphFit.success) {
                if (activeP->toolNumber == 1 || !m_hasReferenceMasterBallCenter) {
                    m_referenceMasterBallCenterMm = sphFit.center + m_activeProbeOffsetMm;
                    m_hasReferenceMasterBallCenter = true;
                    activeP->tipOffsetMm = Eigen::Vector3d::Zero();
                    m_activeProbeOffsetMm = Eigen::Vector3d::Zero();
                }
                else {
                    // Hits already had the prior m_activeProbeOffsetMm subtracted; accumulate residual delta
                    activeP->tipOffsetMm = m_activeProbeOffsetMm + (sphFit.center - m_referenceMasterBallCenterMm);
                    m_activeProbeOffsetMm = activeP->tipOffsetMm;
                }
            }
            saveProbeLibrary();
            syncProbeSelectors();
        }

        updateProbeStatusDisplay();
        playSolveChime(m_lastProbeLobingMm <= m_defaultTolMm);
        finishFeatureBuffer();

        statusBar()->showMessage(QString("Stylus calibrated: R_eff = %1 mm, Lobing = %2 mm")
            .arg(m_effectiveProbeRadius, 0, 'f', 4)
            .arg(m_lastProbeLobingMm, 0, 'f', 4));
    }


    void MainWindow::onFeatureTreeContextMenuRequested(const QPoint& pos) {
        QTreeWidgetItem* item = m_featureTree->itemAt(pos);
        if (!item || item == m_activePointsGroup) {
            return;
        }

        QTreeWidgetItem* topItem = item;
        while (topItem->parent() != nullptr && topItem->parent() != m_activePointsGroup) {
            topItem = topItem->parent();
        }

        QMenu contextMenu(this);
        QAction* datAAction = nullptr;
        QAction* datBAction = nullptr;
        QAction* datCAction = nullptr;
        if (topItem && topItem != m_activePointsGroup && topItem->data(0, ROLE_FEATURE_ID).isValid()) {
            datAAction = contextMenu.addAction("🅰 Set as Primary Datum A (Level +Z)");
            datBAction = contextMenu.addAction("🅱 Set as Secondary Datum B (Rotate +X)");
            datCAction = contextMenu.addAction("🅲 Set as Tertiary Datum C (Origin 0,0,0)");
            contextMenu.addSeparator();
        }
        QAction* gdtAction = contextMenu.addAction("⊕ Evaluate GD&T Callout (Position / ⊥ / ∥)...");
        contextMenu.addSeparator();
        QAction* deleteAction = contextMenu.addAction("🗑 Delete Feature");

        QAction* selectedAction = contextMenu.exec(m_featureTree->mapToGlobal(pos));
        if (!selectedAction) return;

        if (selectedAction == gdtAction) {
            m_featureTree->setCurrentItem(topItem);
            onEvaluateGdtCalloutClicked();
            return;
        }

        if (selectedAction == deleteAction) {
            deleteFeatureTreeItem(topItem);
        }
        else if (topItem && topItem->data(0, ROLE_FEATURE_ID).isValid()) {
            const int fId = topItem->data(0, ROLE_FEATURE_ID).toInt();
            if (selectedAction == datAAction) assignFeatureAsDatum(fId, "A", true);
            else if (selectedAction == datBAction) assignFeatureAsDatum(fId, "B", true);
            else if (selectedAction == datCAction) assignFeatureAsDatum(fId, "C", true);
        }
    }

    void MainWindow::onDeleteSelectedFeature() {
        QTreeWidgetItem* item = m_featureTree->currentItem();
        if (!item || item == m_activePointsGroup) return;

        QTreeWidgetItem* topItem = item;
        while (topItem->parent() != nullptr && topItem->parent() != m_activePointsGroup) {
            topItem = topItem->parent();
        }
        deleteFeatureTreeItem(topItem);
    }

    void MainWindow::deleteFeatureTreeItem(QTreeWidgetItem* topItem) {
        if (!topItem || topItem == m_activePointsGroup) return;

        // Clear any DMIS tree-item tracking pointers before deleting the item (prevents UAF)
        if (m_activeDmisTreeItem == topItem) {
            m_activeDmisTreeItem = nullptr;
            m_activeDmisFeatureName.clear();
            m_activeDmisRefId.clear();
            m_activeDmisFeatureIdx = -1;
            if (m_dmisPlaybackTimer && m_dmisPlaybackTimer->isActive()) {
                stopDmisAutoRun();
            }
            if (m_viewport) {
                m_viewport->clearProgramTargetMarkers();
            }
        }
        for (auto*& plannedItem : m_plannedDmisTreeItems) {
            if (plannedItem == topItem) {
                plannedItem = nullptr;
            }
        }

        if (topItem->data(0, ROLE_FEATURE_ID).isValid()) {
            const int featureId = topItem->data(0, ROLE_FEATURE_ID).toInt();

            auto it = std::remove_if(m_solvedFeatures.begin(), m_solvedFeatures.end(), [featureId](const MeasuredFeature& f) {
                return f.id == featureId;
                });
            if (it != m_solvedFeatures.end()) {
                m_solvedFeatures.erase(it, m_solvedFeatures.end());
            }

            m_featureDmisHits.erase(featureId);
            m_featureRefIds.erase(featureId);
            m_featureDatumLetters.erase(featureId);
            m_solvedFeatureProbeIds.erase(featureId);

            bool datumChanged = false;
            if (m_datumAFeatureId == featureId) { m_datumAFeatureId = -1; datumChanged = true; }
            if (m_datumBFeatureId == featureId) { m_datumBFeatureId = -1; datumChanged = true; }
            if (m_datumCFeatureId == featureId) { m_datumCFeatureId = -1; datumChanged = true; }
            if (datumChanged) {
                m_isPartAligned = false;
                m_pcsMatrix.setIdentity();
                if (m_viewport) m_viewport->clearPcsTriadVisual();
                if (m_alignStatusBtn) {
                    m_alignStatusBtn->setText("MCS (Machine)");
                    m_alignStatusBtn->setStyleSheet(
                        "QPushButton { background-color: #21252b; color: #abb2bf; font-weight: bold; "
                        "border: 1px solid #3e4451; border-radius: 3px; padding: 2px 8px; }");
                }
            }

            if (m_viewport) {
                m_viewport->removeFittedFeature(featureId);
                m_viewport->highlightFittedFeature(-1);
            }
        }

        delete topItem;
        statusBar()->showMessage("Deleted feature from inspection tree.");
    }

    void MainWindow::onClearAllFeaturesClicked() {
        if (m_solvedFeatures.empty() && m_featureTree->topLevelItemCount() <= 1) {
            QMessageBox::information(this, "No Features", "There are no solved features to clear.");
            return;
        }

        const auto resp = QMessageBox::question(
            this,
            "Clear All Features",
            "Are you sure you want to remove all solved features from the inspection tree and viewport?",
            QMessageBox::Yes | QMessageBox::No,
            QMessageBox::No
        );
        if (resp != QMessageBox::Yes) return;

        stopDmisAutoRun();
        m_isDmisProgramActive = false;
        m_activeDmisFeatureIdx = -1;
        m_dmisProgram = DmisProgramData{};
        m_plannedDmisTreeItems.clear();
        m_activeDmisTreeItem = nullptr;
        m_activeDmisFeatureName.clear();
        m_activeDmisRefId.clear();
        m_featureDmisHits.clear();
        m_featureRefIds.clear();
        m_featureDatumLetters.clear();
        m_datumAFeatureId = -1;
        m_datumBFeatureId = -1;
        m_datumCFeatureId = -1;
        if (m_viewport) {
            m_viewport->clearProgramTargetMarkers();
            m_viewport->clearHitMarkers();
            m_viewport->clearPcsTriadVisual();
        }
        m_solvedFeatures.clear();
        m_featureCounter = 1;
        m_hasCustomPlane = false;
        m_isPartAligned = false;
        m_pcsMatrix = Eigen::Matrix4d::Identity();

        if (m_alignStatusBtn) {
            m_alignStatusBtn->setChecked(false);
            m_alignStatusBtn->setText("🌐\nCoord: MCS");
            m_alignStatusBtn->setStyleSheet(
                "QPushButton { background-color: #3a3f4b; color: #e5c07b; border: 1px solid #e5c07b; "
                "border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }");
        }

        for (int i = m_featureTree->topLevelItemCount() - 1; i >= 0; --i) {
            QTreeWidgetItem* top = m_featureTree->topLevelItem(i);
            if (top != m_activePointsGroup) {
                delete m_featureTree->takeTopLevelItem(i);
            }
        }

        if (m_viewport) {
            m_viewport->clearFittedFeatures();
            m_viewport->highlightFittedFeature(-1);
        }

        updateDroDisplay();
        statusBar()->showMessage("Cleared all solved features and reset alignment.");
    }


    void MainWindow::loadProbeLibrary() {
        m_probeLibrary.load();
        setActiveProbeById(m_probeLibrary.activeProbeId(), false);
    }

    void MainWindow::saveProbeLibrary() const {
        m_probeLibrary.save();
    }

    const StylusProbeDef* MainWindow::findProbeById(const QString& probeId) const {
        return m_probeLibrary.findById(probeId);
    }

    StylusProbeDef* MainWindow::findProbeByIdMutable(const QString& probeId) {
        return m_probeLibrary.findByIdMutable(probeId);
    }

    void MainWindow::syncProbeSelectors() {
        const auto& probes = m_probeLibrary.probes();
        auto populateCombo = [this, &probes](QComboBox* cb) {
            if (!cb) return;
            cb->blockSignals(true);
            cb->clear();
            int selIdx = 0;
            for (size_t i = 0; i < probes.size(); ++i) {
                const auto& p = probes[i];
                const QString calTag = p.isCalibrated ? " [CAL]" : "";
                cb->addItem(QString("%1%2").arg(p.name, calTag), p.id);
                if (p.id == m_activeProbeId) {
                    selIdx = static_cast<int>(i);
                }
            }
            cb->setCurrentIndex(selIdx);
            cb->blockSignals(false);
        };

        populateCombo(m_activeProbeDroCombo);
        populateCombo(m_activeProbeRibbonCombo);
    }

    void MainWindow::setActiveProbeById(const QString& probeId, bool announce) {
        const StylusProbeDef* p = m_probeLibrary.findById(probeId);
        if (!p) {
            if (m_probeLibrary.probes().empty()) return;
            p = &m_probeLibrary.probes().front();
            if (announce && statusBar()) {
                statusBar()->showMessage(QString("Probe '%1' not found in library — fell back to '%2'.")
                    .arg(probeId, p->name));
            }
        }

        m_probeLibrary.setActiveProbeId(p->id);
        m_activeProbeId = p->id;
        m_effectiveProbeRadius = p->effectiveRadiusMm;
        m_isProbeCalibrated = p->isCalibrated;
        m_lastProbeLobingMm = p->sphericityLobingMm;
        m_activeProbeStemRadiusMm = std::max(0.2, p->stemDiameterMm * 0.5);
        m_activeProbeStemLengthMm = std::max(2.0, p->stemLengthMm);
        m_activeProbeOffsetMm = p->tipOffsetMm;

        syncProbeSelectors();
        updateProbeStatusDisplay();
        saveProbeLibrary();

        if (announce && statusBar()) {
            const int decimals = (m_unitSystem == UnitSystem::Millimeters) ? 4 : 5;
            const QString unitStr = (m_unitSystem == UnitSystem::Millimeters) ? "mm" : "in";
            statusBar()->showMessage(QString("Active Stylus Switched → %1 | Effective Tip Ø: %2 %3 (R_eff: %4 %3)")
                .arg(p->name)
                .arg(toDisplayUnit(p->effectiveRadiusMm * 2.0, m_unitSystem), 0, 'f', decimals)
                .arg(unitStr)
                .arg(toDisplayUnit(p->effectiveRadiusMm, m_unitSystem), 0, 'f', decimals));
        }
    }

    void MainWindow::onManageProbeLibraryClicked() {
        ProbeLibraryDialog dlg(m_probeLibrary, m_unitSystem, m_isDarkMode, this);

        connect(&dlg, &ProbeLibraryDialog::probeRenamed, this, [this](const QString& oldId, const QString& newId) {
            if (m_activeProbeId == oldId) {
                m_activeProbeId = newId;
            }
            for (auto& kv : m_solvedFeatureProbeIds) {
                if (kv.second == oldId) kv.second = newId;
            }
            for (auto& kv : m_plannedFeatureProbeIds) {
                if (kv.second == oldId) kv.second = newId;
            }
        });
        connect(&dlg, &ProbeLibraryDialog::activeProbeSelected, this, [this](const QString& pid, bool announce) {
            setActiveProbeById(pid, announce);
        });
        connect(&dlg, &ProbeLibraryDialog::libraryChanged, this, [this]() {
            syncProbeSelectors();
            updateProbeStatusDisplay();
        });
        connect(&dlg, &ProbeLibraryDialog::statusMessageRequested, this, [this](const QString& msg) {
            if (statusBar()) statusBar()->showMessage(msg);
        });

        dlg.exec();
        if (dlg.calibrateRequested()) {
            onCalibrateProbeClicked();
        }
    }

} // namespace OpenCMM
