// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later

#include "ui/MainWindow.h"
#include "ui/OcctViewport.h"
#include "ui/RibbonCustomizeDialog.h"
#include "core/AppSettings.h"

#include <QAbstractButton>
#include <QAction>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDockWidget>
#include <QEvent>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QJsonObject>
#include <QKeySequenceEdit>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QPushButton>
#include <QScrollArea>
#include <QSettings>
#include <QShortcut>
#include <QStatusBar>
#include <QTabWidget>
#include <QToolBar>
#include <QToolButton>
#include <QVBoxLayout>

namespace OpenCMM {

    void MainWindow::setupAutoHideBars() {
        const QString barStyle =
            "QToolBar { background-color: #181a1f; border: 1px solid #2c313a; spacing: 4px; padding: 2px; }"
            "QToolButton { background-color: #282c34; color: #abb2bf; border: 1px solid #3a3f4b; "
            "border-radius: 3px; padding: 4px 8px; font-size: 11px; font-weight: bold; }"
            "QToolButton:hover { background-color: #3e4451; color: #ffffff; border: 1px solid #61afef; }"
            "QToolButton:checked { background-color: #2d5a88; color: #ffffff; border: 1px solid #61afef; }";

        m_leftAutoHideBar = new QToolBar("Pinned Left Tabs", this);
        m_leftAutoHideBar->setObjectName("LeftAutoHideBar");
        m_leftAutoHideBar->setMovable(false);
        m_leftAutoHideBar->setFloatable(false);
        m_leftAutoHideBar->setStyleSheet(barStyle);
        addToolBar(Qt::LeftToolBarArea, m_leftAutoHideBar);
        m_leftAutoHideBar->hide();

        m_bottomAutoHideBar = new QToolBar("Pinned Bottom Tabs", this);
        m_bottomAutoHideBar->setObjectName("BottomAutoHideBar");
        m_bottomAutoHideBar->setMovable(false);
        m_bottomAutoHideBar->setFloatable(false);
        m_bottomAutoHideBar->setStyleSheet(barStyle);
        addToolBar(Qt::BottomToolBarArea, m_bottomAutoHideBar);
        m_bottomAutoHideBar->hide();
    }

    void MainWindow::attachPinTitleBar(QDockWidget* dock, Qt::DockWidgetArea area, bool startPinned) {
        if (!dock) return;

        auto* titleBar = new QWidget(dock);
        titleBar->setObjectName("DockCustomTitleBar");
        titleBar->setStyleSheet(
            "QWidget#DockCustomTitleBar { background-color: #282c34; border-bottom: 1px solid #3a3f4b; }"
            "QLabel { color: #ffffff; font-size: 11px; font-weight: bold; border: none; background: transparent; }"
            "QPushButton { background-color: transparent; color: #abb2bf; border: 1px solid transparent; "
            "border-radius: 3px; padding: 2px 6px; font-size: 12px; font-weight: bold; }"
            "QPushButton:hover { background-color: #3e4451; color: #ffffff; border: 1px solid #61afef; }"
        );

        auto* layout = new QHBoxLayout(titleBar);
        layout->setContentsMargins(8, 4, 6, 4);
        layout->setSpacing(6);

        auto* titleLbl = new QLabel(dock->windowTitle(), titleBar);
        layout->addWidget(titleLbl, 1);

        auto* pinBtn = new QPushButton(startPinned ? "📌" : "📍", titleBar);
        pinBtn->setToolTip(startPinned
            ? "Window is Pinned Open — Click to Unpin (Auto-Hide to Tab)"
            : "Window is Unpinned (Auto-Hide) — Click to Pin Open");
        connect(pinBtn, &QPushButton::clicked, this, [this, dock]() {
            const bool currentlyPinned = m_dockPinned[dock];
            setDockPinned(dock, !currentlyPinned);
            });
        layout->addWidget(pinBtn);

        auto* closeBtn = new QPushButton("✕", titleBar);
        closeBtn->setToolTip("Close Window (Re-open anytime via Right-Click Ribbon -> Windows)");
        connect(closeBtn, &QPushButton::clicked, this, [this, dock]() {
            dock->hide();
            syncAutoHideTabForDock(dock);
            });
        layout->addWidget(closeBtn);

        dock->setTitleBarWidget(titleBar);
        m_dockPinned[dock] = startPinned;
        m_dockPinButtons[dock] = pinBtn;

        QToolBar* targetBar = (area == Qt::BottomDockWidgetArea || area == Qt::TopDockWidgetArea)
            ? m_bottomAutoHideBar
            : m_leftAutoHideBar;

        QAction* tabAct = targetBar->addAction("📍 " + dock->windowTitle());
        tabAct->setCheckable(true);
        tabAct->setToolTip("Click to pop open / collapse " + dock->windowTitle());
        m_dockTabActions[dock] = tabAct;

        connect(tabAct, &QAction::triggered, this, [this, dock](bool checked) {
            if (checked) {
                dock->show();
                dock->raise();
            }
            else {
                dock->hide();
            }
            syncAutoHideTabForDock(dock);
            });

        connect(dock, &QDockWidget::visibilityChanged, this, [this, dock](bool) {
            syncAutoHideTabForDock(dock);
            });

        if (!startPinned) {
            dock->hide();
        }
        syncAutoHideTabForDock(dock);
    }

    void MainWindow::setDockPinned(QDockWidget* dock, bool pinned) {
        if (!dock) return;
        m_dockPinned[dock] = pinned;

        if (m_dockPinButtons.count(dock) && m_dockPinButtons[dock]) {
            m_dockPinButtons[dock]->setText(pinned ? "📌" : "📍");
            m_dockPinButtons[dock]->setToolTip(pinned
                ? "Window is Pinned Open — Click to Unpin (Auto-Hide to Tab)"
                : "Window is Unpinned (Auto-Hide) — Click to Pin Open");
        }

        if (pinned) {
            dock->show();
            dock->raise();
        }
        else {
            dock->hide();
        }
        syncAutoHideTabForDock(dock);
    }

    void MainWindow::syncAutoHideTabForDock(QDockWidget* dock) {
        if (!dock || !m_dockTabActions.count(dock)) return;

        QAction* act = m_dockTabActions[dock];
        const bool isPinned = m_dockPinned[dock];

        act->setVisible(!isPinned);
        act->setChecked(dock->isVisible());

        auto updateBarVisibility = [](QToolBar* bar) {
            if (!bar) return;
            bool anyVisible = false;
            for (QAction* a : bar->actions()) {
                if (a->isVisible()) {
                    anyVisible = true;
                    break;
                }
            }
            bar->setVisible(anyVisible);
            };

        updateBarVisibility(m_leftAutoHideBar);
        updateBarVisibility(m_bottomAutoHideBar);
    }

    bool MainWindow::eventFilter(QObject* watched, QEvent* event) {
        if (watched == m_viewport && event->type() == QEvent::MouseButtonPress) {
            for (const auto& kv : m_dockPinned) {
                QDockWidget* dock = kv.first;
                const bool isPinned = kv.second;
                if (dock && !isPinned && dock->isVisible()) {
                    dock->hide();
                    syncAutoHideTabForDock(dock);
                }
            }
        }
        return QMainWindow::eventFilter(watched, event);
    }

    QFrame* MainWindow::createRibbonGroup(const QString& title, const QList<QWidget*>& widgets) {
        auto* group = new QFrame(this);
        group->setObjectName("RibbonGroup");

        auto* vLayout = new QVBoxLayout(group);
        vLayout->setContentsMargins(10, 5, 10, 3);
        vLayout->setSpacing(3);

        auto* row = new QHBoxLayout();
        row->setContentsMargins(0, 0, 0, 0);
        row->setSpacing(6);
        for (QWidget* w : widgets) {
            row->addWidget(w);
        }

        auto* lbl = new QLabel(title.toUpper(), group);
        lbl->setObjectName("RibbonGroupTitle");
        lbl->setAlignment(Qt::AlignCenter);

        vLayout->addLayout(row, 1);
        vLayout->addWidget(lbl, 0);
        return group;
    }

    QPushButton* MainWindow::createRibbonButton(const QString& iconSymbol,
        const QString& labelText,
        const QString& accentBg,
        const QString& borderCol,
        const QString& textCol) {
        auto* btn = new QPushButton(QString("%1\n%2").arg(iconSymbol, labelText), this);
        btn->setMinimumSize(78, 56);
        btn->setMaximumHeight(60);
        btn->setCursor(Qt::PointingHandCursor);
        btn->setProperty("ribbonAccentBg", accentBg);
        btn->setProperty("ribbonBorderCol", borderCol);
        btn->setProperty("ribbonTextCol", textCol);

        if (m_isDarkMode) {
            btn->setStyleSheet(QString(
                "QPushButton { background-color: %1; color: %3; border: 1px solid %2; "
                "border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }"
                "QPushButton:hover { background-color: #3e4451; border: 1px solid #61afef; color: #ffffff; }"
                "QPushButton:pressed { background-color: #181a1f; }"
            ).arg(accentBg, borderCol, textCol));
        }
        else {
            QString lightBg = (accentBg == "#282c34" || accentBg == "#1e2227") ? "#ffffff" : accentBg;
            QString lightText = (textCol == "#abb2bf" || textCol == "#e0e0e0") ? "#334155" : textCol;
            QString lightBorder = (borderCol == "#3a3f4b" || borderCol == "#4b5263") ? "#cbd5e1" : borderCol;

            btn->setStyleSheet(QString(
                "QPushButton { background-color: %1; color: %3; border: 1px solid %2; "
                "border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }"
                "QPushButton:hover { background-color: #e2e8f0; border: 1px solid #0284c7; color: #0f172a; }"
                "QPushButton:pressed { background-color: #cbd5e1; }"
            ).arg(lightBg, lightBorder, lightText));
        }
        return btn;
    }

    void MainWindow::setupToolbar() {
        auto* ribbonTabs = new QTabWidget(this);
        ribbonTabs->setObjectName("RibbonBar");
        ribbonTabs->setFixedHeight(126);

        ribbonTabs->setContextMenuPolicy(Qt::CustomContextMenu);
        connect(ribbonTabs, &QTabWidget::customContextMenuRequested,
            this, &MainWindow::onRibbonContextMenuRequested);

        ribbonTabs->setStyleSheet(
            "QTabWidget#RibbonBar::pane { background-color: #21252b; border-top: 1px solid #3a3f4b; border-bottom: 2px solid #181a1f; }"
            "QTabWidget#RibbonBar QTabBar::tab { background-color: #181a1f; color: #abb2bf; padding: 6px 20px; font-size: 12px; font-weight: bold; border: 1px solid #2c313a; border-bottom: none; border-top-left-radius: 4px; border-top-right-radius: 4px; margin-right: 3px; margin-top: 2px; }"
            "QTabWidget#RibbonBar QTabBar::tab:hover { background-color: #2c313a; color: #ffffff; }"
            "QTabWidget#RibbonBar QTabBar::tab:selected { background-color: #21252b; color: #61afef; border-top: 2px solid #61afef; }"
            "QFrame#RibbonGroup { border-right: 1px solid #3a3f4b; background: transparent; }"
            "QLabel#RibbonGroupTitle { color: #7f848e; font-size: 9px; font-weight: bold; letter-spacing: 1px; }"
            "QComboBox { background-color: #181a1f; color: #ffffff; border: 1px solid #4b5263; border-radius: 3px; padding: 4px 8px; font-weight: bold; min-width: 145px; }"
            "QComboBox QAbstractItemView { background-color: #181a1f; color: #ffffff; selection-background-color: #2d5a88; }"
        );
        setupFileMenuAndQuickAccess(ribbonTabs);
        setMenuWidget(ribbonTabs);
        loadRibbonCustomization();

    }

    QWidget* MainWindow::createCommandWidgetForId(const QString& cmdId) {
        auto makeStackedControl = [this](const QString& labelText, QWidget* control) -> QWidget* {
            auto* box = new QWidget(this);
            auto* v = new QVBoxLayout(box);
            v->setContentsMargins(2, 2, 2, 2);
            v->setSpacing(4);
            auto* lbl = new QLabel(labelText, box);
            lbl->setStyleSheet(m_isDarkMode
                ? "color: #abb2bf; font-size: 10px; font-weight: bold;"
                : "color: #475569; font-size: 10px; font-weight: bold;");
            v->addWidget(lbl);
            v->addWidget(control);
            v->addStretch(1);
            return box;
            };

        // --- System & Hardware ---
        if (cmdId == "sys_settings") {
            auto* btn = createRibbonButton("⚙", "Settings...", "#282c34", "#61afef", "#61afef");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onOpenSettingsClicked);
            if (!m_settingsBtn) m_settingsBtn = btn;
            return btn;
        }
        if (cmdId == "sys_mcp_toggle") {
            // If opencmm_mcp.dll is not installed, return nullptr so the Ribbon omits it
            if (!m_mcpPlugin) {
                return nullptr;
            }
            const bool running = m_mcpPlugin->isRunning();
            auto* btn = createRibbonButton(
                "🤖",
                running ? QString("MCP :%1").arg(m_mcpPlugin->serverPort()) : "MCP: OFF",
                running ? "#1e4620" : "#282c34",
                running ? "#98c379" : "#e5c07b",
                running ? "#98c379" : "#e5c07b"
            );
            btn->setCheckable(true);
            btn->setChecked(running);
            btn->setToolTip(running
                ? QString("MCP Server active on 127.0.0.1:%1 — Click to disable external AI connection").arg(m_mcpPlugin->serverPort())
                : "MCP Server stopped — Click to start listening on 127.0.0.1:8765");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onToggleMcpServerClicked);
            if (!m_mcpStatusBtn) m_mcpStatusBtn = btn;
            return btn;
        }
        if (cmdId == "sys_about") {
            auto* btn = createRibbonButton("ℹ", "About", "#282c34", "#abb2bf", "#abb2bf");
            connect(btn, &QPushButton::clicked, this, [this]() {
                QMessageBox::about(
                    this,
                    "About OpenCMM",
                    "<h3>OpenCMM — Precision Coordinate Metrology Studio</h3>"
                    "<p><b>Copyright &copy; 2026 JLS Machine LLC</b></p>"
                    "<p>OpenCMM is free open-source software licensed under the "
                    "<b>GNU General Public License v3.0 (GPL-3.0-or-later)</b>.</p>"
                    "<p>Built with Qt 6 (LGPLv3), OpenCASCADE Technology (LGPLv2.1), "
                    "Eigen 3 (MPL-2.0), and Raspberry Pi Pico 2 MicroPython.</p>"
                    "<p>This program comes with ABSOLUTELY NO WARRANTY.</p>"
                );
                });
            return btn;
        }
        if (cmdId == "sys_customize") {
            auto* btn = createRibbonButton("🛠", "Customize...", "#282c34", "#e5c07b", "#e5c07b");
            btn->setToolTip("Customize Ribbon Tabs and Commands");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onCustomizeRibbonClicked);
            return btn;
        }
        if (cmdId == "probe_calibrate") {
            auto* btn = createRibbonButton("🔴", "Calibrate Tip", "#5a32a3", "#8957e5", "#ffffff");
            btn->setToolTip("Calibrate active probe on Master Ball or open Probe Library (Right-click)");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onCalibrateProbeClicked);
            return btn;
        }
        if (cmdId == "probe_library") {
            auto* btn = createRibbonButton("🔧", "Probe Library", "#1e3a8a", "#38bdf8", "#ffffff");
            btn->setToolTip("Open Stylus & Probe Library Manager to create, edit, and switch probes");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onManageProbeLibraryClicked);
            return btn;
        }

        // --- Machine DRO & Point Buffer ---
        if (cmdId == "dro_zero") {
            auto* btn = createRibbonButton("🎯", "Zero XYZ");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onZeroAxesClicked);
            return btn;
        }
        if (cmdId == "dro_units") {
            auto* btn = createRibbonButton("📏", "Units (mm/in)");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onUnitToggled);
            return btn;
        }
        if (cmdId == "buf_clear_points") {
            auto* btn = createRibbonButton("🗑", "Clear Points", "#5c2b29", "#e06c75", "#ffffff");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onClearPointsClicked);
            return btn;
        }

        // --- Offline Simulator & CAD Authoring ---
        if (cmdId == "sim_target_combo") {
            auto* combo = new QComboBox(this);
            combo->addItem("Master Ball Ø25.4mm", 0);
            combo->addItem("Bore #1 Ø20.0mm (50,30)", 1);
            combo->addItem("Bore #2 Ø12.0mm (100,30)", 2);
            combo->addItem("Top Datum Plane (Z=20)", 3);
            combo->addItem("Front X-Edge (Y=0)", 4);
            combo->addItem("Left Y-Edge (X=0)", 5);
            if (!m_simTargetCombo) {
                m_simTargetCombo = combo;
            }
            else {
                combo->setCurrentIndex(m_simTargetCombo->currentIndex());
                connect(combo, QOverload<int>::of(&QComboBox::currentIndexChanged), m_simTargetCombo, &QComboBox::setCurrentIndex);
                connect(m_simTargetCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), combo, &QComboBox::setCurrentIndex);
            }
            return makeStackedControl("Virtual Target:", combo);
        }
        if (cmdId == "sim_hit") {
            auto* btn = createRibbonButton("⚡", "Simulate Hit", "#d19a66", "#e5c07b", "#1e2227");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onSimulateHitClicked);
            return btn;
        }
        if (cmdId == "cad_auto_probe") {
            auto* btn = createRibbonButton("🎯", "Auto-Probe CAD", "#2b6cb0", "#61afef", "#ffffff");
            btn->setToolTip("Automatically sample and solve the currently selected 3D CAD face (or Ctrl+Left-Click on CAD to probe individual points)");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onAutoProbeCadFaceClicked);
            return btn;
        }
        if (cmdId == "prog_create_feature") {
            auto* btn = createRibbonButton("➕", "Create Feature", "#1e4620", "#98c379", "#ffffff");
            btn->setToolTip("Create a planned offline inspection feature (Cylinder, Plane, Circle, Sphere, Line) from CAD or print nominals");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onCreateOfflineFeatureClicked);
            return btn;
        }

        // --- DMIS 5.3 Program ---
        if (cmdId == "dmis_save") {
            auto* btn = createRibbonButton("💾", "Save DMIS", "#1e3a8a", "#60a5fa", "#ffffff");
            btn->setToolTip("Export solved features, CAD touch points, and 3-2-1 Datums to a DMIS 5.3 (.dmis) program");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onExportDmisProgramClicked);
            return btn;
        }
        if (cmdId == "dmis_load") {
            auto* btn = createRibbonButton("📂", "Load DMIS", "#1f7a8c", "#61afef", "#ffffff");
            btn->setToolTip("Load a DMIS 5.3 (.dmis) inspection program and display 3D target guide markers");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onLoadDmisProgramClicked);
            return btn;
        }
        if (cmdId == "dmis_run") {
            const bool running = (m_dmisPlaybackTimer && m_dmisPlaybackTimer->isActive());
            auto* btn = createRibbonButton(running ? "⏹" : "▶", running ? "Stop DMIS" : "Run DMIS", "#2f855a", "#98c379", "#ffffff");
            btn->setToolTip("Animate the Digital Twin CMM through all loaded DMIS target points offline");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onToggleAutoRunDmisClicked);
            if (!m_autoRunDmisBtnHome) m_autoRunDmisBtnHome = btn;
            else if (!m_autoRunDmisBtnCad) m_autoRunDmisBtnCad = btn;
            return btn;
        }
        if (cmdId == "dmis_preflight") {
            auto* btn = createRibbonButton("🔍", "Pre-Flight", "#2b4c7e", "#60a5fa", "#ffffff");
            btn->setToolTip("Run automated collision and clearance safety checks on all loaded DMIS inspection features");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onRunDmisPreFlightCheckClicked);
            return btn;
        }

        // --- Probe & Alignment ---
        if (cmdId == "probe_comp_combo") {
            auto* combo = new QComboBox(this);
            combo->addItem("External (-R)", static_cast<int>(ProbeCompMode::External));
            combo->addItem("Internal (+R)", static_cast<int>(ProbeCompMode::Internal));
            combo->addItem("Uncomp (0)", static_cast<int>(ProbeCompMode::Uncompensated));
            if (!m_compModeCombo) {
                m_compModeCombo = combo;
            }
            else {
                combo->setCurrentIndex(m_compModeCombo->currentIndex());
                connect(combo, QOverload<int>::of(&QComboBox::currentIndexChanged), m_compModeCombo, &QComboBox::setCurrentIndex);
                connect(m_compModeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), combo, &QComboBox::setCurrentIndex);
            }
            return makeStackedControl("Tip Compensation:", combo);
        }
        if (cmdId == "probe_calibrate") {
            auto* btn = createRibbonButton("🔴", "Calibrate Tip", "#5a32a3", "#8957e5", "#ffffff");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onCalibrateProbeClicked);
            return btn;
        }
        if (cmdId == "datum_set_a") {
            auto* btn = createRibbonButton("🅰", "Set Datum A", "#1e3a8a", "#60a5fa", "#ffffff");
            btn->setToolTip("Probe selected CAD face (or use highlighted feature) as Primary Datum A (Level +Z)");
            connect(btn, &QPushButton::clicked, this, [this]() { onAssignCadDatumClicked("A"); });
            return btn;
        }
        if (cmdId == "datum_set_b") {
            auto* btn = createRibbonButton("🅱", "Set Datum B", "#14532d", "#4ade80", "#ffffff");
            btn->setToolTip("Probe selected CAD face (or use highlighted feature) as Secondary Datum B (Rotate +X)");
            connect(btn, &QPushButton::clicked, this, [this]() { onAssignCadDatumClicked("B"); });
            return btn;
        }
        if (cmdId == "datum_set_c") {
            auto* btn = createRibbonButton("🅲", "Set Datum C", "#78350f", "#fbbf24", "#ffffff");
            btn->setToolTip("Probe selected CAD face (or use highlighted feature) as Tertiary Datum C (Origin 0,0,0)");
            connect(btn, &QPushButton::clicked, this, [this]() { onAssignCadDatumClicked("C"); });
            return btn;
        }
        if (cmdId == "pcs_align_321") {
            auto* btn = createRibbonButton("📐", "3-2-1 Align...", "#9b2c2c", "#e06c75", "#ffffff");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onRun321AlignmentClicked);
            return btn;
        }
        if (cmdId == "pcs_coord_toggle") {
            auto* btn = createRibbonButton("🌐", m_isPartAligned ? "PCS (Aligned)" : "Coord: MCS", "#3a3f4b", "#e5c07b", "#e5c07b");
            btn->setCheckable(true);
            btn->setChecked(m_isPartAligned);
            connect(btn, &QPushButton::clicked, this, [this, btn](bool checked) {
                if (!m_isPartAligned && checked) {
                    QMessageBox::warning(this, "No Alignment Active", "Please run a 3-2-1 alignment first.");
                    btn->setChecked(false);
                    return;
                }
                if (checked) {
                    btn->setText("🌐\nPCS (Aligned)");
                    btn->setStyleSheet("QPushButton { background-color: #1e4620; color: #98c379; border: 1px solid #98c379; border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }");
                }
                else {
                    btn->setText("🌐\nCoord: MCS");
                    btn->setStyleSheet("QPushButton { background-color: #3a3f4b; color: #e5c07b; border: 1px solid #e5c07b; border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }");
                }
                updateDroDisplay();
                });
            if (!m_alignStatusBtn) m_alignStatusBtn = btn;
            return btn;
        }

        // --- Measure ---
        if (cmdId == "meas_workplane") {
            auto* combo = new QComboBox(this);
            combo->addItem("XY (+Z)", static_cast<int>(StandardWorkplane::XY_PlusZ));
            combo->addItem("YZ (+X)", static_cast<int>(StandardWorkplane::YZ_PlusX));
            combo->addItem("ZX (+Y)", static_cast<int>(StandardWorkplane::ZX_PlusY));
            combo->addItem("Last Fitted Plane", static_cast<int>(StandardWorkplane::CustomPlane));
            if (!m_workplaneCombo) {
                m_workplaneCombo = combo;
            }
            else {
                combo->setCurrentIndex(m_workplaneCombo->currentIndex());
                connect(combo, QOverload<int>::of(&QComboBox::currentIndexChanged), m_workplaneCombo, &QComboBox::setCurrentIndex);
                connect(m_workplaneCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), combo, &QComboBox::setCurrentIndex);
            }
            return makeStackedControl("2D Workplane:", combo);
        }
        if (cmdId == "meas_style") {
            auto* combo = new QComboBox(this);
            combo->addItem("Fully Rendered (Shaded)", 0);
            combo->addItem("Wireframe", 1);
            connect(combo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int index) {
                if (m_viewport) {
                    m_viewport->setFittedFeaturesWireframe(index == 1);
                }
                });
            if (!m_featureRenderCombo) m_featureRenderCombo = combo;
            return makeStackedControl("Feature Style:", combo);
        }
        if (cmdId == "meas_fit_plane") {
            auto* btn = createRibbonButton("▱", "Fit Plane");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onFitPlaneClicked);
            return btn;
        }
        if (cmdId == "meas_fit_sphere") {
            auto* btn = createRibbonButton("🌐", "Fit Sphere");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onFitSphereClicked);
            return btn;
        }
        if (cmdId == "meas_fit_cylinder") {
            auto* btn = createRibbonButton("⌭", "Fit Cylinder", "#2b6cb0", "#61afef", "#ffffff");
            btn->setToolTip("Solve a 3D Cylinder (axis, diameter, and cylindricity) from 5+ multi-depth points");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onFitCylinderClicked);
            return btn;
        }
        if (cmdId == "meas_fit_circle") {
            auto* btn = createRibbonButton("⭕", "Fit 2D Circle", "#2b6cb0", "#61afef", "#ffffff");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onFitCircleClicked);
            return btn;
        }
        if (cmdId == "meas_fit_line") {
            auto* btn = createRibbonButton("╱", "Fit 2D Line", "#2b6cb0", "#61afef", "#ffffff");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onFitLineClicked);
            return btn;
        }
        if (cmdId == "meas_fit_slot") {
            auto* btn = createRibbonButton("💊", "Fit 2D Slot", "#2b6cb0", "#61afef", "#ffffff");
            btn->setToolTip("Solve a 2D machined obround slot (width, total length, center, orientation) from 5+ hits");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onFitSlotClicked);
            return btn;
        }
        if (cmdId == "meas_relation") {
            auto* btn = createRibbonButton("↔", "Distance / ∠", "#2f855a", "#98c379", "#ffffff");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onMeasureRelationClicked);
            return btn;
        }

        // --- CAD & Deviation ---
        if (cmdId == "cad_load_step") {
            auto* btn = createRibbonButton("📦", "Load STEP", "#2d5a88", "#61afef", "#ffffff");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onLoadStepClicked);
            return btn;
        }
        if (cmdId == "cad_orient") {
            auto* btn = createRibbonButton("🧭", "Orient CAD...", "#3b6998", "#61afef", "#ffffff");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onTransformCadClicked);
            return btn;
        }
        if (cmdId == "cad_surface_dev") {
            auto* btn = createRibbonButton("🌡", "Surface Dev", "#0d9488", "#4fd1c5", "#ffffff");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onEvaluateCadDeviationClicked);
            return btn;
        }
        if (cmdId == "cad_reverse_eng") {
            auto* btn = createRibbonButton("🧊", "Reverse Eng", "#14532d", "#4ade80", "#ffffff");
            btn->setToolTip("Reconstruct a 3D STEP solid or 2D DXF sketch from probed features (Ctrl+R)");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onReverseEngineerPartClicked);
            return btn;
        }

        // --- Reporting ---
        if (cmdId == "rep_edit_tol") {
            auto* btn = createRibbonButton("±", "Edit Tol...", "#2d3748", "#e5c07b", "#e5c07b");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onEditToleranceClicked);
            return btn;
        }
        if (cmdId == "rep_clear_all") {
            auto* btn = createRibbonButton("🧹", "Clear All", "#5c2b29", "#e06c75", "#ffffff");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onClearAllFeaturesClicked);
            return btn;
        }
        if (cmdId == "rep_export_report") {
            auto* btn = createRibbonButton("📄", "Export Report", "#1f7a8c", "#61afef", "#ffffff");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onExportReportClicked);
            return btn;
        }
        if (cmdId == "proj_save") {
            auto* btn = createRibbonButton("💾", "Save Project", "#1e3a8a", "#38bdf8", "#ffffff");
            btn->setToolTip("Save complete OpenCMM workspace (.ocmm) (Ctrl+Shift+S)");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onSaveProjectClicked);
            return btn;
        }
        if (cmdId == "proj_open") {
            auto* btn = createRibbonButton("📂", "Open Project", "#1f7a8c", "#facc15", "#ffffff");
            btn->setToolTip("Open a saved OpenCMM workspace (.ocmm) (Ctrl+O)");
            connect(btn, &QPushButton::clicked, this, &MainWindow::onOpenProjectClicked);
            return btn;
        }

        return nullptr;
    }


    void MainWindow::onThemeToggled(bool dark) {
        m_isDarkMode = dark;

        if (qApp) {
            qApp->setStyleSheet(dark
                ? "QToolTip { background-color: #1e293b; color: #f8fafc; border: 1px solid #61afef; border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }"
                : "QToolTip { background-color: #ffffff; color: #0f172a; border: 1px solid #0284c7; border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }");
        }

        if (dark) {
            setStyleSheet(
                "QMainWindow, QDialog { background-color: #1e2227; color: #e2e8f0; }"
                "QDialog QLabel, QDialog QCheckBox { color: #e2e8f0; }"
                "QDockWidget { color: #ffffff; font-weight: bold; }"
                "QDockWidget::title { background: #282c34; padding: 6px; border: 1px solid #3a3f4b; }"
                "QGroupBox { border: 1px solid #3a3f4b; border-radius: 4px; margin-top: 10px; padding-top: 12px; color: #abb2bf; font-weight: bold; }"
                "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }"
                "QDialog QGroupBox { background-color: #181a1f; border: 1px solid #3a3f4b; border-radius: 4px; margin-top: 10px; padding-top: 12px; color: #61afef; font-weight: bold; }"
                "QDialog QTreeWidget, QDialog QListWidget { background-color: #181a1f; color: #e2e8f0; border: 1px solid #3a3f4b; border-radius: 4px; }"
                "QDialog QTreeWidget::item:hover, QDialog QListWidget::item:hover { background-color: #282c34; }"
                "QDialog QTreeWidget::item:selected, QDialog QListWidget::item:selected { background-color: #2d5a88; color: #ffffff; }"
                "QDialog QHeaderView::section { background-color: #282c34; color: #abb2bf; padding: 4px 6px; border: 1px solid #3a3f4b; font-weight: bold; }"
                "QDialog QLineEdit, QDialog QSpinBox, QDialog QDoubleSpinBox, QDialog QComboBox, QDialog QKeySequenceEdit { "
                "  background-color: #0d0f12; color: #ffffff; border: 1px solid #3a3f4b; border-radius: 3px; padding: 4px 6px; font-weight: bold; }"
                "QDialog QComboBox QAbstractItemView { background-color: #181a1f; color: #ffffff; selection-background-color: #2d5a88; }"
                "QDialog QLineEdit:focus, QDialog QSpinBox:focus, QDialog QDoubleSpinBox:focus, QDialog QComboBox:focus { border: 1px solid #61afef; }"
                "QDialog QPushButton { background-color: #282c34; color: #e2e8f0; border: 1px solid #3a3f4b; border-radius: 4px; padding: 5px 12px; font-weight: bold; }"
                "QDialog QPushButton:hover { background-color: #3e4451; border: 1px solid #61afef; color: #ffffff; }"
                "QDialog QPushButton:pressed { background-color: #181a1f; }"
            );

            if (m_droContainer) m_droContainer->setStyleSheet("background-color: #181a1f;");
            if (m_treeContainer) m_treeContainer->setStyleSheet("background-color: #181a1f;");
            if (m_collisionContainer) m_collisionContainer->setStyleSheet("background-color: #181a1f;");

            if (m_droX) m_droX->setStyleSheet("color: #ffffff; background-color: #0d0f12; border: 1px solid #2c313a; border-radius: 4px; padding: 6px 12px; font-size: 28px; font-weight: bold; font-family: 'Consolas', monospace; min-width: 190px;");
            if (m_droY) m_droY->setStyleSheet("color: #ffffff; background-color: #0d0f12; border: 1px solid #2c313a; border-radius: 4px; padding: 6px 12px; font-size: 28px; font-weight: bold; font-family: 'Consolas', monospace; min-width: 190px;");
            if (m_droZ) m_droZ->setStyleSheet("color: #ffffff; background-color: #0d0f12; border: 1px solid #2c313a; border-radius: 4px; padding: 6px 12px; font-size: 28px; font-weight: bold; font-family: 'Consolas', monospace; min-width: 190px;");

            if (auto* ribbon = findChild<QTabWidget*>("RibbonBar")) {
                ribbon->setStyleSheet(
                    "QTabWidget#RibbonBar::pane { background-color: #21252b; border-top: 1px solid #3a3f4b; border-bottom: 2px solid #181a1f; }"
                    "QTabWidget#RibbonBar QTabBar::tab { background-color: #181a1f; color: #abb2bf; padding: 6px 20px; font-size: 12px; font-weight: bold; border: 1px solid #2c313a; border-bottom: none; border-top-left-radius: 4px; border-top-right-radius: 4px; margin-right: 3px; margin-top: 2px; }"
                    "QTabWidget#RibbonBar QTabBar::tab:hover { background-color: #2c313a; color: #ffffff; }"
                    "QTabWidget#RibbonBar QTabBar::tab:selected { background-color: #21252b; color: #61afef; border-top: 2px solid #61afef; }"
                    "QFrame#RibbonGroup { border-right: 1px solid #3a3f4b; background: transparent; }"
                    "QLabel#RibbonGroupTitle { color: #7f848e; font-size: 9px; font-weight: bold; letter-spacing: 1px; }"
                    "QComboBox { background-color: #181a1f; color: #ffffff; border: 1px solid #4b5263; border-radius: 3px; padding: 4px 8px; font-weight: bold; min-width: 145px; }"
                    "QComboBox QAbstractItemView { background-color: #181a1f; color: #ffffff; selection-background-color: #2d5a88; }"
                );
            }

            if (m_featureTree) {
                m_featureTree->setStyleSheet(
                    "QTreeWidget { background-color: #181a1f; color: #e0e0e0; border: 1px solid #3a3f4b; }"
                    "QHeaderView::section { background-color: #282c34; color: #abb2bf; padding: 4px; border: 1px solid #3a3f4b; }"
                );
            }

            for (auto* btn : findChildren<QPushButton*>()) {
                if (btn && btn->parent() && btn->parent()->objectName() == "RibbonGroup") {
                    const QString accentBg = btn->property("ribbonAccentBg").isValid() ? btn->property("ribbonAccentBg").toString() : QString("#282c34");
                    const QString borderCol = btn->property("ribbonBorderCol").isValid() ? btn->property("ribbonBorderCol").toString() : QString("#3a3f4b");
                    const QString textCol = btn->property("ribbonTextCol").isValid() ? btn->property("ribbonTextCol").toString() : QString("#abb2bf");
                    btn->setStyleSheet(QString(
                        "QPushButton { background-color: %1; color: %3; border: 1px solid %2; "
                        "border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }"
                        "QPushButton:hover { background-color: #3e4451; border: 1px solid #61afef; color: #ffffff; }"
                        "QPushButton:pressed { background-color: #181a1f; }"
                    ).arg(accentBg, borderCol, textCol));
                }
            }

            if (m_viewport) {
                m_viewport->setBackgroundColor(true);
                m_viewport->setTheme(true);
            }

            updateProbeStatusDisplay();
            updateMcpButtonStyle();
            statusBar()->setStyleSheet("background-color: #007acc; color: white; font-weight: bold;");
            statusBar()->showMessage("Switched to Dark Metrology Theme.");
        }
        else {
            setStyleSheet(
                "QMainWindow, QDialog { background-color: #f1f5f9; color: #1e293b; }"
                "QDialog QLabel, QDialog QCheckBox { color: #1e293b; }"
                "QDockWidget { color: #1e293b; font-weight: bold; }"
                "QDockWidget::title { background: #cbd5e1; padding: 6px; border: 1px solid #94a3b8; }"
                "QGroupBox { border: 1px solid #cbd5e1; border-radius: 4px; margin-top: 10px; padding-top: 12px; color: #334155; font-weight: bold; }"
                "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }"
                "QDialog QGroupBox { background-color: #ffffff; border: 1px solid #cbd5e1; border-radius: 4px; margin-top: 10px; padding-top: 12px; color: #0284c7; font-weight: bold; }"
                "QDialog QTreeWidget, QDialog QListWidget { background-color: #ffffff; color: #1e293b; border: 1px solid #cbd5e1; border-radius: 4px; }"
                "QDialog QTreeWidget::item:selected, QDialog QListWidget::item:selected { background-color: #0284c7; color: #ffffff; }"
                "QDialog QHeaderView::section { background-color: #e2e8f0; color: #334155; padding: 4px 6px; border: 1px solid #cbd5e1; font-weight: bold; }"
                "QDialog QLineEdit, QDialog QSpinBox, QDialog QDoubleSpinBox, QDialog QComboBox, QDialog QKeySequenceEdit { "
                "  background-color: #ffffff; color: #0f172a; border: 1px solid #94a3b8; border-radius: 3px; padding: 4px 6px; font-weight: bold; }"
                "QDialog QComboBox QAbstractItemView { background-color: #ffffff; color: #0f172a; selection-background-color: #bae6fd; }"
                "QDialog QLineEdit:focus, QDialog QSpinBox:focus, QDialog QDoubleSpinBox:focus, QDialog QComboBox:focus { border: 1px solid #0284c7; }"
                "QDialog QPushButton { background-color: #ffffff; color: #334155; border: 1px solid #cbd5e1; border-radius: 4px; padding: 5px 12px; font-weight: bold; }"
                "QDialog QPushButton:hover { background-color: #e2e8f0; border: 1px solid #0284c7; color: #0f172a; }"
                "QDialog QPushButton:pressed { background-color: #cbd5e1; }"
            );

            if (m_droContainer) m_droContainer->setStyleSheet("background-color: #f8fafc;");
            if (m_treeContainer) m_treeContainer->setStyleSheet("background-color: #f8fafc;");
            if (m_collisionContainer) m_collisionContainer->setStyleSheet("background-color: #f8fafc;");

            if (m_droX) m_droX->setStyleSheet("color: #0f172a; background-color: #ffffff; border: 1px solid #94a3b8; border-radius: 4px; padding: 6px 12px; font-size: 28px; font-weight: bold; font-family: 'Consolas', monospace; min-width: 190px;");
            if (m_droY) m_droY->setStyleSheet("color: #0f172a; background-color: #ffffff; border: 1px solid #94a3b8; border-radius: 4px; padding: 6px 12px; font-size: 28px; font-weight: bold; font-family: 'Consolas', monospace; min-width: 190px;");
            if (m_droZ) m_droZ->setStyleSheet("color: #0f172a; background-color: #ffffff; border: 1px solid #94a3b8; border-radius: 4px; padding: 6px 12px; font-size: 28px; font-weight: bold; font-family: 'Consolas', monospace; min-width: 190px;");

            if (auto* ribbon = findChild<QTabWidget*>("RibbonBar")) {
                ribbon->setStyleSheet(
                    "QTabWidget#RibbonBar::pane { background-color: #ffffff; border-top: 1px solid #cbd5e1; border-bottom: 2px solid #94a3b8; }"
                    "QTabWidget#RibbonBar QTabBar::tab { background-color: #e2e8f0; color: #475569; padding: 6px 20px; font-size: 12px; font-weight: bold; border: 1px solid #cbd5e1; border-bottom: none; border-top-left-radius: 4px; border-top-right-radius: 4px; margin-right: 3px; margin-top: 2px; }"
                    "QTabWidget#RibbonBar QTabBar::tab:hover { background-color: #cbd5e1; color: #0f172a; }"
                    "QTabWidget#RibbonBar QTabBar::tab:selected { background-color: #ffffff; color: #0284c7; border-top: 2px solid #0284c7; }"
                    "QFrame#RibbonGroup { border-right: 1px solid #cbd5e1; background: transparent; }"
                    "QLabel#RibbonGroupTitle { color: #64748b; font-size: 9px; font-weight: bold; letter-spacing: 1px; }"
                    "QComboBox { background-color: #ffffff; color: #0f172a; border: 1px solid #94a3b8; border-radius: 3px; padding: 4px 8px; font-weight: bold; min-width: 145px; }"
                    "QComboBox QAbstractItemView { background-color: #ffffff; color: #0f172a; selection-background-color: #bae6fd; }"
                );
            }

            if (m_featureTree) {
                m_featureTree->setStyleSheet(
                    "QTreeWidget { background-color: #ffffff; color: #1e293b; border: 1px solid #cbd5e1; }"
                    "QHeaderView::section { background-color: #e2e8f0; color: #334155; padding: 4px; border: 1px solid #cbd5e1; }"
                );
            }

            for (auto* btn : findChildren<QPushButton*>()) {
                if (btn && btn->parent() && btn->parent()->objectName() == "RibbonGroup") {
                    const QString accentBg = btn->property("ribbonAccentBg").isValid() ? btn->property("ribbonAccentBg").toString() : QString("#282c34");
                    const QString borderCol = btn->property("ribbonBorderCol").isValid() ? btn->property("ribbonBorderCol").toString() : QString("#3a3f4b");
                    const QString textCol = btn->property("ribbonTextCol").isValid() ? btn->property("ribbonTextCol").toString() : QString("#abb2bf");
                    const QString lightBg = (accentBg == "#282c34" || accentBg == "#1e2227") ? QString("#ffffff") : accentBg;
                    const QString lightText = (textCol == "#abb2bf" || textCol == "#e0e0e0") ? QString("#334155") : textCol;
                    const QString lightBorder = (borderCol == "#3a3f4b" || borderCol == "#4b5263") ? QString("#cbd5e1") : borderCol;
                    btn->setStyleSheet(QString(
                        "QPushButton { background-color: %1; color: %3; border: 1px solid %2; "
                        "border-radius: 4px; padding: 4px 8px; font-size: 11px; font-weight: bold; }"
                        "QPushButton:hover { background-color: #e2e8f0; border: 1px solid #0284c7; color: #0f172a; }"
                        "QPushButton:pressed { background-color: #cbd5e1; }"
                    ).arg(lightBg, lightBorder, lightText));
                }
            }

            if (m_viewport) {
                m_viewport->setBackgroundColor(false);
                m_viewport->setTheme(false);
            }

            updateProbeStatusDisplay();
            updateMcpButtonStyle();
            statusBar()->setStyleSheet("background-color: #0284c7; color: white; font-weight: bold;");
            statusBar()->showMessage("Switched to Light Inspection Theme.");
        }
    }

    void MainWindow::onRibbonContextMenuRequested(const QPoint& pos) {
        auto* ribbonTabs = findChild<QTabWidget*>("RibbonBar");
        if (!ribbonTabs) return;

        QMenu contextMenu(this);

        // --- Windows Submenu with Checkmarks ---
        QMenu* windowsMenu = contextMenu.addMenu("🪟 Windows");
        QDockWidget* docks[3] = { m_droDock, m_treeDock, m_collisionDock };

        for (QDockWidget* dock : docks) {
            if (!dock) continue;
            QAction* winAct = windowsMenu->addAction(dock->windowTitle());
            winAct->setCheckable(true);
            winAct->setChecked(dock->isVisible());
            connect(winAct, &QAction::triggered, this, [this, dock](bool checked) {
                if (checked) {
                    dock->show();
                    dock->raise();
                }
                else {
                    dock->hide();
                }
                syncAutoHideTabForDock(dock);
                });
        }

        windowsMenu->addSeparator();
        QAction* showAllWinAct = windowsMenu->addAction("📌 Show && Pin All Windows");
        connect(showAllWinAct, &QAction::triggered, this, [this]() {
            if (m_droDock) setDockPinned(m_droDock, true);
            if (m_treeDock) setDockPinned(m_treeDock, true);
            if (m_collisionDock) setDockPinned(m_collisionDock, true);
            });

        contextMenu.addSeparator();
        QAction* customizeQatAction = contextMenu.addAction("⚡ Customize Quick Access Toolbar...");
        QAction* customizeAction = contextMenu.addAction("🛠 Customize Ribbon Tabs & Commands...");
        QAction* addTabAction = contextMenu.addAction("➕ Add New Custom Tab...");
        QAction* shortcutsAction = contextMenu.addAction("⌨ Configure Keyboard Shortcuts..."); // <--- Add this line
        contextMenu.addSeparator();
        QAction* resetAction = contextMenu.addAction("↺ Reset Ribbon to Factory Defaults");

        QAction* selectedAction = contextMenu.exec(ribbonTabs->mapToGlobal(pos));
        if (!selectedAction) return;

        if (selectedAction == customizeQatAction) {
            onCustomizeQuickAccessClicked();
        }
        else if (selectedAction == customizeAction) {
            onCustomizeRibbonClicked();
        }
        else if (selectedAction == addTabAction) {
            bool ok = false;
            QString tabName = QInputDialog::getText(
                this,
                "New Custom Ribbon Tab",
                "Enter a name for the new Ribbon Tab:",
                QLineEdit::Normal,
                "Shop Floor",
                &ok
            ).trimmed();
            if (ok && !tabName.isEmpty()) {
                auto layout = RibbonCustomizeDialog::loadSavedLayout();
                RibbonTabConfig customTab;
                customTab.name = tabName;
                customTab.visible = true;
                customTab.isCustom = true;
                customTab.commandIds = { "dro_zero", "cad_auto_probe", "prog_create_feature", "dmis_run", "rep_export_report" };
                layout.push_back(customTab);
                RibbonCustomizeDialog::saveLayout(layout);
                loadRibbonCustomization();
                ribbonTabs->setCurrentIndex(ribbonTabs->count() - 1);
                statusBar()->showMessage(QString("Created custom Ribbon tab '%1' — right-click the ribbon to customize its commands.").arg(tabName));
            }
        }
    
        else if (selectedAction == shortcutsAction) {
            onConfigureShortcutsClicked(); // <--- Handle selection
        }
        else if (selectedAction == resetAction) {
            const auto resp = QMessageBox::question(
                this,
                "Reset Ribbon to Defaults",
                "Restore all default Ribbon tabs and command ordering?",
                QMessageBox::Yes | QMessageBox::No,
                QMessageBox::No
            );
            if (resp == QMessageBox::Yes) {
                RibbonCustomizeDialog::saveLayout(RibbonCustomizeDialog::defaultRibbonLayout());
                loadRibbonCustomization();
                statusBar()->showMessage("Restored Ribbon tabs and commands to factory defaults.");
            }
        }
    }

    void MainWindow::onCustomizeRibbonClicked() {
        RibbonCustomizeDialog dlg(m_isDarkMode, this);
        if (dlg.exec() != QDialog::Accepted) return;

        loadRibbonCustomization();
        statusBar()->showMessage("Ribbon tabs and command order updated.");
    }

    void MainWindow::loadRibbonCustomization() {
        auto* ribbonTabs = findChild<QTabWidget*>("RibbonBar");
        if (!ribbonTabs) return;

        const int savedSimIdx = m_simTargetCombo ? m_simTargetCombo->currentIndex() : 0;
        const int savedCompIdx = m_compModeCombo ? m_compModeCombo->currentIndex() : 0;
        const int savedWpIdx = m_workplaneCombo ? m_workplaneCombo->currentIndex() : 0;
        const int savedStyleIdx = m_featureRenderCombo ? m_featureRenderCombo->currentIndex() : 0;
        const QString prevTabTitle = (ribbonTabs->currentIndex() >= 0)
            ? ribbonTabs->tabText(ribbonTabs->currentIndex())
            : QString();

        m_settingsBtn = nullptr;
        m_mcpStatusBtn = nullptr;
        m_simTargetCombo = nullptr;
        m_compModeCombo = nullptr;
        m_workplaneCombo = nullptr;
        m_featureRenderCombo = nullptr;
        m_alignStatusBtn = nullptr;
        m_autoRunDmisBtnHome = nullptr;
        m_autoRunDmisBtnCad = nullptr;

        while (ribbonTabs->count() > 0) {
            QWidget* page = ribbonTabs->widget(0);
            ribbonTabs->removeTab(0);
            delete page;
        }

        const std::vector<RibbonTabConfig> layout = RibbonCustomizeDialog::loadSavedLayout();
        int restoreTabIdx = -1;

        for (size_t tIdx = 0; tIdx < layout.size(); ++tIdx) {
            const auto& tabCfg = layout[tIdx];

            auto* page = new QWidget(this);
            auto* pageLayout = new QHBoxLayout(page);
            pageLayout->setContentsMargins(6, 2, 6, 2);
            pageLayout->setSpacing(2);

            QString currentGroupTitle;
            QList<QWidget*> currentGroupWidgets;

            auto flushGroup = [&]() {
                if (!currentGroupWidgets.isEmpty()) {
                    pageLayout->addWidget(createRibbonGroup(currentGroupTitle, currentGroupWidgets));
                    currentGroupWidgets.clear();
                }
                };

            for (const QString& cmdId : tabCfg.commandIds) {
                const RibbonCommandMeta* meta = RibbonCustomizeDialog::findCommandMeta(cmdId);
                if (!meta) continue;

                QWidget* w = createCommandWidgetForId(cmdId);
                if (!w) continue;

                if (!currentGroupWidgets.isEmpty() && currentGroupTitle != meta->groupTitle) {
                    flushGroup();
                }
                currentGroupTitle = meta->groupTitle;
                currentGroupWidgets.append(w);
            }
            flushGroup();

            pageLayout->addStretch(1);
            const int addedIdx = ribbonTabs->addTab(page, tabCfg.name);
            ribbonTabs->setTabVisible(addedIdx, tabCfg.visible);

            if (!prevTabTitle.isEmpty() && tabCfg.name == prevTabTitle && tabCfg.visible) {
                restoreTabIdx = addedIdx;
            }
        }

        if (m_simTargetCombo && savedSimIdx >= 0 && savedSimIdx < m_simTargetCombo->count()) {
            m_simTargetCombo->setCurrentIndex(savedSimIdx);
        }
        if (m_compModeCombo && savedCompIdx >= 0 && savedCompIdx < m_compModeCombo->count()) {
            m_compModeCombo->setCurrentIndex(savedCompIdx);
        }
        if (m_workplaneCombo && savedWpIdx >= 0 && savedWpIdx < m_workplaneCombo->count()) {
            m_workplaneCombo->setCurrentIndex(savedWpIdx);
        }
        if (m_featureRenderCombo && savedStyleIdx >= 0 && savedStyleIdx < m_featureRenderCombo->count()) {
            m_featureRenderCombo->setCurrentIndex(savedStyleIdx);
        }

        if (restoreTabIdx >= 0) {
            ribbonTabs->setCurrentIndex(restoreTabIdx);
        }
        else {
            for (int i = 0; i < ribbonTabs->count(); ++i) {
                if (ribbonTabs->isTabVisible(i)) {
                    ribbonTabs->setCurrentIndex(i);
                    break;
                }
            }
        }
    }
    void MainWindow::resetWindowLayout() {
        // 1. Clear all saved window geometry and dock pin states from QSettings
        QSettings settings("JLS Machine", "OpenCMM");
        settings.remove("geometry");
        settings.remove("windowState");
        settings.remove("maximized");
        settings.remove("pinned_LiveDroDock");
        settings.remove("pinned_FeatureTreeDock");
        settings.remove("pinned_CollisionLogDock");
        settings.sync();

        // 2. Reset window geometry to default startup dimensions
        showNormal();
        resize(1280, 800);

        // 3. Forcefully reset in-memory dock states and positions
        if (m_droDock) {
            m_droDock->setFloating(false);
            removeDockWidget(m_droDock);
            addDockWidget(Qt::LeftDockWidgetArea, m_droDock);
            setDockPinned(m_droDock, true);
            m_droDock->show();
        }

        if (m_treeDock) {
            m_treeDock->setFloating(false);
            removeDockWidget(m_treeDock);
            addDockWidget(Qt::LeftDockWidgetArea, m_treeDock);
            setDockPinned(m_treeDock, true);
            m_treeDock->show();
        }

        if (m_collisionDock) {
            m_collisionDock->setFloating(false);
            removeDockWidget(m_collisionDock);
            addDockWidget(Qt::BottomDockWidgetArea, m_collisionDock);
            setDockPinned(m_collisionDock, false); // Unpinned / auto-hidden bottom tab
            m_collisionDock->hide();
        }

        // 4. Update edge tabs, toolbars, and trigger an immediate layout pass
        syncAutoHideTabForDock(m_collisionDock);
        centralWidget()->updateGeometry();
        update();

        statusBar()->showMessage("Window layout and docks successfully restored to factory defaults.");
    }
    namespace {
        struct ShortcutDef {
            const char* id;
            const char* label;
            const char* defaultSeq;
        };

        constexpr ShortcutDef kShortcutCatalog[] = {
            { "sc_zero_axes",        "Zero Axes (DRO)",                "Ctrl+0" },
            { "sc_toggle_units",     "Toggle Units (mm / in)",         "Ctrl+U" },
            { "sc_sim_hit",          "Simulate Probe Hit",             "Space" },
            { "sc_auto_probe_cad",   "Auto-Probe Selected CAD Face",   "Ctrl+Shift+P" },
            { "sc_create_feature",   "Create Offline Feature",         "Ctrl+N" },
            { "sc_run_dmis",         "Run / Stop DMIS Playback",       "F5" },
            { "sc_guided_probe",     "Start Manual Guided Probing",    "F6" },
            { "sc_undo_hit",         "Undo Last Probe Hit",            "Ctrl+Z" },
            { "sc_fit_plane",        "Fit 3D Plane",                   "Ctrl+P" },
            { "sc_fit_sphere",       "Fit 3D Sphere",                  "Ctrl+S" },
            { "sc_fit_circle",       "Fit 2D Circle",                  "Ctrl+C" },
            { "sc_fit_line",         "Fit 2D Line",                    "Ctrl+L" },
            { "sc_fit_cylinder",     "Fit 3D Cylinder",                "Ctrl+Y" },
            { "sc_gdt_callout",      "Evaluate GD&T Callout",          "Ctrl+G" },
            { "sc_reverse_eng",      "Reverse Engineering Studio",     "Ctrl+R" },
            { "sc_clear_points",     "Clear Active Point Buffer",      "Escape" },
            { "sc_toggle_collision", "Toggle Collision & Clearance Log","Ctrl+Shift+L" },
            { "sc_new_project",      "New Workspace Project",          "Ctrl+Shift+N" },
            { "sc_open_project",     "Open Project (.ocmm)",           "Ctrl+O" },
            { "sc_save_project",     "Save Project (.ocmm)",           "Ctrl+Shift+S" },
            { "sc_open_settings",    "Open Settings",                  "Ctrl+," }
        };
    }

    void MainWindow::applyKeyboardShortcuts() {
        for (QShortcut* sc : m_appShortcuts) {
            delete sc;
        }
        m_appShortcuts.clear();

        QSettings settings("JLS Machine", "OpenCMM");
        settings.beginGroup("Shortcuts");

        auto bindAction = [&](const char* id, const char* defaultSeq, auto slotFunc) {
            const QString seqStr = settings.value(id, QString::fromLatin1(defaultSeq)).toString().trimmed();
            if (seqStr.isEmpty()) return;

            auto* sc = new QShortcut(QKeySequence(seqStr), this);
            sc->setContext(Qt::WindowShortcut);
            connect(sc, &QShortcut::activated, this, slotFunc);
            m_appShortcuts.push_back(sc);
            };

        bindAction("sc_zero_axes", "Ctrl+0", &MainWindow::onZeroAxesClicked);
        bindAction("sc_toggle_units", "Ctrl+U", &MainWindow::onUnitToggled);
        bindAction("sc_sim_hit", "Space", &MainWindow::onSimulateHitClicked);
        bindAction("sc_auto_probe_cad", "Ctrl+Shift+P", &MainWindow::onAutoProbeCadFaceClicked);
        bindAction("sc_create_feature", "Ctrl+N", &MainWindow::onCreateOfflineFeatureClicked);
        bindAction("sc_run_dmis", "F5", &MainWindow::onToggleAutoRunDmisClicked);
        bindAction("sc_fit_plane", "Ctrl+P", &MainWindow::onFitPlaneClicked);
        bindAction("sc_fit_sphere", "Ctrl+S", &MainWindow::onFitSphereClicked);
        bindAction("sc_fit_circle", "Ctrl+C", &MainWindow::onFitCircleClicked);
        bindAction("sc_fit_line", "Ctrl+L", &MainWindow::onFitLineClicked);
        bindAction("sc_fit_cylinder", "Ctrl+Y", &MainWindow::onFitCylinderClicked);
        bindAction("sc_clear_points", "Escape", &MainWindow::onClearPointsClicked);
        bindAction("sc_open_settings", "Ctrl+,", &MainWindow::onOpenSettingsClicked);
        bindAction("sc_guided_probe", "F6", &MainWindow::onStartManualGuidedInspectionClicked);
        bindAction("sc_undo_hit", "Ctrl+Z", &MainWindow::onUndoLastProbeHitClicked);
        bindAction("sc_gdt_callout", "Ctrl+G", &MainWindow::onEvaluateGdtCalloutClicked);
        bindAction("sc_reverse_eng", "Ctrl+R", &MainWindow::onReverseEngineerPartClicked);
        bindAction("sc_save_project", "Ctrl+Shift+S", &MainWindow::onSaveProjectClicked);
        bindAction("sc_open_project", "Ctrl+O", &MainWindow::onOpenProjectClicked);
        bindAction("sc_new_project", "Ctrl+Shift+N", &MainWindow::onNewProjectClicked);
  

        // Toggle Collision & Clearance Log dock
        const QString colSeq = settings.value("sc_toggle_collision", "Ctrl+Shift+L").toString().trimmed();
        if (!colSeq.isEmpty()) {
            auto* sc = new QShortcut(QKeySequence(colSeq), this);
            sc->setContext(Qt::WindowShortcut);
            connect(sc, &QShortcut::activated, this, [this]() {
                if (!m_collisionDock) return;
                const bool show = !m_collisionDock->isVisible();
                m_collisionDock->setVisible(show);
                if (show) m_collisionDock->raise();
                syncAutoHideTabForDock(m_collisionDock);
                });
            m_appShortcuts.push_back(sc);
        }

        settings.endGroup();
    }

    void MainWindow::onConfigureShortcutsClicked() {
        QDialog dlg(this);
        dlg.setWindowTitle("Configure Keyboard Shortcuts");
        dlg.resize(540, 460);

        auto* layout = new QVBoxLayout(&dlg);
        auto* tree = new QTreeWidget(&dlg);
        tree->setHeaderLabels({ "Command / Action", "Assigned Shortcut" });
        tree->setColumnCount(2);
        tree->setRootIsDecorated(false);
        tree->header()->setSectionResizeMode(0, QHeaderView::Stretch);
        tree->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);

        QSettings settings("JLS Machine", "OpenCMM");
        settings.beginGroup("Shortcuts");

        struct EditorEntry {
            QString id;
            QString defaultSeq;
            QKeySequenceEdit* editor;
        };
        std::vector<EditorEntry> editors;

        for (const auto& def : kShortcutCatalog) {
            const QString savedSeq = settings.value(def.id, QString::fromLatin1(def.defaultSeq)).toString();
            auto* item = new QTreeWidgetItem(tree, { QString::fromLatin1(def.label), "" });

            auto* seqEdit = new QKeySequenceEdit(QKeySequence(savedSeq), tree);
            seqEdit->setMaximumSequenceLength(1);
            tree->setItemWidget(item, 1, seqEdit);

            editors.push_back({ QString::fromLatin1(def.id), QString::fromLatin1(def.defaultSeq), seqEdit });
        }
        settings.endGroup();

        layout->addWidget(tree);

        auto* infoLbl = new QLabel("Click any shortcut box and press a key combination to rebind.", &dlg);
        infoLbl->setStyleSheet("color: #7f848e; font-size: 11px; font-style: italic;");
        layout->addWidget(infoLbl);

        auto* btnBox = new QDialogButtonBox(
            QDialogButtonBox::Save | QDialogButtonBox::RestoreDefaults | QDialogButtonBox::Cancel,
            &dlg
        );

        connect(btnBox->button(QDialogButtonBox::RestoreDefaults), &QPushButton::clicked, &dlg, [&]() {
            for (auto& e : editors) {
                e.editor->setKeySequence(QKeySequence(e.defaultSeq));
            }
            });

        connect(btnBox, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
        connect(btnBox, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
        layout->addWidget(btnBox);

        if (dlg.exec() != QDialog::Accepted) return;

        settings.beginGroup("Shortcuts");
        for (const auto& e : editors) {
            settings.setValue(e.id, e.editor->keySequence().toString(QKeySequence::PortableText));
        }
        settings.endGroup();
        settings.sync();

        applyKeyboardShortcuts();
        statusBar()->showMessage("Keyboard shortcut bindings saved and activated.");
    }

    namespace {
        struct QatCommandMeta {
            const char* id;
            const char* icon;
            const char* label;
            const char* tooltip;
        };

        constexpr QatCommandMeta kQatCatalog[] = {
            { "qat_new_project",     "📄", "New Workspace Project",          "New Workspace Project (Ctrl+Shift+N)" },
            { "qat_open_project",    "📂", "Open Project (.ocmm)...",        "Open Workspace Project (.ocmm) (Ctrl+O)" },
            { "qat_save_project",    "💾", "Save Project (.ocmm)",           "Save Workspace Project (.ocmm) (Ctrl+Shift+S)" },
            { "qat_save_project_as", "📝", "Save Project As...",             "Save Workspace Project As a new .ocmm file" },
            { "qat_load_step",       "📦", "Load 3D STEP Model...",          "Load 3D STEP CAD Model (.step / .stp)" },
            { "qat_load_dmis",       "📜", "Load DMIS 5.3 Program...",       "Load DMIS 5.3 Inspection Program (.dmis)" },
            { "qat_save_dmis",       "💿", "Save DMIS 5.3 Program...",       "Save DMIS 5.3 Inspection Program (.dmis)" },
            { "qat_reverse_eng",     "🧊", "Reverse Engineering Studio...",  "Reverse Engineering & CAD Reconstruction Studio (Ctrl+R)" },
            { "qat_export_report",   "📊", "Export Inspection Report...",    "Export PDF Certificate, QIF, HTML, or CSV Report" },
            { "qat_undo_hit",        "↩",  "Undo Last Probe Hit",            "Undo Last Recorded Probe Hit (Ctrl+Z)" },
            { "qat_clear_points",    "🗑", "Clear Active Probe Buffer",      "Clear Active Probe Buffer (Escape)" },
            { "qat_zero_axes",       "🎯", "Zero XYZ DRO",                   "Zero Machine Axes at Current Position (Ctrl+0)" },
            { "qat_toggle_units",    "📏", "Toggle Units (mm / in)",         "Toggle Display Units between mm and inches (Ctrl+U)" },
            { "qat_calibrate_probe", "🔴", "Calibrate Stylus Tip...",        "Launch Master Ball Stylus Calibration Wizard" },
            { "qat_align_321",       "📐", "3-2-1 Part Alignment...",        "Run 3-2-1 Datum Reference Frame Alignment" },
            { "qat_gdt_callout",     "⊕",  "Evaluate GD&T Callout...",       "ASME Y14.5 GD&T Evaluator (Ctrl+G)" },
            { "qat_settings",        "⚙",  "Settings & Hardware...",         "Open Hardware, Units & Theme Settings (Ctrl+,)" }
        };

        QStringList defaultQatCommandIds() {
            return {
                "qat_new_project",
                "qat_open_project",
                "qat_save_project",
                "qat_load_step",
                "qat_reverse_eng",
                "qat_export_report",
                "qat_undo_hit",
                "qat_settings"
            };
        }

        QStringList loadSavedQatCommandIds() {
            QSettings settings("JLS Machine", "OpenCMM");
            if (!settings.contains("QuickAccessToolbar/commands")) {
                return defaultQatCommandIds();
            }
            return settings.value("QuickAccessToolbar/commands").toStringList();
        }

        void saveQatCommandIds(const QStringList& ids) {
            QSettings settings("JLS Machine", "OpenCMM");
            settings.setValue("QuickAccessToolbar/commands", ids);
            settings.sync();
        }

        const QatCommandMeta* findQatMeta(const QString& id) {
            for (const auto& m : kQatCatalog) {
                if (id == QLatin1String(m.id)) return &m;
            }
            return nullptr;
        }
    } // anonymous namespace

    void MainWindow::setupFileMenuAndQuickAccess(QTabWidget* ribbonTabs) {
        if (!ribbonTabs) return;

        m_qatCornerWidget = new QWidget(ribbonTabs);
        m_qatCornerWidget->setObjectName("QatCornerBar");

        auto* mainLay = new QHBoxLayout(m_qatCornerWidget);
        mainLay->setContentsMargins(6, 2, 8, 2);
        mainLay->setSpacing(3);

        // 1. Top-Left "File" Menu Button
        auto* fileBtn = new QToolButton(m_qatCornerWidget);
        fileBtn->setProperty("isQatWidget", true);
        fileBtn->setText("📁 File ▾");
        fileBtn->setCursor(Qt::PointingHandCursor);
        fileBtn->setPopupMode(QToolButton::InstantPopup);
        fileBtn->setToolTip("File Menu — Project Management, CAD Import/Export, Reports & Settings");
        fileBtn->setStyleSheet(
            "QToolButton { background-color: #007acc; color: #ffffff; border: 1px solid #38bdf8; "
            "border-radius: 3px; padding: 3px 10px; font-size: 11px; font-weight: bold; min-height: 20px; max-height: 24px; }"
            "QToolButton:hover { background-color: #0284c7; border: 1px solid #ffffff; }"
            "QToolButton::menu-indicator { image: none; }"
        );

        auto* fileMenu = new QMenu(fileBtn);
        fileMenu->setStyleSheet(
            "QMenu { background-color: #1e2227; color: #e2e8f0; border: 1px solid #3a3f4b; padding: 4px; font-size: 12px; }"
            "QMenu::item { padding: 6px 24px 6px 12px; border-radius: 3px; }"
            "QMenu::item:selected { background-color: #2d5a88; color: #ffffff; }"
            "QMenu::separator { height: 1px; background: #3a3f4b; margin: 4px 6px; }"
        );

        // Shortcut bindings are owned solely by applyKeyboardShortcuts() to avoid Qt ambiguous-shortcut conflicts.
        fileMenu->addAction("📄  New Workspace Project\tCtrl+Shift+N", this, &MainWindow::onNewProjectClicked);
        fileMenu->addAction("📂  Open Project (.ocmm)...\tCtrl+O", this, &MainWindow::onOpenProjectClicked);
        fileMenu->addAction("💾  Save Project (.ocmm)\tCtrl+Shift+S", this, &MainWindow::onSaveProjectClicked);
        fileMenu->addAction("📝  Save Project As...", this, &MainWindow::onSaveProjectAsClicked);
        fileMenu->addSeparator();
        fileMenu->addAction("📦  Load 3D STEP Model (.step)...", this, &MainWindow::onLoadStepClicked);
        fileMenu->addAction("📜  Load DMIS 5.3 Program (.dmis)...", this, &MainWindow::onLoadDmisProgramClicked);
        fileMenu->addAction("💿  Save DMIS 5.3 Program (.dmis)...", this, &MainWindow::onExportDmisProgramClicked);
        fileMenu->addSeparator();
        fileMenu->addAction("🧊  Reverse Engineering & CAD Studio...\tCtrl+R", this, &MainWindow::onReverseEngineerPartClicked);
        fileMenu->addAction("📊  Export Inspection Report / Certificate...", this, &MainWindow::onExportReportClicked);
        fileMenu->addSeparator();
        fileMenu->addAction("⚡  Customize Quick Access Toolbar...", this, &MainWindow::onCustomizeQuickAccessClicked);
        fileMenu->addAction("🛠  Customize Ribbon Tabs & Commands...", this, &MainWindow::onCustomizeRibbonClicked);
        fileMenu->addAction("⚙  Settings & Hardware Configuration...\tCtrl+,", this, &MainWindow::onOpenSettingsClicked);
        fileMenu->addSeparator();
        fileMenu->addAction("✕  Exit OpenCMM", QKeySequence("Alt+F4"), this, &QWidget::close);

        fileBtn->setMenu(fileMenu);
        mainLay->addWidget(fileBtn);

        // Vertical divider between File Menu and Quick Access Toolbar icons
        auto* sep = new QFrame(m_qatCornerWidget);
        sep->setFrameShape(QFrame::VLine);
        sep->setStyleSheet("color: #3a3f4b;");
        mainLay->addWidget(sep);

        // 2. Dynamic Quick Access Icon Container
        auto* qatHost = new QWidget(m_qatCornerWidget);
        m_qatButtonsLayout = new QHBoxLayout(qatHost);
        m_qatButtonsLayout->setContentsMargins(0, 0, 0, 0);
        m_qatButtonsLayout->setSpacing(2);
        mainLay->addWidget(qatHost);

        // 3. QAT Customize Dropdown Button (▾)
        auto* qatMenuBtn = new QToolButton(m_qatCornerWidget);
        qatMenuBtn->setProperty("isQatWidget", true);
        qatMenuBtn->setText("▾");
        qatMenuBtn->setCursor(Qt::PointingHandCursor);
        qatMenuBtn->setPopupMode(QToolButton::InstantPopup);
        qatMenuBtn->setToolTip("Customize Quick Access Toolbar");
        qatMenuBtn->setStyleSheet(
            "QToolButton { background-color: transparent; color: #94a3b8; border: 1px solid transparent; "
            "border-radius: 3px; padding: 2px 5px; font-size: 11px; font-weight: bold; min-height: 20px; max-height: 24px; }"
            "QToolButton:hover { background-color: #2c313a; color: #ffffff; border: 1px solid #61afef; }"
            "QToolButton::menu-indicator { image: none; }"
        );

        auto* qatQuickMenu = new QMenu(qatMenuBtn);
        qatQuickMenu->setStyleSheet(fileMenu->styleSheet());
        connect(qatQuickMenu, &QMenu::aboutToShow, this, [this, qatQuickMenu]() {
            qatQuickMenu->clear();
            const QStringList activeIds = loadSavedQatCommandIds();

            for (const auto& meta : kQatCatalog) {
                const QString id = QString::fromLatin1(meta.id);
                QAction* toggleAct = qatQuickMenu->addAction(
                    QString("%1  %2").arg(QString::fromUtf8(meta.icon), QString::fromLatin1(meta.label))
                );
                toggleAct->setCheckable(true);
                toggleAct->setChecked(activeIds.contains(id));
                connect(toggleAct, &QAction::triggered, this, [this, id](bool checked) {
                    QStringList current = loadSavedQatCommandIds();
                    if (checked && !current.contains(id)) {
                        current.append(id);
                    }
                    else if (!checked) {
                        current.removeAll(id);
                    }
                    saveQatCommandIds(current);
                    rebuildQuickAccessToolbar();
                    });
            }

            qatQuickMenu->addSeparator();
            qatQuickMenu->addAction("⚡ More Commands / Reorder QAT...", this, &MainWindow::onCustomizeQuickAccessClicked);
            qatQuickMenu->addAction("↺ Reset Quick Access Toolbar", this, [this]() {
                saveQatCommandIds(defaultQatCommandIds());
                rebuildQuickAccessToolbar();
                statusBar()->showMessage("Reset Quick Access Toolbar to factory defaults.");
                });
            });

        qatMenuBtn->setMenu(qatQuickMenu);
        mainLay->addWidget(qatMenuBtn);

        ribbonTabs->setCornerWidget(m_qatCornerWidget, Qt::TopLeftCorner);
        rebuildQuickAccessToolbar();
    }

    QWidget* MainWindow::createQatButtonForId(const QString& qatId) {
        const QatCommandMeta* meta = findQatMeta(qatId);
        if (!meta) return nullptr;

        auto* btn = new QToolButton(m_qatCornerWidget);
        btn->setProperty("isQatWidget", true);
        btn->setText(QString::fromUtf8(meta->icon));
        btn->setToolTip(QString::fromLatin1(meta->tooltip));
        btn->setCursor(Qt::PointingHandCursor);
        btn->setFixedSize(26, 24);
        btn->setStyleSheet(
            "QToolButton { background-color: #282c34; color: #e2e8f0; border: 1px solid #3a3f4b; "
            "border-radius: 3px; font-size: 13px; padding: 1px; }"
            "QToolButton:hover { background-color: #3e4451; border: 1px solid #61afef; color: #ffffff; }"
            "QToolButton:pressed { background-color: #181a1f; }"
        );

        if (qatId == "qat_new_project")          connect(btn, &QToolButton::clicked, this, &MainWindow::onNewProjectClicked);
        else if (qatId == "qat_open_project")    connect(btn, &QToolButton::clicked, this, &MainWindow::onOpenProjectClicked);
        else if (qatId == "qat_save_project")    connect(btn, &QToolButton::clicked, this, &MainWindow::onSaveProjectClicked);
        else if (qatId == "qat_save_project_as") connect(btn, &QToolButton::clicked, this, &MainWindow::onSaveProjectAsClicked);
        else if (qatId == "qat_load_step")       connect(btn, &QToolButton::clicked, this, &MainWindow::onLoadStepClicked);
        else if (qatId == "qat_load_dmis")       connect(btn, &QToolButton::clicked, this, &MainWindow::onLoadDmisProgramClicked);
        else if (qatId == "qat_save_dmis")       connect(btn, &QToolButton::clicked, this, &MainWindow::onExportDmisProgramClicked);
        else if (qatId == "qat_reverse_eng")     connect(btn, &QToolButton::clicked, this, &MainWindow::onReverseEngineerPartClicked);
        else if (qatId == "qat_export_report")   connect(btn, &QToolButton::clicked, this, &MainWindow::onExportReportClicked);
        else if (qatId == "qat_undo_hit")        connect(btn, &QToolButton::clicked, this, &MainWindow::onUndoLastProbeHitClicked);
        else if (qatId == "qat_clear_points")    connect(btn, &QToolButton::clicked, this, &MainWindow::onClearPointsClicked);
        else if (qatId == "qat_zero_axes")       connect(btn, &QToolButton::clicked, this, &MainWindow::onZeroAxesClicked);
        else if (qatId == "qat_toggle_units")    connect(btn, &QToolButton::clicked, this, &MainWindow::onUnitToggled);
        else if (qatId == "qat_calibrate_probe") connect(btn, &QToolButton::clicked, this, &MainWindow::onCalibrateProbeClicked);
        else if (qatId == "qat_align_321")       connect(btn, &QToolButton::clicked, this, &MainWindow::onRun321AlignmentClicked);
        else if (qatId == "qat_gdt_callout")     connect(btn, &QToolButton::clicked, this, &MainWindow::onEvaluateGdtCalloutClicked);
        else if (qatId == "qat_settings")        connect(btn, &QToolButton::clicked, this, &MainWindow::onOpenSettingsClicked);

        return btn;
    }

    void MainWindow::rebuildQuickAccessToolbar() {
        if (!m_qatButtonsLayout) return;

        while (QLayoutItem* item = m_qatButtonsLayout->takeAt(0)) {
            if (QWidget* w = item->widget()) {
                delete w;
            }
            delete item;
        }

        const QStringList cmdIds = loadSavedQatCommandIds();
        for (const QString& id : cmdIds) {
            if (QWidget* btn = createQatButtonForId(id)) {
                m_qatButtonsLayout->addWidget(btn);
            }
        }

        if (m_qatCornerWidget) {
            m_qatCornerWidget->adjustSize();
            if (auto* ribbonTabs = findChild<QTabWidget*>("RibbonBar")) {
                ribbonTabs->updateGeometry();
                ribbonTabs->update();
            }
        }
    }

    void MainWindow::onCustomizeQuickAccessClicked() {
        QDialog dlg(this);
        dlg.setWindowTitle("Customize Quick Access Toolbar (Top-Left Icons)");
        dlg.resize(620, 420);

        auto* mainLay = new QVBoxLayout(&dlg);
        auto* listsRow = new QHBoxLayout();

        // Left Column: Available Commands
        auto* availCol = new QVBoxLayout();
        availCol->addWidget(new QLabel("<b>Available Commands:</b>", &dlg));
        auto* availList = new QListWidget(&dlg);
        availCol->addWidget(availList, 1);

        // Center Transfer Buttons
        auto* midCol = new QVBoxLayout();
        midCol->addStretch(1);
        auto* addBtn = new QPushButton("Add →", &dlg);
        auto* remBtn = new QPushButton("← Remove", &dlg);
        midCol->addWidget(addBtn);
        midCol->addWidget(remBtn);
        midCol->addStretch(1);

        // Right Column: Active QAT Commands + Reorder
        auto* activeCol = new QVBoxLayout();
        activeCol->addWidget(new QLabel("<b>Quick Access Toolbar (Left to Right):</b>", &dlg));
        auto* activeList = new QListWidget(&dlg);
        activeCol->addWidget(activeList, 1);

        auto* orderRow = new QHBoxLayout();
        auto* upBtn = new QPushButton("▲ Move Left", &dlg);
        auto* dnBtn = new QPushButton("▼ Move Right", &dlg);
        auto* resetBtn = new QPushButton("↺ Reset Defaults", &dlg);
        orderRow->addWidget(upBtn);
        orderRow->addWidget(dnBtn);
        orderRow->addStretch(1);
        orderRow->addWidget(resetBtn);
        activeCol->addLayout(orderRow);

        listsRow->addLayout(availCol, 1);
        listsRow->addLayout(midCol, 0);
        listsRow->addLayout(activeCol, 1);
        mainLay->addLayout(listsRow, 1);

        auto populateLists = [&](const QStringList& currentIds) {
            availList->clear();
            activeList->clear();

            for (const QString& id : currentIds) {
                if (const QatCommandMeta* m = findQatMeta(id)) {
                    auto* item = new QListWidgetItem(
                        QString("%1  %2").arg(QString::fromUtf8(m->icon), QString::fromLatin1(m->label)),
                        activeList
                    );
                    item->setData(Qt::UserRole, id);
                }
            }

            for (const auto& m : kQatCatalog) {
                const QString id = QString::fromLatin1(m.id);
                if (!currentIds.contains(id)) {
                    auto* item = new QListWidgetItem(
                        QString("%1  %2").arg(QString::fromUtf8(m.icon), QString::fromLatin1(m.label)),
                        availList
                    );
                    item->setData(Qt::UserRole, id);
                }
            }
            };

        populateLists(loadSavedQatCommandIds());

        auto currentActiveIdsFromUi = [&]() -> QStringList {
            QStringList ids;
            for (int i = 0; i < activeList->count(); ++i) {
                ids.append(activeList->item(i)->data(Qt::UserRole).toString());
            }
            return ids;
            };

        connect(addBtn, &QPushButton::clicked, &dlg, [&]() {
            QListWidgetItem* cur = availList->currentItem();
            if (!cur) return;
            QStringList ids = currentActiveIdsFromUi();
            ids.append(cur->data(Qt::UserRole).toString());
            populateLists(ids);
            });

        connect(remBtn, &QPushButton::clicked, &dlg, [&]() {
            QListWidgetItem* cur = activeList->currentItem();
            if (!cur) return;
            QStringList ids = currentActiveIdsFromUi();
            ids.removeAll(cur->data(Qt::UserRole).toString());
            populateLists(ids);
            });

        connect(upBtn, &QPushButton::clicked, &dlg, [&]() {
            const int row = activeList->currentRow();
            if (row <= 0) return;
            QListWidgetItem* item = activeList->takeItem(row);
            activeList->insertItem(row - 1, item);
            activeList->setCurrentRow(row - 1);
            });

        connect(dnBtn, &QPushButton::clicked, &dlg, [&]() {
            const int row = activeList->currentRow();
            if (row < 0 || row >= activeList->count() - 1) return;
            QListWidgetItem* item = activeList->takeItem(row);
            activeList->insertItem(row + 1, item);
            activeList->setCurrentRow(row + 1);
            });

        connect(resetBtn, &QPushButton::clicked, &dlg, [&]() {
            populateLists(defaultQatCommandIds());
            });

        auto* btnBox = new QDialogButtonBox(QDialogButtonBox::Save | QDialogButtonBox::Cancel, &dlg);
        connect(btnBox, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
        connect(btnBox, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
        mainLay->addWidget(btnBox);

        if (dlg.exec() != QDialog::Accepted) return;

        saveQatCommandIds(currentActiveIdsFromUi());
        rebuildQuickAccessToolbar();
        statusBar()->showMessage("Updated Quick Access Toolbar layout.");
    }

    void MainWindow::onNewProjectClicked() {
        if (!m_solvedFeatures.empty() || !m_recordedHits.empty() || !m_dmisProgram.features.empty()) {
            const auto resp = QMessageBox::question(
                this,
                "New Workspace Project",
                "Start a new OpenCMM workspace? This will clear current features, alignment, and active buffer hits.",
                QMessageBox::Yes | QMessageBox::No,
                QMessageBox::No
            );
            if (resp != QMessageBox::Yes) return;
        }

        stopDmisAutoRun();
        finishFeatureBuffer();
        m_solvedFeatures.clear();
        m_featureDmisHits.clear();
        m_featureRefIds.clear();
        m_featureDatumLetters.clear();
        m_plannedDmisTreeItems.clear();
        m_activeDmisTreeItem = nullptr;
        m_dmisProgram = DmisProgramData{};
        m_isDmisProgramActive = false;
        m_activeDmisFeatureIdx = -1;
        m_datumAFeatureId = -1;
        m_datumBFeatureId = -1;
        m_datumCFeatureId = -1;
        m_isPartAligned = false;
        m_pcsMatrix = Eigen::Matrix4d::Identity();
        m_featureCounter = 1;
        m_currentProjectFilePath.clear();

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
        updateManualPromptBanner();
        updateDroDisplay();
        setWindowTitle("OpenCMM - Precision Coordinate Metrology Studio");
        statusBar()->showMessage("Started new OpenCMM workspace session.");
    }

    void MainWindow::onSaveProjectClicked() {
        if (!m_currentProjectFilePath.isEmpty()) {
            const QJsonObject res = saveProjectJson(QJsonObject{ { "filePath", m_currentProjectFilePath } });
            if (!res.value("success").toBool()) {
                QMessageBox::warning(this, "Save Project Error", res.value("error").toString());
            }
            return;
        }
        onSaveProjectAsClicked();
    }

    void MainWindow::onSaveProjectAsClicked() {
        const QString defaultPath = m_currentProjectFilePath.isEmpty()
            ? QString("inspection_session.ocmm")
            : m_currentProjectFilePath;

        const QString filePath = QFileDialog::getSaveFileName(
            this,
            "Save OpenCMM Workspace Project (.ocmm)",
            defaultPath,
            "OpenCMM Project Files (*.ocmm);;All Files (*.*)"
        );
        if (filePath.isEmpty()) return;

        const QJsonObject res = saveProjectJson(QJsonObject{ { "filePath", filePath } });
        if (!res.value("success").toBool()) {
            QMessageBox::warning(this, "Save Project Error", res.value("error").toString());
            return;
        }

        m_currentProjectFilePath = res.value("filePath").toString();
        setWindowTitle(QString("OpenCMM — %1").arg(QFileInfo(m_currentProjectFilePath).fileName()));
    }

    void MainWindow::onOpenProjectClicked() {
        const QString filePath = QFileDialog::getOpenFileName(
            this,
            "Open OpenCMM Workspace Project (.ocmm)",
            QString(),
            "OpenCMM Project Files (*.ocmm);;All Files (*.*)"
        );
        if (filePath.isEmpty()) return;

        const QJsonObject res = loadProjectJson(QJsonObject{ { "filePath", filePath } });
        if (!res.value("success").toBool()) {
            QMessageBox::warning(this, "Open Project Error", res.value("error").toString());
            return;
        }

        m_currentProjectFilePath = filePath;
        setWindowTitle(QString("OpenCMM — %1").arg(QFileInfo(filePath).fileName()));
    }

} // namespace OpenCMM
