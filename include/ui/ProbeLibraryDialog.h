// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "core/ProbeLibrary.h"
#include "core/Units.h"
#include <QDialog>
#include <QString>

namespace OpenCMM {

    class ProbeLibraryDialog : public QDialog {
        Q_OBJECT
    public:
        ProbeLibraryDialog(
            ProbeLibrary& library,
            UnitSystem unitSystem,
            bool darkMode,
            QWidget* parent = nullptr
        );
        ~ProbeLibraryDialog() override = default;

        bool calibrateRequested() const { return m_calibrateRequested; }
        QString requestedCalibrationProbeId() const { return m_requestedCalProbeId; }

    signals:
        void activeProbeSelected(const QString& probeId, bool announce);
        void probeRenamed(const QString& oldId, const QString& newId);
        void libraryChanged();
        void statusMessageRequested(const QString& message);

    private:
        ProbeLibrary& m_library;
        UnitSystem m_unitSystem;
        bool m_isDarkMode = true;
        bool m_calibrateRequested = false;
        QString m_requestedCalProbeId;
    };

} // namespace OpenCMM
