// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <QString>
#include <Eigen/Dense>
#include <vector>

namespace OpenCMM {

    struct StylusProbeDef {
        QString id = "T1_3MM_L20";
        QString name = "T1: Ø3.0mm Ruby (L20)";
        int toolNumber = 1;
        double nominalTipDiameterMm = 3.0000;
        double effectiveRadiusMm = 1.5000;
        double stemDiameterMm = 2.0000;
        double stemLengthMm = 20.0000;
        Eigen::Vector3d tipOffsetMm = Eigen::Vector3d::Zero();
        bool isCalibrated = false;
        double sphericityLobingMm = 0.0;
        QString lastCalibratedDate;
    };

    class ProbeLibrary {
    public:
        void load();
        void save() const;

        const std::vector<StylusProbeDef>& probes() const { return m_probes; }
        std::vector<StylusProbeDef>& probesMutable() { return m_probes; }

        const StylusProbeDef* findById(const QString& probeId) const;
        StylusProbeDef* findByIdMutable(const QString& probeId);

        const QString& activeProbeId() const { return m_activeProbeId; }
        void setActiveProbeId(const QString& probeId);
        const StylusProbeDef* activeProbe() const;

        StylusProbeDef createUniqueNewProbe();
        bool removeProbeById(const QString& probeId);

    private:
        void seedDefaults();

        std::vector<StylusProbeDef> m_probes;
        QString m_activeProbeId = "T1_3MM_L20";
    };

} // namespace OpenCMM
