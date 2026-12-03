// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later

#include "core/ProbeLibrary.h"
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSettings>
#include <algorithm>

namespace OpenCMM {

    void ProbeLibrary::seedDefaults() {
        m_probes.clear();

        StylusProbeDef t1;
        t1.id = "T1_3MM_L20";
        t1.name = "T1: Ø3.0mm Ruby x 20mm (Master)";
        t1.toolNumber = 1;
        t1.nominalTipDiameterMm = 3.0000;
        t1.effectiveRadiusMm = 1.5000;
        t1.stemDiameterMm = 2.0000;
        t1.stemLengthMm = 20.0000;
        m_probes.push_back(t1);

        StylusProbeDef t2;
        t2.id = "T2_2MM_L20";
        t2.name = "T2: Ø2.0mm Ruby x 20mm (Small Bore)";
        t2.toolNumber = 2;
        t2.nominalTipDiameterMm = 2.0000;
        t2.effectiveRadiusMm = 1.0000;
        t2.stemDiameterMm = 1.5000;
        t2.stemLengthMm = 20.0000;
        m_probes.push_back(t2);

        StylusProbeDef t3;
        t3.id = "T3_4MM_L30";
        t3.name = "T3: Ø4.0mm Ruby x 30mm (Deep Bore)";
        t3.toolNumber = 3;
        t3.nominalTipDiameterMm = 4.0000;
        t3.effectiveRadiusMm = 2.0000;
        t3.stemDiameterMm = 2.5000;
        t3.stemLengthMm = 30.0000;
        m_probes.push_back(t3);

        StylusProbeDef t4;
        t4.id = "T4_1MM_L15";
        t4.name = "T4: Ø1.0mm Ruby x 15mm (Micro Slot)";
        t4.toolNumber = 4;
        t4.nominalTipDiameterMm = 1.0000;
        t4.effectiveRadiusMm = 0.5000;
        t4.stemDiameterMm = 0.8000;
        t4.stemLengthMm = 15.0000;
        m_probes.push_back(t4);
    }

    void ProbeLibrary::load() {
        m_probes.clear();
        QSettings settings("JLS Machine", "OpenCMM");

        if (settings.contains("ProbeLibrary/json")) {
            const QByteArray raw = settings.value("ProbeLibrary/json").toByteArray();
            const QJsonDocument doc = QJsonDocument::fromJson(raw);
            if (doc.isArray()) {
                const QJsonArray arr = doc.array();
                for (const QJsonValue& v : arr) {
                    const QJsonObject o = v.toObject();
                    StylusProbeDef p;
                    p.id = o.value("id").toString("T1_3MM_L20");
                    p.name = o.value("name").toString("T1: Ø3.0mm Ruby (L20)");
                    p.toolNumber = o.value("toolNumber").toInt(1);
                    p.nominalTipDiameterMm = o.value("nominalTipDiameterMm").toDouble(3.0);
                    p.effectiveRadiusMm = o.value("effectiveRadiusMm").toDouble(p.nominalTipDiameterMm * 0.5);
                    p.stemDiameterMm = o.value("stemDiameterMm").toDouble(2.0);
                    p.stemLengthMm = o.value("stemLengthMm").toDouble(20.0);
                    p.tipOffsetMm = Eigen::Vector3d(
                        o.value("ox").toDouble(0.0),
                        o.value("oy").toDouble(0.0),
                        o.value("oz").toDouble(0.0)
                    );
                    p.isCalibrated = o.value("isCalibrated").toBool(false);
                    p.sphericityLobingMm = o.value("sphericityLobingMm").toDouble(0.0);
                    p.lastCalibratedDate = o.value("lastCalibratedDate").toString();
                    m_probes.push_back(p);
                }
            }
        }

        if (m_probes.empty()) {
            seedDefaults();
            save();
        }

        const QString savedActive = settings.value("ProbeLibrary/activeId", m_probes.front().id).toString();
        m_activeProbeId = findById(savedActive) ? savedActive : m_probes.front().id;
    }

    void ProbeLibrary::save() const {
        QJsonArray arr;
        for (const auto& p : m_probes) {
            arr.append(QJsonObject{
                { "id", p.id },
                { "name", p.name },
                { "toolNumber", p.toolNumber },
                { "nominalTipDiameterMm", p.nominalTipDiameterMm },
                { "effectiveRadiusMm", p.effectiveRadiusMm },
                { "stemDiameterMm", p.stemDiameterMm },
                { "stemLengthMm", p.stemLengthMm },
                { "ox", p.tipOffsetMm.x() },
                { "oy", p.tipOffsetMm.y() },
                { "oz", p.tipOffsetMm.z() },
                { "isCalibrated", p.isCalibrated },
                { "sphericityLobingMm", p.sphericityLobingMm },
                { "lastCalibratedDate", p.lastCalibratedDate }
            });
        }

        QSettings settings("JLS Machine", "OpenCMM");
        settings.setValue("ProbeLibrary/json", QJsonDocument(arr).toJson(QJsonDocument::Compact));
        settings.setValue("ProbeLibrary/activeId", m_activeProbeId);
        settings.sync();
    }

    const StylusProbeDef* ProbeLibrary::findById(const QString& probeId) const {
        for (const auto& p : m_probes) {
            if (p.id == probeId) return &p;
        }
        return nullptr;
    }

    StylusProbeDef* ProbeLibrary::findByIdMutable(const QString& probeId) {
        for (auto& p : m_probes) {
            if (p.id == probeId) return &p;
        }
        return nullptr;
    }

    void ProbeLibrary::setActiveProbeId(const QString& probeId) {
        if (findById(probeId)) {
            m_activeProbeId = probeId;
        }
        else if (!m_probes.empty()) {
            m_activeProbeId = m_probes.front().id;
        }
    }

    const StylusProbeDef* ProbeLibrary::activeProbe() const {
        const StylusProbeDef* p = findById(m_activeProbeId);
        if (!p && !m_probes.empty()) {
            return &m_probes.front();
        }
        return p;
    }

    StylusProbeDef ProbeLibrary::createUniqueNewProbe() {
        int maxTool = 0;
        for (const auto& existing : m_probes) {
            maxTool = std::max(maxTool, existing.toolNumber);
        }
        int nextTool = maxTool + 1;
        QString candidateId = QString("T%1_3MM_L20").arg(nextTool);
        while (findById(candidateId) != nullptr) {
            ++nextTool;
            candidateId = QString("T%1_3MM_L20").arg(nextTool);
        }

        StylusProbeDef np;
        np.toolNumber = nextTool;
        np.id = candidateId;
        np.name = QString("T%1: Ø3.0mm Ruby x 20mm").arg(nextTool);
        np.nominalTipDiameterMm = 3.0;
        np.effectiveRadiusMm = 1.5;
        np.stemDiameterMm = 2.0;
        np.stemLengthMm = 20.0;
        m_probes.push_back(np);
        return np;
    }

    bool ProbeLibrary::removeProbeById(const QString& probeId) {
        if (m_probes.size() <= 1) return false;
        const size_t before = m_probes.size();
        m_probes.erase(
            std::remove_if(m_probes.begin(), m_probes.end(), [&](const StylusProbeDef& item) {
                return item.id == probeId;
            }),
            m_probes.end()
        );
        if (m_probes.size() == before) return false;
        if (m_activeProbeId == probeId && !m_probes.empty()) {
            m_activeProbeId = m_probes.front().id;
        }
        return true;
    }

} // namespace OpenCMM
