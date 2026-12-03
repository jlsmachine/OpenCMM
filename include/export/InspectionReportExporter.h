// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "DMIS/DMIS53Parser.h"
#include "core/ProbeLibrary.h"
#include "math/MetrologyMath.h"
#include <QString>
#include <map>
#include <set>
#include <vector>

namespace OpenCMM {

    struct ReportChildRow {
        QString col0;
        QString col1;
        QString col2;
        QString col3;
        QString col4;
    };

    struct ReportRow {
        int featureId = -1;
        QString refId;
        QString col0;
        QString col1;
        QString col2;
        QString col3;
        QString col4;
        double nominalMm = 0.0;
        double actualMm = 0.0;
        double plusTolMm = 0.025;
        double minusTolMm = 0.025;
        std::vector<ReportChildRow> children;
    };

    struct ReportMetadata {
        QString partName = "JLS-PART-001";
        QString templateStyle = "standard"; // standard, aerospace, compact
        QString customerName;
        QString poNumber;
        QString inspectorName;
        QString batchNumber;
        double effectiveProbeRadiusMm = 1.5;
        bool includeCertificateBanner = false;
    };

    struct DmisExportContext {
        QString partName = "JLS-PART-001";
        double zClearMm = 100.0;
        double effectiveProbeRadiusMm = 1.5;
        QString activeProbeId = "T1_3MM_L20";
        std::vector<StylusProbeDef> probes;
        std::vector<MeasuredFeature> solvedFeatures;
        std::map<int, std::vector<DmisRecordedHit>> featureDmisHits;
        std::map<int, QString> featureRefIds;
        std::map<int, QString> featureDatumLetters;
        DmisProgramData dmisProgram;
        std::set<size_t> solvedPlannedIndices;
        bool emit321Alignment = false;
    };

    struct ExportResult {
        bool success = false;
        QString error;
        QString filePath;
    };

    class InspectionReportExporter {
    public:
        static ExportResult exportDmis(const QString& filePath, const DmisExportContext& ctx);
        static ExportResult exportQif(const QString& filePath, const QString& partName, const std::vector<ReportRow>& rows);
        static ExportResult exportPdf(const QString& filePath, const ReportMetadata& meta, const std::vector<ReportRow>& rows);
        static ExportResult exportCsv(const QString& filePath, const std::vector<ReportRow>& rows);
        static ExportResult exportHtml(const QString& filePath, const ReportMetadata& meta, const std::vector<ReportRow>& rows);
    };

} // namespace OpenCMM
