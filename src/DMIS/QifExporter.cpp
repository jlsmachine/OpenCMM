// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later

#include "DMIS/QifExporter.h"
#include <QFile>
#include <QDateTime>
#include <QXmlStreamWriter>
#include <cmath>

namespace OpenCMM {

    namespace {
        // Strip XML 1.0 illegal control characters (keeping TAB, LF, CR)
        QString sanitizeXmlText(const QString& input) {
            QString out;
            out.reserve(input.size());
            for (const QChar ch : input) {
                const ushort u = ch.unicode();
                if (u == 0x09 || u == 0x0A || u == 0x0D ||
                    (u >= 0x20 && u <= 0xD7FF) ||
                    (u >= 0xE000 && u <= 0xFFFD)) {
                    out.append(ch);
                }
            }
            return out;
        }

        QString formatFinite(double value) {
            return std::isfinite(value) ? QString::number(value, 'f', 5) : QStringLiteral("0.00000");
        }
    }

    bool QifExporter::exportToQif(const QString& filePath,
        const QString& partId,
        const std::vector<InspectionResultItem>& results) {
        QFile file(filePath);
        if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
            return false;
        }

        QXmlStreamWriter xml(&file);
        xml.setAutoFormatting(true);
        xml.setAutoFormattingIndent(2);

        const QString timestamp = QDateTime::currentDateTimeUtc().toString(Qt::ISODate);
        int nextId = 1;

        xml.writeStartDocument();
        xml.writeStartElement("QIFDocument");
        xml.writeDefaultNamespace("http://resources.qifstandards.org/SCHEMA/QIFv2/2/QIFAll.xsd");
        xml.writeNamespace("http://www.w3.org/2001/XMLSchema-instance", "xsi");
        xml.writeAttribute("id", QString::number(nextId++));

        xml.writeStartElement("Version");
        xml.writeTextElement("VersionNumber", "2.1");
        xml.writeEndElement(); // Version

        xml.writeStartElement("ApplicationSoftware");
        xml.writeTextElement("Name", "OpenCMM Studio");
        xml.writeTextElement("Organization", "JLS Machine LLC");
        xml.writeEndElement(); // ApplicationSoftware

        xml.writeStartElement("InspectionDocument");

        xml.writeStartElement("PartSet");
        xml.writeStartElement("Part");
        xml.writeAttribute("id", QString::number(nextId++));
        xml.writeTextElement("Name", sanitizeXmlText(partId));
        xml.writeEndElement(); // Part
        xml.writeEndElement(); // PartSet

        xml.writeStartElement("MeasurementResults");
        xml.writeAttribute("id", QString::number(nextId++));
        xml.writeTextElement("Timestamp", timestamp);

        xml.writeStartElement("FeatureMeasurementSet");
        for (const auto& item : results) {
            xml.writeStartElement("FeatureMeasurement");
            xml.writeAttribute("id", QString::number(nextId++));
            xml.writeTextElement("Name", sanitizeXmlText(item.featureName));
            if (!item.featureType.isEmpty()) {
                xml.writeTextElement("FeatureType", sanitizeXmlText(item.featureType));
            }
            xml.writeTextElement("ExternalId", sanitizeXmlText(item.refId));
            xml.writeTextElement("ActualValue", formatFinite(item.actualMm));
            xml.writeTextElement("NominalValue", formatFinite(item.nominalMm));
            xml.writeTextElement("PlusTolerance", formatFinite(item.plusTolMm));
            xml.writeTextElement("MinusTolerance", formatFinite(item.minusTolMm));
            xml.writeTextElement("Status", item.passed ? "Pass" : "Fail");
            xml.writeEndElement(); // FeatureMeasurement
        }
        xml.writeEndElement(); // FeatureMeasurementSet

        xml.writeEndElement(); // MeasurementResults
        xml.writeEndElement(); // InspectionDocument
        xml.writeEndElement(); // QIFDocument
        xml.writeEndDocument();

        const bool ok = !xml.hasError() && file.flush() && (file.error() == QFileDevice::NoError);
        file.close();
        return ok;
    }

} // namespace OpenCMM