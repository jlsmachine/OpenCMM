// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later

#include "core/ProjectSerializer.h"
#include "core/FilePathSecurity.h"
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonParseError>

namespace OpenCMM {

    ProjectIoResult ProjectSerializer::writeProjectFile(const QString& rawFilePath, const QJsonObject& root) {
        ProjectIoResult res;
        QString filePath = rawFilePath.trimmed();
        if (filePath.isEmpty()) {
            res.error = "Destination filePath is required.";
            return res;
        }
        if (!filePath.endsWith(".ocmm", Qt::CaseInsensitive)) {
            filePath += ".ocmm";
        }
        if (!validateSafeLocalFilePath(filePath, { ".ocmm" }, res.error)) {
            return res;
        }

        const QFileInfo fi(filePath);
        if (!fi.dir().exists()) {
            QDir().mkpath(fi.dir().absolutePath());
        }

        QFile outFile(filePath);
        if (!outFile.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Truncate)) {
            res.error = "Could not open .ocmm project file for writing: " + filePath;
            return res;
        }

        const QByteArray payload = QJsonDocument(root).toJson(QJsonDocument::Indented);
        const qint64 written = outFile.write(payload);
        const bool ok = (written == payload.size()) && outFile.flush() && (outFile.error() == QFileDevice::NoError);
        outFile.close();

        if (!ok) {
            res.error = "Failed while writing .ocmm project file: " + filePath;
            return res;
        }

        res.success = true;
        res.filePath = fi.absoluteFilePath();
        return res;
    }

    ProjectIoResult ProjectSerializer::readProjectFile(const QString& rawFilePath) {
        ProjectIoResult res;
        const QString filePath = rawFilePath.trimmed();
        if (filePath.isEmpty()) {
            res.error = "Source filePath is required.";
            return res;
        }
        if (!validateSafeLocalFilePath(filePath, { ".ocmm" }, res.error)) {
            return res;
        }

        QFile inFile(filePath);
        if (!inFile.open(QIODevice::ReadOnly | QIODevice::Text)) {
            res.error = "Could not open .ocmm project file: " + filePath;
            return res;
        }

        QJsonParseError parseErr;
        const QJsonDocument doc = QJsonDocument::fromJson(inFile.readAll(), &parseErr);
        inFile.close();

        if (parseErr.error != QJsonParseError::NoError || !doc.isObject()) {
            res.error = "Invalid .ocmm JSON format: " + parseErr.errorString();
            return res;
        }

        const QJsonObject root = doc.object();
        if (root.value("format").toString() != "OpenCMM_Project") {
            res.error = "Selected file is not a valid OpenCMM_Project (.ocmm) file.";
            return res;
        }

        res.success = true;
        res.filePath = QFileInfo(filePath).absoluteFilePath();
        res.document = root;
        return res;
    }

} // namespace OpenCMM
