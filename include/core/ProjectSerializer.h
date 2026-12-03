// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <QJsonObject>
#include <QString>

namespace OpenCMM {

    struct ProjectIoResult {
        bool success = false;
        QString error;
        QString filePath;
        QJsonObject document;
    };

    class ProjectSerializer {
    public:
        static ProjectIoResult writeProjectFile(const QString& rawFilePath, const QJsonObject& root);
        static ProjectIoResult readProjectFile(const QString& rawFilePath);
    };

} // namespace OpenCMM
