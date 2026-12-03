// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <QFileInfo>
#include <QString>
#include <QStringList>

namespace OpenCMM {

    inline bool validateSafeLocalFilePath(const QString& rawPath, const QStringList& allowedExts, QString& outError) {
        const QString p = rawPath.trimmed();
        if (p.isEmpty()) {
            outError = "File path must not be empty.";
            return false;
        }
        if (p.contains(QChar('\0'))) {
            outError = "File path contains invalid NUL characters.";
            return false;
        }
        // Reject UNC network paths (\\server\share, //server/share) and Windows device namespaces (\\.\, \\?\)
        if (p.startsWith("\\\\") || p.startsWith("//")) {
            outError = "Network UNC and device paths are not permitted for security reasons.";
            return false;
        }
        const QFileInfo fi(p);
        const QString baseUpper = fi.baseName().trimmed().toUpper();
        static const QStringList kReservedNames = {
            "CON", "PRN", "AUX", "NUL",
            "COM1", "COM2", "COM3", "COM4", "COM5", "COM6", "COM7", "COM8", "COM9",
            "LPT1", "LPT2", "LPT3", "LPT4", "LPT5", "LPT6", "LPT7", "LPT8", "LPT9"
        };
        if (kReservedNames.contains(baseUpper)) {
            outError = "Reserved operating system device filenames are not permitted.";
            return false;
        }
        if (!allowedExts.isEmpty()) {
            bool extOk = false;
            for (const QString& ext : allowedExts) {
                if (p.endsWith(ext, Qt::CaseInsensitive)) {
                    extOk = true;
                    break;
                }
            }
            if (!extOk) {
                outError = "Disallowed file extension; expected one of: " + allowedExts.join(", ");
                return false;
            }
        }
        return true;
    }

} // namespace OpenCMM
