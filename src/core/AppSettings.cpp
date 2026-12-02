// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later

#include "core/AppSettings.h"
#include <QSettings>
#include <cmath>

namespace OpenCMM {

    void AppSettings::loadSettings(
        QString& machinePath, QString& port, int& baud,
        Eigen::Vector3d& scale, Eigen::Vector3i& sign,
        UnitSystem& units, double& defaultTol, bool& audioEnabled,
        bool& isDarkMode
    ) {
        QSettings settings("JLS Machine", "OpenCMM");
        machinePath = settings.value("machinePath", "").toString();
        port = settings.value("port", "").toString();

        const int loadedBaud = settings.value("baud", 115200).toInt();
        baud = (loadedBaud > 0) ? loadedBaud : 115200;

        auto loadScale = [&](const char* key, double fallback) -> double {
            const double v = settings.value(key, fallback).toDouble();
            return (std::isfinite(v) && v > 0.0) ? v : fallback;
        };
        auto loadSign = [&](const char* key, int fallback) -> int {
            const int v = settings.value(key, fallback).toInt();
            return (v < 0) ? -1 : 1;
        };

        scale.x() = loadScale("scaleX", 0.001);
        scale.y() = loadScale("scaleY", 0.001);
        scale.z() = loadScale("scaleZ", 0.001);
        sign.x() = loadSign("signX", 1);
        sign.y() = loadSign("signY", 1);
        sign.z() = loadSign("signZ", 1);

        const int unitVal = settings.value("unitSystem", static_cast<int>(UnitSystem::Millimeters)).toInt();
        units = (unitVal == static_cast<int>(UnitSystem::Inches))
            ? UnitSystem::Inches
            : UnitSystem::Millimeters;

        const double loadedTol = settings.value("defaultTolerance", 0.025).toDouble();
        defaultTol = (std::isfinite(loadedTol) && loadedTol > 0.0) ? loadedTol : 0.025;

        audioEnabled = settings.value("audioEnabled", true).toBool();
        isDarkMode = settings.value("isDarkMode", true).toBool();
    }

    void AppSettings::saveSettings(
        const QString& machinePath, const QString& port, int baud,
        const Eigen::Vector3d& scale, const Eigen::Vector3i& sign,
        UnitSystem units, double defaultTol, bool audioEnabled,
        bool isDarkMode
    ) {
        QSettings settings("JLS Machine", "OpenCMM");
        settings.setValue("machinePath", machinePath);
        settings.setValue("port", port);
        settings.setValue("baud", (baud > 0) ? baud : 115200);

        settings.setValue("scaleX", (std::isfinite(scale.x()) && scale.x() > 0.0) ? scale.x() : 0.001);
        settings.setValue("scaleY", (std::isfinite(scale.y()) && scale.y() > 0.0) ? scale.y() : 0.001);
        settings.setValue("scaleZ", (std::isfinite(scale.z()) && scale.z() > 0.0) ? scale.z() : 0.001);
        settings.setValue("signX", (sign.x() < 0) ? -1 : 1);
        settings.setValue("signY", (sign.y() < 0) ? -1 : 1);
        settings.setValue("signZ", (sign.z() < 0) ? -1 : 1);

        settings.setValue("unitSystem", static_cast<int>(units));
        settings.setValue("defaultTolerance", (std::isfinite(defaultTol) && defaultTol > 0.0) ? defaultTol : 0.025);
        settings.setValue("audioEnabled", audioEnabled);
        settings.setValue("isDarkMode", isDarkMode);
        settings.sync();
    }

    void AppSettings::resetToDefaults() {
        QSettings settings("JLS Machine", "OpenCMM");
        settings.clear();
        settings.sync();
    }

} // namespace OpenCMM