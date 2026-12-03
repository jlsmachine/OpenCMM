// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later
#include "hal/PicoSerialController.h"
#include <nlohmann/json.hpp>
#include <cmath>

namespace OpenCMM {

    namespace {
        constexpr qsizetype MAX_SERIAL_BUFFER_BYTES = 65536;
    }

    PicoSerialController::PicoSerialController(QObject* parent)
        : ICmmController(parent),
        m_serial(new QSerialPort(this)) {
        connect(m_serial, &QSerialPort::readyRead, this, &PicoSerialController::onReadyRead);
        connect(m_serial, &QSerialPort::errorOccurred, this, &PicoSerialController::onSerialError);
    }

    PicoSerialController::~PicoSerialController() {
        if (m_serial && m_serial->isOpen()) {
            m_serial->blockSignals(true);
            m_serial->close();
        }
    }

    void PicoSerialController::setAxisCalibration(const Eigen::Vector3d& scaleMm, const Eigen::Vector3i& sign) {
        if (std::isfinite(scaleMm.x()) && scaleMm.x() > 0.0) m_scaleMm.x() = scaleMm.x();
        if (std::isfinite(scaleMm.y()) && scaleMm.y() > 0.0) m_scaleMm.y() = scaleMm.y();
        if (std::isfinite(scaleMm.z()) && scaleMm.z() > 0.0) m_scaleMm.z() = scaleMm.z();

        m_sign.x() = (sign.x() < 0) ? -1 : 1;
        m_sign.y() = (sign.y() < 0) ? -1 : 1;
        m_sign.z() = (sign.z() < 0) ? -1 : 1;
    }

    bool PicoSerialController::connectToPort(const QString& portName, int baudRate) {
        if (!m_serial) return false;
        if (m_serial->isOpen()) {
            m_serial->close();
        }

        m_serial->setPortName(portName);
        m_serial->setBaudRate(baudRate);
        m_serial->setDataBits(QSerialPort::Data8);
        m_serial->setParity(QSerialPort::NoParity);
        m_serial->setStopBits(QSerialPort::OneStop);
        m_serial->setFlowControl(QSerialPort::NoFlowControl);

        if (m_serial->open(QIODevice::ReadWrite)) {
            m_serial->setDataTerminalReady(true);
            m_serial->setRequestToSend(true);
            m_buffer.clear();
            m_rawX = 0;
            m_rawY = 0;
            m_rawZ = 0;
            m_offsetX = 0;
            m_offsetY = 0;
            m_offsetZ = 0;
            m_lastProbeState = false;
            m_lastHitId = -1;

            m_serial->write("STREAM_ON\n");

            emit connectionStatusChanged(true, "Connected to Pico 2 on " + portName);
            return true;
        }

        emit connectionStatusChanged(false, "Failed to open " + portName + ": " + m_serial->errorString());
        return false;
    }

    void PicoSerialController::disconnectFromPort() {
        if (m_serial && m_serial->isOpen()) {
            m_serial->close();
            emit connectionStatusChanged(false, "Disconnected from serial port.");
        }
    }

    bool PicoSerialController::isConnected() const {
        return m_serial && m_serial->isOpen();
    }

    void PicoSerialController::zeroAxes() {
        // Software tare only: keep hardware encoder counts monotonic so DRO does not
        // double-zero and jump to -m_offsetX when an async firmware ZERO arrives.
        m_offsetX = m_rawX;
        m_offsetY = m_rawY;
        m_offsetZ = m_rawZ;

        Position3D zeroPos{ 0.0, 0.0, 0.0 };
        emit positionUpdated(zeroPos);
    }

    void PicoSerialController::sendRawCommand(const QString& cmd) {
        if (!isConnected()) return;
        QByteArray payload = cmd.trimmed().toUtf8() + "\n";
        m_serial->write(payload);
        emit rawLineReceived("TX >> " + cmd.trimmed());
    }

    void PicoSerialController::onReadyRead() {
        if (!m_serial || !m_serial->isOpen()) {
            return;
        }
        processIncomingBytes(m_serial->readAll());
    }

    void PicoSerialController::processIncomingBytes(const QByteArray& chunk) {
        if (chunk.isEmpty()) {
            return;
        }
        m_buffer.append(chunk);
        if (m_buffer.size() > MAX_SERIAL_BUFFER_BYTES) {
            // Prevent unbounded memory growth from malformed streams lacking '\n'
            const qsizetype lastNl = m_buffer.lastIndexOf('\n');
            if (lastNl >= 0) {
                m_buffer.remove(0, lastNl + 1);
            }
            else {
                m_buffer.clear();
                return;
            }
        }

        qsizetype start = 0;
        qsizetype newlineIdx = -1;
        while ((newlineIdx = m_buffer.indexOf('\n', start)) != -1) {
            QByteArray line = m_buffer.mid(start, newlineIdx - start).trimmed();
            start = newlineIdx + 1;
            if (!line.isEmpty()) {
                emit rawLineReceived(QString::fromUtf8(line));
                parseJsonLine(line);
            }
        }
        if (start > 0) {
            m_buffer.remove(0, start);
        }
    }

    void PicoSerialController::parseJsonLine(const QByteArray& line) {
        try {
            auto j = nlohmann::json::parse(line.constBegin(), line.constEnd());
            if (!j.is_object()) {
                return;
            }

            const std::string msgType = j.value("type", "");
            if (msgType == "pong" || msgType == "ack" || msgType == "status") {
                return;
            }
            if (msgType == "hello" || msgType == "boot") {
                // Firmware restarted: reset hit deduplication state
                m_lastHitId = -1;
                m_lastProbeState = false;
                return;
            }

            const bool hasCoords = j.contains("x") || j.contains("y") || j.contains("z");
            if (!hasCoords && msgType != "dro" && msgType != "hit") {
                return;
            }

            if (j.contains("x")) m_rawX = j["x"].get<int32_t>();
            if (j.contains("y")) m_rawY = j["y"].get<int32_t>();
            if (j.contains("z")) m_rawZ = j["z"].get<int32_t>();

            const int64_t dx = static_cast<int64_t>(m_rawX) - static_cast<int64_t>(m_offsetX);
            const int64_t dy = static_cast<int64_t>(m_rawY) - static_cast<int64_t>(m_offsetY);
            const int64_t dz = static_cast<int64_t>(m_rawZ) - static_cast<int64_t>(m_offsetZ);

            Position3D pos{
                static_cast<double>(dx) * m_scaleMm.x() * m_sign.x(),
                static_cast<double>(dy) * m_scaleMm.y() * m_sign.y(),
                static_cast<double>(dz) * m_scaleMm.z() * m_sign.z()
            };

            emit positionUpdated(pos);

            bool probeTriggeredNow = false;
            const std::string eventType = j.value("event", "");
            if (msgType == "hit" || eventType == "hit") {
                probeTriggeredNow = true;
                const int hitId = j.value("id", -1);
                if (hitId == -1 || hitId != m_lastHitId) {
                    m_lastHitId = hitId;
                    emit probeTriggered(pos);
                }
                m_lastProbeState = true;
                emit rawCountsUpdated(m_rawX, m_rawY, m_rawZ, probeTriggeredNow);
                return;
            }

            if (j.contains("probe")) {
                if (j["probe"].is_boolean()) {
                    probeTriggeredNow = j["probe"].get<bool>();
                }
                else if (j["probe"].is_number_integer()) {
                    probeTriggeredNow = (j["probe"].get<int>() != 0);
                }

                // In Pico typed protocol ("type":"dro"), explicit "type":"hit" packets are the sole
                // authoritative probe-hit trigger to avoid duplicate hit emissions per touch.
                // Only use rising-edge detection on untyped legacy JSON streams.
                if (msgType.empty() && probeTriggeredNow && !m_lastProbeState) {
                    emit probeTriggered(pos);
                }
                m_lastProbeState = probeTriggeredNow;
            }

            emit rawCountsUpdated(m_rawX, m_rawY, m_rawZ, probeTriggeredNow);
        }
        catch (...) {
            // Ignore malformed serial fragments
        }
    }

    void PicoSerialController::onSerialError(QSerialPort::SerialPortError error) {
        const bool isFatal =
            error == QSerialPort::ResourceError ||
            error == QSerialPort::ReadError ||
            error == QSerialPort::WriteError ||
            error == QSerialPort::DeviceNotFoundError ||
            error == QSerialPort::PermissionError;

        if (isFatal && m_serial && m_serial->isOpen()) {
            const QString errStr = m_serial->errorString();
            m_serial->close();
            emit connectionStatusChanged(false, "Serial port error: " + errStr);
        }
    }

} // namespace OpenCMM