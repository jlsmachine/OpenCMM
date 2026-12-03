// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later

#include "hal/PicoSerialController.h"
#include <QCoreApplication>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

namespace {
    bool approx(double a, double b, double tol = 1e-6) {
        return std::isfinite(a) && std::abs(a - b) <= tol;
    }
}

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    using namespace OpenCMM;

    int failures = 0;
    auto check = [&](bool cond, const char* msg) {
        if (!cond) {
            std::cerr << "[FAIL] " << msg << "\n";
            ++failures;
        }
        else {
            std::cout << "[PASS] " << msg << "\n";
        }
    };

    PicoSerialController ctrl;
    std::vector<Position3D> positions;
    std::vector<Position3D> hits;

    QObject::connect(&ctrl, &ICmmController::positionUpdated, [&](const Position3D& p) {
        positions.push_back(p);
    });
    QObject::connect(&ctrl, &ICmmController::probeTriggered, [&](const Position3D& h) {
        hits.push_back(h);
    });

    // 1. Axis calibration (Helmel 0.5 um 4x scale, inverted Y sign, invalid NaN/<=0 ignored)
    ctrl.setAxisCalibration(Eigen::Vector3d(0.0005, 0.0005, 0.0005), Eigen::Vector3i(1, -1, 1));
    ctrl.setAxisCalibration(Eigen::Vector3d(-1.0, std::numeric_limits<double>::quiet_NaN(), 0.0), Eigen::Vector3i(1, -1, 1));

    // 2. Chunked JSON framing across multiple reads
    ctrl.processIncomingBytes("{\"type\":\"dro\",\"x\":2000,");
    check(positions.empty(), "Partial JSON fragment does not emit prematurely");
    ctrl.processIncomingBytes("\"y\":4000,\"z\":-6000,\"probe\":0}\n");
    check(positions.size() == 1 &&
        approx(positions.back().x, 1.0) &&
        approx(positions.back().y, -2.0) &&
        approx(positions.back().z, -3.0),
        "Chunked DRO packet parses with 0.5 um scale and inverted Y sign");

    // 3. Software zeroAxes() tare does not double-zero when hardware counts stay monotonic
    ctrl.zeroAxes();
    check(positions.size() == 2 &&
        approx(positions.back().x, 0.0) &&
        approx(positions.back().y, 0.0) &&
        approx(positions.back().z, 0.0),
        "zeroAxes() immediately emits (0, 0, 0)");

    ctrl.processIncomingBytes("{\"type\":\"dro\",\"x\":2200,\"y\":4000,\"z\":-6000,\"probe\":0}\n");
    check(approx(positions.back().x, 0.1) &&
        approx(positions.back().y, 0.0) &&
        approx(positions.back().z, 0.0),
        "Post-zero DRO tracks delta from monotonic hardware counters without jumping to -offset");

    // 4. Typed protocol deduplication: dro with probe=1 must NOT double-fire with hit id=1
    ctrl.processIncomingBytes("{\"type\":\"dro\",\"x\":2200,\"y\":4000,\"z\":-6000,\"probe\":1}\n");
    check(hits.empty(), "Typed DRO packet with probe=1 does not emit duplicate probeTriggered");

    ctrl.processIncomingBytes("{\"type\":\"hit\",\"event\":\"hit\",\"id\":1,\"x\":2200,\"y\":4000,\"z\":-6000,\"probe\":1}\n");
    check(hits.size() == 1 && approx(hits.back().x, 0.1),
        "Typed hit id=1 emits probeTriggered once");

    ctrl.processIncomingBytes("{\"type\":\"hit\",\"event\":\"hit\",\"id\":1,\"x\":2200,\"y\":4000,\"z\":-6000,\"probe\":1}\n");
    check(hits.size() == 1, "Duplicate hit id=1 is deduplicated");

    // 5. Boot banner resets hit deduplication state after Pico reboot
    ctrl.processIncomingBytes("{\"type\":\"boot\",\"fw\":\"OpenCMM-Pico2\",\"ver\":\"2.0\",\"quadrature\":\"4x\"}\n");
    ctrl.processIncomingBytes("{\"type\":\"hit\",\"event\":\"hit\",\"id\":1,\"x\":2400,\"y\":4000,\"z\":-6000,\"probe\":1}\n");
    check(hits.size() == 2 && approx(hits.back().x, 0.2),
        "Firmware boot banner resets m_lastHitId so post-reboot hit id=1 is accepted");

    // 6. Control replies (pong, ack, status) do not corrupt DRO position
    const size_t posBeforeCtrl = positions.size();
    ctrl.processIncomingBytes("{\"type\":\"pong\"}\n{\"type\":\"ack\",\"cmd\":\"STREAM_ON\"}\n{\"type\":\"status\",\"x\":999999}\n");
    check(positions.size() == posBeforeCtrl, "pong/ack/status packets do not alter DRO position");

    // 7. Oversized malformed buffer (>64 KB without newline) is safely bounded and recovers
    QByteArray garbage(70000, 'X');
    ctrl.processIncomingBytes(garbage);
    ctrl.processIncomingBytes("{\"type\":\"dro\",\"x\":2600,\"y\":4000,\"z\":-6000,\"probe\":0}\n");
    check(approx(positions.back().x, 0.3),
        "Oversized garbage buffer is discarded without OOM and recovers on next valid JSON line");

    // 8. Legacy untyped JSON stream still supports rising-edge probe trigger
    ctrl.processIncomingBytes("{\"x\":2600,\"y\":4000,\"z\":-6000,\"probe\":0}\n");
    ctrl.processIncomingBytes("{\"x\":2600,\"y\":4000,\"z\":-6000,\"probe\":1}\n");
    ctrl.processIncomingBytes("{\"x\":2600,\"y\":4000,\"z\":-6000,\"probe\":1}\n");
    check(hits.size() == 3, "Legacy untyped JSON emits once on 0->1 probe rising edge");

    // 9. Extreme int32_t difference uses int64_t without signed overflow UB
    ctrl.setAxisCalibration(Eigen::Vector3d(1.0, 1.0, 1.0), Eigen::Vector3i(1, 1, 1));
    ctrl.processIncomingBytes("{\"type\":\"dro\",\"x\":2000000000,\"y\":0,\"z\":0,\"probe\":0}\n");
    ctrl.zeroAxes();
    ctrl.processIncomingBytes("{\"type\":\"dro\",\"x\":-2000000000,\"y\":0,\"z\":0,\"probe\":0}\n");
    check(approx(positions.back().x, -4000000000.0, 1.0),
        "int64_t offset subtraction avoids signed 32-bit overflow across +/-2e9 counts");

    if (failures > 0) {
        std::cerr << failures << " PicoSerialController test(s) failed.\n";
        return 1;
    }
    std::cout << "All PicoSerialController HAL unit tests passed.\n";
    return 0;
}
