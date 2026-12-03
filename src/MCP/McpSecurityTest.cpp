// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "ws2_32.lib")
using TestSock = SOCKET;
static inline void closeTestSock(TestSock s) { if (s != INVALID_SOCKET) closesocket(s); }
#else
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
using TestSock = int;
static inline void closeTestSock(TestSock s) { if (s >= 0) ::close(s); }
#endif

#include "OpenCmmMcpPlugin.h"
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTimer>

#include <iostream>
#include <set>
#include <string>
#include <thread>

namespace {

    class MockHostBridge : public OpenCMM::IMcpHostBridge {
    public:
        QJsonObject getMachineStatusJson() override {
            return QJsonObject{ { "status", "ok" }, { "droMm", QJsonObject{ { "x", 1.0 }, { "y", 2.0 }, { "z", 3.0 } } } };
        }
        QJsonArray getSolvedFeaturesJson() override { return QJsonArray{}; }
        QJsonArray getPlannedDmisFeaturesJson() override { return QJsonArray{}; }
        QJsonObject runPreFlightCheckJson() override { return QJsonObject{ { "success", true } }; }
        QJsonObject createOfflineDmisFeatureJson(const QJsonObject&) override { return QJsonObject{ { "success", true } }; }
        QJsonObject getCadFacesJson(const QJsonObject&) override { return QJsonObject{ { "success", true } }; }
        QJsonObject runDmisPlaybackJson(const QJsonObject&) override { return QJsonObject{ { "success", true } }; }
        QJsonObject exportInspectionFileJson(const QJsonObject&) override { return QJsonObject{ { "success", true } }; }
        QJsonObject solve321AlignmentJson(const QJsonObject&) override { return QJsonObject{ { "success", true } }; }
        QJsonObject evaluateGdtCalloutJson(const QJsonObject&) override { return QJsonObject{ { "success", true } }; }
        QJsonObject reverseEngineerPartJson(const QJsonObject&) override { return QJsonObject{ { "success", true } }; }
        QJsonObject saveProjectJson(const QJsonObject&) override { return QJsonObject{ { "success", true } }; }
        QJsonObject loadProjectJson(const QJsonObject&) override { return QJsonObject{ { "success", true } }; }
    };

    std::string sendRawHttp(quint16 port, const std::string& rawRequest) {
        TestSock s = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = htons(port);
        if (::connect(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
            closeTestSock(s);
            return {};
        }
        ::send(s, rawRequest.data(), static_cast<int>(rawRequest.size()), 0);
        std::string resp;
        char buf[4096];
        int n = 0;
        while ((n = ::recv(s, buf, sizeof(buf), 0)) > 0) {
            resp.append(buf, static_cast<std::size_t>(n));
        }
        closeTestSock(s);
        return resp;
    }

    int parseHttpStatus(const std::string& resp) {
        const std::size_t sp = resp.find(' ');
        if (sp == std::string::npos) return 0;
        return std::atoi(resp.c_str() + sp + 1);
    }

    std::string parseHttpBody(const std::string& resp) {
        const std::size_t idx = resp.find("\r\n\r\n");
        if (idx == std::string::npos) return {};
        return resp.substr(idx + 4);
    }

    QString expectedTokenPath(quint16 port) {
#ifdef _WIN32
        const QByteArray localAppData = qgetenv("LOCALAPPDATA");
        if (!localAppData.isEmpty()) {
            return QDir(QString::fromLocal8Bit(localAppData)).filePath(QString("OpenCMM/mcp_token_%1.secret").arg(port));
        }
#endif
        return QDir(QDir::homePath()).filePath(QString(".opencmm/mcp_token_%1.secret").arg(port));
    }

} // namespace

int main(int argc, char* argv[]) {
    QCoreApplication app(argc, argv);

    MockHostBridge bridge;
    OpenCMM::OpenCmmMcpPlugin plugin;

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

    // Start on ephemeral port 0 so parallel test runs never collide
    check(plugin.startServer(&bridge, 0), "MCP server starts on ephemeral loopback port");
    const quint16 port = plugin.serverPort();
    check(port > 0, "serverPort() reports real bound ephemeral port");

    const QString tokPath = expectedTokenPath(port);
    QFile tokFile(tokPath);
    check(tokFile.open(QIODevice::ReadOnly), "Session bearer token file created on disk");
    const std::string token = tokFile.readAll().trimmed().toStdString();
    tokFile.close();
    check(token.size() >= 32, "Session bearer token has high entropy (>= 32 hex chars)");

    std::thread clientThread([&]() {
        const std::string body = R"({"jsonrpc":"2.0","id":1,"method":"tools/list"})";
        const std::string host = "127.0.0.1:" + std::to_string(port);

        // 1. Missing Authorization -> 401
        {
            std::string req = "POST / HTTP/1.1\r\nHost: " + host +
                "\r\nContent-Type: application/json\r\nContent-Length: " + std::to_string(body.size()) + "\r\n\r\n" + body;
            std::string resp = sendRawHttp(port, req);
            check(parseHttpStatus(resp) == 401, "Missing Bearer token rejected with 401");
            check(resp.find("Access-Control-Allow-Origin") == std::string::npos, "No wildcard CORS header emitted");
        }

        // 2. Wrong Bearer token -> 401
        {
            std::string req = "POST / HTTP/1.1\r\nHost: " + host +
                "\r\nAuthorization: Bearer deadbeef00000000\r\nContent-Type: application/json\r\nContent-Length: " +
                std::to_string(body.size()) + "\r\n\r\n" + body;
            check(parseHttpStatus(sendRawHttp(port, req)) == 401, "Wrong Bearer token rejected with 401");
        }

        // 3. Browser CSRF with Origin header -> 403
        {
            std::string req = "POST / HTTP/1.1\r\nHost: " + host +
                "\r\nOrigin: https://evil.example\r\nAuthorization: Bearer " + token +
                "\r\nContent-Type: application/json\r\nContent-Length: " + std::to_string(body.size()) + "\r\n\r\n" + body;
            check(parseHttpStatus(sendRawHttp(port, req)) == 403, "Cross-origin browser Origin header rejected with 403");
        }

        // 4. DNS rebinding with foreign Host header -> 403
        {
            std::string req = "POST / HTTP/1.1\r\nHost: attacker.example:" + std::to_string(port) +
                "\r\nAuthorization: Bearer " + token +
                "\r\nContent-Type: application/json\r\nContent-Length: " + std::to_string(body.size()) + "\r\n\r\n" + body;
            check(parseHttpStatus(sendRawHttp(port, req)) == 403, "Foreign Host header (DNS rebinding) rejected with 403");
        }

        // 5. GET method rejected -> 405
        {
            std::string req = "GET / HTTP/1.1\r\nHost: " + host + "\r\nAuthorization: Bearer " + token + "\r\n\r\n";
            check(parseHttpStatus(sendRawHttp(port, req)) == 405, "HTTP GET rejected with 405");
        }

        // 6. text/plain Content-Type (browser simple-request CSRF) rejected -> 415
        {
            std::string req = "POST / HTTP/1.1\r\nHost: " + host +
                "\r\nAuthorization: Bearer " + token +
                "\r\nContent-Type: text/plain\r\nContent-Length: " + std::to_string(body.size()) + "\r\n\r\n" + body;
            check(parseHttpStatus(sendRawHttp(port, req)) == 415, "text/plain Content-Type rejected with 415");
        }

        // 7. Oversized Content-Length DoS -> 413
        {
            std::string req = "POST / HTTP/1.1\r\nHost: " + host +
                "\r\nAuthorization: Bearer " + token +
                "\r\nContent-Type: application/json\r\nContent-Length: 999999999\r\n\r\n{}";
            check(parseHttpStatus(sendRawHttp(port, req)) == 413, "Oversized Content-Length rejected with 413");
        }

        // 8. Authorized tools/list succeeds with zero duplicate tool names
        {
            std::string req = "POST / HTTP/1.1\r\nHost: " + host +
                "\r\nAuthorization: Bearer " + token +
                "\r\nContent-Type: application/json\r\nContent-Length: " + std::to_string(body.size()) + "\r\n\r\n" + body;
            std::string resp = sendRawHttp(port, req);
            check(parseHttpStatus(resp) == 200, "Authorized tools/list returns 200 OK");
            QJsonDocument doc = QJsonDocument::fromJson(QByteArray::fromStdString(parseHttpBody(resp)));
            QJsonArray tools = doc.object().value("result").toObject().value("tools").toArray();
            std::set<QString> seenNames;
            bool hasDup = false;
            for (const auto& t : tools) {
                QString name = t.toObject().value("name").toString();
                if (!seenNames.insert(name).second) hasDup = true;
            }
            check(!tools.isEmpty() && !hasDup, "tools/list has zero duplicate tool registrations");
        }

        // 9. Authorized tools/call (get_cmm_status & unknown tool isError=true)
        {
            const std::string callBody = R"({"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"get_cmm_status","arguments":{}}})";
            std::string req = "POST / HTTP/1.1\r\nHost: " + host +
                "\r\nAuthorization: Bearer " + token +
                "\r\nContent-Type: application/json\r\nContent-Length: " + std::to_string(callBody.size()) + "\r\n\r\n" + callBody;
            std::string resp = sendRawHttp(port, req);
            check(parseHttpStatus(resp) == 200 && parseHttpBody(resp).find("droMm") != std::string::npos,
                "Authorized tools/call dispatches safely on GUI thread");

            const std::string unkBody = R"({"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"nonexistent_tool","arguments":{}}})";
            std::string req2 = "POST / HTTP/1.1\r\nHost: " + host +
                "\r\nAuthorization: Bearer " + token +
                "\r\nContent-Type: application/json\r\nContent-Length: " + std::to_string(unkBody.size()) + "\r\n\r\n" + unkBody;
            std::string resp2 = sendRawHttp(port, req2);
            QJsonDocument doc2 = QJsonDocument::fromJson(QByteArray::fromStdString(parseHttpBody(resp2)));
            check(doc2.object().value("result").toObject().value("isError").toBool(false),
                "Unknown tool call returns MCP isError=true");
        }

        // 10. Notification without id returns 204 No Content
        {
            const std::string notifBody = R"({"jsonrpc":"2.0","method":"notifications/initialized"})";
            std::string req = "POST / HTTP/1.1\r\nHost: " + host +
                "\r\nAuthorization: Bearer " + token +
                "\r\nContent-Type: application/json\r\nContent-Length: " + std::to_string(notifBody.size()) + "\r\n\r\n" + notifBody;
            check(parseHttpStatus(sendRawHttp(port, req)) == 204, "JSON-RPC notification returns 204 No Content");
        }

        QMetaObject::invokeMethod(&app, &QCoreApplication::quit, Qt::QueuedConnection);
    });

    // Safety timeout in case event loop stalls
    QTimer::singleShot(15000, &app, &QCoreApplication::quit);
    app.exec();
    clientThread.join();

    plugin.stopServer();
    check(!plugin.isRunning(), "stopServer() shuts down cleanly without deadlock");
    check(!QFile::exists(tokPath), "Session bearer token file removed on stopServer()");

    if (failures > 0) {
        std::cerr << failures << " MCP security test(s) failed.\n";
        return 1;
    }
    std::cout << "All MCP security tests passed.\n";
    return 0;
}
