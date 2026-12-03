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
using SocketHandle = SOCKET;
static constexpr SocketHandle kInvalidSocket = INVALID_SOCKET;
static inline void closeSocket(SocketHandle s) { if (s != INVALID_SOCKET) closesocket(s); }
static inline void shutdownSocketBoth(SocketHandle s) { if (s != INVALID_SOCKET) shutdown(s, SD_BOTH); }
static inline void shutdownSocketSend(SocketHandle s) { if (s != INVALID_SOCKET) shutdown(s, SD_SEND); }
#else
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
using SocketHandle = int;
static constexpr SocketHandle kInvalidSocket = -1;
static inline void closeSocket(SocketHandle s) { if (s >= 0) ::close(s); }
static inline void shutdownSocketBoth(SocketHandle s) { if (s >= 0) ::shutdown(s, SHUT_RDWR); }
static inline void shutdownSocketSend(SocketHandle s) { if (s >= 0) ::shutdown(s, SHUT_WR); }
#endif

#include "OpenCmmMcpPlugin.h"
#include <QJsonDocument>
#include <QJsonArray>
#include <QCoreApplication>
#include <QThread>
#include <QDir>
#include <QFile>
#include <QRandomGenerator>
#include <QSaveFile>
#include <QStandardPaths>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace OpenCMM {

    namespace {
        constexpr int kMaxConcurrentClients = 16;
        constexpr int kMaxHeaderBytes = 16 * 1024;
        constexpr qint64 kMaxBodyBytes = 4 * 1024 * 1024; // 4 MB cap
        constexpr int kSocketTimeoutMs = 15000;
        constexpr int kGuiDispatchTimeoutSec = 60;

        bool setSocketTimeouts(SocketHandle s, int timeoutMs) {
#ifdef _WIN32
            DWORD tv = static_cast<DWORD>(timeoutMs);
            bool ok1 = setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&tv), sizeof(tv)) == 0;
            bool ok2 = setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&tv), sizeof(tv)) == 0;
            return ok1 && ok2;
#else
            struct timeval tv{};
            tv.tv_sec = timeoutMs / 1000;
            tv.tv_usec = (timeoutMs % 1000) * 1000;
            bool ok1 = setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) == 0;
            bool ok2 = setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv)) == 0;
            return ok1 && ok2;
#endif
        }

        bool sendAll(SocketHandle s, const char* data, qsizetype len) {
            qsizetype sentTotal = 0;
            while (sentTotal < len) {
                const int chunk = static_cast<int>(std::min<qsizetype>(len - sentTotal, 65536));
                const int n = ::send(s, data + sentTotal, chunk, 0);
                if (n <= 0) {
                    return false;
                }
                sentTotal += n;
            }
            return true;
        }

        bool constantTimeEquals(const QByteArray& a, const QByteArray& b) {
            if (a.size() != b.size() || a.isEmpty()) return false;
            unsigned char diff = 0;
            for (qsizetype i = 0; i < a.size(); ++i) {
                diff |= static_cast<unsigned char>(a[i] ^ b[i]);
            }
            return diff == 0;
        }

        QByteArray generateSessionToken() {
            const QByteArray envTok = qgetenv("OPENCMM_MCP_TOKEN").trimmed();
            if (envTok.size() >= 16) {
                return envTok;
            }
            quint32 raw[8];
            QRandomGenerator::system()->fillRange(raw);
            return QByteArray(reinterpret_cast<const char*>(raw), sizeof(raw)).toHex();
        }

        QString resolveTokenFilePath(quint16 port) {
            QString baseDir;
#ifdef _WIN32
            const QByteArray localAppData = qgetenv("LOCALAPPDATA");
            if (!localAppData.isEmpty()) {
                baseDir = QDir(QString::fromLocal8Bit(localAppData)).filePath("OpenCMM");
            }
#else
            const QByteArray xdgRuntime = qgetenv("XDG_RUNTIME_DIR");
            if (!xdgRuntime.isEmpty()) {
                baseDir = QDir(QString::fromLocal8Bit(xdgRuntime)).filePath("opencmm");
            }
#endif
            if (baseDir.isEmpty()) {
                baseDir = QDir(QDir::homePath()).filePath(".opencmm");
            }
            QDir().mkpath(baseDir);
            return QDir(baseDir).filePath(QString("mcp_token_%1.secret").arg(port));
        }

        bool writeTokenFile(const QString& path, const QByteArray& token) {
            QSaveFile f(path);
            if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
                return false;
            }
            f.setPermissions(QFileDevice::ReadOwner | QFileDevice::WriteOwner);
            if (f.write(token) != token.size()) {
                f.cancelWriting();
                return false;
            }
            if (!f.commit()) {
                return false;
            }
#ifndef _WIN32
            ::chmod(path.toLocal8Bit().constData(), 0600);
#endif
            return true;
        }

        void sendHttpResponse(SocketHandle s, int statusCode, const char* statusText, const QByteArray& jsonBody = QByteArray()) {
            QByteArray pkt;
            pkt.append("HTTP/1.1 " + QByteArray::number(statusCode) + " " + statusText + "\r\n");
            pkt.append("Cache-Control: no-store\r\n");
            pkt.append("X-Content-Type-Options: nosniff\r\n");
            if (!jsonBody.isEmpty()) {
                pkt.append("Content-Type: application/json; charset=utf-8\r\n");
            }
            pkt.append("Content-Length: " + QByteArray::number(jsonBody.size()) + "\r\n");
            pkt.append("Connection: close\r\n\r\n");
            pkt.append(jsonBody);
            sendAll(s, pkt.constData(), pkt.size());
        }

        QByteArray makeJsonRpcError(int code, const QString& message, const QJsonValue& idVal = QJsonValue::Null) {
            QJsonObject resp;
            resp["jsonrpc"] = "2.0";
            resp["id"] = idVal;
            resp["error"] = QJsonObject{
                { "code", code },
                { "message", message }
            };
            return QJsonDocument(resp).toJson(QJsonDocument::Compact);
        }

        struct PendingGuiCall {
            std::mutex mutex;
            std::condition_variable cv;
            bool done = false;
            bool cancelled = false;
            QJsonObject response;
        };

        struct ServerState {
            std::mutex mutex;
            OpenCmmMcpPlugin* owner = nullptr;
            IMcpHostBridge* bridge = nullptr;
            bool stopping = false;
            QByteArray authToken;
            quint16 port = 8765;

            std::vector<SocketHandle> activeSockets;
            std::vector<std::shared_ptr<PendingGuiCall>> pendingCalls;

            void registerSocket(SocketHandle s) {
                std::lock_guard<std::mutex> lock(mutex);
                activeSockets.push_back(s);
            }

            void unregisterSocket(SocketHandle s) {
                std::lock_guard<std::mutex> lock(mutex);
                activeSockets.erase(
                    std::remove(activeSockets.begin(), activeSockets.end(), s),
                    activeSockets.end()
                );
            }

            void registerPendingCall(const std::shared_ptr<PendingGuiCall>& call) {
                std::lock_guard<std::mutex> lock(mutex);
                pendingCalls.push_back(call);
            }

            void unregisterPendingCall(const std::shared_ptr<PendingGuiCall>& call) {
                std::lock_guard<std::mutex> lock(mutex);
                pendingCalls.erase(
                    std::remove(pendingCalls.begin(), pendingCalls.end(), call),
                    pendingCalls.end()
                );
            }

            void signalStopAndAbortAll() {
                std::vector<SocketHandle> socketsCopy;
                std::vector<std::shared_ptr<PendingGuiCall>> callsCopy;
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    stopping = true;
                    bridge = nullptr;
                    owner = nullptr;
                    socketsCopy = activeSockets;
                    callsCopy = pendingCalls;
                }
                for (SocketHandle s : socketsCopy) {
                    shutdownSocketBoth(s);
                    closeSocket(s);
                }
                for (const auto& call : callsCopy) {
                    {
                        std::lock_guard<std::mutex> cLock(call->mutex);
                        call->cancelled = true;
                        call->done = true;
                    }
                    call->cv.notify_all();
                }
            }
        };
    } // namespace

    class OpenCmmMcpPluginPrivate {
    public:
        explicit OpenCmmMcpPluginPrivate(OpenCmmMcpPlugin* owner) : m_owner(owner) {
#ifdef _WIN32
            WSADATA wsaData{};
            if (WSAStartup(MAKEWORD(2, 2), &wsaData) == 0) {
                m_wsaInitialized = true;
            }
#else
            m_wsaInitialized = true;
#endif
        }

        ~OpenCmmMcpPluginPrivate() {
            stopServer();
#ifdef _WIN32
            if (m_wsaInitialized) {
                WSACleanup();
            }
#endif
        }

        bool startServer(IMcpHostBridge* bridge, quint16 port) {
            stopServer();
            if (!m_wsaInitialized || !bridge) return false;
            if (bridge->bridgeAbiVersion() != IMcpHostBridge::BRIDGE_ABI_VERSION) return false;

            SocketHandle s = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
            if (s == kInvalidSocket) return false;

#ifdef _WIN32
            // Prevent local port hijacking on Windows (never use SO_REUSEADDR here)
            BOOL exclusive = TRUE;
            setsockopt(s, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, reinterpret_cast<const char*>(&exclusive), sizeof(exclusive));
#else
            int reuse = 1;
            setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
#endif

            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK); // 127.0.0.1 only
            addr.sin_port = htons(port);

            if (::bind(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
                closeSocket(s);
                return false;
            }

            // Query actual bound port (supports ephemeral port == 0)
            sockaddr_in boundAddr{};
#ifdef _WIN32
            int boundLen = sizeof(boundAddr);
#else
            socklen_t boundLen = sizeof(boundAddr);
#endif
            if (::getsockname(s, reinterpret_cast<sockaddr*>(&boundAddr), &boundLen) == 0) {
                m_port = ntohs(boundAddr.sin_port);
            }
            else {
                m_port = port;
            }

            if (::listen(s, SOMAXCONN) != 0) {
                closeSocket(s);
                return false;
            }

            const QByteArray sessionToken = generateSessionToken();
            m_tokenFilePath = resolveTokenFilePath(m_port);
            if (!writeTokenFile(m_tokenFilePath, sessionToken)) {
                closeSocket(s);
                m_tokenFilePath.clear();
                return false;
            }

            m_state = std::make_shared<ServerState>();
            m_state->owner = m_owner;
            m_state->bridge = bridge;
            m_state->authToken = sessionToken;
            m_state->port = m_port;

            m_listenSocket = s;
            m_running.store(true);
            m_acceptThread = std::thread(&OpenCmmMcpPluginPrivate::acceptLoop, this, m_state);
            return true;
        }

        void stopServer() {
            m_running.store(false);

            if (m_listenSocket != kInvalidSocket) {
                shutdownSocketBoth(m_listenSocket);
                closeSocket(m_listenSocket);
                m_listenSocket = kInvalidSocket;
            }

            if (m_state) {
                m_state->signalStopAndAbortAll();
            }

            if (m_acceptThread.joinable()) {
                m_acceptThread.join();
            }

            // Join all tracked worker threads cleanly (all sockets & pending waits already aborted)
            std::vector<WorkerEntry> workersToJoin;
            {
                std::lock_guard<std::mutex> lock(m_workersMutex);
                workersToJoin.swap(m_workerThreads);
            }
            for (auto& w : workersToJoin) {
                if (w.thread.joinable()) {
                    w.thread.join();
                }
            }

            if (!m_tokenFilePath.isEmpty()) {
                QFile::remove(m_tokenFilePath);
                m_tokenFilePath.clear();
            }

            m_state.reset();
        }

        bool isRunning() const {
            return m_running.load();
        }

        quint16 serverPort() const {
            return m_port;
        }

        IMcpHostBridge* currentBridge() const {
            if (!m_state) return nullptr;
            std::lock_guard<std::mutex> lock(m_state->mutex);
            return m_state->bridge;
        }

    private:
        struct WorkerEntry {
            std::shared_ptr<std::atomic<bool>> finished;
            std::thread thread;
        };

        void reapFinishedWorkersLocked() {
            auto it = m_workerThreads.begin();
            while (it != m_workerThreads.end()) {
                if (it->finished->load()) {
                    if (it->thread.joinable()) {
                        it->thread.join();
                    }
                    it = m_workerThreads.erase(it);
                }
                else {
                    ++it;
                }
            }
        }

        void acceptLoop(std::shared_ptr<ServerState> state) {
            while (m_running.load()) {
                SocketHandle clientSock = ::accept(m_listenSocket, nullptr, nullptr);
                if (clientSock == kInvalidSocket) {
                    if (!m_running.load()) break;
                    continue;
                }

                if (m_activeClients.load() >= kMaxConcurrentClients) {
                    sendHttpResponse(clientSock, 503, "Service Unavailable",
                        makeJsonRpcError(-32003, "Too many concurrent MCP connections"));
                    shutdownSocketSend(clientSock);
                    closeSocket(clientSock);
                    continue;
                }

                m_activeClients.fetch_add(1);
                state->registerSocket(clientSock);

                auto doneFlag = std::make_shared<std::atomic<bool>>(false);
                std::lock_guard<std::mutex> lock(m_workersMutex);
                reapFinishedWorkersLocked();
                m_workerThreads.push_back(WorkerEntry{
                    doneFlag,
                    std::thread(&OpenCmmMcpPluginPrivate::handleClient, this, state, clientSock, doneFlag)
                });
            }
        }

        void handleClient(std::shared_ptr<ServerState> state, SocketHandle clientSock, std::shared_ptr<std::atomic<bool>> doneFlag) {
            struct Guard {
                std::shared_ptr<ServerState> st;
                SocketHandle sock;
                std::atomic<int>& active;
                std::shared_ptr<std::atomic<bool>> finished;
                ~Guard() {
                    st->unregisterSocket(sock);
                    shutdownSocketSend(sock);
                    closeSocket(sock);
                    active.fetch_sub(1);
                    finished->store(true);
                }
            } guard{ state, clientSock, m_activeClients, doneFlag };

            setSocketTimeouts(clientSock, kSocketTimeoutMs);

            // 1. Read HTTP request headers completely (bounded at kMaxHeaderBytes)
            QByteArray rawData;
            rawData.reserve(4096);
            char buf[8192];
            qsizetype headerEnd = -1;

            while (headerEnd < 0) {
                const int n = ::recv(clientSock, buf, sizeof(buf), 0);
                if (n <= 0) {
                    return;
                }
                rawData.append(buf, n);
                headerEnd = rawData.indexOf("\r\n\r\n");
                if (headerEnd < 0 && rawData.size() > kMaxHeaderBytes) {
                    sendHttpResponse(clientSock, 431, "Request Header Fields Too Large",
                        makeJsonRpcError(-32600, "HTTP headers exceed 16 KB limit"));
                    return;
                }
            }

            if (headerEnd > kMaxHeaderBytes) {
                sendHttpResponse(clientSock, 431, "Request Header Fields Too Large",
                    makeJsonRpcError(-32600, "HTTP headers exceed 16 KB limit"));
                return;
            }

            // 2. Parse request line & headers (only inside [0, headerEnd))
            const QByteArray headerBlock = rawData.left(headerEnd);
            const QList<QByteArray> lines = headerBlock.split('\n');
            if (lines.isEmpty()) {
                sendHttpResponse(clientSock, 400, "Bad Request",
                    makeJsonRpcError(-32600, "Malformed HTTP request"));
                return;
            }

            const QByteArray requestLine = lines[0].trimmed();
            const QList<QByteArray> reqParts = requestLine.split(' ');
            if (reqParts.size() < 2) {
                sendHttpResponse(clientSock, 400, "Bad Request",
                    makeJsonRpcError(-32600, "Malformed HTTP request line"));
                return;
            }

            const QByteArray method = reqParts[0].toUpper();
            if (method != "POST") {
                sendHttpResponse(clientSock, 405, "Method Not Allowed",
                    makeJsonRpcError(-32600, "Only HTTP POST is permitted"));
                return;
            }

            std::map<QByteArray, QByteArray> headers;
            for (int i = 1; i < lines.size(); ++i) {
                const QByteArray line = lines[i].trimmed();
                const qsizetype colon = line.indexOf(':');
                if (colon > 0) {
                    const QByteArray key = line.left(colon).trimmed().toLower();
                    const QByteArray val = line.mid(colon + 1).trimmed();
                    headers[key] = val;
                }
            }

            // 3. Anti-CSRF & Anti-DNS-Rebinding checks
            if (headers.count("origin")) {
                // Browsers attach Origin to cross-origin POSTs; local CLI/bridge clients do not.
                sendHttpResponse(clientSock, 403, "Forbidden",
                    makeJsonRpcError(-32001, "Cross-origin browser requests are forbidden"));
                return;
            }

            if (!headers.count("host")) {
                sendHttpResponse(clientSock, 400, "Bad Request",
                    makeJsonRpcError(-32600, "Missing Host header"));
                return;
            }
            const QByteArray hostLower = headers["host"].toLower();
            const QByteArray portBytes = QByteArray::number(state->port);
            const bool validHost =
                (hostLower == "127.0.0.1:" + portBytes) ||
                (hostLower == "localhost:" + portBytes) ||
                (hostLower == "127.0.0.1") ||
                (hostLower == "localhost");
            if (!validHost) {
                sendHttpResponse(clientSock, 403, "Forbidden",
                    makeJsonRpcError(-32001, "Invalid Host header"));
                return;
            }

            if (!headers.count("content-type") ||
                !headers["content-type"].toLower().startsWith("application/json")) {
                sendHttpResponse(clientSock, 415, "Unsupported Media Type",
                    makeJsonRpcError(-32600, "Content-Type must be application/json"));
                return;
            }

            // 4. Bearer token authentication (constant-time)
            if (!headers.count("authorization") || !headers["authorization"].startsWith("Bearer ")) {
                sendHttpResponse(clientSock, 401, "Unauthorized",
                    makeJsonRpcError(-32001, "Missing Bearer authorization token"));
                return;
            }
            const QByteArray providedToken = headers["authorization"].mid(7).trimmed();
            if (!constantTimeEquals(providedToken, state->authToken)) {
                sendHttpResponse(clientSock, 401, "Unauthorized",
                    makeJsonRpcError(-32001, "Invalid authorization token"));
                return;
            }

            // 5. Strict Content-Length framing (reject chunked / negative / oversized)
            if (headers.count("transfer-encoding")) {
                sendHttpResponse(clientSock, 501, "Not Implemented",
                    makeJsonRpcError(-32600, "Transfer-Encoding is not supported; send Content-Length"));
                return;
            }
            if (!headers.count("content-length")) {
                sendHttpResponse(clientSock, 411, "Length Required",
                    makeJsonRpcError(-32600, "Content-Length header is required"));
                return;
            }

            bool clOk = false;
            const qint64 contentLength = headers["content-length"].toLongLong(&clOk);
            if (!clOk || contentLength < 0) {
                sendHttpResponse(clientSock, 400, "Bad Request",
                    makeJsonRpcError(-32600, "Invalid Content-Length header"));
                return;
            }
            if (contentLength > kMaxBodyBytes) {
                sendHttpResponse(clientSock, 413, "Payload Too Large",
                    makeJsonRpcError(-32600, "Request body exceeds 4 MB limit"));
                return;
            }

            QByteArray payload = rawData.mid(headerEnd + 4);
            while (payload.size() < contentLength) {
                const qint64 remaining = contentLength - payload.size();
                const int toRead = static_cast<int>(std::min<qint64>(remaining, sizeof(buf)));
                const int more = ::recv(clientSock, buf, toRead, 0);
                if (more <= 0) {
                    sendHttpResponse(clientSock, 400, "Bad Request",
                        makeJsonRpcError(-32700, "Truncated request body"));
                    return;
                }
                payload.append(buf, more);
            }
            if (payload.size() > contentLength) {
                payload.truncate(static_cast<qsizetype>(contentLength));
            }
            payload = payload.trimmed();

            // 6. Parse JSON-RPC request
            QJsonParseError err;
            const QJsonDocument doc = QJsonDocument::fromJson(payload, &err);
            if (err.error != QJsonParseError::NoError || !doc.isObject()) {
                sendHttpResponse(clientSock, 400, "Bad Request",
                    makeJsonRpcError(-32700, "Parse error: " + err.errorString()));
                return;
            }

            // 7. Safely dispatch onto Qt GUI thread without BlockingQueuedConnection deadlock
            QCoreApplication* app = QCoreApplication::instance();
            if (!app) {
                sendHttpResponse(clientSock, 503, "Service Unavailable",
                    makeJsonRpcError(-32000, "OpenCMM application event loop unavailable"));
                return;
            }

            auto pending = std::make_shared<PendingGuiCall>();
            state->registerPendingCall(pending);

            const QJsonObject reqObj = doc.object();
            const bool posted = QMetaObject::invokeMethod(
                app,
                [state, pending, reqObj]() {
                    OpenCmmMcpPlugin* owner = nullptr;
                    {
                        std::lock_guard<std::mutex> lock(state->mutex);
                        if (!state->stopping && state->owner && state->bridge) {
                            owner = state->owner;
                        }
                    }
                    QJsonObject result;
                    bool cancelled = (owner == nullptr);
                    if (owner) {
                        // Safe on GUI thread: stopServer() also runs on GUI thread so owner/bridge stay alive
                        result = owner->handleJsonRpcRequest(reqObj);
                    }
                    {
                        std::lock_guard<std::mutex> cLock(pending->mutex);
                        pending->cancelled = cancelled;
                        pending->response = result;
                        pending->done = true;
                    }
                    pending->cv.notify_all();
                },
                Qt::QueuedConnection
            );

            if (!posted) {
                state->unregisterPendingCall(pending);
                sendHttpResponse(clientSock, 503, "Service Unavailable",
                    makeJsonRpcError(-32000, "Failed to schedule request on GUI thread"));
                return;
            }

            QJsonObject responseObj;
            bool cancelled = false;
            bool timedOut = false;
            {
                std::unique_lock<std::mutex> cLock(pending->mutex);
                const bool finished = pending->cv.wait_for(
                    cLock,
                    std::chrono::seconds(kGuiDispatchTimeoutSec),
                    [&]() { return pending->done; }
                );
                if (!finished) {
                    timedOut = true;
                }
                else {
                    cancelled = pending->cancelled;
                    responseObj = pending->response;
                }
            }
            state->unregisterPendingCall(pending);

            if (cancelled) {
                sendHttpResponse(clientSock, 503, "Service Unavailable",
                    makeJsonRpcError(-32000, "OpenCMM MCP server is shutting down"));
                return;
            }
            if (timedOut) {
                sendHttpResponse(clientSock, 504, "Gateway Timeout",
                    makeJsonRpcError(-32000, "Timed out waiting for OpenCMM GUI thread"));
                return;
            }

            // JSON-RPC notifications return an empty QJsonObject -> 204 No Content
            if (responseObj.isEmpty()) {
                sendHttpResponse(clientSock, 204, "No Content");
                return;
            }

            const QByteArray outBytes = QJsonDocument(responseObj).toJson(QJsonDocument::Compact);
            sendHttpResponse(clientSock, 200, "OK", outBytes);
        }

        OpenCmmMcpPlugin* m_owner = nullptr;
        std::shared_ptr<ServerState> m_state;
        SocketHandle m_listenSocket = kInvalidSocket;
        std::thread m_acceptThread;
        std::mutex m_workersMutex;
        std::vector<WorkerEntry> m_workerThreads;
        std::atomic<int> m_activeClients{ 0 };
        std::atomic<bool> m_running{ false };
        quint16 m_port = 8765;
        QString m_tokenFilePath;
        bool m_wsaInitialized = false;
    };

    OpenCmmMcpPlugin::OpenCmmMcpPlugin(QObject* parent)
        : QObject(parent), d(new OpenCmmMcpPluginPrivate(this)) {
    }

    OpenCmmMcpPlugin::~OpenCmmMcpPlugin() = default;

    bool OpenCmmMcpPlugin::startServer(IMcpHostBridge* bridge, quint16 port) {
        return d->startServer(bridge, port);
    }

    void OpenCmmMcpPlugin::stopServer() {
        d->stopServer();
    }

    bool OpenCmmMcpPlugin::isRunning() const {
        return d->isRunning();
    }

    quint16 OpenCmmMcpPlugin::serverPort() const {
        return d->serverPort();
    }

    QJsonObject OpenCmmMcpPlugin::handleJsonRpcRequest(const QJsonObject& req) {
        const QString method = req.value("method").toString();

        // Per JSON-RPC 2.0, a message without an "id" member is a notification and must not produce a reply
        if (!req.contains("id")) {
            return QJsonObject{};
        }

        const QJsonValue idVal = req.value("id");
        const QJsonObject params = req.value("params").toObject();

        QJsonObject resp;
        resp["jsonrpc"] = "2.0";
        resp["id"] = idVal;

        if (method == "initialize") {
            QJsonObject result;
            result["protocolVersion"] = "2024-11-05";
            result["serverInfo"] = QJsonObject{
                { "name", "OpenCMM-MCP-Server" },
                { "version", "1.1.0" }
            };
            result["capabilities"] = QJsonObject{
                { "tools", QJsonObject{} }
            };
            resp["result"] = result;
        }
        else if (method == "ping") {
            resp["result"] = QJsonObject{};
        }
        else if (method == "tools/list") {
            resp["result"] = buildToolsListResult();
        }
        else if (method == "tools/call") {
            resp["result"] = handleToolCall(params);
        }
        else {
            resp["error"] = QJsonObject{
                { "code", -32601 },
                { "message", "Method not found: " + method }
            };
        }
        return resp;
    }

    QJsonObject OpenCmmMcpPlugin::buildToolsListResult() const {
        QJsonArray tools;

        tools.append(QJsonObject{
            { "name", "get_cmm_status" },
            { "description", "Get live CMM DRO coordinates, active stylus calibration radius, units, and 3-2-1 PCS alignment state." },
            { "inputSchema", QJsonObject{ { "type", "object" }, { "properties", QJsonObject{} } } }
            });

        tools.append(QJsonObject{
            { "name", "list_inspection_features" },
            { "description", "List all solved and planned DMIS 5.3 inspection features, nominals, actuals, and PASS/FAIL status." },
            { "inputSchema", QJsonObject{ { "type", "object" }, { "properties", QJsonObject{} } } }
            });

        tools.append(QJsonObject{
            { "name", "run_preflight_check" },
            { "description", "Run CAD collision and standoff clearance validation across all loaded DMIS 5.3 features." },
            { "inputSchema", QJsonObject{ { "type", "object" }, { "properties", QJsonObject{} } } }
            });

        tools.append(QJsonObject{
            { "name", "create_dmis_feature" },
            { "description", "Queue a planned offline DMIS 5.3 feature with optional per-feature tolerances and Datum A/B/C assignment. If faceIndex (from list_cad_faces) is provided, nominals and valid interior UV touch points (TopAbs_IN) are automatically extracted from the STEP B-Rep face." },
            { "inputSchema", QJsonObject{
                { "type", "object" },
                { "properties", QJsonObject{
                    { "label", QJsonObject{ { "type", "string" } } },
                    { "faceIndex", QJsonObject{ { "type", "integer" }, { "description", "Optional 0-based faceIndex from list_cad_faces to sample valid interior UV points and auto-fill nominals" } } },
                    { "featureType", QJsonObject{ { "type", "string" }, { "description", "PLANE, CYLNDR, CIRCLE, SPHERE, or LINE (auto-detected if faceIndex is set)" } } },
                    { "boundarySub", QJsonObject{ { "type", "string" }, { "description", "INNER, OUTER, or UNBND (auto-detected if faceIndex is set)" } } },
                    { "datumLetter", QJsonObject{ { "type", "string" }, { "description", "Optional 3-2-1 datum letter: A, B, or C" } } },
                    { "plusToleranceMm", QJsonObject{ { "type", "number" }, { "description", "Upper tolerance limit in mm (default app default)" } } },
                    { "minusToleranceMm", QJsonObject{ { "type", "number" }, { "description", "Lower tolerance limit in mm (default app default)" } } },
                    { "nomX", QJsonObject{ { "type", "number" } } },
                    { "nomY", QJsonObject{ { "type", "number" } } },
                    { "nomZ", QJsonObject{ { "type", "number" } } },
                    { "nomI", QJsonObject{ { "type", "number" } } },
                    { "nomJ", QJsonObject{ { "type", "number" } } },
                    { "nomK", QJsonObject{ { "type", "number" } } },
                    { "nominalDiameter", QJsonObject{ { "type", "number" } } },
                    { "hitCount", QJsonObject{ { "type", "integer" }, { "description", "Number of PTMEAS hits to generate (default 4 for planes/circles, 6 for cylinders)" } } }
                } },
                { "required", QJsonArray{ "label" } }
            } }
            });

        tools.append(QJsonObject{
            { "name", "list_cad_faces" },
            { "description", "Extract geometric faces (PLANE, CYLNDR, SPHERE, CONE) from the loaded STEP CAD model including centroids, outward normals/axes, INNER/OUTER bore orientation, and nominal diameters." },
            { "inputSchema", QJsonObject{
                { "type", "object" },
                { "properties", QJsonObject{
                    { "surfaceType", QJsonObject{
                        { "type", "string" },
                        { "description", "Optional filter: ALL, PLANE, CYLNDR, SPHERE, or CONE (default ALL)" }
                    } },
                    { "maxFaces", QJsonObject{
                        { "type", "integer" },
                        { "description", "Maximum number of faces to return (default 100)" }
                    } }
                } }
            } }
            });

        tools.append(QJsonObject{
            { "name", "run_dmis_program" },
            { "description", "Start, stop, or reset offline DMIS 5.3 path simulation playback in the 3D viewport." },
            { "inputSchema", QJsonObject{
                { "type", "object" },
                { "properties", QJsonObject{
                    { "action", QJsonObject{
                        { "type", "string" },
                        { "description", "Playback command: start, stop, or reset (default start)" }
                    } }
                } }
            } }
            });

        tools.append(QJsonObject{
            { "name", "solve_321_alignment" },
            { "description", "Compute and activate an orthogonal 3-2-1 Part Coordinate System (PCS) alignment from Datums A (Level +Z), B (Rotate +X), and C (Origin 0,0,0)." },
            { "inputSchema", QJsonObject{
                { "type", "object" },
                { "properties", QJsonObject{
                    { "datumAFeatureId", QJsonObject{ { "type", "integer" }, { "description", "Feature ID or index for primary Datum A plane" } } },
                    { "datumBFeatureId", QJsonObject{ { "type", "integer" }, { "description", "Feature ID or index for secondary Datum B line/axis" } } },
                    { "datumCFeatureId", QJsonObject{ { "type", "integer" }, { "description", "Feature ID or index for tertiary Datum C point/circle" } } }
                } }
            } }
            });

        tools.append(QJsonObject{
            { "name", "export_inspection_file" },
            { "description", "Headlessly export inspection program/results to disk as a DMIS, QIF, CSV, HTML, or professional PDF inspection certificate with custom metadata and template styles." },
            { "inputSchema", QJsonObject{
                { "type", "object" },
                { "properties", QJsonObject{
                    { "format", QJsonObject{ { "type", "string" }, { "description", "Export format: dmis, qif, pdf, csv, or html" } } },
                    { "templateStyle", QJsonObject{ { "type", "string" }, { "description", "PDF template layout: standard, aerospace, or compact (default standard)" } } },
                    { "partName", QJsonObject{ { "type", "string" }, { "description", "Part name or job number" } } },
                    { "customerName", QJsonObject{ { "type", "string" }, { "description", "Customer name / client" } } },
                    { "poNumber", QJsonObject{ { "type", "string" }, { "description", "Customer Purchase Order (PO) number" } } },
                    { "inspectorName", QJsonObject{ { "type", "string" }, { "description", "Quality inspector name or ID" } } },
                    { "batchNumber", QJsonObject{ { "type", "string" }, { "description", "Lot / serial / batch number" } } },
                    { "filePath", QJsonObject{ { "type", "string" }, { "description", "Optional output file path" } } }
                } },
                { "required", QJsonArray{ "format" } }
            } }
            });

        tools.append(QJsonObject{
            { "name", "evaluate_gdt_callout" },
            { "description", "Evaluate an ASME Y14.5 GD&T callout (POSITION, PERPENDICULARITY, PARALLELISM, or CONCENTRICITY) on a solved feature and log it to the Inspection Feature Tree." },
            { "inputSchema", QJsonObject{
                { "type", "object" },
                { "properties", QJsonObject{
                    { "calloutType", QJsonObject{
                        { "type", "string" },
                        { "description", "POSITION, PERPENDICULARITY, PARALLELISM, or CONCENTRICITY" }
                    } },
                    { "targetFeatureId", QJsonObject{
                        { "type", "integer" },
                        { "description", "ID of the solved feature to evaluate (from list_inspection_features)" }
                    } },
                    { "datumFeatureId", QJsonObject{
                        { "type", "integer" },
                        { "description", "ID of the reference datum feature (required for PERPENDICULARITY, PARALLELISM, CONCENTRICITY)" }
                    } },
                    { "toleranceMm", QJsonObject{
                        { "type", "number" },
                        { "description", "Geometric tolerance zone in mm (e.g. 0.050)" }
                    } },
                    { "materialCondition", QJsonObject{
                        { "type", "string" },
                        { "description", "For POSITION: RFS, MMC, or LMC (default RFS)" }
                    } },
                    { "isInternalBore", QJsonObject{
                        { "type", "boolean" },
                        { "description", "For MMC/LMC bonus calculation: true for internal bore, false for external boss (default true)" }
                    } },
                    { "nominalSizeMm", QJsonObject{
                        { "type", "number" },
                        { "description", "Nominal diameter in mm for MMC/LMC bonus calculation" }
                    } },
                    { "sizePlusTolMm", QJsonObject{
                        { "type", "number" },
                        { "description", "Upper diameter tolerance (+Tol) in mm for MMC/LMC bonus calculation" }
                    } },
                    { "sizeMinusTolMm", QJsonObject{
                        { "type", "number" },
                        { "description", "Lower diameter tolerance (-Tol) in mm for MMC/LMC bonus calculation" }
                    } },
                    { "basicX", QJsonObject{ { "type", "number" }, { "description", "Basic X coordinate in mm (for POSITION)" } } },
                    { "basicY", QJsonObject{ { "type", "number" }, { "description", "Basic Y coordinate in mm (for POSITION)" } } },
                    { "basicZ", QJsonObject{ { "type", "number" }, { "description", "Basic Z coordinate in mm (for 3D POSITION)" } } },
                    { "axesMode", QJsonObject{
                        { "type", "string" },
                        { "description", "For POSITION: XY, YZ, ZX, or XYZ (default XY)" }
                    } }
                } },
                { "required", QJsonArray{ "calloutType", "targetFeatureId", "toleranceMm" } }
            } }
            });

        tools.append(QJsonObject{
            { "name", "reverse_engineer_part" },
            { "description", "Reconstruct a 3D CAD solid (.step) or 2D CAD profile (.dxf) from solved CMM features and probe hits, and optionally load the reconstructed model into the 3D viewport." },
            { "inputSchema", QJsonObject{
                { "type", "object" },
                { "properties", QJsonObject{
                    { "mode", QJsonObject{
                        { "type", "string" },
                        { "description", "PRISMATIC_SOLID (extruded plate with boolean holes), PRIMITIVES_COMPOUND (individual 3D surfaces), or DXF_2D_PROFILE" }
                    } },
                    { "filePath", QJsonObject{
                        { "type", "string" },
                        { "description", "Output .step or .dxf file path" }
                    } },
                    { "thicknessMm", QJsonObject{
                        { "type", "number" },
                        { "description", "Part Z thickness in mm for PRISMATIC_SOLID (default 15.0)" }
                    } },
                    { "edgeMarginMm", QJsonObject{
                        { "type", "number" },
                        { "description", "Outer stock margin around outer features in mm when perimeter planes are not all probed (default 10.0)" }
                    } },
                    { "loadIntoViewport", QJsonObject{
                        { "type", "boolean" },
                        { "description", "Display the newly reconstructed 3D solid in the OpenCMM viewport (default true)" }
                    } }
                } },
                { "required", QJsonArray{ "filePath" } }
            } }
            });

        tools.append(QJsonObject{
            { "name", "save_project" },
            { "description", "Save the entire OpenCMM workspace state (CAD path, 3-2-1 PCS matrix, stylus calibration, solved features, GD&T evaluations, and active probe hits) to a .ocmm project file." },
            { "inputSchema", QJsonObject{
                { "type", "object" },
                { "properties", QJsonObject{
                    { "filePath", QJsonObject{ { "type", "string" }, { "description", "Destination .ocmm file path" } } }
                } },
                { "required", QJsonArray{ "filePath" } }
            } }
            });

        tools.append(QJsonObject{
            { "name", "load_project" },
            { "description", "Load a saved .ocmm workspace project file and restore all solved features, 3D visuals, 3-2-1 PCS alignment, and inspection tree items." },
            { "inputSchema", QJsonObject{
                { "type", "object" },
                { "properties", QJsonObject{
                    { "filePath", QJsonObject{ { "type", "string" }, { "description", "Source .ocmm file path to load" } } }
                } },
                { "required", QJsonArray{ "filePath" } }
            } }
            });

        return QJsonObject{ { "tools", tools } };
    }

    QJsonObject OpenCmmMcpPlugin::handleToolCall(const QJsonObject& params) {
        IMcpHostBridge* bridge = d->currentBridge();
        if (!bridge) {
            return QJsonObject{
                { "isError", true },
                { "content", QJsonArray{ QJsonObject{
                    { "type", "text" },
                    { "text", "{\"error\":\"OpenCMM host bridge is not attached\"}" }
                } } }
            };
        }

        const QString toolName = params.value("name").toString();
        const QJsonObject args = params.value("arguments").toObject();
        QJsonObject payload;
        bool isError = false;

        if (toolName == "get_cmm_status") {
            payload = bridge->getMachineStatusJson();
        }
        else if (toolName == "list_inspection_features") {
            payload["solvedFeatures"] = bridge->getSolvedFeaturesJson();
            payload["plannedDmisFeatures"] = bridge->getPlannedDmisFeaturesJson();
        }
        else if (toolName == "run_preflight_check") {
            payload = bridge->runPreFlightCheckJson();
        }
        else if (toolName == "create_dmis_feature") {
            payload = bridge->createOfflineDmisFeatureJson(args);
        }
        else if (toolName == "list_cad_faces") {
            payload = bridge->getCadFacesJson(args);
        }
        else if (toolName == "run_dmis_program") {
            payload = bridge->runDmisPlaybackJson(args);
        }
        else if (toolName == "export_inspection_file") {
            payload = bridge->exportInspectionFileJson(args);
        }
        else if (toolName == "solve_321_alignment") {
            payload = bridge->solve321AlignmentJson(args);
        }
        else if (toolName == "evaluate_gdt_callout") {
            payload = bridge->evaluateGdtCalloutJson(args);
        }
        else if (toolName == "reverse_engineer_part") {
            payload = bridge->reverseEngineerPartJson(args);
        }
        else if (toolName == "save_project") {
            payload = bridge->saveProjectJson(args);
        }
        else if (toolName == "load_project") {
            payload = bridge->loadProjectJson(args);
        }
        else {
            payload["error"] = "Unknown tool: " + toolName;
            isError = true;
        }

        if (payload.contains("success") && !payload.value("success").toBool(true)) {
            isError = true;
        }

        QJsonArray content;
        content.append(QJsonObject{
            { "type", "text" },
            { "text", QString::fromUtf8(QJsonDocument(payload).toJson(QJsonDocument::Indented)) }
            });

        QJsonObject result{ { "content", content } };
        if (isError) {
            result["isError"] = true;
        }
        return result;
    }

} // namespace OpenCMM
