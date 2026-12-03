// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later
#ifdef OPENCMM_BRIDGE_STANDALONE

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
#include <io.h>
#include <fcntl.h>
using SocketHandle = SOCKET;
static constexpr SocketHandle kInvalidSocket = INVALID_SOCKET;
static inline void closeSocket(SocketHandle s) { if (s != INVALID_SOCKET) closesocket(s); }
#else
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
using SocketHandle = int;
static constexpr SocketHandle kInvalidSocket = -1;
static inline void closeSocket(SocketHandle s) { if (s >= 0) ::close(s); }
#endif

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

namespace {
    constexpr std::size_t kMaxResponseBytes = 8 * 1024 * 1024; // 8 MB
    constexpr int kSendTimeoutMs = 15000;
    constexpr int kRecvTimeoutMs = 65000;

    std::string trimAscii(std::string s) {
        auto notSpace = [](unsigned char ch) { return !std::isspace(ch); };
        s.erase(s.begin(), std::find_if(s.begin(), s.end(), notSpace));
        s.erase(std::find_if(s.rbegin(), s.rend(), notSpace).base(), s.end());
        return s;
    }

    void setTimeouts(SocketHandle s) {
#ifdef _WIN32
        DWORD sndTv = static_cast<DWORD>(kSendTimeoutMs);
        DWORD rcvTv = static_cast<DWORD>(kRecvTimeoutMs);
        setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&sndTv), sizeof(sndTv));
        setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&rcvTv), sizeof(rcvTv));
#else
        struct timeval sndTv{};
        sndTv.tv_sec = kSendTimeoutMs / 1000;
        sndTv.tv_usec = (kSendTimeoutMs % 1000) * 1000;
        struct timeval rcvTv{};
        rcvTv.tv_sec = kRecvTimeoutMs / 1000;
        rcvTv.tv_usec = (kRecvTimeoutMs % 1000) * 1000;
        setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &sndTv, sizeof(sndTv));
        setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &rcvTv, sizeof(rcvTv));
#endif
    }

    bool sendAll(SocketHandle s, const char* data, std::size_t len) {
        std::size_t sentTotal = 0;
        while (sentTotal < len) {
            const int chunk = static_cast<int>(std::min<std::size_t>(len - sentTotal, 65536));
            const int n = ::send(s, data + sentTotal, chunk, 0);
            if (n <= 0) return false;
            sentTotal += static_cast<std::size_t>(n);
        }
        return true;
    }

    std::string loadSessionToken(unsigned short port) {
        if (const char* envTok = std::getenv("OPENCMM_MCP_TOKEN")) {
            std::string t = trimAscii(envTok);
            if (!t.empty()) return t;
        }

        std::string tokenPath;
#ifdef _WIN32
        if (const char* localAppData = std::getenv("LOCALAPPDATA")) {
            tokenPath = std::string(localAppData) + "\\OpenCMM\\mcp_token_" + std::to_string(port) + ".secret";
        }
        else if (const char* userProfile = std::getenv("USERPROFILE")) {
            tokenPath = std::string(userProfile) + "\\.opencmm\\mcp_token_" + std::to_string(port) + ".secret";
        }
#else
        if (const char* xdgRuntime = std::getenv("XDG_RUNTIME_DIR")) {
            tokenPath = std::string(xdgRuntime) + "/opencmm/mcp_token_" + std::to_string(port) + ".secret";
        }
        else if (const char* home = std::getenv("HOME")) {
            tokenPath = std::string(home) + "/.opencmm/mcp_token_" + std::to_string(port) + ".secret";
        }
#endif
        if (tokenPath.empty()) return {};

        std::ifstream f(tokenPath, std::ios::in | std::ios::binary);
        if (!f.is_open()) return {};
        std::string tok;
        std::getline(f, tok);
        return trimAscii(tok);
    }

    struct HttpReply {
        bool connected = false;
        int statusCode = 0;
        std::string body;
    };

    HttpReply postToOpenCmm(const std::string& jsonLine, unsigned short port, const std::string& bearerToken) {
        HttpReply out;
        SocketHandle s = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (s == kInvalidSocket) return out;

        setTimeouts(s);

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK); // 127.0.0.1 only
        addr.sin_port = htons(port);

        if (::connect(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
            closeSocket(s);
            return out;
        }
        out.connected = true;

        std::ostringstream req;
        req << "POST / HTTP/1.1\r\n"
            << "Host: 127.0.0.1:" << port << "\r\n"
            << "Content-Type: application/json\r\n";
        if (!bearerToken.empty()) {
            req << "Authorization: Bearer " << bearerToken << "\r\n";
        }
        req << "Content-Length: " << jsonLine.size() << "\r\n"
            << "Connection: close\r\n\r\n"
            << jsonLine;

        const std::string packet = req.str();
        if (!sendAll(s, packet.data(), packet.size())) {
            closeSocket(s);
            return out;
        }

        std::string rawResponse;
        char buffer[8192];
        int bytesRead = 0;
        while ((bytesRead = ::recv(s, buffer, sizeof(buffer), 0)) > 0) {
            if (rawResponse.size() + static_cast<std::size_t>(bytesRead) > kMaxResponseBytes) {
                closeSocket(s);
                out.statusCode = 502;
                return out;
            }
            rawResponse.append(buffer, static_cast<std::size_t>(bytesRead));
        }
        closeSocket(s);

        const std::size_t headerEnd = rawResponse.find("\r\n\r\n");
        if (headerEnd == std::string::npos) return out;

        // Parse HTTP status code from status line (e.g. "HTTP/1.1 200 OK")
        const std::size_t firstLineEnd = rawResponse.find("\r\n");
        const std::string statusLine = rawResponse.substr(0, firstLineEnd);
        const std::size_t sp1 = statusLine.find(' ');
        if (sp1 != std::string::npos) {
            out.statusCode = std::atoi(statusLine.c_str() + sp1 + 1);
        }

        out.body = trimAscii(rawResponse.substr(headerEnd + 4));
        return out;
    }

    std::string buildBridgeError(const nlohmann::json& reqId, int code, const std::string& message) {
        nlohmann::json err{
            { "jsonrpc", "2.0" },
            { "id", reqId },
            { "error", {
                { "code", code },
                { "message", message }
            } }
        };
        return err.dump();
    }

} // namespace

int main(int argc, char* argv[]) {
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif

    unsigned short port = 8765;
    if (argc > 1) {
        char* endPtr = nullptr;
        const long parsed = std::strtol(argv[1], &endPtr, 10);
        if (!endPtr || *endPtr != '\0' || parsed <= 0 || parsed > 65535) {
            std::cerr << "Invalid MCP port argument: '" << argv[1] << "' (expected 1-65535)\n";
            return 2;
        }
        port = static_cast<unsigned short>(parsed);
    }

#ifdef _WIN32
    WSADATA wsaData{};
    if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0) {
        return 1;
    }
#endif

    std::string line;
    while (std::getline(std::cin, line)) {
        line = trimAscii(line);
        if (line.empty()) continue;

        bool isNotification = false;
        nlohmann::json reqId = nullptr;
        try {
            const nlohmann::json parsedReq = nlohmann::json::parse(line);
            if (parsedReq.is_object()) {
                if (parsedReq.contains("id")) {
                    reqId = parsedReq["id"];
                }
                else {
                    isNotification = true;
                }
            }
        }
        catch (...) {
            // Forward malformed JSON to server so it returns standard -32700 Parse error
        }

        const std::string token = loadSessionToken(port);
        const HttpReply reply = postToOpenCmm(line, port, token);

        if (reply.statusCode == 204) {
            // Notification accepted with no response body
            continue;
        }
        if (reply.statusCode == 200 && !reply.body.empty()) {
            std::cout << reply.body << "\n" << std::flush;
        }
        else if (!isNotification) {
            if (!reply.connected) {
                std::cout << buildBridgeError(
                    reqId, -32000,
                    "OpenCMM MCP server is offline or disabled on port " + std::to_string(port)
                ) << "\n" << std::flush;
            }
            else if (reply.statusCode == 401 || reply.statusCode == 403) {
                std::cout << buildBridgeError(
                    reqId, -32001,
                    "OpenCMM MCP authentication failed (HTTP " + std::to_string(reply.statusCode) +
                    "): verify OpenCMM is running under the same user account or set OPENCMM_MCP_TOKEN."
                ) << "\n" << std::flush;
            }
            else if (!reply.body.empty()) {
                std::cout << reply.body << "\n" << std::flush;
            }
            else {
                std::cout << buildBridgeError(
                    reqId, -32000,
                    "OpenCMM MCP bridge received invalid response (HTTP " + std::to_string(reply.statusCode) + ")"
                ) << "\n" << std::flush;
            }
        }
    }

#ifdef _WIN32
    WSACleanup();
#endif
    return 0;
}

#endif // OPENCMM_BRIDGE_STANDALONE
