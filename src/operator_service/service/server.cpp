/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 * @file server.cpp
 * @brief Bounded asynchronous server and internal transport bridge
 */
#include "server.h"
#include "whep_proxy.h"

#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <net/if_arp.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <boost/asio.hpp>
#include <boost/beast.hpp>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <deque>
#include <filesystem> // NOLINT(build/c++17): this module requires C++17.
#include <fstream>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

#include "runtime_logger.h"
#include "transport_executor.h"
namespace operator_service {
namespace net = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
namespace ws = beast::websocket;
using Tcp = net::ip::tcp;
namespace {
// Trust only an explicitly enrolled NetworkManager hotspot profile. Neither a
// client-supplied address nor a matching private subnet proves AP attachment.
bool FromHotspot(const Config &config, Tcp::socket &socket, const std::string &host) {
    const auto &uuid = config.hotspot_profile_uuid;
    if (config.terminal_only || uuid.size() != 36 || config.public_url != "http://" + host) return false;
    boost::system::error_code ec;
    const auto local = socket.local_endpoint(ec);
    if (ec || !local.address().is_v4() || local.address().is_loopback() ||
        host != local.address().to_string() + ":" + std::to_string(local.port())) return false;
    const auto peer = socket.remote_endpoint(ec);
    if (ec || !peer.address().is_v4() || peer.address() == local.address()) return false;
    ifaddrs *addresses = nullptr;
    if (getifaddrs(&addresses) != 0) return false;
    const std::unique_ptr<ifaddrs, decltype(&freeifaddrs)> cleanup(addresses, freeifaddrs);
    for (auto *it = addresses; it; it = it->ifa_next) {
        if (!it->ifa_addr || it->ifa_addr->sa_family != AF_INET || !it->ifa_netmask ||
            !(it->ifa_flags & IFF_UP)) continue;
        const auto address = reinterpret_cast<sockaddr_in *>(it->ifa_addr)->sin_addr.s_addr;
        if (address != htonl(local.address().to_v4().to_uint())) continue;
        const auto mask = reinterpret_cast<sockaddr_in *>(it->ifa_netmask)->sin_addr.s_addr;
        if (!mask || ((address ^ htonl(peer.address().to_v4().to_uint())) & mask)) return false;
        const std::string device = it->ifa_name;
        if (access(("/sys/class/net/" + device + "/phy80211").c_str(), F_OK) != 0) return false;
        arpreq neighbor{};
        std::memcpy(&neighbor.arp_pa, peer.data(), sizeof(sockaddr_in));
        if (device.size() >= sizeof(neighbor.arp_dev)) return false;
        device.copy(neighbor.arp_dev, device.size());
        if (ioctl(socket.native_handle(), SIOCGARP, &neighbor) != 0 || !(neighbor.arp_flags & ATF_COM)) return false;
        const auto index = if_nametoindex(device.c_str());
        std::ifstream state("/run/NetworkManager/devices/" + std::to_string(index));
        std::string line;
        while (std::getline(state, line))
            if (line == "connection-uuid=" + uuid) return true;
        return false;
    }
    return false;
}

void SecureParent(const std::string &path) {
    const auto parent = std::filesystem::path(path).parent_path();
    if (parent.empty()) throw std::runtime_error("operator file requires a parent directory");
    // One output's ancestor may be another file's private directory. Give
    // every newly created directory owner-only access regardless of order.
    if (!std::filesystem::exists(parent)) {
        std::filesystem::path current;
        for (const auto &part : parent) {
            current /= part;
            if (!std::filesystem::exists(current) && mkdir(current.c_str(), 0700) != 0 && errno != EEXIST)
                throw std::runtime_error("cannot create private operator directory");
        }
    }
    struct stat st {};
    if (lstat(parent.c_str(), &st) != 0 || !S_ISDIR(st.st_mode) || st.st_uid != getuid() || (st.st_mode & 0077))
        throw std::runtime_error("operator directory requires owner mode 0700");
}

// Plan every file before SecureParent creates anything. A bind mount can
// give the same directory different canonical names. Identify its entries
// by the deepest existing directory and the remaining path components.
void CheckPairingPaths(const std::vector<std::string> &paths) {
    namespace fs = std::filesystem;
    using Entry = std::tuple<dev_t, ino_t, fs::path>;
    std::set<Entry> files, directories;
    std::set<std::pair<dev_t, ino_t>> existing_files;
    constexpr auto conflict = "operator files and directories must have distinct paths";
    for (const auto &path : paths) {
        const fs::path file(path);
        if (!file.has_parent_path() || !file.has_filename() || file.filename() == "." || file.filename() == ".." ||
            path.find('\0') != std::string::npos)
            throw std::runtime_error("invalid operator file path");

        const auto parent = fs::absolute(file.parent_path());
        auto existing = parent.root_path();
        fs::path missing;
        const auto entry = [&](const fs::path &suffix) {
            struct stat st {};
            if (stat(existing.c_str(), &st) != 0 || !S_ISDIR(st.st_mode))
                throw std::runtime_error("cannot inspect operator directory");
            return Entry{st.st_dev, st.st_ino, suffix};
        };
        for (const auto &part : parent.relative_path()) {
            if (part.empty() || part == ".") continue;
            if (part == ".." && !missing.empty()) {
                missing = missing.parent_path();
            } else if (missing.empty() && fs::exists(fs::symlink_status(existing / part))) {
                // A dangling link could start resolving as we create other parents.
                existing /= part;
                if (!fs::is_directory(existing)) throw std::runtime_error(conflict);
            } else {
                // Even a component followed by ".." must be a directory
                // for the original path to be usable.
                missing /= part;
                directories.insert(entry(missing));
            }
        }
        if (!files.insert(entry(missing / file.filename())).second) throw std::runtime_error(conflict);
        if (!missing.empty()) continue;

        // Files can also be mounted individually, with unrelated names.
        struct stat leaf {};
        if (lstat((existing / file.filename()).c_str(), &leaf) == 0) {
            if (!S_ISREG(leaf.st_mode) || leaf.st_nlink != 1 ||
                !existing_files.emplace(leaf.st_dev, leaf.st_ino).second)
                throw std::runtime_error(conflict);
        } else if (errno != ENOENT) {
            throw std::runtime_error("cannot inspect operator file");
        }
    }
    for (const auto &file : files)
        if (directories.count(file)) throw std::runtime_error(conflict);
}

void WritePrivate(const std::string &path, const std::string &data, int flags) {
    SecureParent(path);
    const int fd = open(path.c_str(), flags | O_WRONLY | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd < 0) throw std::runtime_error("cannot write operator file: " + path);
    struct stat st {};
    const bool ok = fstat(fd, &st) == 0 && S_ISREG(st.st_mode) && st.st_uid == getuid() && st.st_nlink == 1 &&
        fchmod(fd, 0600) == 0 && ftruncate(fd, 0) == 0 &&
        write(fd, data.data(), data.size()) == static_cast<ssize_t>(data.size()) && fsync(fd) == 0;
    close(fd);
    if (!ok) throw std::runtime_error("operator file write failed: " + path);
}

std::string PersistentSecret(const std::string &path) {
    SecureParent(path);
    int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0 && errno == ENOENT) {
        WritePrivate(path, Secret(), O_CREAT | O_EXCL);
        fd = open(path.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    }
    if (fd < 0) throw std::runtime_error("cannot read operator credential");
    struct stat st {};
    char bytes[48];
    const bool ok = fstat(fd, &st) == 0 && S_ISREG(st.st_mode) && st.st_uid == getuid() && st.st_nlink == 1 &&
        !(st.st_mode & 0077) && st.st_size == sizeof(bytes) && read(fd, bytes, sizeof(bytes)) == sizeof(bytes);
    close(fd);
    const std::string result = ok ? std::string(bytes, sizeof(bytes)) : "";
    if (result.empty() || result.find_first_not_of("0123456789abcdef") != std::string::npos)
        throw std::runtime_error(
            "operator credential must be an owner-only file containing 48 hex characters");
    return result;
}

class ConnectionFile {
public:
    ConnectionFile(const Config &c, const std::string &endpoint) : path_(c.connection_file) {
        SecureParent(path_);
        lock_ = open((path_ + ".lock").c_str(), O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
        if (lock_ < 0 || flock(lock_, LOCK_EX | LOCK_NB) != 0) {
            if (lock_ >= 0) close(lock_);
            lock_ = -1;
            throw std::runtime_error("operator instance lock unavailable");
        }
        const int fd = open(path_.c_str(), O_CREAT | O_WRONLY | O_TRUNC | O_CLOEXEC | O_NOFOLLOW, 0600);
        if (fd < 0) {
            close(lock_);
            lock_ = -1;
            throw std::runtime_error("cannot create connection file");
        }
        Json settings = {{"v", 1}, {"endpoint", endpoint},
            {"token", c.control_token.empty() ? c.token : c.control_token}, {"public_token", c.token}};
        if (c.managed_motion) {
            settings["voice_token"] = c.voice_token;
            settings["navigation_token"] = c.navigation_token;
        }
        const auto data = settings.dump();
        const bool ok =
            fchmod(fd, 0600) == 0 && write(fd, data.data(), data.size()) == static_cast<ssize_t>(data.size());
        close(fd);
        if (!ok) {
            unlink(path_.c_str());
            close(lock_);
            lock_ = -1;
            throw std::runtime_error("connection write failed");
        }
    }
    ~ConnectionFile() {
        if (lock_ >= 0) {
            unlink(path_.c_str());
            close(lock_);
        }
    }

private:
    std::string path_;
    int lock_ = -1;
};
} // namespace

void PreparePairing(Config *config) {
    if (config->terminal_only) throw std::runtime_error("terminal-only mode has no web, App or QR entry");
    if (config->public_url.empty()) {
        const auto host = config->bind_address == "0.0.0.0" ? "127.0.0.1" : config->bind_address;
        config->public_url = "http://" + host + ":" + std::to_string(config->port);
    }
    while (!config->public_url.empty() && config->public_url.back() == '/') config->public_url.pop_back();
    const auto &url = config->public_url;
    if (url.rfind("http://", 0) != 0 || url.size() <= 7 || url.size() > 512 || url.find('/', 7) != std::string::npos ||
        url.find_first_of("?#\r\n@ ") != std::string::npos)
        throw std::runtime_error(
            "public_url must be an HTTP origin without credentials, query or fragment");
    const auto &credential = config->credential_file;
    const auto navigation = credential + ".navigation";
    const auto voice = credential + ".voice";
    const auto control = credential + ".control";
    std::vector<std::string> paths{
        config->connection_file, config->connection_file + ".lock", config->qr_file, credential};
    if (config->managed_motion) {
        paths.push_back(navigation);
        paths.push_back(voice);
    }
    if (!config->admin_password_hash.empty()) paths.push_back(control);
    CheckPairingPaths(paths);
    SecureParent(config->connection_file);
    SecureParent(config->qr_file);
    config->token = PersistentSecret(credential);
    if (config->managed_motion) {
        config->navigation_token = PersistentSecret(navigation);
        config->voice_token = PersistentSecret(voice);
    }
    if (!config->admin_password_hash.empty()) config->control_token = PersistentSecret(control);
    ValidateCredentialRoles(*config);
    WritePrivate(config->qr_file, PairingSvg(PairingUrl(*config)), O_CREAT);
}

class Server;
class Session : public std::enable_shared_from_this<Session> {
public:
    Session(Tcp::socket socket, Server &server);
    ~Session();
    void Start();
    void Send(const Json &message, bool status = false);
    void SendFeedback(const std::string &message);
    void CheckMic();
    void Stop();
    uint64_t Id() const { return id_; }
    bool AuthenticationExpired() const { return std::chrono::steady_clock::now() - created_ > std::chrono::seconds(5); }

private:
    void ReadHttp();
    void Download(const std::string &path, const char *type, bool apk = false);
    void Preview();
    void ReplyPreview(http::status code, std::string sdp = {});
    void ReadWs();
    void Microphone(const std::string &action, Json reply);
    struct Recording {
        explicit Recording(net::io_context &io) : stream(io) {}
        beast::tcp_stream stream;
        std::string line;
        std::optional<uint64_t> sequence;
        bool ready = false;
        std::chrono::steady_clock::time_point deadline;
    };
    std::shared_ptr<Recording> mic_;
    void Write();
    Server &server_;
    beast::tcp_stream stream_;
    std::unique_ptr<ws::stream<beast::tcp_stream>> socket_;
    beast::flat_buffer buffer_;
    http::request<http::string_body> request_;
    http::request_parser<http::string_body> parser_;
    struct Outgoing {
        std::string message;
        bool feedback;
    };
    std::deque<Outgoing> writes_;
    uint64_t id_ = 0;
    bool stopped_ = false;
    int request_count_ = 0;
    std::chrono::steady_clock::time_point window_ = std::chrono::steady_clock::now();
    std::chrono::steady_clock::time_point created_ = window_;
};
class Server {
public:
    explicit Server(Config config, const std::string &yaml)
        : service(std::move(config)), acceptor(io,
            Tcp::endpoint(net::ip::make_address(service.Configuration().bind_address), service.Configuration().port)),
        timer(io), signals(io, SIGINT, SIGTERM), preview(io, service.Configuration().preview_port) {
        transport = transport::CreateV2(yaml);
        if (!transport->Init(yaml, transport::Role::HMI))
            throw std::runtime_error("HMI transport initialization failed");
    }
    void RunLoop() {
        signals.async_wait([this](boost::system::error_code, int) {
            for (const auto &w : sessions)
                if (auto s = w.lock()) s->Stop();
            service.Tick();
            auto neutral = service.Command();
            neutral.key = 0;
            neutral.switch_policy.clear();
            neutral.vx = neutral.vy = neutral.wz = 0;
            transport->SendCommandV2(neutral, 0);
            io.stop();
        });
        Accept();
        Pump();
        io.run();
    }
    void Accept() {
        acceptor.async_accept([this](boost::system::error_code ec, Tcp::socket socket) {
            if (!ec && connections < 64) std::make_shared<Session>(std::move(socket), *this)->Start();
            if (acceptor.is_open()) Accept();
        });
    }
    void Pump() {
        robot_base::ControlStatus status;
        robot_base::FaultStatus fault;
        for (int i = 0; i < 32 && transport->RecvStatusV2(status, fault); ++i) service.UpdateStatus(status, fault);
        robot_base::RobotFeedback feedback;
        for (int i = 0; i < 32 && transport->RecvFeedback(feedback); ++i) service.UpdateFeedback(feedback);
        service.Tick();
        preview.Sweep([this](const auto &ticket, const auto &source) {
            return service.PreviewPath() == source && service.PreviewAuthorized(ticket);
        });
        const bool sent = transport->SendCommandV2(service.Command(), service.AcknowledgeSequence());
        if (sent) service.MarkCommandSent();
        if (!sent && !send_failed)
            runtime_logging::Log(runtime_logging::Level::kError, "operator command transport send failed", false);
        send_failed = !sent;
        if (!sent)
            for (const auto &w : sessions)
                if (auto s = w.lock()) s->Stop();
        const auto now = std::chrono::steady_clock::now();
        const bool publish = now - last_publish >= std::chrono::milliseconds(100);
        if (publish) last_publish = now;
        // Sessions authenticated earlier hold the catalog of their hello reply.
        const bool publish_catalog = catalog_revision != service.CatalogRevision();
        catalog_revision = service.CatalogRevision();
        std::optional<std::string> feedback_message;
        for (auto it = sessions.begin(); it != sessions.end();) {
            const auto session = it->lock();
            if (!session) {
                it = sessions.erase(it);
                continue;
            }
            if (service.Authenticated(session->Id())) {
                session->CheckMic();
                if (publish_catalog)
                    session->Send({{"v", 1}, {"event", "catalog"}, {"data", service.Catalog()}});
                if (publish)
                    session->Send(
                        {{"v", 1}, {"event", "status"}, {"data", service.StatusMessage(session->Id())}}, true);
                if (service.FeedbackSubscribed(session->Id())) {
                    if (!feedback_message) feedback_message =
                        Json{{"v", 1}, {"event", "robot_feedback"}, {"data", Encode(service.FeedbackSnapshot())}}.dump();
                    session->SendFeedback(*feedback_message);
                }
            } else if (session->AuthenticationExpired()) session->Stop();
            ++it;
        }
        timer.expires_after(std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::duration<double>(1 / service.Configuration().heartbeat_hz)));
        timer.async_wait([this](boost::system::error_code ec) {
            if (!ec) Pump();
        });
    }
    Service service;
    net::io_context io;
    Tcp::acceptor acceptor;
    net::steady_timer timer;
    net::signal_set signals;
    std::unique_ptr<transport::TransportBaseV2> transport;
    std::vector<std::weak_ptr<Session>> sessions;
    int connections = 0;
    WhepProxy preview;
    bool send_failed = false;
    std::chrono::steady_clock::time_point last_publish{};
    uint64_t catalog_revision = 0;
};
Session::Session(Tcp::socket socket, Server &server) : server_(server), stream_(std::move(socket)) {
    ++server_.connections;
}
Session::~Session() {
    server_.service.Disconnect(id_);
    --server_.connections;
}
void Session::Stop() {
    if (stopped_) return;
    stopped_ = true;
    server_.service.Disconnect(id_);
    CheckMic();
    boost::system::error_code ec;
    auto &tcp = socket_ ? beast::get_lowest_layer(*socket_).socket() : stream_.socket();
    tcp.shutdown(Tcp::socket::shutdown_both, ec);
    tcp.close(ec);
}
void Session::Start() { ReadHttp(); }
void Session::ReadHttp() {
    stream_.expires_after(std::chrono::seconds(5));
    parser_.body_limit(64 * 1024);  // Bounded SDP offer for camera negotiation.
    parser_.header_limit(8192);
    http::async_read(stream_, buffer_, parser_, [self = shared_from_this()](boost::system::error_code ec, size_t) {
        if (ec) {
            self->Stop();
            return;
        }
        self->request_ = self->parser_.release();
        const std::string target(self->request_.target());
        if (target == "/api/v1/camera" &&
            (self->request_.method() == http::verb::post || self->request_.method() == http::verb::delete_)) {
            self->Preview();
            return;
        }
        const auto &config = self->server_.service.Configuration();
        if (!config.terminal_only &&
            (self->request_.method() == http::verb::get || self->request_.method() == http::verb::head)) {
            if (target == "/downloads/SpacemiT-Operator.apk")
                return self->Download(config.web_root + target, "application/vnd.android.package-archive", true);
            if (!config.action_preview_root.empty()) {
                if (target == "/action-previews/manifest.json")
                    return self->Download(config.action_preview_root + "/manifest.json", "application/json");
                const std::string prefix = "/action-previews/clips/";
                if (target.size() == prefix.size() + 68 && target.rfind(prefix, 0) == 0 &&
                    target.compare(prefix.size() + 64, 4, ".mp4") == 0 &&
                    target.find_first_not_of("0123456789abcdef", prefix.size()) == prefix.size() + 64)
                    return self->Download(config.action_preview_root + "/clips/" + target.substr(prefix.size()),
                        "video/mp4");
            }
        }
        if (ws::is_upgrade(self->request_) && target == "/api/v1/ws") {
            const std::string origin(self->request_[http::field::origin]);
            const std::string host(self->request_[http::field::host]);
            if ((!origin.empty() && self->server_.service.Configuration().terminal_only) ||
                (!origin.empty() && origin != "http://" + host && origin != "https://" + host)) {
                self->Stop();
                return;
            }
            const bool hotspot = origin == "http://" + host && FromHotspot(config, self->stream_.socket(), host);
            self->id_ = self->server_.service.Open(config.preview_paths.empty() ? "" : Secret(), hotspot);
            if (!self->id_) {
                self->Stop();
                return;
            }
            self->stream_.expires_never();
            self->socket_ = std::make_unique<ws::stream<beast::tcp_stream>>(std::move(self->stream_));
            self->socket_->set_option(ws::stream_base::timeout::suggested(beast::role_type::server));
            self->socket_->read_message_max(16384);
            self->socket_->async_accept(self->request_, [self](boost::system::error_code error) {
                if (error) {
                    self->Stop();
                    return;
                }
                self->server_.sessions.push_back(self);
                self->ReadWs();
            });
            return;
        }
        auto response = std::make_shared<http::response<http::string_body>>(http::status::ok, 11);
        response->set(http::field::content_type, "text/html; charset=utf-8");
        response->set(http::field::cache_control, "no-store");
        response->set("X-Content-Type-Options", "nosniff");
        response->set("Referrer-Policy", "no-referrer");
        response->set("Content-Security-Policy",
            "default-src 'self'; script-src 'self'; style-src 'self'; "
            "connect-src 'self'; img-src 'self' data:; media-src 'self' blob:; frame-ancestors 'none'");
        std::string filename;
        if (target == "/") filename = "index.html";
        if (target == "/app.js") {
            filename = "app.js";
            response->set(http::field::content_type, "text/javascript");
        }
        if (target == "/teleop.js") {
            filename = "teleop.js";
            response->set(http::field::content_type, "text/javascript");
        }
        if (target == "/booth_scenes.js" || target == "/booth_recorder.js" || target == "/voice_wav.js" ||
            target == "/forum.js" || target == "/full_audio.js" || target == "/action_previews.js") {
            filename = target.substr(1);
            response->set(http::field::content_type, "text/javascript");
        }
        if (target == "/style.css") {
            filename = "style.css";
            response->set(http::field::content_type, "text/css");
        }
        if (target == "/vendor/lucide.min.js") {
            filename = "vendor/lucide.min.js";
            response->set(http::field::content_type, "text/javascript");
        }
        if (target == "/assets/spacemit-logo.svg") {
            filename = "assets/spacemit-logo.svg";
            response->set(http::field::content_type, "image/svg+xml");
        }
        boost::system::error_code address_error;
        const auto peer_address = self->stream_.socket().remote_endpoint(address_error).address();
        const bool internal = !address_error && peer_address.is_loopback() &&
            self->request_[http::field::origin].empty();
        if (self->server_.service.Configuration().terminal_only) {
            response->result(http::status::not_found);
            response->body() = "Simulation supports the local terminal only";
        } else if (target == "/api/v1/hotspot" && self->request_.method() == http::verb::get &&
            FromHotspot(self->server_.service.Configuration(), self->stream_.socket(),
                std::string(self->request_[http::field::host]))) {
            response->set(http::field::content_type, "application/json");
            response->body() = R"({"application":"spacemit-operator","version":1})";
        } else if (self->request_.method() == http::verb::get &&
            (target == "/api/v1/local-session" || target == "/pairing.svg")) {
            const auto &config = self->server_.service.Configuration();
            boost::system::error_code peer_error;
            const auto peer = self->stream_.socket().remote_endpoint(peer_error);
            const std::string host(self->request_[http::field::host]);
            const std::string origin(self->request_[http::field::origin]);
            const std::string port = ":" + std::to_string(config.port);
            const bool local_host = host == "127.0.0.1" + port || host == "localhost" + port || host == "[::1]" + port;
            // Pairing grants access. Never expose it to LAN callers or
            // DNS-rebound browser origins.
            if (peer_error || !peer.address().is_loopback() || !local_host ||
                (!origin.empty() && origin != "http://" + host)) {
                response->result(http::status::forbidden);
                response->body() = "Scan the operator QR code to connect";
            } else if (target == "/pairing.svg") {
                response->set(http::field::content_type, "image/svg+xml");
                response->body() = PairingSvg(PairingUrl(config));
            } else {
                response->set(http::field::content_type, "application/json");
                response->body() = Json{{"token", config.token}}.dump();
            }
        } else if ((target == "/api/v1/audio-ticket/device" || target == "/api/v1/audio-ticket/tts") &&
            self->request_.method() == http::verb::post) {
            response->result(internal && self->server_.service.TakeAudioTicket(self->request_.body(), target.substr(21)) ?
                http::status::ok : http::status::forbidden);
        } else if (target == "/api/v1/booth-narration" && self->request_.method() == http::verb::post) {
            const auto text = internal ? self->server_.service.TakeBoothNarration(self->request_.body()) : std::nullopt;
            response->result(text ? http::status::ok : http::status::forbidden);
            response->set(http::field::content_type, "text/plain; charset=utf-8");
            response->body() = text.value_or("");
        } else if (self->request_.method() != http::verb::get || filename.empty()) {
            response->result(http::status::not_found);
            response->body() = "Not found";
        } else {
            std::ifstream file(self->server_.service.Configuration().web_root + "/" + filename);
            if (!file) {
                response->result(http::status::not_found);
                response->body() = "Asset unavailable";
            } else response->body() = std::string(std::istreambuf_iterator<char>(file), {});
        }
        response->keep_alive(false);
        response->prepare_payload();
        http::async_write(
            self->stream_, *response, [self, response](boost::system::error_code, size_t) { self->Stop(); });
    });
}
void Session::ReplyPreview(http::status code, std::string sdp) {
    auto reply = std::make_shared<http::response<http::string_body>>(code, 11);
    reply->set(http::field::cache_control, "no-store");
    reply->set(http::field::content_type, sdp.empty() ? "text/plain" : "application/sdp");
    reply->set("X-Content-Type-Options", "nosniff");
    reply->body() = std::move(sdp);
    reply->prepare_payload();
    stream_.expires_after(std::chrono::seconds(1));
    http::async_write(stream_, *reply, [self = shared_from_this(), reply](boost::system::error_code, size_t) {
        self->Stop();
    });
}
void Session::Preview() {
    const std::string auth(request_[http::field::authorization]);
    if (auth.rfind("Bearer ", 0) != 0 || !server_.service.PreviewAuthorized(auth.substr(7)))
        return ReplyPreview(http::status::forbidden);
    if (request_.method() == http::verb::delete_) {
        server_.preview.Close(auth.substr(7));
        return ReplyPreview(http::status::no_content);
    }
    const auto source = server_.service.PreviewPath();
    if (source.empty()) return ReplyPreview(http::status::not_found);
    if (request_[http::field::content_type] != "application/sdp" || request_.body().empty())
        return ReplyPreview(http::status::bad_request);
    server_.preview.Open(auth.substr(7), source, std::move(request_.body()),
        [self = shared_from_this()](bool ok, std::string sdp) {
            self->ReplyPreview(ok ? http::status::created : http::status::service_unavailable, std::move(sdp));
        });
}
void Session::Download(const std::string &path, const char *type, bool apk) {
    auto response = std::make_shared<http::response<http::file_body>>(http::status::ok, 11);
    boost::system::error_code ec;
    struct stat st {};
    if (!apk && (lstat(path.c_str(), &st) != 0 || !S_ISREG(st.st_mode)))
        ec = boost::system::errc::make_error_code(boost::system::errc::no_such_file_or_directory);
    else
        response->body().open(path.c_str(), beast::file_mode::scan, ec);
    if (ec) {
        auto missing = std::make_shared<http::response<http::empty_body>>(http::status::not_found, 11);
        missing->content_length(0);
        missing->keep_alive(false);
        http::async_write(stream_, *missing,
            [self = shared_from_this(), missing](boost::system::error_code, size_t) { self->Stop(); });
        return;
    }
    response->set(http::field::content_type, type);
    if (apk) response->set(http::field::content_disposition, "attachment; filename=\"SpacemiT-Operator.apk\"");
    response->set(http::field::cache_control, "no-store");
    response->set("X-Content-Type-Options", "nosniff");
    response->content_length(response->body().size());
    response->keep_alive(false);
    // Stream files instead of loading them into the control heartbeat loop.
    auto serializer = std::make_shared<http::response_serializer<http::file_body>>(*response);
    auto complete = [self = shared_from_this(), response, serializer](boost::system::error_code, size_t) {
        self->Stop();
    };
    if (request_.method() == http::verb::head)
        http::async_write_header(stream_, *serializer, std::move(complete));
    else
        http::async_write(stream_, *serializer, std::move(complete));
}
// A TCP connection spans one hold only. Closing it without the explicit end
// byte discards audio. Never block the control heartbeat on the mic or ASR.
void Session::CheckMic() {
    if (mic_ && (stopped_ || !mic_->sequence || std::chrono::steady_clock::now() >= mic_->deadline ||
        mic_->sequence != server_.service.InstructionSession(id_))) {
        mic_->stream.close();
        mic_.reset();
    }
}
void Session::Microphone(const std::string &action, Json reply) {
    CheckMic();
    if (action == "cancel") {
        if (mic_) mic_->stream.close();
        mic_.reset();
        return Send(reply);
    }
    const bool start = action == "start";
    const auto &config = server_.service.Configuration();
    boost::system::error_code ec;
    const auto ip = net::ip::make_address_v4(config.asr_host, ec);
    if (ec || (start ? mic_ != nullptr : !mic_ || !mic_->ready)) {
        reply["ok"] = false;
        reply["code"] = "not_ready";
        reply["message"] = "microphone not ready";
        return Send(reply);
    }
    if (start) {
        mic_ = std::make_shared<Recording>(server_.io);
        mic_->sequence = server_.service.InstructionSession(id_);
    }
    auto mic = mic_;
    mic->ready = false;
    mic->deadline = std::chrono::steady_clock::now() + std::chrono::seconds(start ? 10 : 8);
    mic->stream.expires_after(std::chrono::seconds(start ? 2 : 8));
    auto done = [self = shared_from_this(), mic, start, reply = std::move(reply)](bool ok) mutable {
        self->CheckMic();
        if (self->mic_ != mic) return;
        if (start) {
            mic->ready = ok = ok && mic->line == "ready\n";
        } else if (ok) {
            auto data = Json::parse(mic->line, nullptr, false);
            ok = data.contains("text") && data["text"].is_string();
            if (ok) reply["data"]["text"] = data["text"];
        }
        if (!start || !ok) self->mic_.reset();
        if (!ok) {
            reply["ok"] = false;
            reply["code"] = "unavailable";
            reply["message"] = "microphone or transcription unavailable";
        }
        self->Send(reply);
    };
    mic->line = start ? config.asr_token + "\n" : "E";
    auto write = [mic, done](boost::system::error_code error) mutable {
        if (error) return done(false);
        net::async_write(mic->stream, net::buffer(mic->line),
            [mic, done](boost::system::error_code err, size_t) mutable {
                if (err) return done(false);
                mic->line.clear();
                net::async_read_until(mic->stream, net::dynamic_buffer(mic->line, 1024), '\n',
                    [done](boost::system::error_code e, size_t) mutable { done(!e); });
            });
    };
    if (start) mic->stream.async_connect(Tcp::endpoint(ip, config.asr_port), std::move(write));
    else write({});
}
void Session::ReadWs() {
    socket_->async_read(buffer_, [self = shared_from_this()](boost::system::error_code ec, size_t) {
        if (ec) {
            self->Stop();
            return;
        }
        const auto now = std::chrono::steady_clock::now();
        if (now - self->window_ > std::chrono::seconds(1)) {
            self->window_ = now;
            self->request_count_ = 0;
        }
        if (++self->request_count_ > 50) {
            self->Stop();
            return;
        }
        try {
            auto request = Json::parse(beast::buffers_to_string(self->buffer_.data()));
            auto reply = self->server_.service.Handle(self->id_, request);
            if (reply.at("ok").get<bool>() && request.at("op") == "instruction_mic")
                self->Microphone(request.at("args").at("action"), std::move(reply));
            else
                self->Send(reply);
        } catch (const Json::exception &) {
            self->Send({{"v", 1}, {"id", 0}, {"ok", false}, {"code", "bad_request"}, {"message", "invalid JSON"},
                {"data", Json::object()}});
        }
        self->buffer_.consume(self->buffer_.size());
        if (!self->stopped_) self->ReadWs();
    });
}
void Session::Send(const Json &message, bool status) {
    if (stopped_) return;
    if (writes_.size() > 1 && writes_.back().feedback) writes_.pop_back();
    if (status && writes_.size() >= 2) return;
    if (writes_.size() >= 16) {
        Stop();
        return;
    }
    const bool idle = writes_.empty();
    writes_.push_back({message.dump(), false});
    if (idle) Write();
}
void Session::SendFeedback(const std::string &message) {
    if (stopped_ || writes_.size() >= 2) return;
    const bool idle = writes_.empty();
    writes_.push_back({message, true});
    if (idle) Write();
}
void Session::Write() {
    socket_->text(true);
    socket_->async_write(
        net::buffer(writes_.front().message), [self = shared_from_this()](boost::system::error_code ec, size_t) {
            if (ec) {
                self->Stop();
                return;
            }
            self->writes_.pop_front();
            if (!self->writes_.empty()) self->Write();
        });
}
int Run(Config config, const std::string &yaml_path) {
    if (config.terminal_only) {
        config.bind_address = "127.0.0.1";
        config.public_url.clear();
        config.token = Secret();
        config.control_token = Secret();
        if (config.managed_motion) {
            config.voice_token = Secret();
            config.navigation_token = Secret();
        }
    } else {
        PreparePairing(&config);
    }
    const std::string host = config.bind_address == "0.0.0.0" ? "127.0.0.1" : config.bind_address;
    ConnectionFile file(config, "ws://" + host + ":" + std::to_string(config.port));
    Server server(config, yaml_path);
    if (config.terminal_only) {
        std::puts("[hmi] local terminal only; web, App and QR disabled");
    } else {
        std::printf("[hmi] operator service: %s\n[hmi] fixed QR: %s\n[hmi] credential file: %s\n",
            config.public_url.c_str(), config.qr_file.c_str(), config.credential_file.c_str());
    }
    std::printf("[hmi] terminal: hmi_tui --connection %s\n", config.connection_file.c_str());
    runtime_logging::Log(runtime_logging::Level::kInfo, "operator service started", false);
    std::fflush(stdout);
    server.RunLoop();
    return 0;
}
} // namespace operator_service
