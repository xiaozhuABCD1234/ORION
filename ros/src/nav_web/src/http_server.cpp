// nav_web::HttpServer —— Boost.Beast HTTP/1.1 + WebSocket 服务器实现。
//
// 线程模型：
//   * 一个 io_context 由 4 条线程驱动，所有网络 I/O 异步执行。
//   * 每个连接（HTTP session / WebSocket session）拥有自己的 strand，
//     该连接上所有异步操作的“发起”都串行化到这条 strand 上。
//   * 服务器级共享状态（session 注册表、WS 客户端集合、200ms 定时器）
//     由 ServerState::mutex_ 保护，并只在必要时才跨线程交互。
//   * 所有 io_context 内回调只持有 ServerState 的 weak_ptr，避免
//     State -> io_context -> 回调 -> State 的循环引用；连接对象持有
//     ServerState 的裸指针，其生命周期由 stop() 的 join 保证。

#include "nav_web/http_server.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <iterator>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <boost/asio/bind_executor.hpp>
#include <boost/asio/executor_work_guard.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/ip/address.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/ip/v6_only.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/socket_base.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/asio/strand.hpp>
#include <boost/asio/write.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>
#include <boost/beast/websocket/rfc6455.hpp>
#include <boost/system/error_code.hpp>

namespace nav_web {
namespace {

namespace asio = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
using tcp = asio::ip::tcp;
using error_code = boost::system::error_code;

// ---- 常量 ----------------------------------------------------------------

constexpr std::uint64_t kMaxBodyBytes = 1024ULL * 1024ULL;   // 1 MiB
constexpr std::uint32_t kMaxHeaderBytes = 64U * 1024U;       // 64 KiB
constexpr std::size_t kIoThreads = 4;
constexpr std::chrono::milliseconds kStateInterval{200};
constexpr std::size_t kMaxErrorDrainBytes = 4U * 1024U * 1024U;  // 出错时最多丢弃 4 MiB
constexpr std::chrono::milliseconds kErrorDrainIdle{300};        // 每个 drain 读的超时
constexpr std::chrono::seconds kCloseHandshakeTimeout{2};        // 等对端关 TCP 的上限
constexpr std::string_view kStatePath = "/ws/state";
constexpr std::string_view kDefaultContentType = "application/json";
constexpr std::string_view kJsonContentType = "application/json; charset=utf-8";

using IoStrand = asio::strand<asio::io_context::executor_type>;

// ---- 小工具 --------------------------------------------------------------

std::string lower_ascii(std::string text) {
  for (auto& ch : text) {
    if (ch >= 'A' && ch <= 'Z') {
      ch = static_cast<char>(ch - 'A' + 'a');
    }
  }
  return text;
}

bool valid_header_name(std::string_view name) {
  if (name.empty()) {
    return false;
  }
  for (char ch : name) {
    const auto byte = static_cast<unsigned char>(ch);
    if (byte <= 0x20 || byte >= 0x7f || ch == ':') {
      return false;
    }
  }
  return true;
}

bool valid_header_value(std::string_view value) {
  for (char ch : value) {
    if (ch == '\r' || ch == '\n') {
      return false;
    }
  }
  return true;
}

// 响应是否允许携带 body（HEAD 由调用方额外处理）。
bool status_allows_body(int status) {
  return status >= 200 && status != 204 && status != 304;
}

HttpResponse make_json_error(int status, const std::string& message) {
  HttpResponse response;
  response.status = status;
  response.content_type = std::string(kJsonContentType);
  Json payload;
  payload["ok"] = false;
  payload["error"] = message;
  try {
    response.body = payload.dump(-1, ' ', false, Json::error_handler_t::replace);
  } catch (const std::exception&) {
    response.body = R"({"ok":false,"error":"请求失败"})";
  }
  return response;
}

// 与 Python 版逐字节一致的 500 响应体。
HttpResponse make_internal_error() {
  HttpResponse response;
  response.status = 500;
  response.content_type = std::string(kJsonContentType);
  response.body = R"({"ok":false,"error":"内部错误"})";
  return response;
}

HttpRequest to_http_request(const http::request<http::string_body>& request) {
  HttpRequest out;
  out.method = std::string(request.method_string());
  out.target.assign(request.target().data(), request.target().size());
  const auto query_pos = out.target.find('?');
  if (query_pos == std::string::npos) {
    out.path = out.target;
  } else {
    out.path = out.target.substr(0, query_pos);
    out.query = out.target.substr(query_pos + 1);
  }
  for (const auto& field : request.base()) {
    const std::string name = lower_ascii(std::string(field.name_string()));
    out.headers.emplace(name, std::string(field.value()));
  }
  out.body = request.body();
  return out;
}

std::string path_of(std::string_view target) {
  const auto query_pos = target.find('?');
  return std::string(target.substr(0, query_pos));
}

// nlohmann::json::dump 对 NaN/Inf 会抛异常；这种快照宁可丢一帧也不要杀掉定时器。
std::string dump_safe(const Json& value, const std::string& fallback) {
  try {
    return value.dump(-1, ' ', false, Json::error_handler_t::replace);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[nav_web] WebSocket 状态序列化失败: %s\n", error.what());
    return fallback;
  }
}

void log_handler_error(const char* what) {
  std::fprintf(stderr, "[nav_web] HTTP handler %s\n", what);
}

// ---- 关闭栅栏 ------------------------------------------------------------

// stop() 与 io 线程之间的一次性同步：每个连接关完后 done()，全部完成时唤醒 stop()。
class ShutdownBarrier {
 public:
  ShutdownBarrier() : future_(promise_.get_future()) {}
  ShutdownBarrier(const ShutdownBarrier&) = delete;
  ShutdownBarrier& operator=(const ShutdownBarrier&) = delete;

  void add(int count) { pending_.fetch_add(count, std::memory_order_acq_rel); }

  void done() {
    if (pending_.fetch_sub(1, std::memory_order_acq_rel) == 1) {
      promise_.set_value();
    }
  }

  bool wait_for(std::chrono::milliseconds timeout) {
    return future_.wait_for(timeout) == std::future_status::ready;
  }

 private:
  std::atomic<int> pending_{1};
  std::promise<void> promise_;
  std::future<void> future_;
};

class SessionBase {
 public:
  SessionBase() = default;
  SessionBase(const SessionBase&) = delete;
  SessionBase& operator=(const SessionBase&) = delete;
  virtual ~SessionBase() = default;

  virtual std::uint64_t id() const = 0;

  // 由 ServerState::begin_shutdown 在 io 线程上调用；实现内部再投递到
  // 该连接自己的 strand 上关 socket，完成时 barrier->done()。
  virtual void shutdown(const std::shared_ptr<ShutdownBarrier>& barrier) = 0;
};

class WsSession;

// ---- 服务器共享状态 ------------------------------------------------------

class ServerState : public std::enable_shared_from_this<ServerState> {
 public:
  ServerState(std::string host, unsigned short port, HttpHandler handler, WsProvider provider);
  ~ServerState();

  ServerState(const ServerState&) = delete;
  ServerState& operator=(const ServerState&) = delete;

  void start();
  void stop();

  bool stopped() const { return stopped_.load(std::memory_order_acquire); }
  asio::io_context& context() { return ioc_; }
  std::uint64_t next_session_id() { return next_id_.fetch_add(1, std::memory_order_relaxed); }

  HttpResponse invoke_handler(const HttpRequest& request);
  Json state_snapshot();  // 由广播定时器在 io 线程上调用

  void register_session(const std::shared_ptr<SessionBase>& session);
  void register_ws(const std::shared_ptr<WsSession>& client);
  void unregister_session(std::uint64_t id);

 private:
  void do_accept();
  void on_accept(const error_code& ec, std::shared_ptr<tcp::socket> socket);
  void begin_shutdown(const std::shared_ptr<ShutdownBarrier>& barrier);

  void schedule_broadcast_locked(std::chrono::milliseconds delay);
  void on_broadcast(const error_code& ec);

  std::string host_;
  unsigned short port_;
  HttpHandler handler_;
  WsProvider provider_;

  asio::io_context ioc_;
  IoStrand accept_strand_{asio::make_strand(ioc_)};
  std::optional<tcp::acceptor> acceptor_;
  std::optional<asio::executor_work_guard<asio::io_context::executor_type>> work_guard_;
  asio::steady_timer state_timer_{ioc_};
  std::vector<std::thread> threads_;

  std::atomic<bool> started_{false};
  std::atomic<bool> stopped_{false};
  std::atomic<std::uint64_t> next_id_{1};

  std::mutex mutex_;
  std::unordered_map<std::uint64_t, std::weak_ptr<SessionBase>> sessions_;
  std::unordered_map<std::uint64_t, std::weak_ptr<WsSession>> ws_clients_;
  bool timer_running_ = false;  // guarded by mutex_
};

// ---- HTTP session --------------------------------------------------------

class HttpSession final : public SessionBase,
                          public std::enable_shared_from_this<HttpSession> {
 public:
  HttpSession(beast::tcp_stream&& stream, ServerState* state, IoStrand strand)
      : stream_(std::move(stream)),
        state_(state),
        strand_(std::move(strand)),
        id_(state->next_session_id()) {}

  HttpSession(const HttpSession&) = delete;
  HttpSession& operator=(const HttpSession&) = delete;
  ~HttpSession() override = default;

  std::uint64_t id() const override { return id_; }

  void start() {
    state_->register_session(shared_from_this());
    do_read();
  }

  void shutdown(const std::shared_ptr<ShutdownBarrier>& barrier) override {
    auto self = shared_from_this();
    asio::post(strand_, [self, barrier]() {
      self->close_socket();
      barrier->done();
    });
  }

 private:
  using RequestParser = http::request_parser<http::string_body>;

  void do_read() {
    if (closed_) {
      return;
    }
    auto parser = std::make_shared<RequestParser>();
    parser->body_limit(kMaxBodyBytes);
    parser->header_limit(kMaxHeaderBytes);
    http::async_read(
        stream_, buffer_, *parser,
        asio::bind_executor(
            strand_, [self = shared_from_this(), parser](error_code ec, std::size_t /*bytes*/) {
              self->on_read(ec, parser);
            }));
  }

  void on_read(const error_code& ec, const std::shared_ptr<RequestParser>& parser) {
    if (closed_) {
      return;
    }
    if (ec) {
      if (ec == http::error::body_limit) {
        send_error_and_drain(make_json_error(413, "请求体过大"));
      } else if (ec == http::error::header_limit) {
        send_error_and_drain(make_json_error(431, "请求头过大"));
      } else if (ec == http::error::end_of_stream || ec == asio::error::eof ||
                 ec == asio::error::connection_reset || ec == asio::error::broken_pipe ||
                 ec == asio::error::operation_aborted) {
        close_socket();
      } else {
        send_error_and_drain(make_json_error(400, "请求格式错误"));
      }
      return;
    }

    http::request<http::string_body> request = parser->release();

    if (websocket::is_upgrade(request)) {
      const std::string path = path_of(std::string_view(
          request.target().data(), request.target().size()));
      if (path != kStatePath) {
        send_and_close(make_json_error(404, "未找到"));
        return;
      }
      upgrade_to_websocket(std::move(request));
      return;
    }

    const HttpRequest parsed = to_http_request(request);
    const HttpResponse response = state_->invoke_handler(parsed);
    const bool keep_alive = request.keep_alive() && !state_->stopped();
    const bool head_only = request.method() == http::verb::head;
    auto payload = std::make_shared<http::response<http::string_body>>(
        make_http_response(response, keep_alive, head_only));
    http::async_write(
        stream_, *payload,
        asio::bind_executor(strand_, [self = shared_from_this(), payload, keep_alive](
                                         error_code write_ec, std::size_t /*bytes*/) {
          self->on_write(write_ec, keep_alive);
        }));
  }

  void on_write(const error_code& ec, bool keep_alive) {
    if (closed_) {
      return;
    }
    if (ec) {
      close_socket();
      return;
    }
    if (!keep_alive || state_->stopped()) {
      close_socket();
      return;
    }
    do_read();
  }

  // 错误响应 + 关闭。解析失败时对端可能仍在发送请求体，若直接 close() 会
  // 因接收缓冲仍有未读数据而触发 TCP RST，可能把刚写出的错误响应冲掉；
  // 因此先有界地把残留请求数据读掉再关闭。
  void send_error_and_drain(const HttpResponse& response) {
    auto payload = std::make_shared<http::response<http::string_body>>(
        make_http_response(response, false, false));
    http::async_write(
        stream_, *payload,
        asio::bind_executor(strand_, [self = shared_from_this(), payload](error_code ec,
                                                                         std::size_t /*bytes*/) {
          if (ec) {
            self->close_socket();
            return;
          }
          self->drain_then_close(std::make_shared<std::size_t>(0));
        }));
  }

  void drain_then_close(std::shared_ptr<std::size_t> received) {
    if (closed_) {
      return;
    }
    if (*received >= kMaxErrorDrainBytes) {
      close_socket();
      return;
    }
    auto sink = std::make_shared<std::array<char, 16384>>();
    stream_.expires_after(kErrorDrainIdle);
    stream_.async_read_some(
        asio::buffer(*sink),
        asio::bind_executor(strand_, [self = shared_from_this(), sink, received](
                                         error_code ec, std::size_t bytes) {
          if (ec) {  // eof/reset/超时都说明对端不会再发数据了
            self->close_socket();
            return;
          }
          *received += bytes;
          self->drain_then_close(std::move(received));
        }));
  }

  void send_and_close(const HttpResponse& response) {
    auto payload = std::make_shared<http::response<http::string_body>>(
        make_http_response(response, false, false));
    http::async_write(
        stream_, *payload,
        asio::bind_executor(
            strand_, [self = shared_from_this(), payload](error_code /*ec*/, std::size_t /*bytes*/) {
              self->close_socket();
            }));
  }

  // 把底层 TCP 连接交给 WebSocket 会话；本对象从此不再碰 socket。
  // 定义在 WsSession 完整类型之后（见文件下方）。
  void upgrade_to_websocket(http::request<http::string_body>&& request);

  void close_socket() {
    if (closed_) {
      return;
    }
    closed_ = true;
    state_->unregister_session(id_);
    error_code ec;
    beast::get_lowest_layer(stream_).socket().close(ec);
  }

  beast::tcp_stream stream_;
  beast::flat_buffer buffer_;
  ServerState* state_;
  IoStrand strand_;
  std::uint64_t id_;
  bool closed_ = false;
};

// ---- WebSocket session ---------------------------------------------------

class WsSession final : public SessionBase,
                        public std::enable_shared_from_this<WsSession> {
 public:
  WsSession(beast::tcp_stream&& stream, ServerState* state,
            http::request<http::string_body>&& request, IoStrand strand)
      : ws_(std::move(stream)),
        request_(std::move(request)),
        state_(state),
        strand_(std::move(strand)),
        close_timer_(state->context()),
        id_(state->next_session_id()) {}

  WsSession(const WsSession&) = delete;
  WsSession& operator=(const WsSession&) = delete;
  ~WsSession() override = default;

  std::uint64_t id() const override { return id_; }

  void start() {
    state_->register_session(shared_from_this());
    ws_.read_message_max(1024 * 1024);
    // 收到 close 帧后 Beast 会回 close 帧并等对端关 TCP；若对端一直不关，
    // teardown 会永久挂住该连接。这里加一个兜底定时器强制关闭。
    ws_.control_callback([this](websocket::frame_type kind, beast::string_view /*payload*/) {
      if (kind == websocket::frame_type::close) {
        arm_close_timeout();
      }
    });
    ws_.set_option(websocket::stream_base::decorator(
        [](websocket::response_type& response) {
          response.set(http::field::server, "nav_web");
        }));
    ws_.async_accept(
        request_,
        asio::bind_executor(strand_, [self = shared_from_this()](error_code ec) {
          self->on_accept(ec);
        }));
  }

  void shutdown(const std::shared_ptr<ShutdownBarrier>& barrier) override {
    auto self = shared_from_this();
    asio::post(strand_, [self, barrier]() {
      self->close_socket();
      barrier->done();
    });
  }

  // 由广播定时器（任意 io 线程、串行执行）调用：计算本站连接相对上一帧
  // 的顶层 key 变化，把最新一帧投递到本连接的 strand。
  void deliver(const Json& snapshot) {
    std::string frame = make_frame(snapshot);
    auto self = shared_from_this();
    asio::post(strand_, [self, frame = std::move(frame)]() mutable {
      if (self->closed_) {
        return;
      }
      self->pending_ = std::move(frame);  // 旧待发帧被直接覆盖（合并）
      self->maybe_write();
    });
  }

 private:
  std::string make_frame(const Json& snapshot) {
    Json data = Json::object();
    if (previous_.is_object()) {
      for (auto it = snapshot.begin(); it != snapshot.end(); ++it) {
        const auto prev = previous_.find(it.key());
        if (prev == previous_.end() || *prev != it.value()) {
          data[it.key()] = it.value();
        }
      }
    } else {
      data = snapshot;  // 首帧：完整快照
    }
    previous_ = snapshot;

    const std::string body = dump_safe(data, "{}");
    return std::string(R"({"type":"state","data":)") + body + "}";
  }

  void on_accept(const error_code& ec) {
    if (closed_) {
      return;
    }
    if (ec) {
      close_socket();
      return;
    }
    state_->register_ws(shared_from_this());
    do_read();
  }

  void do_read() {
    if (closed_) {
      return;
    }
    ws_.async_read(buffer_, asio::bind_executor(strand_, [self = shared_from_this()](error_code ec,
                                                                                    std::size_t) {
                      self->on_read(ec);
                    }));
  }

  void on_read(const error_code& ec) {
    if (closed_) {
      return;
    }
    if (ec) {
      close_socket();  // close 帧/网络错误/写失败统一处理（ping 由 Beast 自动 pong）
      return;
    }
    buffer_.consume(buffer_.size());
    do_read();
  }

  void maybe_write() {
    if (closed_ || writing_ || pending_.empty()) {
      return;
    }
    outgoing_ = std::move(pending_);
    pending_.clear();
    writing_ = true;
    ws_.text(true);
    ws_.async_write(
        asio::buffer(outgoing_),
        asio::bind_executor(strand_, [self = shared_from_this()](error_code ec, std::size_t) {
          self->on_write(ec);
        }));
  }

  void on_write(const error_code& ec) {
    if (closed_) {
      return;
    }
    writing_ = false;
    if (ec) {
      close_socket();
      return;
    }
    if (!pending_.empty()) {
      maybe_write();
    }
  }

  // 仅在收到 close 帧时由 control_callback 调用（运行在 read strand 上）。
  void arm_close_timeout() {
    auto self = shared_from_this();
    close_timer_.expires_after(kCloseHandshakeTimeout);
    close_timer_.async_wait(asio::bind_executor(strand_, [self](error_code ec) {
      if (!ec) {
        self->close_socket();
      }
    }));
  }

  void close_socket() {
    if (closed_) {
      return;
    }
    closed_ = true;
    error_code ignored;
    close_timer_.cancel(ignored);
    state_->unregister_session(id_);
    error_code ec;
    beast::get_lowest_layer(ws_).socket().close(ec);
  }

  websocket::stream<beast::tcp_stream> ws_;
  http::request<http::string_body> request_;  // 握手请求必须活到 async_accept 完成
  beast::flat_buffer buffer_;
  ServerState* state_;
  IoStrand strand_;
  asio::steady_timer close_timer_;
  std::uint64_t id_;

  bool closed_ = false;
  bool writing_ = false;
  std::string pending_;   // 最新待发帧（最多一帧，新帧覆盖旧帧）
  std::string outgoing_;  // 正在写出的帧，必须保持到写完成
  Json previous_;         // 上一次快照，仅由广播线程访问
};

void HttpSession::upgrade_to_websocket(http::request<http::string_body>&& request) {
  closed_ = true;
  state_->unregister_session(id_);
  auto session = std::make_shared<WsSession>(std::move(stream_), state_, std::move(request),
                                             asio::make_strand(state_->context()));
  session->start();
}

// ---- ServerState 实现 ----------------------------------------------------

ServerState::ServerState(std::string host, unsigned short port, HttpHandler handler,
                         WsProvider provider)
    : host_(std::move(host)),
      port_(port),
      handler_(std::move(handler)),
      provider_(std::move(provider)) {}

ServerState::~ServerState() { stop(); }

void ServerState::start() {
  bool expected = false;
  if (!started_.compare_exchange_strong(expected, true)) {
    return;
  }
  try {
    tcp::endpoint endpoint;
    error_code ec;
    const auto address = asio::ip::make_address(host_, ec);
    if (!ec) {
      endpoint = tcp::endpoint(address, port_);
    } else {
      tcp::resolver resolver(ioc_);
      const auto results = resolver.resolve(host_, std::to_string(port_), ec);
      if (ec || results.empty()) {
        throw std::runtime_error("无法解析监听地址: " + host_);
      }
      endpoint = results.begin()->endpoint();
    }

    acceptor_.emplace(ioc_);
    acceptor_->open(endpoint.protocol(), ec);
    if (ec) {
      throw std::runtime_error("监听 socket 打开失败: " + ec.message());
    }
    acceptor_->set_option(asio::socket_base::reuse_address(true), ec);
    if (ec) {
      throw std::runtime_error("设置 SO_REUSEADDR 失败: " + ec.message());
    }
    if (endpoint.protocol() == tcp::v6()) {
      acceptor_->set_option(asio::ip::v6_only(true), ec);  // 与 Python 版一致：不双栈
      ec.clear();
    }
    acceptor_->bind(endpoint, ec);
    if (ec) {
      throw std::runtime_error("监听端口绑定失败: " + ec.message());
    }
    acceptor_->listen(asio::socket_base::max_listen_connections, ec);
    if (ec) {
      throw std::runtime_error("监听失败: " + ec.message());
    }

    work_guard_.emplace(asio::make_work_guard(ioc_));
    do_accept();

    threads_.reserve(kIoThreads);
    for (std::size_t i = 0; i < kIoThreads; ++i) {
      threads_.emplace_back([this]() {
        try {
          ioc_.run();
        } catch (const std::exception& error) {
          std::fprintf(stderr, "[nav_web] io 线程异常退出: %s\n", error.what());
        }
      });
    }
  } catch (...) {
    started_.store(false);
    error_code close_ec;
    if (acceptor_) {
      acceptor_->close(close_ec);
      acceptor_.reset();
    }
    if (work_guard_) {
      work_guard_->reset();
      work_guard_.reset();
    }
    ioc_.stop();
    for (auto& thread : threads_) {
      if (thread.joinable()) {
        thread.join();
      }
    }
    threads_.clear();
    throw;
  }
}

void ServerState::stop() {
  if (!started_.exchange(false)) {
    return;  // 幂等；也处理从未 start() 的析构
  }
  stopped_.store(true, std::memory_order_release);

  if (threads_.empty()) {
    error_code ec;
    if (acceptor_) {
      acceptor_->close(ec);
      acceptor_.reset();
    }
    if (work_guard_) {
      work_guard_->reset();
      work_guard_.reset();
    }
    ioc_.stop();
    return;
  }

  // 1) 在 accept strand 上关闭 acceptor / 定时器并通知每个连接关闭。
  auto barrier = std::make_shared<ShutdownBarrier>();
  auto weak = weak_from_this();
  asio::post(accept_strand_, [weak, barrier]() {
    if (auto self = weak.lock()) {
      self->begin_shutdown(barrier);
    } else {
      barrier->done();
    }
  });

  // 2) 等连接关完（最多 2s，避免个别连接卡住整个退出流程）。
  barrier->wait_for(std::chrono::seconds(2));

  // 3) 停 io_context、join 全部 io 线程，此后不再有回调执行。
  if (work_guard_) {
    work_guard_->reset();
    work_guard_.reset();
  }
  ioc_.stop();
  for (auto& thread : threads_) {
    if (thread.joinable()) {
      thread.join();
    }
  }
  threads_.clear();

  // 4) 无并发情况下做最后清理。
  {
    std::lock_guard<std::mutex> lock(mutex_);
    timer_running_ = false;
    sessions_.clear();
    ws_clients_.clear();
  }
  error_code ec;
  if (acceptor_) {
    acceptor_->close(ec);
    acceptor_.reset();
  }
}

void ServerState::do_accept() {
  if (stopped_.load(std::memory_order_acquire) || !acceptor_) {
    return;
  }
  auto socket = std::make_shared<tcp::socket>(ioc_);
  acceptor_->async_accept(
      *socket, asio::bind_executor(accept_strand_, [weak = weak_from_this(), socket](
                                               const error_code& ec) mutable {
        if (auto self = weak.lock()) {
          self->on_accept(ec, std::move(socket));
        }
      }));
}

void ServerState::on_accept(const error_code& ec, std::shared_ptr<tcp::socket> socket) {
  if (stopped_.load(std::memory_order_acquire)) {
    return;
  }
  if (ec) {
    if (ec != asio::error::operation_aborted && acceptor_ && acceptor_->is_open()) {
      do_accept();  // 瞬时错误（如 EMFILE）继续接受后续连接
    }
    return;
  }

  error_code option_ec;
  socket->set_option(tcp::no_delay(true), option_ec);

  auto session = std::make_shared<HttpSession>(beast::tcp_stream(std::move(*socket)), this,
                                               asio::make_strand(ioc_));
  session->start();
  do_accept();
}

void ServerState::begin_shutdown(const std::shared_ptr<ShutdownBarrier>& barrier) {
  error_code ec;
  if (acceptor_) {
    acceptor_->close(ec);
    acceptor_.reset();
  }

  std::vector<std::shared_ptr<SessionBase>> sessions;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    timer_running_ = false;
    sessions.reserve(sessions_.size());
    for (auto& entry : sessions_) {
      if (auto session = entry.second.lock()) {
        sessions.push_back(std::move(session));
      }
    }
    sessions_.clear();
    ws_clients_.clear();
  }

  barrier->add(static_cast<int>(sessions.size()));
  for (auto& session : sessions) {
    session->shutdown(barrier);
  }
  barrier->done();
}

HttpResponse ServerState::invoke_handler(const HttpRequest& request) {
  try {
    return handler_(request);
  } catch (const std::exception& error) {
    log_handler_error(error.what());
  } catch (...) {
    log_handler_error("unknown exception");
  }
  return make_internal_error();
}

Json ServerState::state_snapshot() {
  Json snapshot = Json::object();
  try {
    snapshot = provider_();
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[nav_web] WebSocket provider 异常: %s\n", error.what());
    return snapshot;
  } catch (...) {
    std::fprintf(stderr, "[nav_web] WebSocket provider 未知异常\n");
    return snapshot;
  }
  if (!snapshot.is_object()) {
    return Json::object();
  }
  return snapshot;
}

void ServerState::register_session(const std::shared_ptr<SessionBase>& session) {
  std::lock_guard<std::mutex> lock(mutex_);
  sessions_[session->id()] = session;
}

void ServerState::register_ws(const std::shared_ptr<WsSession>& client) {
  std::lock_guard<std::mutex> lock(mutex_);
  sessions_[client->id()] = client;
  ws_clients_[client->id()] = client;
  if (!timer_running_ && !stopped_.load(std::memory_order_acquire)) {
    timer_running_ = true;
    schedule_broadcast_locked(std::chrono::milliseconds(0));  // 首帧尽快发出
  }
}

void ServerState::unregister_session(std::uint64_t id) {
  std::lock_guard<std::mutex> lock(mutex_);
  sessions_.erase(id);
  ws_clients_.erase(id);
}

void ServerState::schedule_broadcast_locked(std::chrono::milliseconds delay) {
  state_timer_.expires_after(delay);
  auto weak = weak_from_this();
  state_timer_.async_wait([weak](const error_code& ec) {
    if (auto self = weak.lock()) {
      self->on_broadcast(ec);
    }
  });
}

void ServerState::on_broadcast(const error_code& ec) {
  if (ec || stopped_.load(std::memory_order_acquire)) {
    std::lock_guard<std::mutex> lock(mutex_);
    timer_running_ = false;
    return;
  }

  std::vector<std::shared_ptr<WsSession>> clients;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    clients.reserve(ws_clients_.size());
    for (auto& entry : ws_clients_) {
      if (auto client = entry.second.lock()) {
        clients.push_back(std::move(client));
      }
    }
  }

  if (clients.empty()) {
    std::lock_guard<std::mutex> lock(mutex_);
    timer_running_ = false;
    return;
  }

  // 所有客户端共享同一次快照生成。
  const Json snapshot = state_snapshot();
  for (auto& client : clients) {
    client->deliver(snapshot);
  }

  std::lock_guard<std::mutex> lock(mutex_);
  if (stopped_.load(std::memory_order_acquire)) {
    timer_running_ = false;
    return;
  }
  for (auto it = ws_clients_.begin(); it != ws_clients_.end();) {
    it = it->second.expired() ? ws_clients_.erase(it) : std::next(it);
  }
  if (ws_clients_.empty()) {
    timer_running_ = false;
    return;
  }
  schedule_broadcast_locked(kStateInterval);
}

}  // namespace

// HttpResponse -> Beast 标准响应。状态行、Content-Length、Connection 与
// reason phrase 全部交给 Beast 生成（不再手工拼 HTTP 报文）。
http::response<http::string_body> make_http_response(const HttpResponse& response,
                                                      bool keep_alive, bool head_only) {
  int status = response.status;
  if (status < 100 || status > 599) {
    status = 500;
  }

  http::response<http::string_body> message;
  message.version(11);
  message.result(status);
  message.set(http::field::server, "nav_web");

  const std::string& content_type =
      response.content_type.empty() ? std::string(kDefaultContentType) : response.content_type;
  message.set(http::field::content_type, content_type);

  for (const auto& header : response.headers) {
    if (!valid_header_name(header.first) || !valid_header_value(header.second)) {
      continue;  // 防止头部注入；非法头直接丢弃
    }
    const std::string lowered = lower_ascii(header.first);
    if (lowered == "content-length" || lowered == "transfer-encoding" ||
        lowered == "connection" || lowered == "server") {
      continue;  // 这些头由本层统一生成
    }
    message.set(header.first, header.second);
  }

  message.keep_alive(keep_alive);  // Beast 负责 Connection 头

  if (!status_allows_body(status)) {
    // 1xx/204 按 RFC 7230 §3.3.2 不得携带 Content-Length；304 按 RFC 7232
    // 不再输出旧实现的 Content-Length: 0（否则下游会误判 304 的实体长度）。
    message.body().clear();
    return message;
  }

  message.body() = response.body;
  message.prepare_payload();  // Beast 计算并写入 Content-Length
  if (head_only) {
    message.body().clear();  // HEAD：保留 Content-Length，不发送 body
  }
  return message;
}

// ---- HttpServer 公开接口 -------------------------------------------------

struct HttpServer::Impl {
  std::shared_ptr<ServerState> state;
};

HttpServer::HttpServer(std::string host, unsigned short port, HttpHandler handler,
                       WsProvider provider)
    : impl_(new Impl{std::make_shared<ServerState>(
          std::move(host), port, std::move(handler), std::move(provider))}) {}

HttpServer::~HttpServer() {
  if (impl_ && impl_->state) {
    impl_->state->stop();
  }
}

void HttpServer::start() { impl_->state->start(); }

void HttpServer::stop() {
  if (impl_ && impl_->state) {
    impl_->state->stop();
  }
}

}  // namespace nav_web
