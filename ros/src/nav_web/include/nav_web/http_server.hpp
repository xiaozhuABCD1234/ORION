#pragma once

#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <boost/beast/http.hpp>

#include "nav_web/json_util.hpp"

namespace nav_web {

struct HttpRequest {
  std::string method;
  std::string target;
  std::string path;
  std::string query;
  std::unordered_map<std::string, std::string> headers;
  std::string body;
};

struct HttpResponse {
  int status{200};
  std::string content_type{"application/json"};
  std::string body;
  std::vector<std::pair<std::string, std::string>> headers;
};

using HttpHandler = std::function<HttpResponse(const HttpRequest&)>;
/** 返回当前完整状态快照；只有存在 WebSocket 客户端时才会被调用。 */
using WsProvider = std::function<Json()>;

/**
 * 把 HttpResponse 转成 Beast 标准响应：状态行 / Content-Length / Connection /
 * reason phrase 全部由 Beast 生成。
 *
 * - HEAD：保留 GET 的 Content-Length，但不携带 body；
 * - 1xx/204/304：不携带 body，也不携带 Content-Length（RFC 7230 §3.3.2、
 *   RFC 7232；旧实现会给 304 写 Content-Length: 0）；
 * - 非法/保留头（Content-Length、Transfer-Encoding、Connection、Server）与
 *   带 CR/LF 的注入头在此层过滤。
 */
boost::beast::http::response<boost::beast::http::string_body> make_http_response(
    const HttpResponse& response, bool keep_alive, bool head_only);

/**
 * Boost.Beast HTTP/1.1 + WebSocket 服务器（无 TLS）。
 * /ws/state：5Hz 推送变化字段，首帧完整；每个客户端只保留最新一帧。
 */
class HttpServer {
public:
  HttpServer(std::string host, unsigned short port, HttpHandler handler, WsProvider provider);
  ~HttpServer();

  HttpServer(const HttpServer&) = delete;
  HttpServer& operator=(const HttpServer&) = delete;

  void start();
  void stop();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace nav_web
