#include <gtest/gtest.h>

#include <string>
#include <vector>

#include <boost/beast/http.hpp>

#include "nav_web/http_server.hpp"

namespace {

namespace http = boost::beast::http;
using nav_web::HttpResponse;
using nav_web::make_http_response;

HttpResponse ok_response() {
  HttpResponse response;
  response.content_type = "application/json; charset=utf-8";
  response.body = R"({"ok":true})";
  return response;
}

std::string header(const http::response<http::string_body>& response, http::field name) {
  return std::string(response.base()[name]);
}

}  // namespace

TEST(http_response, get_sets_content_length_and_defaults_to_keep_alive) {
  const auto response = make_http_response(ok_response(), true, false);
  EXPECT_EQ(response.result_int(), 200);
  EXPECT_EQ(response.version(), 11U);
  EXPECT_EQ(response.reason(), "OK");
  EXPECT_EQ(std::string(response.body()), R"({"ok":true})");
  EXPECT_EQ(response.base().count(http::field::content_length), 1U);
  EXPECT_EQ(header(response, http::field::content_length), "11");
  EXPECT_EQ(header(response, http::field::server), "nav_web");
  EXPECT_EQ(header(response, http::field::content_type), "application/json; charset=utf-8");
  // HTTP/1.1 默认持久连接，Beast 不再显式写 Connection: keep-alive。
  EXPECT_EQ(response.base().count(http::field::connection), 0U);
  EXPECT_TRUE(response.keep_alive());
}

TEST(http_response, connection_close_is_managed_by_beast) {
  const auto response = make_http_response(ok_response(), false, false);
  EXPECT_EQ(header(response, http::field::connection), "close");
  EXPECT_FALSE(response.keep_alive());
}

TEST(http_response, head_keeps_content_length_but_drops_body) {
  const auto response = make_http_response(ok_response(), true, true);
  EXPECT_TRUE(response.body().empty());
  EXPECT_EQ(response.base().count(http::field::content_length), 1U);
  EXPECT_EQ(header(response, http::field::content_length), "11");
  EXPECT_EQ(response.base().count(http::field::transfer_encoding), 0U);
}

TEST(http_response, no_content_and_not_modified_have_no_body_or_content_length) {
  for (const int status : {204, 304}) {
    HttpResponse payload = ok_response();
    payload.status = status;
    payload.headers.push_back({"ETag", "\"42\""});
    const auto response = make_http_response(payload, true, false);
    EXPECT_EQ(response.result_int(), status);
    EXPECT_TRUE(response.body().empty()) << status;
    EXPECT_EQ(response.base().count(http::field::content_length), 0U) << status;
    EXPECT_EQ(response.base().count(http::field::transfer_encoding), 0U) << status;
    EXPECT_EQ(header(response, http::field::etag), "\"42\"") << status;
  }
}

TEST(http_response, header_injection_and_reserved_headers_are_filtered) {
  HttpResponse payload = ok_response();
  payload.headers = {
      {"X-Ok", "1"},
      {"X-Bad", "a\r\nInjected: yes"},
      {"Bad\r\nName", "x"},
      {"Content-Length", "999"},
      {"Transfer-Encoding", "chunked"},
      {"Connection", "close"},
      {"Server", "evil"},
  };
  const auto response = make_http_response(payload, true, false);
  EXPECT_EQ(response.base().count("X-Ok"), 1U);
  EXPECT_EQ(response.base().count("X-Bad"), 0U);
  EXPECT_EQ(response.base().count("Bad\r\nName"), 0U);
  EXPECT_EQ(response.base().count(http::field::content_length), 1U);
  EXPECT_EQ(header(response, http::field::content_length), "11");  // 以 Beast 计算为准
  EXPECT_EQ(response.base().count(http::field::transfer_encoding), 0U);
  EXPECT_EQ(header(response, http::field::server), "nav_web");
}

TEST(http_response, out_of_range_status_becomes_500) {
  HttpResponse payload = ok_response();
  payload.status = 42;
  EXPECT_EQ(make_http_response(payload, false, false).result_int(), 500);
  payload.status = 700;
  EXPECT_EQ(make_http_response(payload, false, false).result_int(), 500);
}

TEST(http_response, empty_content_type_falls_back_to_json) {
  HttpResponse payload;
  payload.content_type.clear();
  payload.body = "{}";
  const auto response = make_http_response(payload, true, false);
  EXPECT_EQ(header(response, http::field::content_type), "application/json");
}
