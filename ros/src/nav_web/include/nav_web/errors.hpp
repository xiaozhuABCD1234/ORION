#pragma once

#include <stdexcept>
#include <string>

namespace nav_web {

/** HTTP 层可识别的业务异常：status 决定响应码。 */
class ApiError : public std::runtime_error {
public:
  ApiError(int status, const std::string& message)
      : std::runtime_error(message), status_(status) {}

  int status() const noexcept { return status_; }

private:
  int status_;
};

inline ApiError bad_request(const std::string& message) { return ApiError(400, message); }
inline ApiError not_found_api(const std::string& message) { return ApiError(404, message); }
inline ApiError conflict(const std::string& message) { return ApiError(409, message); }
inline ApiError unavailable(const std::string& message) { return ApiError(503, message); }

}  // namespace nav_web
