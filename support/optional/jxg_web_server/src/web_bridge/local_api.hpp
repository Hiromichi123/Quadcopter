#pragma once

#include <functional>
#include <map>
#include <string>
#include <utility>
#include <vector>

// 本机(web_server 内)HTTP API 的统一返回。
// 由 web_bridge 在 BrainPath 代理之前调用; 返回 false 表示不接管该路径。
namespace local_api {

struct Response
{
    int status = 200;
    std::string content_type = "application/json; charset=utf-8";
    std::string body;
    std::vector<std::pair<std::string, std::string>> headers;
};

using Handler = std::function<bool(
    const std::string &method,
    const std::string &path,
    const std::string &query,
    const std::map<std::string, std::string> &headers,
    const std::string &body,
    Response *out)>;

// web_server_main 启动时注入 LocalApi::Handle
inline Handler handler;

}  // namespace local_api
