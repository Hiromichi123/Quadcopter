// ============================================================================
// brain_proxy —— 平台数据面在机器人侧的聚合器
//
// 平台与大小脑不保证同网、大小脑没有外网地址,平台不得直连 8088/9101。
// 平台沿机器人主动建立的 TCP 桥下发 data_req,本模块在机器人自身局域网内
// 取数(大脑 Web / 中继),结果由 platform_bridge 沿同一连接上行。
//
// 只做 HTTP 拉取与 JSON 透传,不修改大脑侧任何文件或状态(写接口仅转发)。
// ============================================================================
#ifndef BRAIN_PROXY_HPP
#define BRAIN_PROXY_HPP

#include <string>

namespace brain_proxy
{
struct Result
{
    bool        ok = false;
    std::string json;   // 原始 JSON 文本(可空)
    std::string bin;    // 原始二进制(可空,发送前由调用方 base64)
    std::string mime;   // 二进制 MIME
    std::string error;  // ok=false 时的原因(不含上游响应体)
};

/// 执行一次数据面请求。res/args_json 与平台协议一致。
Result Fetch(const std::string &res, const std::string &args_json);

// ---- 供 platform_bridge 复用 ROS 命令构造/校验(内部实现保持不变)
std::string RosSetupPrefixForShell();
std::string ShellQuoteForShell(const std::string &text);
bool        ValidateRosName(const std::string &name);
std::string NormalizeRosTypeForPlatform(const std::string &type);
}  // namespace brain_proxy

#endif  // BRAIN_PROXY_HPP
