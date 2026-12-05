#ifndef JXG_YOLO_API_HPP
#define JXG_YOLO_API_HPP

// ============================================================================
// yolo_api: 8088 内置的「智能分析 / 算法布控 / 模型管理」后端
//
// 数据面直连本机 yolo_node 的 HTTP 控制面 127.0.0.1:9123：
//   GET  /state    4 路会话状态 + 检测框
//   GET  /models   模型 registry（含 models/*.model.json 热加载）
//   POST /command?action=start|stop|settings|remove&session=s1...
//
// 本地持久化（JSON 文件，不依赖平台）：
//   <repo>/data/yolo/sessions.json   布控会话配置
//   <repo>/data/yolo/rules.json      告警规则
//   <repo>/data/yolo/alarms.jsonl    告警历史
//   <repo>/data/yolo/evidence/*.jpg  告警证据图
//
// 模型库就是设备自己的 ~/ros2_ws/src/jxg_yolo/models：
//   文件写入 models/，元数据写 <model_id>.model.json（sidecar 覆盖内置 registry）
// ============================================================================

#include <map>
#include <string>

namespace yolo_api {

struct Result {
    int status = 200;
    std::string body;
    std::string content_type = "application/json; charset=utf-8";
    std::string extra_header;
    bool raw = false;   // true: body 按原始字节发送（图片 / CSV）
};

void Start();   // 幂等；启动告警引擎线程并加载本地配置
void Stop();

Result Dispatch(const std::string &method, const std::string &path,
                const std::map<std::string, std::string> &query,
                const std::string &body);

}  // namespace yolo_api

#endif  // JXG_YOLO_API_HPP
