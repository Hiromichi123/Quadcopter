// ============================================================================
// board_ops —— 板端运维能力(供 platform_bridge 的 ops 协议调用)
//
// 功能:系统信息采集、systemd 单元状态/控制、journalctl 日志尾读与流式跟随。
// 设计:对外只产出 JSON 片段字符串,不依赖 ROS/平台协议;内部自行 fork/exec,
//       不经过 shell,参数按 argv 传递,避免注入。
// ============================================================================
#ifndef BOARD_OPS_HPP
#define BOARD_OPS_HPP

#include <functional>
#include <string>

namespace board_ops
{
// 允许运维的 systemd 单元(rl-real-jxg / jxg-web)与动作(start/stop/restart)
bool ValidUnit(const std::string &unit);
bool ValidAction(const std::string &action);

/// 系统信息 data:{"hostname","kernel","uptime_seconds","loadavg","cpu_count",
///                "mem_total","mem_available","disks","cpu_temp_c"}
std::string SystemJson();

/// 服务状态 data:{"services":[{"unit","active","sub","pid","desc","uptime_seconds","started_at"}]}
std::string ServicesJson();

/// 服务控制 data:{"unit","action","ok","code","output"}
std::string ServiceActionJson(const std::string &unit, const std::string &action);

/// 日志尾读 data:{"unit","lines":["..."]}
std::string LogTailJson(const std::string &unit, int lines);

/// 启动日志跟随(journalctl -f),每读到一行调用 emit(已过滤 libselinux 噪声)。
/// 阻塞直到子进程退出或被 LogStreamStop() 终止;返回 true 表示流已成功建立。
bool LogStreamStart(const std::string &unit, int lines, std::function<void(const std::string &)> emit);

/// 终止日志跟随(同步发信号,由 LogStreamStart 所在线程回收子进程)
void LogStreamStop();

/// 最近一次日志流是否由 LogStreamStop() 主动终止(reason=stop / exit 判定用)
bool LogStreamStopRequested();

// ---------------------------------------------------------------- 交互终端(PTY)
/// 启动 /bin/bash 登录 shell 的伪终端;on_data 收到已 base64 编码的数据块。
/// 同一 id 重复启动会先关闭旧会话。
bool PtyStart(const std::string &id, int cols, int rows,
              std::function<void(const std::string &)> on_data);
/// 向终端写入原始字节(内部互斥保护 master fd)
bool PtyInput(const std::string &id, const std::string &raw);
/// 调整终端窗口大小(ioctl TIOCSWINSZ)
bool PtyResize(const std::string &id, int cols, int rows);
/// 关闭会话:终止子进程并回收读线程
void PtyClose(const std::string &id);
/// 关闭全部会话(断连清理)
void PtyCloseAll();
/// 子进程退出回调(id, 退出码),由读线程在 EOF/错误时触发
void PtySetExitHandler(std::function<void(const std::string &, int)> cb);

// ---------------------------------------------------------------- 文件管理(白名单当前用户 HOME)
/// 各函数返回 {"ok":true,"data":{...}} 或 {"ok":false,"error":"..."}
std::string FsListJson(const std::string &path);
std::string FsReadJson(const std::string &path);
std::string FsWriteJson(const std::string &path, const std::string &b64);
std::string FsMkdirJson(const std::string &path);
std::string FsDeleteJson(const std::string &path);

// ---------------------------------------------------------------- SLAM 地图(~/lidar_maps)
/// 各函数返回 {"ok":true,"data":{...}} 或 {"ok":false,"error":"..."}
/// map_list data:{"dir","maps":[{"name","size","mtime","points","frames","elapsed_s","voxel_size"}]}
std::string MapListJson();
/// map_read data:{"name","count","total_points","step","bounds":{"min","max"},
///                "xyz":"<base64 float32 LE x,y,z>","rgb":"<base64 uint8 RGB>","has_rgb"}
std::string MapReadJson(const std::string &name, int max_points);
/// map_delete data:{"name","deleted":true}(顺带删除同名 .json 边车)
std::string MapDeleteJson(const std::string &name);

// ---------------------------------------------------------------- 只读系统信息
/// 进程列表 data:{"procs":[{"pid","ppid","comm","state","rss_kb","cpu_s","cmd"}]}
std::string PsJson();
/// 网络接口 data:{"ifaces":[{"name","up","running","loopback","operstate","mac","mtu","type","v4","v6","rx","tx","rx_err","tx_err"}]}
std::string NetJson();
/// /dev 顶层枚举 data:{"devs":[{"name","type","major","minor","size","mtime","link"}]}
std::string DevJson();
/// 本次启动的 journalctl 日志 data:{"lines":["..."]}
std::string SyslogJson(int lines);
/// 版本信息 data:{"proc","version","build","built","cwd"}
std::string AboutJson();

// ---------------------------------------------------------------- 主控模型
/// 模型列表 data:{"policy_dir","robots":[{"name","models":[{"name","active","has_config","files":[...]}]}]}
std::string ModelListJson();
/// 切换模型:改写 <policy_dir>/<robot>/<model>/config.yaml 的 model_name
/// data:{"robot","model","active"} 或 {"ok":false,"error":"..."}
std::string ModelSwitchJson(const std::string &robot, const std::string &model,
                            const std::string &file);

// ---------------------------------------------------------------- base64
std::string Base64Encode(const std::string &s);
bool        Base64Decode(const std::string &in, std::string *out);
}  // namespace board_ops

#endif  // BOARD_OPS_HPP
