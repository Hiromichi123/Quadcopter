#pragma once

#include <cstdlib>
#include <pwd.h>
#include <string>
#include <unistd.h>

// 统一路径解析: 与 scripts/jxg.env 使用同一组变量名。
// 不写死用户名/仓库位置:
//   HOME 优先 JXG_HOME, 其次 $HOME, 最后 passwd 数据库
//   ROOT 优先 JXG_ROOT, 其次可执行文件位置(bin/..), 最后编译期源码根
namespace jxg_paths {

inline std::string EnvOr(const char *key, const std::string &fallback)
{
    const char *v = std::getenv(key);
    return (v && *v) ? std::string(v) : fallback;
}

inline std::string Home()
{
    const char *jxg = std::getenv("JXG_HOME");
    if (jxg && *jxg) return jxg;
    const char *env = std::getenv("HOME");
    if (env && *env) return env;
    if (const passwd *pw = ::getpwuid(::getuid())) {
        if (pw->pw_dir && *pw->pw_dir) return pw->pw_dir;
    }
    return "/";
}

inline std::string ExeDir()
{
    char buf[4096];
    const ssize_t n = ::readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (n <= 0) return {};
    const std::string path(buf, static_cast<size_t>(n));
    const size_t slash = path.find_last_of('/');
    return slash == std::string::npos ? std::string() : path.substr(0, slash);
}

// 可执行文件位于 <root>/bin/web_server 时返回 <root>；否则返回其所在目录。
inline std::string RootFromExe()
{
    const std::string dir = ExeDir();
    if (dir.empty()) return {};
    if (dir.size() >= 4 && dir.compare(dir.size() - 4, 4, "/bin") == 0)
        return dir.substr(0, dir.size() - 4);
    return dir;
}

inline std::string Root()
{
    const char *env = std::getenv("JXG_ROOT");
    if (env && *env) return env;
    const std::string from_exe = RootFromExe();
    if (!from_exe.empty()) return from_exe;
#ifdef JXG_SOURCE_ROOT
    return JXG_SOURCE_ROOT;
#else
    return Home();
#endif
}

inline std::string Scripts()
{
    return EnvOr("JXG_SCRIPTS", Root() + "/scripts");
}

// 工作区: 若仓库位于 <ws>/src/<pkg>, 则 ws = <ws>; 否则退回 $HOME/ros2_ws。
inline std::string RosWs()
{
    const char *env = std::getenv("JXG_ROS_WS");
    if (env && *env) return env;
    const std::string root = Root();
    const size_t p = root.find_last_of('/');
    if (p != std::string::npos) {
        const std::string parent = root.substr(0, p);
        if (parent.size() >= 4 && parent.compare(parent.size() - 4, 4, "/src") == 0)
            return parent.substr(0, parent.size() - 4);
    }
    return Home() + "/ros2_ws";
}

inline std::string Install()
{
    return EnvOr("JXG_INSTALL", RosWs() + "/install");
}

inline std::string Data()
{
    return EnvOr("JXG_DATA", Home());
}

inline std::string State()
{
    return EnvOr("JXG_STATE", Home() + "/.local/state");
}

}  // namespace jxg_paths
