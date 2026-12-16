#pragma once

// ---------------------------------------------------------------------------
// 定位事件留证（P3）：单条事件 JSON 写入器。
// 方案：docs/planning/_loop/loc-robustness-20261210/plan.md §7
//
// - 目录：loc_incident_dir（空 ⇒ $HOME/.ros/loc_incidents），按天 YYYYMMDD/
// - 文件名：<unix_ms>_<seq>_<EVENT>.json
// - 先写 <file>.tmp，fsync 后 rename（原子可见；读者不会看到半条事件）
// - C++14 手写 JSON，无第三方依赖，可脱离 ROS 单测
//
// 事件字段（最少）：
//   schema=1, task, t_wall, t_ros, event, state, reason,
//   metrics{...}, poses{map_T_odom, map_T_base, odom_T_base}
// poses 中未知的矩阵写 null（启动完成前 / 无位姿时不要伪造单位阵）。
// ---------------------------------------------------------------------------

#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <Eigen/Dense>

namespace loc_incident
{

constexpr int kSchema = 1;
constexpr const char *kTask = "loc-robustness-20261210";

struct Poses
{
    bool map_T_odom_valid = false;
    bool map_T_base_valid = false;
    bool odom_T_base_valid = false;
    Eigen::Matrix4d map_T_odom = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d map_T_base = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d odom_T_base = Eigen::Matrix4d::Identity();
};

struct Metric
{
    std::string key;
    std::string json_value; ///< 已序列化：数字 / 布尔 / 带引号字符串
};

/// @brief 一条待写事件（链式构造，调用处可读性优先）
class Event
{
public:
    Event(std::string event, std::string state, std::string reason, double t_ros)
        : event_(std::move(event)), state_(std::move(state)),
          reason_(std::move(reason)), t_ros_(t_ros)
    {
    }

    Event &Num(const std::string &key, double v, int precision = 6)
    {
        char buf[64];
        if (!std::isfinite(v))
        {
            metrics_.push_back({key, "null"});
            return *this;
        }
        std::snprintf(buf, sizeof(buf), "%.*f", precision, v);
        metrics_.push_back({key, buf});
        return *this;
    }

    Event &Int(const std::string &key, long long v)
    {
        metrics_.push_back({key, std::to_string(v)});
        return *this;
    }

    Event &Bool(const std::string &key, bool v)
    {
        metrics_.push_back({key, v ? "true" : "false"});
        return *this;
    }

    Event &Str(const std::string &key, const std::string &v)
    {
        metrics_.push_back({key, Quote(v)});
        return *this;
    }

    Event &LegId(const std::string &leg_id)
    {
        leg_id_ = leg_id;
        return *this;
    }

    Event &SetPoses(const Poses &p)
    {
        poses_ = p;
        return *this;
    }

    const std::string &event() const { return event_; }
    const std::string &state() const { return state_; }
    const std::string &reason() const { return reason_; }
    double t_ros() const { return t_ros_; }
    const std::vector<Metric> &metrics() const { return metrics_; }
    const Poses &poses() const { return poses_; }
    const std::string &leg_id() const { return leg_id_; }

    /// @brief JSON 字符串转义（含控制字符）
    static std::string Escape(const std::string &in)
    {
        std::string out;
        out.reserve(in.size() + 8);
        for (unsigned char c : in)
        {
            switch (c)
            {
            case '"':
                out += "\\\"";
                break;
            case '\\':
                out += "\\\\";
                break;
            case '\b':
                out += "\\b";
                break;
            case '\f':
                out += "\\f";
                break;
            case '\n':
                out += "\\n";
                break;
            case '\r':
                out += "\\r";
                break;
            case '\t':
                out += "\\t";
                break;
            default:
                if (c < 0x20)
                {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", c);
                    out += buf;
                }
                else
                {
                    out += static_cast<char>(c);
                }
            }
        }
        return out;
    }

    static std::string Quote(const std::string &in)
    {
        return std::string("\"") + Escape(in) + "\"";
    }

private:
    std::string event_;
    std::string state_;
    std::string reason_;
    double t_ros_;
    std::string leg_id_;
    Poses poses_;
    std::vector<Metric> metrics_;
};

/// @brief 事件写入器（进程内串行；每次写入独立文件）
class Writer
{
public:
    Writer() = default;

    void Configure(const std::string &dir, bool enabled)
    {
        std::lock_guard<std::mutex> lk(mu_);
        dir_ = ResolveDir(dir);
        enabled_ = enabled;
    }

    bool enabled() const
    {
        std::lock_guard<std::mutex> lk(mu_);
        return enabled_;
    }

    std::string directory() const
    {
        std::lock_guard<std::mutex> lk(mu_);
        return dir_;
    }

    /// @brief 写一条事件；dir/IO 失败返回 false 并填 error（不抛异常）
    bool Write(const Event &ev, std::string *error = nullptr)
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!enabled_)
            return true;

        const int64_t t_wall_ms = NowUnixMs();
        const std::string day = DayDir(t_wall_ms / 1000);
        const std::string dir = JoinPath(dir_, day);
        if (!MakeDirs(dir))
        {
            SetError(error, "mkdir failed: " + dir + " (" + std::strerror(errno) + ")");
            return false;
        }

        const uint64_t seq = seq_.fetch_add(1);
        char fname[256];
        std::snprintf(fname, sizeof(fname), "%lld_%06llu_%s.json",
                      static_cast<long long>(t_wall_ms),
                      static_cast<unsigned long long>(seq),
                      ev.event().c_str());
        const std::string final_path = JoinPath(dir, fname);
        const std::string tmp_path = final_path + ".tmp";

        std::string body = Render(ev, t_wall_ms, seq);
        FILE *f = std::fopen(tmp_path.c_str(), "wb");
        if (!f)
        {
            SetError(error, "fopen failed: " + tmp_path + " (" + std::strerror(errno) + ")");
            return false;
        }
        const size_t n = std::fwrite(body.data(), 1, body.size(), f);
        const bool flushed = (std::fflush(f) == 0);
        const bool synced = flushed && (::fsync(::fileno(f)) == 0);
        const bool closed = (std::fclose(f) == 0);
        if (n != body.size() || !synced || !closed)
        {
            std::remove(tmp_path.c_str());
            SetError(error, "write failed: " + tmp_path);
            return false;
        }
        if (std::rename(tmp_path.c_str(), final_path.c_str()) != 0)
        {
            std::remove(tmp_path.c_str());
            SetError(error, "rename failed: " + tmp_path + " -> " + final_path +
                                " (" + std::strerror(errno) + ")");
            return false;
        }
        return true;
    }

    /// @brief 供单测/汇总工具：目录展开规则（空 ⇒ $HOME/.ros/loc_incidents）
    static std::string ResolveDir(const std::string &dir)
    {
        std::string d = dir;
        if (d.empty())
        {
            const char *home = std::getenv("HOME");
            d = (home && *home) ? std::string(home) + "/.ros/loc_incidents"
                                : std::string(".ros/loc_incidents");
        }
        while (d.size() > 1 && d.back() == '/')
            d.pop_back();
        return d;
    }

private:
    static int64_t NowUnixMs()
    {
        struct timespec ts;
        ::clock_gettime(CLOCK_REALTIME, &ts);
        return static_cast<int64_t>(ts.tv_sec) * 1000 +
               static_cast<int64_t>(ts.tv_nsec / 1000000);
    }

    static std::string DayDir(int64_t unix_s)
    {
        std::time_t t = static_cast<std::time_t>(unix_s);
        struct tm tmv;
        ::localtime_r(&t, &tmv);
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%04d%02d%02d",
                      tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday);
        return buf;
    }

    static std::string IsoUtc(int64_t unix_ms)
    {
        std::time_t t = static_cast<std::time_t>(unix_ms / 1000);
        struct tm tmv;
        ::gmtime_r(&t, &tmv);
        char buf[96];
        std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02d.%03dZ",
                      tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                      tmv.tm_hour, tmv.tm_min, tmv.tm_sec,
                      static_cast<int>(unix_ms % 1000));
        return buf;
    }

    static std::string JoinPath(const std::string &a, const std::string &b)
    {
        if (a.empty())
            return b;
        if (a.back() == '/')
            return a + b;
        return a + "/" + b;
    }

    /// @brief POSIX 逐级 mkdir（EEXIST 视为成功）
    static bool MakeDirs(const std::string &path)
    {
        if (path.empty())
            return false;
        std::string cur;
        size_t i = 0;
        if (path[0] == '/')
        {
            cur = "/";
            i = 1;
        }
        while (i <= path.size())
        {
            const size_t slash = path.find('/', i);
            const std::string part = path.substr(i, slash == std::string::npos ? std::string::npos : slash - i);
            if (!part.empty() && part != ".")
            {
                if (!cur.empty() && cur.back() != '/')
                    cur += '/';
                cur += part;
                if (::mkdir(cur.c_str(), 0755) != 0 && errno != EEXIST)
                    return false;
            }
            if (slash == std::string::npos)
                break;
            i = slash + 1;
        }
        return true;
    }

    static void AppendMatrix(std::string &out, const Eigen::Matrix4d &m)
    {
        out += '[';
        for (int r = 0; r < 4; ++r)
        {
            if (r)
                out += ',';
            out += '[';
            for (int c = 0; c < 4; ++c)
            {
                if (c)
                    out += ',';
                char buf[64];
                std::snprintf(buf, sizeof(buf), "%.9f", m(r, c));
                out += buf;
            }
            out += ']';
        }
        out += ']';
    }

    static std::string Render(const Event &ev, int64_t t_wall_ms, uint64_t seq)
    {
        std::string out;
        out.reserve(1024);
        out += "{\"schema\":";
        out += std::to_string(kSchema);
        out += ",\"task\":";
        out += Event::Quote(kTask);
        out += ",\"seq\":";
        out += std::to_string(seq);
        out += ",\"t_wall\":";
        out += std::to_string(t_wall_ms);
        out += ",\"t_wall_iso\":";
        out += Event::Quote(IsoUtc(t_wall_ms));
        out += ",\"t_ros\":";
        {
            char buf[64];
            std::snprintf(buf, sizeof(buf), "%.6f", ev.t_ros());
            out += buf;
        }
        out += ",\"leg_id\":";
        out += Event::Quote(ev.leg_id());
        out += ",\"event\":";
        out += Event::Quote(ev.event());
        out += ",\"state\":";
        out += Event::Quote(ev.state());
        out += ",\"reason\":";
        out += Event::Quote(ev.reason());

        out += ",\"metrics\":{";
        bool first = true;
        for (const auto &m : ev.metrics())
        {
            if (!first)
                out += ',';
            first = false;
            out += Event::Quote(m.key);
            out += ':';
            out += m.json_value;
        }
        out += "},\"poses\":{";

        const Poses &p = ev.poses();
        auto append_pose = [&out](const char *name, bool valid, const Eigen::Matrix4d &m)
        {
            out += '"';
            out += name;
            out += "\":";
            if (valid)
                AppendMatrix(out, m);
            else
                out += "null";
        };
        append_pose("map_T_odom", p.map_T_odom_valid, p.map_T_odom);
        out += ',';
        append_pose("map_T_base", p.map_T_base_valid, p.map_T_base);
        out += ',';
        append_pose("odom_T_base", p.odom_T_base_valid, p.odom_T_base);
        out += "}}\n";
        return out;
    }

    void SetError(std::string *error, const std::string &msg) const
    {
        if (error)
            *error = msg;
    }

    mutable std::mutex mu_;
    bool enabled_ = false;
    std::string dir_;
    std::atomic<uint64_t> seq_{0};
};

} // namespace loc_incident
