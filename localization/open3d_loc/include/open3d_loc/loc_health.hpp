#pragma once

// ---------------------------------------------------------------------------
// 定位健康监测（L2）：状态机 + 检测信号。
// 方案：docs/planning/_loop/loc-robustness-20261210/plan.md §4
//       （v4 冻结版 + Δ1 离线回放给出的两处 v4.1 修订：
//         ① 冷启动初始态 OK，拒收/检测器从第一拍就生效；
//         ② 单帧 odom_jump 未标定，DEGRADED 改由 0.6 s 窗净位移
//            > v_max·W + margin（标定 0.40 m）驱动，单帧值只记录。）
// 纯 C++（无 ROS 依赖），便于单测与离线回放对照。
// ---------------------------------------------------------------------------

#include <cstdint>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
#include <deque>
#include <mutex>
#include <algorithm>
#include <utility>

namespace loc_health
{

constexpr double kPi = 3.14159265358979323846;


enum class State : uint8_t
{
    OK = 0,
    DEGRADED = 1,
    LOST = 2
};

inline const char *StateName(State s)
{
    switch (s)
    {
    case State::OK:
        return "OK";
    case State::DEGRADED:
        return "DEGRADED";
    case State::LOST:
        return "LOST";
    }
    return "UNKNOWN";
}

/// @brief 映射到 diagnostic_msgs level：OK=0 / DEGRADED=1(WARN) / LOST=2(ERROR)
inline int StateLevel(State s)
{
    switch (s)
    {
    case State::OK:
        return 0;
    case State::DEGRADED:
        return 1;
    case State::LOST:
        return 2;
    }
    return 0;
}

struct Config
{
    bool enable = false;
    double fitness_threshold = 0.9;

    // 状态迁移（plan §4.1）
    int degraded_reject_streak = 2;
    int lost_reject_streak = 4;
    double window_s = 20.0;
    int window_min_attempts = 6;
    double degraded_accept_rate = 0.5;
    double lost_hold_s = 10.0;
    double lost_no_accept_s = 10.0;
    int ok_accept_streak = 3;
    double ok_fitness_margin = 0.05;

    // 物理不可能（Δ3a）：0.6 s 窗净位移 > v_max*W + margin。
    // Δ1 标定：健康批最大 0.281 m，阈值 0.40 m，余量 0.119 m。
    double phys_window_s = 0.6;
    double phys_vmax_mps = 0.5;
    double phys_margin_m = 0.10;

    // v4 单帧跳变：离线数据无法标定，仅记录
    double single_frame_jump_m = 0.30;

    // 数据面
    double odom_hist_s = 2.0;
    double data_timeout_s = 5.0;

    // 健康开启时的快速重试（只缩短两次 ICP 尝试间的等待）
    double fast_retry_period_s = 0.5;
    int fast_retry_max = 4;

    // v4.1：LOST/DEGRADED 回 OK 的附加 innovation 条件；0 = 关闭（待 Δ2 标定）
    double ok_innovation_max_m = 0.0;
    double ok_innovation_max_deg = 0.0;
};

struct Snapshot
{
    bool enabled = false;
    bool armed = false;
    State state = State::OK;
    std::string reason = "startup";
    double state_age_s = 0.0;
    double degraded_hold_s = 0.0;

    double fitness = 0.0;
    double fitness_med = 0.0;
    double accept_rate = 1.0;
    int accept_count = 0;
    int reject_count = 0;
    int reject_streak = 0;
    int accept_streak = 0;
    int fast_retry_count = 0;
    bool last_attempt_rejected = false;
    double last_accept_age_s = -1.0;

    double innov_m = 0.0;
    double innov_deg = 0.0;

    double odom_travel_m = 0.0;
    double odom_net_m = 0.0;
    double odom_rot_deg = 0.0;
    double odom_jump_m = 0.0;      // 近 5 s 最大单帧位移（记录）
    double odom_phys_peak_m = 0.0; // 近 5 s 最大 0.6 s 窗净位移（触发）
    double odom_phys_thr_m = 0.0;
    double odom_speed_mps = 0.0;
    bool still = false;

    bool loc_initialized = false;
    bool data_ok = true;
    uint64_t pose_version = 0;
    int window_samples = 0;

    double map_T_base_x = 0.0;
    double map_T_base_y = 0.0;
    double map_T_base_yaw_deg = 0.0;
};

struct Transition
{
    State from;
    State to;
    std::string reason;
    double t;
};

class HealthMonitor
{
public:
    void Configure(const Config &cfg) { cfg_ = cfg; }

    bool Enabled() const { return cfg_.enable; }

    /// @brief 定位初始化完成时武装；v4.1：初始态 OK（启动位姿人工给定）
    void Arm(double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        armed_ = true;
        state_ = State::OK;
        last_reason_ = "startup";
        state_since_ = now;
        degraded_since_ = now;
        last_accept_t_ = now;
        last_data_t_ = now;
        has_odom_ = false;
        has_ref_ = false;
        reject_streak_ = 0;
        accept_streak_ = 0;
        fast_retry_count_ = 0;
        last_rejected_ = false;
        still_ = false;
        samples_.clear();
        odom_hist_.clear();
        jump_hist_.clear();
        phys_hist_.clear();
    }

    /// @brief 操作员重定位（/initialpose）：回到 OK 并清空检测窗口
    void ForceOk(double now, const std::string &reason)
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!armed_)
            return;
        if (state_ != State::OK)
            transitions_.push_back({state_, State::OK, reason, now});
        state_ = State::OK;
        last_reason_ = reason;
        state_since_ = now;
        degraded_since_ = now;
        last_accept_t_ = now;
        reject_streak_ = 0;
        accept_streak_ = 0;
        fast_retry_count_ = 0;
        last_rejected_ = false;
        has_ref_ = false; // 下一次 odom 重设 travel 基准
        samples_.clear();
    }

    /// @brief 每个 /Odometry 回调调用一次
    /// @param x,y,yaw_rad base_link 在 odom 系下的位姿
    /// @param map_x,map_y,map_yaw_rad base_link 在 map 系下的位姿（仅供状态输出）
    void OnOdom(double x, double y, double yaw_rad,
                double map_x, double map_y, double map_yaw_rad, double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!cfg_.enable || !armed_)
            return;
        last_data_t_ = now;
        last_map_x_ = map_x;
        last_map_y_ = map_y;
        last_map_yaw_ = map_yaw_rad;

        if (has_odom_)
        {
            const double dt = now - last_odom_t_;
            const double d = std::hypot(x - last_odom_x_, y - last_odom_y_);
            if (dt > 1e-3 && dt < 0.5)
            {
                if (has_ref_)
                    travel_since_ref_ += d;
                jump_hist_.push_back({now, d});
            }
        }
        last_odom_x_ = x;
        last_odom_y_ = y;
        last_odom_yaw_ = yaw_rad;
        last_odom_t_ = now;
        has_odom_ = true;

        if (!has_ref_)
        {
            ref_x_ = x;
            ref_y_ = y;
            ref_yaw_ = yaw_rad;
            travel_since_ref_ = 0.0;
            has_ref_ = true;
        }

        odom_hist_.push_back({now, x, y});
        const double keep = std::max(cfg_.odom_hist_s, cfg_.phys_window_s + 0.5);
        while (!odom_hist_.empty() && now - odom_hist_.front().t > keep)
            odom_hist_.pop_front();
        while (!jump_hist_.empty() && now - jump_hist_.front().t > 5.0)
            jump_hist_.pop_front();

        // Δ3a：0.6 s 窗净位移（滑窗，10 Hz）
        const double phys_net = WindowNetLocked(now, cfg_.phys_window_s);
        if (phys_net >= 0.0)
            phys_hist_.push_back({now, phys_net});
        while (!phys_hist_.empty() && now - phys_hist_.front().t > 5.0)
            phys_hist_.pop_front();

        // 静止窗（用于状态输出；恢复梯子后续步骤再消费）
        const double v = OdomSpeedLocked(now);
        still_ = (v >= 0.0 && v <= 0.05 &&
                  WindowPathLocked(now, 1.0) <= 0.10 &&
                  CountSamplesLocked(now, 1.0) >= 8);

        if (state_ == State::OK && phys_net > PhysThresholdLocked())
            EnterLocked(State::DEGRADED, "odom_phys", now);
    }

    /// @brief 每次 ICP 尝试结束后调用（accept / reject 都算一次 attempt）
    /// @param innov_m/innov_deg seed⁻¹·reg_matrix 的平移/旋转偏差（仅记录）
    void OnAttempt(bool accepted, double fitness, double innov_m, double innov_deg, double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!cfg_.enable || !armed_)
            return;
        last_data_t_ = now;
        last_fitness_ = fitness;
        last_innov_m_ = innov_m;
        last_innov_deg_ = innov_deg;
        samples_.push_back({now, fitness, accepted ? 1 : 0});
        while (!samples_.empty() && now - samples_.front().t > cfg_.window_s)
            samples_.pop_front();
        last_rejected_ = !accepted;

        if (accepted)
        {
            reject_streak_ = 0;
            ++accept_streak_;
            last_accept_t_ = now;
            fast_retry_count_ = 0;
            travel_since_ref_ = 0.0;
            if (has_odom_)
            {
                ref_x_ = last_odom_x_;
                ref_y_ = last_odom_y_;
                ref_yaw_ = last_odom_yaw_;
                has_ref_ = true;
            }
        }
        else
        {
            ++reject_streak_;
            accept_streak_ = 0;
            ++fast_retry_count_;
        }

        const WindowStats st = StatsLocked();

        if (state_ == State::OK)
        {
            if (reject_streak_ >= cfg_.lost_reject_streak)
                EnterLocked(State::LOST, "reject_streak", now);
            else if (reject_streak_ >= cfg_.degraded_reject_streak)
                EnterLocked(State::DEGRADED, "reject_streak", now);
            else if (st.valid && st.accept_rate < cfg_.degraded_accept_rate)
                EnterLocked(State::DEGRADED, "accept_rate", now);
        }
        else if (state_ == State::DEGRADED && reject_streak_ >= cfg_.lost_reject_streak)
        {
            EnterLocked(State::LOST, "reject_streak", now);
        }

        if ((state_ == State::DEGRADED || state_ == State::LOST) && accepted &&
            accept_streak_ >= cfg_.ok_accept_streak &&
            fitness > cfg_.fitness_threshold + cfg_.ok_fitness_margin &&
            InnovationOkLocked(innov_m, innov_deg))
        {
            EnterLocked(State::OK, "recovered", now);
        }
    }

    /// @brief G2 void（无新扫描 / 源点云空）：不迁移状态，但算一次数据面心跳
    void OnVoid(double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!cfg_.enable || !armed_)
            return;
        last_data_t_ = now;
        fast_retry_count_ = 0;
        last_rejected_ = false;
    }

    /// @brief 2 Hz 定时求值：超时类迁移（degraded_hold / last_accept_age）
    void Evaluate(double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!cfg_.enable || !armed_)
            return;
        if (state_ == State::DEGRADED)
        {
            if (now - last_accept_t_ >= cfg_.lost_no_accept_s)
                EnterLocked(State::LOST, "last_accept_age", now);
            else if (now - degraded_since_ >= cfg_.lost_hold_s)
                EnterLocked(State::LOST, "degraded_hold", now);
        }
    }

    /// @brief ICP 周期提示：上一拍被拒且快速重试未用完时用快周期
    double PeriodHint(double normal_period) const
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!cfg_.enable || !armed_)
            return normal_period;
        if (last_rejected_ && fast_retry_count_ < cfg_.fast_retry_max)
            return cfg_.fast_retry_period_s;
        return normal_period;
    }

    Snapshot Get(double now, bool loc_initialized, uint64_t pose_version) const
    {
        std::lock_guard<std::mutex> lk(mu_);
        Snapshot s;
        s.enabled = cfg_.enable;
        s.armed = armed_;
        s.state = state_;
        s.reason = last_reason_;
        s.state_age_s = armed_ ? (now - state_since_) : 0.0;
        s.degraded_hold_s = (state_ == State::DEGRADED) ? (now - degraded_since_) : 0.0;

        const WindowStats st = StatsLocked();
        s.fitness = last_fitness_;
        s.fitness_med = st.median_fitness;
        s.accept_rate = st.accept_rate;
        s.accept_count = st.accepts;
        s.reject_count = st.total - st.accepts;
        s.window_samples = st.total;
        s.reject_streak = reject_streak_;
        s.accept_streak = accept_streak_;
        s.fast_retry_count = fast_retry_count_;
        s.last_attempt_rejected = last_rejected_;
        s.last_accept_age_s = armed_ ? (now - last_accept_t_) : -1.0;
        s.innov_m = last_innov_m_;
        s.innov_deg = last_innov_deg_;

        s.odom_travel_m = travel_since_ref_;
        s.odom_net_m = has_ref_ ? std::hypot(last_odom_x_ - ref_x_, last_odom_y_ - ref_y_) : 0.0;
        s.odom_rot_deg = has_ref_ ? std::fabs(WrapDeg((last_odom_yaw_ - ref_yaw_) * 180.0 / kPi)) : 0.0;
        s.odom_jump_m = MaxScalarLocked(jump_hist_);
        s.odom_phys_peak_m = MaxScalarLocked(phys_hist_);
        s.odom_phys_thr_m = PhysThresholdLocked();
        s.odom_speed_mps = OdomSpeedLocked(now);
        s.still = still_;

        s.loc_initialized = loc_initialized;
        // 未 arm（尚未开始 ICP 采样）时没有数据新鲜度可言，报 false 而不是假装健康
        s.data_ok = armed_ ? (now - last_data_t_ <= cfg_.data_timeout_s) : false;
        s.pose_version = pose_version;

        s.map_T_base_x = last_map_x_;
        s.map_T_base_y = last_map_y_;
        s.map_T_base_yaw_deg = WrapDeg(last_map_yaw_ * 180.0 / kPi);
        return s;
    }

    /// @brief 是否有未取的迁移事件（供 odom 回调决定立即发状态）
    bool HasPendingTransition() const
    {
        std::lock_guard<std::mutex> lk(mu_);
        return !transitions_.empty();
    }

    std::vector<Transition> DrainTransitions()
    {
        std::lock_guard<std::mutex> lk(mu_);
        std::vector<Transition> out(transitions_.begin(), transitions_.end());
        transitions_.clear();
        return out;
    }

private:
    struct OdomSample
    {
        double t;
        double x;
        double y;
    };
    struct IcpSample
    {
        double t;
        double fitness;
        int accepted;
    };
    struct ScalarSample
    {
        double t;
        double v;
    };
    struct WindowStats
    {
        int total = 0;
        int accepts = 0;
        double median_fitness = 0.0;
        double accept_rate = 1.0;
        bool valid = false;
    };

    void EnterLocked(State to, const std::string &reason, double now)
    {
        if (state_ == to)
            return;
        transitions_.push_back({state_, to, reason, now});
        state_ = to;
        last_reason_ = reason;
        state_since_ = now;
        if (to == State::DEGRADED)
            degraded_since_ = now;
        if (to == State::OK)
        {
            reject_streak_ = 0;
            fast_retry_count_ = 0;
            last_rejected_ = false;
        }
    }

    bool InnovationOkLocked(double m, double deg) const
    {
        if (cfg_.ok_innovation_max_m > 0.0 && m > cfg_.ok_innovation_max_m)
            return false;
        if (cfg_.ok_innovation_max_deg > 0.0 && deg > cfg_.ok_innovation_max_deg)
            return false;
        return true;
    }

    double PhysThresholdLocked() const
    {
        return cfg_.phys_vmax_mps * cfg_.phys_window_s + cfg_.phys_margin_m;
    }

    /// @brief 窗内首末样本净位移；覆盖不足半窗时返回 -1（不判）
    ///
    /// 覆盖率取 50% 而不是 90%：10 Hz 里程计下 0.6 s 窗恰好是 6 个采样间隔，
    /// 浮点时间差（如 100.7-100.1=0.6000000000000085>0.6）会把边界样本
    /// 排除掉，跨度退化为 0.5 s；若按 90%（0.54 s）要求，判据会在理想
    /// 10 Hz 流上永久失效。50% 下限在 5–20 Hz 采样下都能求值；阈值本身
    /// 仍按整窗标定（0.40 m），短跨度下只会更保守。
    double WindowNetLocked(double now, double window) const
    {
        size_t i = 0;
        while (i < odom_hist_.size() && now - odom_hist_[i].t > window + 1e-6)
            ++i;
        if (i >= odom_hist_.size())
            return -1.0;
        const OdomSample &a = odom_hist_[i];
        const OdomSample &b = odom_hist_.back();
        if (b.t - a.t < 0.5 * window)
            return -1.0;
        return std::hypot(b.x - a.x, b.y - a.y);
    }

    double WindowPathLocked(double now, double window) const
    {
        size_t i = 0;
        while (i < odom_hist_.size() && now - odom_hist_[i].t > window)
            ++i;
        double path = 0.0;
        for (size_t k = i + 1; k < odom_hist_.size(); ++k)
            path += std::hypot(odom_hist_[k].x - odom_hist_[k - 1].x,
                               odom_hist_[k].y - odom_hist_[k - 1].y);
        return path;
    }

    int CountSamplesLocked(double now, double window) const
    {
        int n = 0;
        for (const auto &s : odom_hist_)
            if (now - s.t <= window)
                ++n;
        return n;
    }

    /// @brief 1.0 s 窗净位移 / 跨度；样本跨度不足 0.8 s 返回 -1
    double OdomSpeedLocked(double now) const
    {
        size_t i = 0;
        while (i < odom_hist_.size() && now - odom_hist_[i].t > 1.0)
            ++i;
        if (i + 1 >= odom_hist_.size())
            return -1.0;
        const OdomSample &a = odom_hist_[i];
        const OdomSample &b = odom_hist_.back();
        const double span = b.t - a.t;
        if (span < 0.8)
            return -1.0;
        return std::hypot(b.x - a.x, b.y - a.y) / span;
    }

    static double MaxScalarLocked(const std::deque<ScalarSample> &hist)
    {
        double m = 0.0;
        for (const auto &s : hist)
            m = std::max(m, s.v);
        return m;
    }

    static double WrapDeg(double deg)
    {
        while (deg > 180.0)
            deg -= 360.0;
        while (deg < -180.0)
            deg += 360.0;
        return deg;
    }

    WindowStats StatsLocked() const
    {
        WindowStats st;
        std::vector<double> fits;
        fits.reserve(samples_.size());
        for (const auto &m : samples_)
        {
            ++st.total;
            if (m.accepted)
                ++st.accepts;
            fits.push_back(m.fitness);
        }
        if (!fits.empty())
        {
            std::sort(fits.begin(), fits.end());
            st.median_fitness = fits[fits.size() / 2];
        }
        if (st.total > 0)
            st.accept_rate = static_cast<double>(st.accepts) / static_cast<double>(st.total);
        st.valid = st.total >= cfg_.window_min_attempts;
        return st;
    }

    Config cfg_;
    mutable std::mutex mu_;
    bool armed_ = false;
    State state_ = State::OK;
    std::string last_reason_ = "startup";
    double state_since_ = 0.0;
    double degraded_since_ = 0.0;
    double last_accept_t_ = 0.0;
    double last_data_t_ = 0.0;
    double last_fitness_ = 0.0;
    double last_innov_m_ = 0.0;
    double last_innov_deg_ = 0.0;
    int reject_streak_ = 0;
    int accept_streak_ = 0;
    int fast_retry_count_ = 0;
    bool last_rejected_ = false;
    bool still_ = false;

    std::deque<IcpSample> samples_;
    std::deque<OdomSample> odom_hist_;
    std::deque<ScalarSample> jump_hist_;
    std::deque<ScalarSample> phys_hist_;
    std::deque<Transition> transitions_;

    bool has_odom_ = false;
    double last_odom_x_ = 0.0;
    double last_odom_y_ = 0.0;
    double last_odom_yaw_ = 0.0;
    double last_odom_t_ = 0.0;
    bool has_ref_ = false;
    double ref_x_ = 0.0;
    double ref_y_ = 0.0;
    double ref_yaw_ = 0.0;
    double travel_since_ref_ = 0.0;

    // map 系输出（仅状态上报用，不参与判定）
    double last_map_x_ = 0.0;
    double last_map_y_ = 0.0;
    double last_map_yaw_ = 0.0;
};

} // namespace loc_health
