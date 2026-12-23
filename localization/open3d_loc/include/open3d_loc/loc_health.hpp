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

#include <Eigen/Dense>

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

    // ---- 恢复梯子（默认关闭；master 开关 recovery_enable）----
    // R1：静止窗内回上一条可信位姿（last_good），只覆盖静止小漂移/map 侧污染
    bool recovery_enable = false;
    bool r1_enable = true;
    double r1_max_age_s = 10.0;        // last_good 距现在最大年龄
    double r1_max_odom_net_m = 0.10;   // 相对 last_good 的 odom 净位移上限
    double r1_max_odom_travel_m = 0.20;// 相对 last_good 的 odom 路程上限
    double r1_max_rot_deg = 5.0;       // 相对 last_good 的 odom 转角上限
    int r1_max_attempts = 2;           // 每个 episode 的 R1 提交次数上限
    double r1_min_interval_s = 1.5;    // 两次 R1 提交最小间隔
    double r1_odom_fresh_s = 0.5;      // odom 数据新鲜度（静止判据依赖它）

    // R2：LOST 后的重定位窗口（粗 FPFH → 粗 ICP 复核 → 精 ICP 确认）
    // LOST 即「主线 ICP 已无力纠漂」：开窗后窗口内背靠背重抽、主线 ICP 整窗让位
    // （LOST 下主线 innovation 闸关闭时会接受漂移位姿假回 OK，与重抽抢拍）。
    // 不要求静止、不按次数预算：窗口到点即止，交接 R3。
    bool r2_enable = true;
    double r2_window_s = 15.0;         // 单次 LOST 回合的重定位总窗口（15 s ≈ 4–5 次抽取）
    double r2_confirm_s = 6.0;         // 提交后等一次 ICP 接受的确认窗

    // R3：FAST-LIO 清图 + IMU 重初始化（LIO 自身发散时，改位姿无意义）
    // 复位不清位姿（set_pose=false），只清 LIO 内部状态 + 局部图；
    // 之后紧跟一次 R2 local，用「清图后新扫描」在精图上重新确认。
    bool r3_enable = true;
    double r3_max_age_s = 10.0;        // last_good 距现在最大年龄
    int r3_max_attempts = 1;           // 每个 episode 的 R3 次数上限
    double r3_min_interval_s = 5.0;    // 两次 R3 最小间隔
    double suppress_after_reset_s = 2.0; // 复位后抑制状态迁移的窗口（无扫描期）

    // R3 重锚：复位服务成功后，用 last_good × 当前 odom 反解 map_T_odom 并提交，
    // 把「以为自己在哪」拉回掉锁前的可信位姿。只改 map→odom，不动 FAST-LIO 内部
    // （不发 set_pose），语义与 R1 相同、但不受 R1 的静止/位移/龄期约束。
    bool r3_reanchor_enable = true;
    // 重锚后的主 ICP 确认宽限：此窗内 R2/R3 不抢拍，让主线 ICP（2 Hz、LOST 下
    // innovation 闸开）用连续接受自证重锚是否成立；否则 R2 会立刻开新窗抢拍，
    // 把「重锚正确」判成失败（2026-12-17 D6：R3 后第二个窗再失败 = 永久 LOST）。
    double r3_reanchor_confirm_s = 5.0;

    // P1：R2 大幅纠偏后的静止窗主动清图（打断「漂一次→重影墙→越漂越密」正反馈）。
    // 判定口径：单次 R2 提交对 map_T_base 的纠偏量（非单位时间速度）≥ 阈值，说明
    // FastLIO 局部图已写入大偏移重影；仅置待清图标志，不打断行进，待回到 OK 且
    // 物理停稳（still_odom 且无活跃速度指令）时再触发一次 0.2 s 归零清图。
    bool r2_clean_reset_enable = true;
    double r2_clean_reset_trans_m = 1.0;
    double r2_clean_reset_yaw_deg = 15.0;
    double r2_clean_reset_cooldown_s = 30.0;
    // 桥侧锁零回执作为独立静止证据（与 odom / cmd 支路 OR）。
    // 作用：LOST 期间导航仍在发速度（cmd 支路不成立），odom 发散（odom 支路不成立），
    // 但执行层已按零目标刹停——回执是第三条证据；桥未升级（无回执）时该支路恒 false，
    // 行为与改动前完全一致。
    bool hold_still_enable = true;
    double hold_fresh_s = 1.0;         // 回执新鲜度（桥活着才认）

    // 静止窗（R1 准入；速度取 1.0 s 窗，路程/样本数取 static_hold_s 窗）
    double static_speed_mps = 0.05;
    double static_hold_s = 1.0;
    double static_path_m = 0.10;
    int static_min_samples = 8;

    // Δ4：/cmd_vel 静默作为独立静止证据（与 odom 判据 OR）
    // 幽灵速度时 odom 判据永远不成立，而「已下发停车」是独立证据；
    // 若话题从未发布（has_cmd_=false）则该支路不生效，不会误开恢复。
    bool static_cmd_enable = true;
    double static_cmd_hold_s = 2.5;    // 持续零指令多久才算静默
    double static_cmd_eps_mps = 0.01;  // 线速度视为零的门限
    double static_cmd_eps_rps = 0.02;  // 角速度视为零的门限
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
    // 边缘接受占比（只观测，不参与迁移）：accepts 中 fitness ≤ threshold + margin 的比例
    double marginal_accept_frac = 0.0;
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
    bool still_odom = false;   // 静止支路：odom 速度/路程/样本
    bool still_cmd = false;    // 静止支路：/cmd_vel 持续零指令
    bool still_hold = false;   // 静止支路：桥侧锁零回执新鲜
    bool hold_applied = false; // 桥侧是否回报「已锁零速」
    double hold_ack_age_s = -1.0;
    double cmd_quiet_s = -1.0; // 最近一次非零指令距现在（-1 = 从未收到 cmd）

    bool loc_initialized = false;
    bool data_ok = true;
    uint64_t pose_version = 0;
    int window_samples = 0;

    // 恢复梯子（R1）
    bool recovery_enabled = false;
    bool r1_enabled = false;
    bool last_good_valid = false;
    double last_good_age_s = -1.0;
    int r1_attempts = 0;
    double last_r1_age_s = -1.0;
    bool recovering = false;
    std::string r1_block_reason = "not_evaluated";

    // 恢复梯子（R2）：仅 LOST 启动；整窗背靠背重抽；成功提交后进入确认窗
    bool r2_enabled = false;
    std::string recovery_stage = "none"; // none | r2_window | r2_local | r2_global | r2_confirm | r3
    bool r2_window_open = false;         // 本回合窗口是否已用（每 LOST 回合只开一次）
    double r2_window_remaining_s = -1.0; // 窗口剩余（-1 = 未开/已关）
    int r2_draws = 0;                    // 本窗口已抽取次数（只记录）
    double r2_confirm_remaining_s = -1.0;
    std::string r2_block_reason = "not_evaluated";

    // 恢复梯子（R3）：FAST-LIO 清图复位；复位后 suppress 窗
    bool r3_enabled = false;
    int r3_attempts = 0;
    double last_r3_age_s = -1.0;
    std::string r3_block_reason = "not_evaluated";
    bool reset_suppressed = false;
    double reset_suppress_remaining_s = -1.0;
    bool r3_reanchored = false;               // 本次 R3 是否成功重锚（否则只清图）
    double r3_reanchor_confirm_remaining_s = -1.0;
    bool pending_clean_reset = false;         // R2 大幅纠偏后等待静止窗清图
    int clean_reset_count = 0;                // 本会话已执行的主动清图次数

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

/// @brief R1 判决：ok=false 时 reason 说明拒绝原因（供 /loc_status 与单测）
struct R1Decision
{
    bool ok = false;
    std::string reason = "not_evaluated";
    Eigen::Matrix4d map_T_odom = Eigen::Matrix4d::Identity();
};

/// @brief R2 判决：ok=true 表示本回合可开重定位窗口
struct R2Decision
{
    bool ok = false;
    std::string reason = "not_evaluated";
};

/// @brief R3 判决：ok 时允许对 FAST-LIO 发起一次清图复位
struct R3Decision
{
    bool ok = false;
    std::string reason = "not_evaluated";
};

/// @brief last_good 快照（R3 重锚用；只出 pose 与时间，不含 odom 侧约束）
struct LastGood
{
    bool valid = false;
    Eigen::Matrix4d map_T_base = Eigen::Matrix4d::Identity();
    double t = 0.0;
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
        still_odom_ = false;
        still_cmd_ = false;
        still_hold_ = false;
        // has_cmd_/last_nonzero_cmd_t_ 是外部指令通道的历史，不能随 arm 清零：
        // 清零会让「启动时早已停车」也白等一个 hold 窗；重臂定后仍以真实指令为准。
        has_good_ = false;
        r1_attempts_ = 0;
        r1_tried_ = false;
        last_r1_t_ = -1e9;
        last_r1_reason_ = "not_evaluated";
        r2_committed_ = false;
        pending_clean_reset_ = false;
        clean_reset_count_ = 0;
        last_clean_reset_t_ = -1e9;
        ResetR2Locked();
        ResetR3Locked();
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
        // last_good 属于旧位姿链：操作员给出的新位姿是权威值，必须作废，
        // 否则 R1 会把这个新位姿"恢复"回人工重定位之前的位置。
        has_good_ = false;
        r1_attempts_ = 0;
        r1_tried_ = false;
        last_r1_t_ = -1e9;
        last_r1_reason_ = "not_evaluated";
        r2_committed_ = false;
        pending_clean_reset_ = false;
        ResetR2Locked();
        ResetR3Locked();
        has_ref_ = false; // 下一次 odom 重设 travel 基准
        samples_.clear();
    }

    /// @brief 每个 /cmd_vel 回调调用一次（Δ4 静止证据，独立于 odom 速度）
    /// @param lin_mps 线速度模长（x/y 平面合速度）
    /// @param ang_rps 偏航角速度绝对值
    /// 首条消息（即使为零）开始计时，保证至少观察满 static_cmd_hold_s；
    /// 之后任何超门限指令都把静默计时重新归零。话题停发不算非零指令，
    /// 停发后的静默同样有效（由 Odom 心跳保证 still_cmd 不会在死链上成立）。
    void OnCmd(double lin_mps, double ang_rps, double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!cfg_.enable)
            return;
        if (!has_cmd_)
        {
            has_cmd_ = true;
            last_nonzero_cmd_t_ = now;
        }
        if (std::fabs(lin_mps) > cfg_.static_cmd_eps_mps ||
            std::fabs(ang_rps) > cfg_.static_cmd_eps_rps)
            last_nonzero_cmd_t_ = now;
    }

    /// @brief 桥侧锁零回执（/loc_stop_applied）：执行层真实收到并已按零目标刹停
    ///
    /// 这是一条独立静止证据：LOST 期间 nav2 仍在发速度（cmd 支路不成立），
    /// FAST-LIO 发散时 odom 支路也不成立；回执证明「车没在动，是指令被
    /// 执行层拿掉了」。桥未升级（无回执）时该支路恒 false，行为与改动前一致。
    /// 回执停止刷新（桥死）超过 hold_fresh_s 即作废——不允许死链点亮静止。
    void SetHoldApplied(bool applied, double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!cfg_.enable)
            return;
        hold_applied_ = applied;
        hold_ack_t_ = applied ? now : -1e9;
        still_hold_ = HoldStillLocked(now);
        still_ = still_odom_ || still_cmd_ || still_hold_;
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

        // 静止窗（R1/R2/R3 准入）。Δ4：odom 静止 OR cmd 静默 OR 桥锁回执——
        // FAST-LIO 幽灵速度时 odom 支路永远不成立；「已下发零指令」是独立证据，
        // 但 LOST 期间 nav2 仍在发速度，cmd 支路也不成立；桥锁回执（见
        // SetHoldApplied）说明执行层已按零目标刹停。三者都可能误判（odom 噪声 /
        // 指令未生效 / 回执与实车不符），取 OR 放宽准入，具体恢复仍要过各自的
        // 位姿/配准校验。
        const double v = OdomSpeedLocked(now);
        still_odom_ = (v >= 0.0 && v <= cfg_.static_speed_mps &&
                       WindowPathLocked(now, cfg_.static_hold_s) <= cfg_.static_path_m &&
                       CountSamplesLocked(now, cfg_.static_hold_s) >= cfg_.static_min_samples);
        still_cmd_ = StillCmdLocked(now);
        still_hold_ = HoldStillLocked(now);
        still_ = still_odom_ || still_cmd_ || still_hold_;

        // R3 复位后无扫描期：odom 仍记流水但抑制迁移（plan §6.5）
        if (state_ == State::OK && phys_net > PhysThresholdLocked() && !SuppressedLocked(now))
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

        // R3 复位后无扫描期：流水照记，迁移延后到扫描恢复（suppress 窗结束后由下一次 attempt 判定）
        if (SuppressedLocked(now))
            return;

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

    /// @brief ICP 接受时登记 last_good 快照（R1 唯一可信回退点）
    /// @param map_T_base 本拍接受后的 map 位姿（reg_matrix * odom_T_base_cur）
    /// @param odom_T_base 同一拍的 odom 位姿（用于 R1 反解 map_T_odom）
    void OnAcceptedPose(const Eigen::Matrix4d &map_T_base,
                        const Eigen::Matrix4d &odom_T_base,
                        uint64_t pose_version, double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!cfg_.enable || !armed_)
            return;
        good_map_T_base_ = map_T_base;
        good_odom_T_base_ = odom_T_base;
        good_t_ = now;
        good_version_ = pose_version;
        has_good_ = true;
    }

    /// @brief R1 判决（不改定位状态；只记录最近一次判决原因供 /loc_status）
    ///
    /// 只有同时满足以下条件才 ok：
    ///   - 状态为 DEGRADED/LOST，且恢复梯子 + R1 开启
    ///   - last_good 存在、年龄 ≤ r1_max_age_s
    ///   - odom 新鲜且静止（still_，由 1.0 s 窗速度/路程/样本数判）
    ///   - 相对 last_good 的 odom 净位移/路程/转角未超限（真实移动交给 R2）
    ///   - pose_version 仍等于 last_good 版本（期间没有别的位姿写入）
    ///   - 本 episode 的 R1 次数与最小间隔满足
    R1Decision EvaluateR1(const Eigen::Matrix4d &cur_odom_T_base,
                          uint64_t pose_version, double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        R1Decision d;
        auto deny = [&](const char *r)
        {
            d.reason = r;
            last_r1_reason_ = r;
            return d;
        };

        if (!cfg_.enable)
            return deny("disabled");
        if (!armed_)
            return deny("unarmed");
        if (state_ == State::OK)
            return deny("state_ok");
        if (!cfg_.recovery_enable)
            return deny("recovery_disabled");
        if (!cfg_.r1_enable)
            return deny("r1_disabled");
        // R3 已复位过：last_good 相对新 LIO 内参不再可信，R1 不再尝试（本 episode）
        if (r3_attempts_ > 0)
            return deny("after_r3");
        // R3 复位后无扫描期：任何恢复动作都等扫描恢复（plan §6.5）
        if (SuppressedLocked(now))
            return deny("suppressed");
        // R2 提交后的确认窗里，R1 不得再用新 last_good 抢先提交一次：
        // 候选位姿等主 ICP 判定（确认/超时升级）后再恢复常规恢复流程。
        if (r2_confirming_)
            return deny("r2_confirming");
        // 本回合（OK 之后）已由 R2 提交过位姿：last_good 已被抬到 R2 候选，
        // 此时 R1 回滚是几何 no-op，却会清 accept_streak_ 并重设 fitness 基准，
        // 使「连续 3 次接受」的 OK 出口永远凑不齐（2026-12-15 活体 F3：
        // R2 后 2.5 s 内两次多余 R1，accept_rate 0.222）。把 R1 标记为已试过，
        // 保持 R3 准入不被 r1_not_tried 挡死。
        if (r2_committed_)
        {
            r1_tried_ = true;
            return deny("after_r2");
        }
        if (!has_good_)
            return deny("no_last_good");
        if (!has_odom_ || now - last_odom_t_ > cfg_.r1_odom_fresh_s)
            return deny("odom_stale");
        if (!still_)
            return deny("not_still");
        if (now - good_t_ > cfg_.r1_max_age_s)
        {
            r1_tried_ = true; // last_good 过老：R1 本 episode 已无意义
            return deny("last_good_stale");
        }
        if (pose_version != good_version_)
        {
            r1_tried_ = true; // 别的恢复已改过版本：last_good 不再对应当前位姿
            return deny("version_changed");
        }
        if (r1_attempts_ >= cfg_.r1_max_attempts)
        {
            r1_tried_ = true;
            return deny("attempts_exhausted");
        }
        if (r1_attempts_ > 0 && now - last_r1_t_ < cfg_.r1_min_interval_s)
            return deny("interval");

        const double net = std::hypot(cur_odom_T_base(0, 3) - good_odom_T_base_(0, 3),
                                      cur_odom_T_base(1, 3) - good_odom_T_base_(1, 3));
        if (net > cfg_.r1_max_odom_net_m)
        {
            r1_tried_ = true; // 移动越过 last_good：R1 永久不适用本轮
            return deny("odom_net");
        }
        if (travel_since_ref_ > cfg_.r1_max_odom_travel_m)
        {
            r1_tried_ = true;
            return deny("odom_travel");
        }
        const double good_yaw = std::atan2(good_odom_T_base_(1, 0), good_odom_T_base_(0, 0));
        const double cur_yaw = std::atan2(cur_odom_T_base(1, 0), cur_odom_T_base(0, 0));
        const double rot_deg = std::fabs(WrapDeg((cur_yaw - good_yaw) * 180.0 / kPi));
        if (rot_deg > cfg_.r1_max_rot_deg)
        {
            r1_tried_ = true;
            return deny("odom_rot");
        }

        r1_tried_ = true;
        d.ok = true;
        d.reason = "ok";
        last_r1_reason_ = "ok";
        d.map_T_odom = good_map_T_base_ * cur_odom_T_base.inverse();
        return d;
    }

    /// @brief R1 提交成功后的登记：attempt+1、刷新 last_good、清连续拒收与 odom 基准
    void OnRecoveryCommitted(const Eigen::Matrix4d &map_T_base,
                             const Eigen::Matrix4d &odom_T_base,
                             uint64_t new_pose_version, double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        ++r1_attempts_;
        last_r1_t_ = now;
        good_map_T_base_ = map_T_base;
        good_odom_T_base_ = odom_T_base;
        good_t_ = now;
        good_version_ = new_pose_version;
        has_good_ = true;
        reject_streak_ = 0;
        accept_streak_ = 0;
        fast_retry_count_ = 0;
        last_rejected_ = false;
        if (has_odom_)
        {
            ref_x_ = last_odom_x_;
            ref_y_ = last_odom_y_;
            ref_yaw_ = last_odom_yaw_;
            has_ref_ = true;
        }
        travel_since_ref_ = 0.0;
    }

    /// @brief R2 准入（不改定位状态；只记录最近一次判决原因供 /loc_status）
    ///
    /// R2 是「真实移动后 last_good 已不是答案」时的重定位，所以刻意不检查
    /// last_good 年龄与 odom 净位移（那两条正是 R1 的地盘），也不要求静止：
    /// LOST 下主线 ICP 已无力纠漂，静止条件只会让窗口空转。只要求：
    ///   - LOST（DEGRADED 先由 R1/常规 ICP 处理；R1 在真实移动下会自己让位）
    ///   - 恢复梯子 + R2 开启、当前不在确认窗、本回合窗口未用过
    ///   - odom 新鲜
    R2Decision EvaluateR2(double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        R2Decision d;
        auto deny = [&](const char *r)
        {
            d.reason = r;
            last_r2_reason_ = r;
            return d;
        };

        if (!cfg_.enable)
            return deny("disabled");
        if (!armed_)
            return deny("unarmed");
        if (state_ != State::LOST)
            return deny("state_not_lost");
        if (!cfg_.recovery_enable)
            return deny("recovery_disabled");
        if (!cfg_.r2_enable)
            return deny("r2_disabled");
        // R3 复位后无扫描期：不启动 R2（要等清图后的新扫描）
        if (SuppressedLocked(now))
            return deny("suppressed");
        if (r2_confirming_)
            return deny("confirming");
        // R3 重锚后的主 ICP 确认宽限：重锚已把 map 位姿拉回 last_good，先让主线
        // ICP 自证（连续接受回 OK）；此窗内抢开新窗会把「重锚正确」判成失败。
        if (ReanchorConfirmLocked(now))
            return deny("reanchor_confirm");
        // 窗口已开且未到点：继续在窗内重抽（数据前置失败的拍可用下一拍再进）
        if (r2_window_open_ && now <= r2_window_deadline_)
        {
            d.ok = true;
            d.reason = "window_continue";
            last_r2_reason_ = d.reason;
            return d;
        }
        if (r2_window_open_)
            return deny("window_used");
        if (!has_odom_ || now - last_odom_t_ > cfg_.r1_odom_fresh_s)
            return deny("odom_stale");

        d.ok = true;
        d.reason = "ok";
        last_r2_reason_ = "ok";
        return d;
    }

    /// @brief 开一个重定位窗口；返回窗口截止时刻（<0 = 不可开）
    ///
    /// 每 LOST 回合只开一次：窗口到点即止，交接 R3（R3 提交后再开新窗）。
    /// 窗口内主线 ICP 整窗让位（见 global_localization.cpp 的 TryRecoveryR2）。
    /// 窗口已开且未到点时幂等返回原截止时刻（跨拍续抽）。
    double BeginR2Window(double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!armed_ || state_ != State::LOST || r2_confirming_)
            return -1.0;
        if (r2_window_open_)
            return (now <= r2_window_deadline_) ? r2_window_deadline_ : -1.0;
        r2_window_open_ = true;
        r2_window_start_ = now;
        r2_window_deadline_ = now + cfg_.r2_window_s;
        r2_draws_ = 0;
        r2_stage_ = "r2_window";
        last_r2_t_ = now;
        last_r2_reason_ = "running";
        return r2_window_deadline_;
    }

    /// @brief 窗口内取一次抽取：计数 + 置阶段（global=true 走整图）
    bool BeginR2Draw(bool global, double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!armed_ || state_ != State::LOST || r2_confirming_ || !r2_window_open_)
            return false;
        ++r2_draws_;
        r2_stage_ = global ? "r2_global" : "r2_local";
        last_r2_t_ = now;
        last_r2_reason_ = "running";
        return true;
    }

    /// @brief 一次 R2 抽取失败（任一配准级被拒/超时）：清阶段，窗口内继续重抽
    void OnR2AttemptFailed(const std::string &reason)
    {
        std::lock_guard<std::mutex> lk(mu_);
        r2_stage_ = r2_window_open_ ? "r2_window" : "none";
        last_r2_reason_ = reason;
    }

    /// @brief 本回合窗口累计抽取次数（日志/取证用，只记录不做预算）
    int R2DrawCount()
    {
        std::lock_guard<std::mutex> lk(mu_);
        return r2_draws_;
    }

    /// @brief R2 提交成功：LOST → DEGRADED 并进入确认窗
    ///
    /// 不扣 R1 预算，也不把状态直接置 OK：候选位姿要等主 ICP 真正接受一次
    /// （OnR2ConfirmAttempt）才确认。确认窗超时由 Evaluate 判 NO_CONFIRM，
    /// 之后按「不确认、不回滚」升级（量程交给 R4/R3），避免把错误候选钉死。
    void OnR2Committed(const Eigen::Matrix4d &map_T_base,
                       const Eigen::Matrix4d &odom_T_base,
                       uint64_t new_pose_version, double now,
                       double corr_m = 0.0, double corr_deg = 0.0)
    {
        std::lock_guard<std::mutex> lk(mu_);
        good_map_T_base_ = map_T_base;
        good_odom_T_base_ = odom_T_base;
        good_t_ = now;
        good_version_ = new_pose_version;
        has_good_ = true;
        reject_streak_ = 0;
        accept_streak_ = 0;
        fast_retry_count_ = 0;
        last_rejected_ = false;
        if (has_odom_)
        {
            ref_x_ = last_odom_x_;
            ref_y_ = last_odom_y_;
            ref_yaw_ = last_odom_yaw_;
            has_ref_ = true;
        }
        travel_since_ref_ = 0.0;
        // 确认窗从提交时刻起算：把 last_accept 的计时一并刷新，否则刚提交就可能
        // 被「10 s 无接受」打回 LOST，确认窗形同虚设。
        last_accept_t_ = now;
        r2_confirming_ = true;
        r2_confirm_deadline_ = now + cfg_.r2_confirm_s;
        r2_confirm_failed_ = false;
        r2_stage_ = "r2_confirm";
        last_r2_reason_ = "committed";
        // 本回合的地图锚已由 R2 给出：此后 R1 只做几何 no-op（见 EvaluateR1 after_r2）
        r2_committed_ = true;
        // P1：R2 纠偏幅度超阈 ⇒ FastLIO 局部图已有重影，登记「回 OK 停稳后清图」
        if (cfg_.r2_clean_reset_enable &&
            (corr_m >= cfg_.r2_clean_reset_trans_m ||
             std::fabs(corr_deg) >= cfg_.r2_clean_reset_yaw_deg))
        {
            pending_clean_reset_ = true;
        }
        EnterLocked(State::DEGRADED, "r2_commit", now);
    }

    /// @brief 确认窗内的主 ICP 结果：一次接受即确认
    void OnR2ConfirmAttempt(bool accepted, double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        (void)now;
        if (!r2_confirming_)
            return;
        if (accepted)
        {
            r2_confirming_ = false;
            r2_stage_ = "none";
            last_r2_reason_ = "confirmed";
        }
    }

    /// @brief 取走并清除「确认窗超时」标志（供节点打 RECOVERY_FAIL(NO_CONFIRM)）
    bool TakeR2ConfirmFailed()
    {
        std::lock_guard<std::mutex> lk(mu_);
        const bool f = r2_confirm_failed_;
        r2_confirm_failed_ = false;
        return f;
    }

    /// @brief R3 准入（plan §5.6 / §6.5）
    ///
    /// R3 = 清 FAST-LIO 局部图 + IMU 重初始化，不动位姿。只在「LIO 自身发散、
    /// 改 map_T_odom 也没用」时用；须 R1 已试过、R2 窗口已用尽
    /// （阶梯 R1 → R2 窗口 → R3 → R2 新窗口 → R4）。
    R3Decision EvaluateR3(double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        R3Decision d;
        auto deny = [&](const char *r)
        {
            d.reason = r;
            last_r3_reason_ = r;
            return d;
        };

        if (!cfg_.enable)
            return deny("disabled");
        if (!armed_)
            return deny("unarmed");
        if (state_ != State::LOST)
            return deny("state_not_lost");
        if (!cfg_.recovery_enable)
            return deny("recovery_disabled");
        if (!cfg_.r3_enable)
            return deny("r3_disabled");
        if (SuppressedLocked(now))
            return deny("suppressed");
        if (r2_confirming_)
            return deny("confirming");
        // R3 重锚后的确认宽限：同 EvaluateR2，先让主线 ICP 自证。
        if (ReanchorConfirmLocked(now))
            return deny("reanchor_confirm");
        if (!has_odom_ || now - last_odom_t_ > cfg_.r1_odom_fresh_s)
            return deny("odom_stale");
        if (!still_)
            return deny("not_still");
        if (!has_good_)
            return deny("no_last_good");
        // 龄期按「进 LOST 那一刻」量：R2 整窗（15 s）先跑，若按 now 量，
        // 窗口到点时 last_good 必然超过 10 s，R3 永远轮不到。这里问的是
        // 「掉锁时锚还新不新」，与在 LOST 里站了多久无关。
        if (state_since_ - good_t_ > cfg_.r3_max_age_s)
            return deny("last_good_stale");
        if (r3_attempts_ >= cfg_.r3_max_attempts)
            return deny("attempts_exhausted");
        if (r3_attempts_ > 0 && now - last_r3_t_ < cfg_.r3_min_interval_s)
            return deny("interval");
        // 台阶顺序：R1 先试（开启且未试过时不得越级）。
        // 「试过」= 提交过，或已判定 R1 不适用（移动越过 last_good / 龄期过老 /
        // 别的恢复已改版本）；单纯「现在不静止/odom 不新鲜」不算，等它。
        if (cfg_.r1_enable && !r1_tried_)
            return deny("r1_not_tried");
        // R2 窗口须先到点（R2 整窗在 R3 之前）；R2 关闭时不需要等
        if (cfg_.r2_enable &&
            (!r2_window_open_ || now <= r2_window_deadline_))
            return deny("r2_window_pending");

        d.ok = true;
        d.reason = "ok";
        last_r3_reason_ = "ok";
        return d;
    }

    /// @brief 扣一次 R3 预算并置阶段；关闭本回合的 R2 窗口
    bool BeginR3Attempt(double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!armed_ || state_ != State::LOST || r2_confirming_)
            return false;
        if (!cfg_.recovery_enable || !cfg_.r3_enable)
            return false;
        if (r3_attempts_ >= cfg_.r3_max_attempts)
            return false;
        ++r3_attempts_;
        last_r3_t_ = now;
        last_r3_reason_ = "running";
        r3_reanchored_ = false;
        reanchor_confirm_until_ = -1e9;
        r2_stage_ = "r3";
        return true;
    }

    /// @brief R3 复位成功：开抑制窗、清窗口与 odom 历史（防归零坐标跳变污染滑窗）
    void OnR3Committed(double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        suppress_until_ = now + cfg_.suppress_after_reset_s;
        r2_stage_ = "none";
        // 清图后给一个新的 R2 窗口：抑制窗过后可立即对整图重定位
        r2_window_open_ = false;
        r2_window_start_ = 0.0;
        r2_window_deadline_ = 0.0;
        r2_draws_ = 0;
        last_r3_reason_ = r3_reanchored_ ? "reanchored" : "committed";
        reject_streak_ = 0;
        accept_streak_ = 0;
        fast_retry_count_ = 0;
        last_rejected_ = false;
        // 归零复位后 odom 坐标系回到原点：必须清空旧坐标滑窗，否则首帧 (0,0) 与旧
        // (-326,-53) 差出 330 m，污染 odom_speed_mps / still_odom / odom_phys。
        odom_hist_.clear();
        jump_hist_.clear();
        phys_hist_.clear();
        has_odom_ = false;
        has_ref_ = false;
        travel_since_ref_ = 0.0;
        still_odom_ = false;
        still_ = still_cmd_ || still_hold_;
        pending_clean_reset_ = false;
        last_data_t_ = now;
    }

    /// @brief P1 准入：R2 大幅纠偏回到 OK 且物理停稳时，允许执行一次 0.2 s 归零清图
    R3Decision EvaluateCleanReset(double now) const
    {
        std::lock_guard<std::mutex> lk(mu_);
        R3Decision d;
        auto deny = [&](const char *r)
        {
            d.reason = r;
            return d;
        };
        if (!cfg_.enable)
            return deny("disabled");
        if (!armed_)
            return deny("unarmed");
        if (!cfg_.recovery_enable)
            return deny("recovery_disabled");
        if (!cfg_.r3_enable || !cfg_.r2_clean_reset_enable)
            return deny("clean_reset_disabled");
        if (!pending_clean_reset_)
            return deny("not_pending");
        if (state_ != State::OK)
            return deny("state_not_ok");
        if (SuppressedLocked(now))
            return deny("suppressed");
        if (!has_odom_ || now - last_odom_t_ > cfg_.r1_odom_fresh_s)
            return deny("odom_stale");
        if (!still_odom_)
            return deny("odom_not_still");
        if (has_cmd_ && !still_cmd_)
            return deny("cmd_active");
        if (now - last_clean_reset_t_ < cfg_.r2_clean_reset_cooldown_s)
            return deny("cooldown");
        d.ok = true;
        d.reason = "ok";
        return d;
    }

    /// @brief P1 主动清图提交：清待清标志、开抑制窗、清 odom 滑窗、刷新 last_good（不扣 R3 预算）
    void OnCleanResetCommitted(const Eigen::Matrix4d &map_T_base,
                               const Eigen::Matrix4d &odom_T_base,
                               uint64_t new_pose_version, double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        pending_clean_reset_ = false;
        ++clean_reset_count_;
        last_clean_reset_t_ = now;
        suppress_until_ = now + cfg_.suppress_after_reset_s;
        good_map_T_base_ = map_T_base;
        good_odom_T_base_ = odom_T_base;
        good_t_ = now;
        good_version_ = new_pose_version;
        has_good_ = true;
        last_accept_t_ = now;
        last_data_t_ = now;
        odom_hist_.clear();
        jump_hist_.clear();
        phys_hist_.clear();
        has_odom_ = false;
        has_ref_ = false;
        travel_since_ref_ = 0.0;
        still_odom_ = false;
        still_ = still_cmd_ || still_hold_;
    }

    /// @brief P1 主动清图失败：记冷却时间避免每拍重打，保留 pending_clean_reset_ 待下次静止再试
    void OnCleanResetFailed(double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        last_clean_reset_t_ = now;
    }

    /// @brief R3 重锚提交：last_good 刷新为重锚后的位姿，并开主 ICP 确认宽限
    ///
    /// 与 OnRecoveryCommitted 的区别：不扣 R1 预算（r1_attempts_），也不置
    /// r2_committed_——重锚是「借 R3 的资格把地图锚拉回可信点」，不是 R1 的静止回滚。
    /// 重锚后的 last_good 就是当前提交位姿，R1 即便再跑也只是几何 no-op，故直接
    /// 记 r1_tried_ = true（维持 R3 阶梯语义，避免 r1_not_tried 把后续判据挡死）。
    void OnR3ReanchorCommitted(const Eigen::Matrix4d &map_T_base,
                               const Eigen::Matrix4d &odom_T_base,
                               uint64_t new_pose_version, double now)
    {
        std::lock_guard<std::mutex> lk(mu_);
        good_map_T_base_ = map_T_base;
        good_odom_T_base_ = odom_T_base;
        good_t_ = now;
        good_version_ = new_pose_version;
        has_good_ = true;
        r1_tried_ = true;
        r3_reanchored_ = true;
        reject_streak_ = 0;
        accept_streak_ = 0;
        fast_retry_count_ = 0;
        last_rejected_ = false;
        // 重锚本身就是一次「锚已确认」：刷新 last_accept，避免状态若处于 DEGRADED
        // 时被 10 s 无接受立即打回 LOST，白费确认宽限。
        last_accept_t_ = now;
        if (has_odom_)
        {
            ref_x_ = last_odom_x_;
            ref_y_ = last_odom_y_;
            ref_yaw_ = last_odom_yaw_;
            has_ref_ = true;
        }
        travel_since_ref_ = 0.0;
        if (cfg_.r3_reanchor_confirm_s > 0.0)
            reanchor_confirm_until_ = now + cfg_.r3_reanchor_confirm_s;
        last_r3_reason_ = "reanchored";
    }

    /// @brief last_good 快照（R3 重锚在服务成功后读取）
    LastGood GetLastGood() const
    {
        std::lock_guard<std::mutex> lk(mu_);
        LastGood g;
        g.valid = has_good_;
        g.map_T_base = good_map_T_base_;
        g.t = good_t_;
        return g;
    }

    /// @brief R3 服务被拒/超时：记失败，预算不退（避免反复打 LIO）
    void OnR3AttemptFailed(const std::string &reason)
    {
        std::lock_guard<std::mutex> lk(mu_);
        r2_stage_ = "none";
        last_r3_reason_ = reason;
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
        // R3 复位后无扫描期：超时类迁移同样推迟（plan §6.5）
        if (SuppressedLocked(now))
            return;
        // R2 确认窗超时：候选没有被主 ICP 接受 → 打 RECOVERY_FAIL(NO_CONFIRM)，
        // 不回滚候选位姿（回滚会让机器人带着错位继续跑），交给后续尝试/升级。
        if (r2_confirming_ && now >= r2_confirm_deadline_)
        {
            r2_confirming_ = false;
            r2_stage_ = "none";
            r2_confirm_failed_ = true;
            last_r2_reason_ = "no_confirm";
        }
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
        s.marginal_accept_frac =
            st.accepts > 0 ? static_cast<double>(st.marginal_accepts) / static_cast<double>(st.accepts) : 0.0;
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
        s.still_odom = still_odom_;
        s.still_cmd = still_cmd_;
        s.still_hold = still_hold_;
        s.hold_applied = hold_applied_;
        s.hold_ack_age_s = hold_applied_ ? (now - hold_ack_t_) : -1.0;
        s.cmd_quiet_s = has_cmd_ ? (now - last_nonzero_cmd_t_) : -1.0;

        s.loc_initialized = loc_initialized;
        // 未 arm（尚未开始 ICP 采样）时没有数据新鲜度可言，报 false 而不是假装健康
        s.data_ok = armed_ ? (now - last_data_t_ <= cfg_.data_timeout_s) : false;
        s.pose_version = pose_version;

        s.recovery_enabled = cfg_.recovery_enable;
        s.r1_enabled = cfg_.recovery_enable && cfg_.r1_enable;
        s.last_good_valid = has_good_;
        s.last_good_age_s = has_good_ ? (now - good_t_) : -1.0;
        s.r1_attempts = r1_attempts_;
        s.last_r1_age_s = (r1_attempts_ > 0) ? (now - last_r1_t_) : -1.0;
        s.recovering = cfg_.recovery_enable && armed_ && state_ != State::OK;
        s.r1_block_reason = last_r1_reason_;

        s.r2_enabled = cfg_.recovery_enable && cfg_.r2_enable;
        s.recovery_stage = r2_stage_;
        s.r2_window_open = r2_window_open_;
        s.r2_window_remaining_s =
            (r2_window_open_ && now < r2_window_deadline_) ? (r2_window_deadline_ - now) : -1.0;
        s.r2_draws = r2_draws_;
        s.r2_confirm_remaining_s = r2_confirming_ ? std::max(0.0, r2_confirm_deadline_ - now) : -1.0;
        s.r2_block_reason = last_r2_reason_;

        s.r3_enabled = cfg_.recovery_enable && cfg_.r3_enable;
        s.r3_attempts = r3_attempts_;
        s.last_r3_age_s = (r3_attempts_ > 0) ? (now - last_r3_t_) : -1.0;
        s.r3_block_reason = last_r3_reason_;
        s.reset_suppressed = SuppressedLocked(now);
        s.reset_suppress_remaining_s = SuppressedLocked(now) ? (suppress_until_ - now) : -1.0;
        s.r3_reanchored = r3_reanchored_;
        s.r3_reanchor_confirm_remaining_s =
            ReanchorConfirmLocked(now) ? (reanchor_confirm_until_ - now) : -1.0;
        s.pending_clean_reset = pending_clean_reset_;
        s.clean_reset_count = clean_reset_count_;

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
        // 边缘接受：被接受但 fitness 只在 threshold + ok_fitness_margin 以内。
        // 只做观测（/loc_status 的 marginal_accept_frac），不参与任何状态迁移——
        // 2026-12-15 活体盲区（170617：2.0 m 误差全程零拒收、fitness≈0.75–0.77）
        // 需要先有可观测证据，再谈判据。
        int marginal_accepts = 0;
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
            r1_attempts_ = 0; // 新 episode 重新给 R1/R2/R3 预算
            r1_tried_ = false;
            r2_committed_ = false; // 回到 OK：本回合结束，下次异常重新允许 R1
            ResetR2Locked();
            ResetR3Locked();
        }
    }

    bool SuppressedLocked(double now) const { return now < suppress_until_; }

    /// @brief R3 重锚后的主 ICP 确认宽限（窗内 R2/R3 让位）
    bool ReanchorConfirmLocked(double now) const
    {
        return cfg_.r3_reanchor_confirm_s > 0.0 && now < reanchor_confirm_until_;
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

    /// @brief Δ4 cmd 静止支路：持续零指令 ≥static_cmd_hold_s 且 odom 新鲜
    /// odom 新鲜度沿用 r1_odom_fresh_s：指令和里程计都活着才算「静止可判」，
    /// 否则 odom 死链会把 still_cmd 永久点亮，恢复在没有位姿流的情况下启动。
    bool StillCmdLocked(double now) const
    {
        if (!cfg_.static_cmd_enable || !has_cmd_)
            return false;
        if (!has_odom_ || now - last_odom_t_ > cfg_.r1_odom_fresh_s)
            return false;
        return (now - last_nonzero_cmd_t_) >= cfg_.static_cmd_hold_s;
    }

    /// @brief 桥锁回执支路：回执为真且持续刷新（桥活着）
    /// 回执由 /loc_stop_applied 以约 20 Hz 推送；停发超过 hold_fresh_s 即作废，
    /// 死链不会点亮静止。桥未升级时 hold_ack_t_ 恒为 -1e9，该支路恒 false。
    bool HoldStillLocked(double now) const
    {
        return cfg_.hold_still_enable && hold_applied_ &&
               now - hold_ack_t_ <= cfg_.hold_fresh_s;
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
            {
                ++st.accepts;
                if (m.fitness <= cfg_.fitness_threshold + cfg_.ok_fitness_margin)
                    ++st.marginal_accepts;
            }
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
    bool still_odom_ = false;
    bool still_cmd_ = false;
    bool still_hold_ = false;
    // 桥锁回执（外部通道历史，跨 arm 保留；-1e9 = 从未收到，支路恒 false）
    bool hold_applied_ = false;
    double hold_ack_t_ = -1e9;
    // /cmd_vel 通道历史（跨 arm 保留；-1e9 保证首条消息前不会误判静默）
    bool has_cmd_ = false;
    double last_nonzero_cmd_t_ = -1e9;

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

    // R1：last_good 快照与预算
    bool has_good_ = false;
    Eigen::Matrix4d good_map_T_base_ = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d good_odom_T_base_ = Eigen::Matrix4d::Identity();
    double good_t_ = 0.0;
    uint64_t good_version_ = 0;
    int r1_attempts_ = 0;
    double last_r1_t_ = -1e9;
    std::string last_r1_reason_ = "not_evaluated";
    // R1 是否已「试过」（提交过，或已判定本轮不适用：越过 last_good / 龄期过老 /
    // 版本已变 / 预算用尽）。R3 准入要求 R1 先试——否则机器人走远后 R1 永远
    // 不提交，R3 会被永久挡死。
    bool r1_tried_ = false;

    // R2：单窗口（每 LOST 回合一次）、阶段与确认窗
    bool r2_window_open_ = false;   // 本回合窗口是否已开（到点即止，不重开）
    double r2_window_start_ = 0.0;
    double r2_window_deadline_ = 0.0;
    int r2_draws_ = 0;
    double last_r2_t_ = -1e9;
    std::string r2_stage_ = "none";
    std::string last_r2_reason_ = "not_evaluated";
    bool r2_confirming_ = false;
    double r2_confirm_deadline_ = 0.0;
    bool r2_confirm_failed_ = false;
    // 本恢复回合（OK 之后）是否已由 R2 提交过位姿。R2 提交会把 last_good 抬到
    // 候选位姿，之后 R1 回滚只是几何 no-op，却会清 accept_streak_ 并抢确认窗
    // （2026-12-15 活体 F3：R2 后 2.5 s 内两次多余 R1）。只在 Arm/ForceOk/回 OK
    // 时清除——即 R2 提交的位姿一旦成为「本回合的地图锚」，本回合不再用 R1。
    bool r2_committed_ = false;

    // 新回合（OK/Arm/ForceOk）：窗口清零，可再开一次
    void ResetR2Locked()
    {
        r2_window_open_ = false;
        r2_window_start_ = 0.0;
        r2_window_deadline_ = 0.0;
        r2_draws_ = 0;
        last_r2_t_ = -1e9;
        r2_stage_ = "none";
        last_r2_reason_ = "not_evaluated";
        r2_confirming_ = false;
        r2_confirm_deadline_ = 0.0;
        r2_confirm_failed_ = false;
    }

    // R3：清图复位预算与抑制窗
    int r3_attempts_ = 0;
    double last_r3_t_ = -1e9;
    std::string last_r3_reason_ = "not_evaluated";
    double suppress_until_ = -1e9;
    // R3 重锚（本次尝试是否重锚 + 主 ICP 确认宽限截止）
    bool r3_reanchored_ = false;
    double reanchor_confirm_until_ = -1e9;

    // P1：R2 大幅纠偏后的静止窗主动清图状态
    bool pending_clean_reset_ = false;
    int clean_reset_count_ = 0;
    double last_clean_reset_t_ = -1e9;

    void ResetR3Locked()
    {
        r3_attempts_ = 0;
        last_r3_t_ = -1e9;
        last_r3_reason_ = "not_evaluated";
        suppress_until_ = -1e9;
        r3_reanchored_ = false;
        reanchor_confirm_until_ = -1e9;
    }

    // map 系输出（仅状态上报用，不参与判定）
    double last_map_x_ = 0.0;
    double last_map_y_ = 0.0;
    double last_map_yaw_ = 0.0;
};

} // namespace loc_health
