// 定位健康状态机单测（纯 C++，不依赖 ROS/ICP）
// 覆盖：v4 §4.1 迁移、v4.1 修订 A1/A2/A3/A4、快重试提示、ForceOk。
#include <gtest/gtest.h>

#include <open3d_loc/loc_health.hpp>

using namespace loc_health;

namespace
{
Config MakeCfg()
{
    Config c;
    c.enable = true;
    c.fitness_threshold = 0.75;
    return c;
}

// 10 Hz 直线运动；步长 < 0.4 m，不触发物理判据
void Drive(HealthMonitor &h, double t0, int n, double step_m)
{
    double t = t0, x = 0.0;
    for (int i = 0; i < n; ++i)
    {
        h.OnOdom(x, 0.0, 0.0, x, 0.0, 0.0, t);
        t += 0.1;
        x += step_m;
    }
}
} // namespace

TEST(LocHealth, UnarmedHasNoFreshness)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    Snapshot s = h.Get(100.0, false, 0);
    EXPECT_FALSE(s.armed);
    EXPECT_FALSE(s.data_ok); // A4
    EXPECT_LT(s.last_accept_age_s, 0.0);
}

TEST(LocHealth, ArmStartsOk)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    Snapshot s = h.Get(100.0, true, 1);
    EXPECT_TRUE(s.armed);
    EXPECT_EQ(s.state, State::OK);
    EXPECT_EQ(s.reason, "startup");
    EXPECT_TRUE(s.data_ok);
    EXPECT_EQ(s.loc_initialized, true);
    EXPECT_EQ(s.pose_version, 1u);
}

TEST(LocHealth, DataTimeout)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    h.OnOdom(0, 0, 0, 0, 0, 0, 100.1);
    EXPECT_TRUE(h.Get(100.1, true, 1).data_ok);
    EXPECT_FALSE(h.Get(106.0, true, 1).data_ok); // > data_timeout_s(5.0)
}

TEST(LocHealth, HealthyMotionNoFalsePositive)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    Drive(h, 100.0, 60, 0.047); // 0.47 m/s × 6 s
    Snapshot s = h.Get(106.0, true, 1);
    EXPECT_EQ(s.state, State::OK);
    EXPECT_LE(s.odom_phys_peak_m, 0.40);
}

// Δ3(a)：0.6 s 窗净位移 > 0.40 m 触发；0.10 m 单帧位移不够
TEST(LocHealth, WindowTeleportTriggersDegraded)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    for (int i = 0; i <= 6; ++i)
        h.OnOdom(0.0, 0, 0, 0, 0, 0, 100.0 + 0.1 * i);
    h.OnOdom(0.5, 0, 0, 0.5, 0, 0, 100.7); // 0.1 s 内 0.5 m
    Snapshot s = h.Get(100.7, true, 1);
    EXPECT_EQ(s.state, State::DEGRADED);
    EXPECT_EQ(s.reason, "odom_phys");
}

// 8 Hz 采样（dt=0.125 s）下同一判据仍生效（覆盖率≥半窗）
TEST(LocHealth, WindowTeleportAt8Hz)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    for (int i = 0; i <= 5; ++i)
        h.OnOdom(0.0, 0, 0, 0, 0, 0, 100.0 + 0.125 * i);
    h.OnOdom(0.5, 0, 0, 0.5, 0, 0, 100.75);
    Snapshot s = h.Get(100.75, true, 1);
    EXPECT_EQ(s.state, State::DEGRADED);
    EXPECT_EQ(s.reason, "odom_phys");
}

// v4.1：单帧 >0.30 m 只记录，不迁移（0.35 < 0.40）
TEST(LocHealth, SingleFrameJumpOnlyRecorded)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    for (int i = 0; i <= 6; ++i)
        h.OnOdom(0.0, 0, 0, 0, 0, 0, 100.0 + 0.1 * i);
    h.OnOdom(0.35, 0, 0, 0.35, 0, 0, 100.7);
    Snapshot s = h.Get(100.7, true, 1);
    EXPECT_EQ(s.state, State::OK);
    EXPECT_GT(s.odom_jump_m, 0.30);
}

TEST(LocHealth, RejectStreakAndRecovery)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    double t = 100.0;
    h.OnAttempt(false, 0.3, 0, 0, t += 1.0);
    EXPECT_EQ(h.Get(t, true, 1).state, State::OK);
    h.OnAttempt(false, 0.3, 0, 0, t += 1.0);
    Snapshot s = h.Get(t, true, 1);
    EXPECT_EQ(s.state, State::DEGRADED);
    EXPECT_EQ(s.reason, "reject_streak");
    EXPECT_EQ(s.fast_retry_count, 2);
    EXPECT_EQ(h.PeriodHint(2.5), 0.5);
    h.OnAttempt(false, 0.3, 0, 0, t += 1.0);
    h.OnAttempt(false, 0.3, 0, 0, t += 1.0);
    s = h.Get(t, true, 1);
    EXPECT_EQ(s.state, State::LOST);
    EXPECT_EQ(s.fast_retry_count, 4);
    EXPECT_EQ(h.PeriodHint(2.5), 2.5); // 快重试用尽
    h.OnAttempt(true, 0.82, 0.01, 0.1, t += 1.0);
    h.OnAttempt(true, 0.82, 0.01, 0.1, t += 1.0);
    EXPECT_EQ(h.Get(t, true, 1).state, State::LOST);
    h.OnAttempt(true, 0.82, 0.01, 0.1, t += 1.0);
    s = h.Get(t, true, 1);
    EXPECT_EQ(s.state, State::OK);
    EXPECT_EQ(s.reason, "recovered");
}

// 125651 型：自信接受（fitness 0.79 < threshold+0.05）不足以回 OK
TEST(LocHealth, ConfidentWrongLockDoesNotRecover)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    double t = 100.0;
    h.OnAttempt(false, 0.3, 0, 0, t += 1.0);
    h.OnAttempt(false, 0.3, 0, 0, t += 1.0);
    ASSERT_EQ(h.Get(t, true, 1).state, State::DEGRADED);
    for (int i = 0; i < 5; ++i)
        h.OnAttempt(true, 0.79, 0.01, 0.1, t += 1.0);
    EXPECT_EQ(h.Get(t, true, 1).state, State::DEGRADED);
}

// A3：opt-in innovation 门（默认 0 = 关闭）
TEST(LocHealth, InnovationGate)
{
    Config c = MakeCfg();
    c.ok_innovation_max_m = 0.05;
    c.ok_innovation_max_deg = 2.0;
    HealthMonitor h;
    h.Configure(c);
    h.Arm(100.0);
    double t = 100.0;
    h.OnAttempt(false, 0.3, 0, 0, t += 1.0);
    h.OnAttempt(false, 0.3, 0, 0, t += 1.0);
    for (int i = 0; i < 4; ++i)
        h.OnAttempt(true, 0.85, 0.20, 0.5, t += 1.0); // 创新 0.20 m 超限
    EXPECT_EQ(h.Get(t, true, 1).state, State::DEGRADED);
    for (int i = 0; i < 3; ++i)
        h.OnAttempt(true, 0.85, 0.02, 0.5, t += 1.0);
    EXPECT_EQ(h.Get(t, true, 1).state, State::OK);
}

TEST(LocHealth, LastAcceptAgeToLost)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    h.OnAttempt(false, 0.3, 0, 0, 101.0);
    h.OnAttempt(false, 0.3, 0, 0, 102.0);
    ASSERT_EQ(h.Get(102.0, true, 1).state, State::DEGRADED);
    h.Evaluate(111.0); // last_accept=100.0，11 s
    Snapshot s = h.Get(111.0, true, 1);
    EXPECT_EQ(s.state, State::LOST);
    EXPECT_EQ(s.reason, "last_accept_age");
}

TEST(LocHealth, DegradedHoldToLost)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    h.OnAttempt(false, 0.3, 0, 0, 100.5);
    h.OnAttempt(false, 0.3, 0, 0, 101.0); // DEGRADED at 101，degraded_since=101
    // 之后两次“自信度不足”的 accept：刷新 last_accept，但不满足回 OK 的 3 连
    h.OnAttempt(true, 0.60, 0.01, 0.1, 106.0);
    h.OnAttempt(true, 0.60, 0.01, 0.1, 107.0);
    ASSERT_EQ(h.Get(107.0, true, 1).state, State::DEGRADED);
    h.Evaluate(111.5); // last_accept_age=4.5 <10；degraded_hold=10.5 ≥10
    Snapshot s = h.Get(111.5, true, 1);
    EXPECT_EQ(s.state, State::LOST);
    EXPECT_EQ(s.reason, "degraded_hold");
}

TEST(LocHealth, ForceOkClearsWindow)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    h.OnAttempt(false, 0.3, 0, 0, 101.0);
    h.OnAttempt(false, 0.3, 0, 0, 102.0);
    ASSERT_EQ(h.Get(102.0, true, 1).state, State::DEGRADED);
    h.ForceOk(102.5, "initialpose");
    Snapshot s = h.Get(102.5, true, 1);
    EXPECT_EQ(s.state, State::OK);
    EXPECT_EQ(s.reason, "initialpose");
    EXPECT_EQ(s.fast_retry_count, 0);
    EXPECT_EQ(h.PeriodHint(2.5), 2.5);
    auto tr = h.DrainTransitions();
    ASSERT_EQ(tr.size(), 2u);
    EXPECT_EQ(tr[1].to, State::OK);
}

// 默认关闭：Arm 后 OnAttempt/OnOdom 不驱动迁移、不给快周期
TEST(LocHealth, DisabledIsInert)
{
    Config c = MakeCfg();
    c.enable = false;
    HealthMonitor h;
    h.Configure(c);
    h.Arm(100.0);
    h.OnAttempt(false, 0.1, 0, 0, 101.0);
    h.OnAttempt(false, 0.1, 0, 0, 102.0);
    Snapshot s = h.Get(102.0, true, 1);
    EXPECT_EQ(s.state, State::OK);
    EXPECT_EQ(s.reject_streak, 0);
    EXPECT_EQ(h.PeriodHint(2.5), 2.5);
    EXPECT_FALSE(s.enabled);
}

TEST(LocHealth, TransitionEvents)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    h.OnAttempt(false, 0.3, 0, 0, 101.0);
    h.OnAttempt(false, 0.3, 0, 0, 102.0);
    EXPECT_TRUE(h.HasPendingTransition());
    auto tr = h.DrainTransitions();
    ASSERT_EQ(tr.size(), 1u);
    EXPECT_EQ(tr[0].from, State::OK);
    EXPECT_EQ(tr[0].to, State::DEGRADED);
    EXPECT_EQ(tr[0].reason, "reject_streak");
    EXPECT_FALSE(h.HasPendingTransition());
}

// ---------------------------------------------------------------------------
// R1：静止窗内回 last_good（plan §5.3）
// ---------------------------------------------------------------------------
namespace
{
Eigen::Matrix4d PoseXY(double x, double y, double yaw_deg)
{
    const double yaw = yaw_deg * kPi / 180.0;
    Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
    m(0, 0) = std::cos(yaw);
    m(0, 1) = -std::sin(yaw);
    m(1, 0) = std::sin(yaw);
    m(1, 1) = std::cos(yaw);
    m(0, 3) = x;
    m(1, 3) = y;
    return m;
}

double YawOf(const Eigen::Matrix4d &m)
{
    return std::atan2(m(1, 0), m(0, 0));
}

// 从 t_start 起 10 Hz 原地静止喂 n 个 odom 样本
void FeedStill(HealthMonitor &h, const Eigen::Matrix4d &odom_T_base,
               double t_start, int n)
{
    const double x = odom_T_base(0, 3);
    const double y = odom_T_base(1, 3);
    const double yaw = YawOf(odom_T_base);
    for (int i = 0; i < n; ++i)
        h.OnOdom(x, y, yaw, x, y, yaw, t_start + 0.1 * i);
}

// 布置成 DEGRADED：静止 odom + 一帧接受登记 last_good + 两次拒收。
// feed_odom = 最近喂给 OnOdom 的 odom（决定静止窗），good_odom = last_good 的 odom。
void PrepareDegraded(HealthMonitor &h, double &t,
                     const Eigen::Matrix4d &feed_odom,
                     const Eigen::Matrix4d &good_odom,
                     const Eigen::Matrix4d &good_map,
                     uint64_t good_version = 1)
{
    h.Arm(100.0);
    FeedStill(h, feed_odom, 100.0, 13); // 100.0 .. 101.2，静止窗成立
    t = 101.2;
    h.OnAttempt(true, 0.95, 0.0, 0.0, t);
    h.OnAcceptedPose(good_map, good_odom, good_version, t);
    t = 101.3;
    h.OnAttempt(false, 0.20, 0.0, 0.0, t);
    t = 101.4;
    h.OnAttempt(false, 0.20, 0.0, 0.0, t); // -> DEGRADED
}

Config R1Cfg()
{
    Config c = MakeCfg();
    c.recovery_enable = true;
    return c;
}
} // namespace

// R1 数学：map_T_odom = last_good_map_T_base * cur_odom_T_base⁻¹
TEST(R1, RestoresLastGoodPose)
{
    HealthMonitor h;
    h.Configure(R1Cfg());
    const Eigen::Matrix4d odom = PoseXY(4.0, -2.0, 10.0);
    const Eigen::Matrix4d good_map = PoseXY(4.05, -1.95, 12.0);
    double t = 0.0;
    PrepareDegraded(h, t, odom, odom, good_map);

    ASSERT_EQ(h.Get(t, true, 1).state, State::DEGRADED);
    const R1Decision d = h.EvaluateR1(odom, 1, t);
    EXPECT_TRUE(d.ok) << d.reason;
    EXPECT_EQ(d.reason, "ok");
    EXPECT_TRUE(d.map_T_odom.isApprox(good_map * odom.inverse(), 1e-9));

    const Snapshot s = h.Get(t, true, 1);
    EXPECT_TRUE(s.r1_enabled);
    EXPECT_TRUE(s.recovering);
    EXPECT_TRUE(s.last_good_valid);
    EXPECT_EQ(s.r1_block_reason, "ok");
    EXPECT_NEAR(s.last_good_age_s, 0.2, 1e-9);
    EXPECT_EQ(s.r1_attempts, 0);
}

TEST(R1, OkStateBlocks)
{
    HealthMonitor h;
    h.Configure(R1Cfg());
    const Eigen::Matrix4d odom = PoseXY(1.0, 1.0, 0.0);
    h.Arm(100.0);
    FeedStill(h, odom, 100.0, 13);
    h.OnAttempt(true, 0.95, 0.0, 0.0, 101.2);
    h.OnAcceptedPose(odom, odom, 1, 101.2);
    const R1Decision d = h.EvaluateR1(odom, 1, 101.2);
    EXPECT_FALSE(d.ok);
    EXPECT_EQ(d.reason, "state_ok");
}

TEST(R1, MovingBlocks)
{
    HealthMonitor h;
    h.Configure(R1Cfg());
    const Eigen::Matrix4d good = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareDegraded(h, t, good, good, good);

    // 0.02 m/0.1 s = 0.2 m/s 的移动，覆盖 1 s 静止窗
    for (int i = 1; i <= 13; ++i)
        h.OnOdom(0.02 * i, 0.0, 0.0, 0.02 * i, 0.0, 0.0, 101.4 + 0.1 * i);
    const Eigen::Matrix4d cur = PoseXY(0.26, 0.0, 0.0);
    const R1Decision d = h.EvaluateR1(cur, 1, 102.7);
    EXPECT_FALSE(d.ok);
    EXPECT_EQ(d.reason, "not_still");
}

TEST(R1, OdomNetBlocks)
{
    HealthMonitor h;
    h.Configure(R1Cfg());
    const Eigen::Matrix4d good = PoseXY(0.0, 0.0, 0.0);
    const Eigen::Matrix4d feed = PoseXY(0.15, 0.0, 0.0); // 原地但偏离 0.15 m
    double t = 0.0;
    PrepareDegraded(h, t, feed, good, PoseXY(1.0, 1.0, 0.0));
    const R1Decision d = h.EvaluateR1(feed, 1, t);
    EXPECT_FALSE(d.ok);
    EXPECT_EQ(d.reason, "odom_net");
}

TEST(R1, OdomRotBlocks)
{
    HealthMonitor h;
    h.Configure(R1Cfg());
    const Eigen::Matrix4d good = PoseXY(0.0, 0.0, 0.0);
    const Eigen::Matrix4d feed = PoseXY(0.0, 0.0, 10.0); // 原地但转了 10°
    double t = 0.0;
    PrepareDegraded(h, t, feed, good, PoseXY(1.0, 1.0, 0.0));
    const R1Decision d = h.EvaluateR1(feed, 1, t);
    EXPECT_FALSE(d.ok);
    EXPECT_EQ(d.reason, "odom_rot");
}

// 往返移动：净位移 ≈0、路程 0.51 m > 0.20 → 即使静止也拒绝（真实移动交给 R2）
TEST(R1, OdomTravelBlocks)
{
    HealthMonitor h;
    h.Configure(R1Cfg());
    const Eigen::Matrix4d good = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareDegraded(h, t, good, good, good);

    double x = 0.0, tt = 101.4;
    for (int i = 0; i < 9; ++i) // 去程 0.27 m
    {
        x += 0.03;
        tt += 0.1;
        h.OnOdom(x, 0.0, 0.0, x, 0.0, 0.0, tt);
    }
    for (int i = 0; i < 8; ++i) // 回程 0.24 m
    {
        x -= 0.03;
        tt += 0.1;
        h.OnOdom(x, 0.0, 0.0, x, 0.0, 0.0, tt);
    }
    for (int i = 1; i <= 13; ++i) // 再静止 1.2 s
        h.OnOdom(x, 0.0, 0.0, x, 0.0, 0.0, tt + 0.1 * i);

    const Eigen::Matrix4d cur = PoseXY(x, 0.0, 0.0);
    const R1Decision d = h.EvaluateR1(cur, 1, tt + 1.3);
    EXPECT_FALSE(d.ok);
    EXPECT_EQ(d.reason, "odom_travel");
}

TEST(R1, LastGoodStaleBlocks)
{
    HealthMonitor h;
    h.Configure(R1Cfg()); // max_age = 10 s
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareDegraded(h, t, odom, odom, odom);

    FeedStill(h, odom, 101.4, 108); // 101.4 .. 112.1
    const R1Decision d = h.EvaluateR1(odom, 1, 112.1);
    EXPECT_FALSE(d.ok);
    EXPECT_EQ(d.reason, "last_good_stale");
}

TEST(R1, OdomStaleBlocks)
{
    HealthMonitor h;
    h.Configure(R1Cfg());
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareDegraded(h, t, odom, odom, odom);
    const R1Decision d = h.EvaluateR1(odom, 1, t + 1.0); // 1.0 > 0.5 s
    EXPECT_FALSE(d.ok);
    EXPECT_EQ(d.reason, "odom_stale");
}

TEST(R1, VersionChangedBlocks)
{
    HealthMonitor h;
    h.Configure(R1Cfg());
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareDegraded(h, t, odom, odom, odom, /*good_version=*/1);
    const R1Decision d = h.EvaluateR1(odom, 2, t);
    EXPECT_FALSE(d.ok);
    EXPECT_EQ(d.reason, "version_changed");
}

TEST(R1, NoLastGoodBlocks)
{
    HealthMonitor h;
    h.Configure(R1Cfg());
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    h.Arm(100.0);
    FeedStill(h, odom, 100.0, 13);
    h.OnAttempt(false, 0.2, 0.0, 0.0, 101.3);
    h.OnAttempt(false, 0.2, 0.0, 0.0, 101.4); // DEGRADED，但从未接受过
    const R1Decision d = h.EvaluateR1(odom, 0, 101.4);
    EXPECT_FALSE(d.ok);
    EXPECT_EQ(d.reason, "no_last_good");
}

TEST(R1, RecoveryDisabledBlocks)
{
    Config c = MakeCfg(); // recovery_enable 默认 false
    HealthMonitor h;
    h.Configure(c);
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareDegraded(h, t, odom, odom, odom);
    const R1Decision d = h.EvaluateR1(odom, 1, t);
    EXPECT_FALSE(d.ok);
    EXPECT_EQ(d.reason, "recovery_disabled");
    EXPECT_FALSE(h.Get(t, true, 1).r1_enabled);
}

TEST(R1, R1DisabledBlocks)
{
    Config c = R1Cfg();
    c.r1_enable = false;
    HealthMonitor h;
    h.Configure(c);
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareDegraded(h, t, odom, odom, odom);
    const R1Decision d = h.EvaluateR1(odom, 1, t);
    EXPECT_FALSE(d.ok);
    EXPECT_EQ(d.reason, "r1_disabled");
}

// 每 episode 预算 2 次 + 两次之间最小间隔 1.5 s
TEST(R1, AttemptCapAndInterval)
{
    HealthMonitor h;
    h.Configure(R1Cfg());
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareDegraded(h, t, odom, odom, odom);

    ASSERT_TRUE(h.EvaluateR1(odom, 1, 101.5).ok);
    h.OnRecoveryCommitted(odom, odom, 2, 101.5); // attempts=1

    FeedStill(h, odom, 101.4, 13); // 连续到 102.6，保持静止窗样本数
    EXPECT_EQ(h.EvaluateR1(odom, 2, 102.6).reason, "interval");

    FeedStill(h, odom, 102.7, 7); // 到 103.3
    const R1Decision d2 = h.EvaluateR1(odom, 2, 103.3); // 距上次 1.8 s
    ASSERT_TRUE(d2.ok) << d2.reason;
    h.OnRecoveryCommitted(odom, odom, 3, 103.3); // attempts=2

    FeedStill(h, odom, 103.4, 14); // 到 104.7
    const Snapshot s = h.Get(104.7, true, 3);
    EXPECT_EQ(s.r1_attempts, 2);
    EXPECT_NEAR(s.last_r1_age_s, 1.4, 1e-9);
    EXPECT_EQ(h.EvaluateR1(odom, 3, 104.7).reason, "attempts_exhausted");
}

// 提交登记：last_good 换成新位姿、清拒收连击与 odom 基准
TEST(R1, CommitResetsHealth)
{
    HealthMonitor h;
    h.Configure(R1Cfg());
    const Eigen::Matrix4d odom = PoseXY(2.0, 3.0, 0.0);
    double t = 0.0;
    PrepareDegraded(h, t, odom, odom, odom);
    ASSERT_EQ(h.Get(t, true, 1).reject_streak, 2);

    const Eigen::Matrix4d new_map = PoseXY(2.05, 3.05, 1.0);
    h.OnRecoveryCommitted(new_map, odom, 2, t);
    const Snapshot s = h.Get(t, true, 2);
    EXPECT_EQ(s.reject_streak, 0);
    EXPECT_EQ(s.r1_attempts, 1);
    EXPECT_NEAR(s.last_good_age_s, 0.0, 1e-9);
    // last_good 已刷新：用新 map 位姿反解（间隔 ≥1.5 s，保持 odom 新鲜静止）
    FeedStill(h, odom, 101.5, 16); // 101.5 .. 103.0
    const R1Decision d = h.EvaluateR1(odom, 2, 103.0);
    ASSERT_TRUE(d.ok) << d.reason;
    EXPECT_TRUE(d.map_T_odom.isApprox(new_map * odom.inverse(), 1e-9));
}

// 人工重定位是权威值：ForceOk 作废 last_good，R1 不得把人定位"恢复"回去
TEST(R1, ForceOkInvalidatesLastGood)
{
    HealthMonitor h;
    h.Configure(R1Cfg());
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareDegraded(h, t, odom, odom, odom);
    ASSERT_TRUE(h.EvaluateR1(odom, 1, t).ok);

    h.ForceOk(101.5, "initialpose");
    FeedStill(h, odom, 101.5, 3);
    h.OnAttempt(false, 0.2, 0.0, 0.0, 101.7);
    h.OnAttempt(false, 0.2, 0.0, 0.0, 101.8);
    ASSERT_EQ(h.Get(101.8, true, 2).state, State::DEGRADED);
    const R1Decision d = h.EvaluateR1(odom, 2, 101.8);
    EXPECT_FALSE(d.ok);
    EXPECT_EQ(d.reason, "no_last_good");
    EXPECT_FALSE(h.Get(101.8, true, 2).last_good_valid);
}

// 回到 OK 开新 episode：R1 预算重置
TEST(R1, BudgetResetsOnOk)
{
    HealthMonitor h;
    h.Configure(R1Cfg());
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareDegraded(h, t, odom, odom, odom);

    ASSERT_TRUE(h.EvaluateR1(odom, 1, 101.5).ok);
    h.OnRecoveryCommitted(odom, odom, 2, 101.5);
    ASSERT_EQ(h.Get(101.5, true, 2).r1_attempts, 1);

    // 3 连接受（fitness > threshold+0.05）回 OK
    h.OnAttempt(true, 0.95, 0.0, 0.0, 102.0);
    h.OnAttempt(true, 0.95, 0.0, 0.0, 102.5);
    h.OnAttempt(true, 0.95, 0.0, 0.0, 103.0);
    ASSERT_EQ(h.Get(103.0, true, 2).state, State::OK);
    EXPECT_EQ(h.Get(103.0, true, 2).r1_attempts, 0);

    // 再退化：预算重新可用
    FeedStill(h, odom, 103.1, 13); // 到 104.3
    h.OnAttempt(false, 0.2, 0.0, 0.0, 104.3);
    h.OnAttempt(false, 0.2, 0.0, 0.0, 104.4);
    ASSERT_EQ(h.Get(104.4, true, 2).state, State::DEGRADED);
    EXPECT_EQ(h.Get(104.4, true, 2).r1_attempts, 0);
    EXPECT_TRUE(h.EvaluateR1(odom, 2, 104.4).ok);
}

// ============================ Δ4：still_cmd 支路 ============================
// 幽灵速度场景：odom 报 0.4 m/s（1.0 s 路程 0.4 m），但 /cmd_vel 持续零指令。
// A2 的 0.6 s / 0.40 m 窗内净位移 0.24 m，不触发 DEGRADED，只让 still_odom 不成立。

namespace
{
// 10 Hz 喂幽灵 odom（0.04 m/步 = 0.4 m/s），可选同时喂零指令
void FeedGhost(HealthMonitor &h, double t, double &x, int n, bool cmd_quiet,
               double ghost_mps = 0.4)
{
    for (int i = 0; i < n; ++i)
    {
        h.OnOdom(x, 0.0, 0.0, x, 0.0, 0.0, t);
        if (cmd_quiet)
            h.OnCmd(0.0, 0.0, t);
        x += ghost_mps * 0.1;
        t += 0.1;
    }
}
} // namespace

TEST(StillCmd, QuietUnlocksDespiteGhostOdom)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    double x = 0.0;
    FeedGhost(h, 100.1, x, 27, true); // 100.1 .. 102.7

    Snapshot s = h.Get(102.7, true, 1);
    EXPECT_EQ(s.state, State::OK); // 0.6 s 净位移 0.24 m < 0.40 m，不退化
    EXPECT_FALSE(s.still_odom);
    EXPECT_TRUE(s.still_cmd);
    EXPECT_TRUE(s.still);
    EXPECT_NEAR(s.cmd_quiet_s, 2.6, 0.11);
}

TEST(StillCmd, RecentNonzeroBlocks)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    double x = 0.0;
    FeedGhost(h, 100.1, x, 27, true); // 到 102.7，已静默 > 2.5 s
    ASSERT_TRUE(h.Get(102.7, true, 1).still_cmd);

    double t = 102.8;
    h.OnCmd(0.20, 0.0, t); // 重新下发速度 → 静默计时清零
    FeedGhost(h, t + 0.1, x, 5, true); // 到 103.3
    Snapshot s = h.Get(103.3, true, 1);
    EXPECT_FALSE(s.still_cmd);
    EXPECT_FALSE(s.still);
    EXPECT_LT(s.cmd_quiet_s, 0.6);

    // 再次静默满 2.5 s 后恢复
    FeedGhost(h, 103.4, x, 26, true); // 到 105.9
    EXPECT_TRUE(h.Get(105.9, true, 1).still_cmd);
}

TEST(StillCmd, NoCmdNeverUnlocks)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    double x = 0.0;
    FeedGhost(h, 100.1, x, 40, false); // 从不收到 /cmd_vel

    Snapshot s = h.Get(104.0, true, 1);
    EXPECT_FALSE(s.still_odom);
    EXPECT_FALSE(s.still_cmd); // 话题未接线时该支路不生效
    EXPECT_FALSE(s.still);
    EXPECT_LT(s.cmd_quiet_s, 0.0);
}

TEST(StillCmd, FirstZeroStartsHold)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    double x = 0.0;
    h.OnOdom(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 100.1);
    h.OnCmd(0.0, 0.0, 102.0); // 首条消息（零速）才开始计时

    h.OnOdom(x, 0.0, 0.0, x, 0.0, 0.0, 103.0);
    EXPECT_FALSE(h.Get(103.0, true, 1).still_cmd); // 静默 1.0 s < 2.5 s

    h.OnOdom(x, 0.0, 0.0, x, 0.0, 0.0, 104.5);
    EXPECT_TRUE(h.Get(104.5, true, 1).still_cmd); // 静默 2.5 s
}

TEST(StillCmd, OdomStaleBlocks)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    h.OnOdom(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 100.1);
    h.OnCmd(0.0, 0.0, 100.1);

    // 指令静默已远超 2.5 s，但 odom 已 2.9 s 不新鲜 → 不允许锁死静止
    Snapshot s = h.Get(103.0, true, 1);
    EXPECT_FALSE(s.still_cmd);
    EXPECT_FALSE(s.still);
    EXPECT_GT(s.cmd_quiet_s, 2.5);
}

TEST(StillCmd, CfgDisableKillsBranch)
{
    HealthMonitor h;
    Config c = MakeCfg();
    c.static_cmd_enable = false;
    h.Configure(c);
    h.Arm(100.0);
    double x = 0.0;
    FeedGhost(h, 100.1, x, 40, true);

    Snapshot s = h.Get(104.0, true, 1);
    EXPECT_FALSE(s.still_cmd);
    EXPECT_FALSE(s.still);
}

// ============================ R2（整窗重定位） ============================

namespace
{
// DEGRADED 再连拒 2 次 → reject_streak=4 → LOST
void PrepareLost(HealthMonitor &h, double &t,
                 const Eigen::Matrix4d &feed_odom,
                 const Eigen::Matrix4d &good_odom,
                 const Eigen::Matrix4d &good_map,
                 uint64_t good_version = 1)
{
    PrepareDegraded(h, t, feed_odom, good_odom, good_map, good_version);
    h.OnAttempt(false, 0.20, 0.0, 0.0, 101.5);
    h.OnAttempt(false, 0.20, 0.0, 0.0, 101.6); // streak 4 -> LOST
    t = 101.6;
}

Config R2Cfg()
{
    Config c = MakeCfg();
    c.recovery_enable = true;
    return c;
}
} // namespace

// R2 只在 LOST 启动：DEGRADED 是 R1 的地盘
TEST(R2, RequiresLost)
{
    HealthMonitor h;
    h.Configure(R2Cfg());
    const Eigen::Matrix4d odom = PoseXY(1.0, 2.0, 0.0);
    double t = 0.0;
    PrepareDegraded(h, t, odom, odom, odom);
    ASSERT_EQ(h.Get(t, true, 1).state, State::DEGRADED);
    const R2Decision d = h.EvaluateR2(t);
    EXPECT_FALSE(d.ok);
    EXPECT_EQ(d.reason, "state_not_lost");
}

// 恢复梯子开启但 R2 被单独关掉：LOST 也不得启动
TEST(R2, DisabledBlocks)
{
    HealthMonitor h;
    Config c = R2Cfg();
    c.r2_enable = false;
    h.Configure(c);
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareLost(h, t, odom, odom, odom);
    ASSERT_EQ(h.Get(t, true, 1).state, State::LOST);
    const R2Decision d = h.EvaluateR2(t);
    EXPECT_FALSE(d.ok);
    EXPECT_EQ(d.reason, "r2_disabled");
    EXPECT_FALSE(h.Get(t, true, 1).r2_enabled);
}

// LOST 后不再要求静止：移动中也可开窗（R2 是整窗背靠背重抽，不依赖静止窗）
TEST(R2, MovingAdmits)
{
    HealthMonitor h;
    h.Configure(R2Cfg());
    const Eigen::Matrix4d still = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareLost(h, t, still, still, still);
    for (int i = 1; i <= 13; ++i)
        h.OnOdom(0.02 * i, 0.0, 0.0, 0.02 * i, 0.0, 0.0, 101.6 + 0.1 * i);
    const R2Decision d = h.EvaluateR2(102.9);
    EXPECT_TRUE(d.ok) << d.reason;
    EXPECT_EQ(d.reason, "ok");
}

// 每 LOST 回合只开一个窗口：未到点幂等续用、到点即止（不重开、不按次数预算）
TEST(R2, WindowOnceIdempotentThenUsed)
{
    HealthMonitor h;
    h.Configure(R2Cfg());
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareLost(h, t, odom, odom, odom);
    FeedStill(h, odom, t + 0.1, 152); // 窗口期 odom 保持新鲜，喂到 t + 15.2

    const R2Decision d = h.EvaluateR2(t);
    ASSERT_TRUE(d.ok) << d.reason;
    EXPECT_EQ(d.reason, "ok");

    const double deadline = h.BeginR2Window(t);
    EXPECT_NEAR(deadline, t + 15.0, 1e-9);
    Snapshot s = h.Get(t + 2.0, true, 2);
    EXPECT_TRUE(s.r2_window_open);
    EXPECT_NEAR(s.r2_window_remaining_s, 13.0, 1e-9);
    EXPECT_EQ(s.recovery_stage, "r2_window");
    EXPECT_EQ(s.r2_draws, 0);
    EXPECT_EQ(s.r2_block_reason, "running");

    // 幂等：窗口未到点时返回同一截止时刻，判决为 window_continue
    EXPECT_NEAR(h.BeginR2Window(t + 5.0), t + 15.0, 1e-9);
    const R2Decision c = h.EvaluateR2(t + 5.0);
    EXPECT_TRUE(c.ok) << c.reason;
    EXPECT_EQ(c.reason, "window_continue");

    // 窗内抽取：计次 + 置阶段；单次失败只清阶段，不关窗
    ASSERT_TRUE(h.BeginR2Draw(true, t + 6.0));
    s = h.Get(t + 6.0, true, 2);
    EXPECT_EQ(s.recovery_stage, "r2_global");
    EXPECT_EQ(s.r2_draws, 1);
    h.OnR2AttemptFailed("fpfh_below_threshold");
    s = h.Get(t + 6.1, true, 2);
    EXPECT_EQ(s.recovery_stage, "r2_window");
    EXPECT_EQ(s.r2_block_reason, "fpfh_below_threshold");
    EXPECT_TRUE(s.r2_window_open);
    EXPECT_EQ(h.R2DrawCount(), 1);

    // 到点：本回合窗口已用，不可再开；交接 R3
    EXPECT_LT(h.BeginR2Window(t + 15.1), 0.0);
    EXPECT_EQ(h.EvaluateR2(t + 15.1).reason, "window_used");
    s = h.Get(t + 15.1, true, 2);
    EXPECT_TRUE(s.r2_window_open); // 本回合开过（不再重开）
    EXPECT_LT(s.r2_window_remaining_s, 0.0); // 已到点
}

// 提交闭环：开窗 -> 窗内抽取 -> 提交进确认窗 -> 接受一次即确认
TEST(R2, CommitConfirmFlow)
{
    HealthMonitor h;
    h.Configure(R2Cfg());
    const Eigen::Matrix4d odom = PoseXY(3.0, -1.0, 0.0);
    const Eigen::Matrix4d cand_map = PoseXY(3.06, -1.04, 2.0); // 候选 map 位姿（含小偏差）
    double t = 0.0;
    PrepareLost(h, t, odom, odom, odom);

    const R2Decision d = h.EvaluateR2(t);
    ASSERT_TRUE(d.ok) << d.reason;
    EXPECT_EQ(d.reason, "ok");
    ASSERT_GT(h.BeginR2Window(t), 0.0);
    ASSERT_TRUE(h.BeginR2Draw(false, t));

    Snapshot s = h.Get(t, true, 2);
    EXPECT_EQ(s.recovery_stage, "r2_local");
    EXPECT_EQ(s.r2_draws, 1);
    EXPECT_EQ(s.r2_block_reason, "running");
    EXPECT_LT(s.r2_confirm_remaining_s, 0.0); // 未提交前无确认窗

    h.OnR2Committed(cand_map, odom, 2, t + 0.1);
    s = h.Get(t + 0.1, true, 2);
    EXPECT_EQ(s.state, State::DEGRADED);
    EXPECT_EQ(s.recovery_stage, "r2_confirm");
    EXPECT_EQ(s.r2_block_reason, "committed");
    EXPECT_NEAR(s.r2_confirm_remaining_s, 6.0, 1e-9);
    EXPECT_TRUE(h.EvaluateR1(odom, 2, t + 0.1).reason == "r2_confirming");

    // 确认窗内状态已回 DEGRADED（候选待验证），不再启动新的 R2 尝试
    EXPECT_EQ(h.EvaluateR2(t + 0.2).reason, "state_not_lost");
    // 一次拒收不确认
    h.OnR2ConfirmAttempt(false, t + 0.5);
    EXPECT_EQ(h.Get(t + 0.5, true, 2).recovery_stage, "r2_confirm");
    // 一次接受即确认
    h.OnR2ConfirmAttempt(true, t + 0.8);
    s = h.Get(t + 0.8, true, 2);
    EXPECT_EQ(s.recovery_stage, "none");
    EXPECT_EQ(s.r2_block_reason, "confirmed");
    EXPECT_LT(s.r2_confirm_remaining_s, 0.0);
    EXPECT_FALSE(h.TakeR2ConfirmFailed());
}

// 确认窗超时：不确认、不回滚，如实报 NO_CONFIRM 供上层升级
TEST(R2, ConfirmTimeoutEscalates)
{
    HealthMonitor h;
    h.Configure(R2Cfg());
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareLost(h, t, odom, odom, odom);
    ASSERT_TRUE(h.EvaluateR2(t).ok);
    ASSERT_GT(h.BeginR2Window(t), 0.0);
    ASSERT_TRUE(h.BeginR2Draw(false, t));
    h.OnR2Committed(odom, odom, 2, t);

    EXPECT_FALSE(h.TakeR2ConfirmFailed()); // 窗未到
    Snapshot s = h.Get(t + 5.9, true, 2);
    EXPECT_EQ(s.recovery_stage, "r2_confirm");
    EXPECT_NEAR(s.r2_confirm_remaining_s, 0.1, 1e-9);

    h.Evaluate(t + 6.1); // 超时后果在 Evaluate 中结算
    s = h.Get(t + 6.1, true, 2);
    EXPECT_EQ(s.recovery_stage, "none");
    EXPECT_EQ(s.r2_block_reason, "no_confirm");
    EXPECT_LT(s.r2_confirm_remaining_s, 0.0);
    EXPECT_TRUE(h.TakeR2ConfirmFailed());
    EXPECT_FALSE(h.TakeR2ConfirmFailed()); // 只消费一次

    // 仍是 DEGRADED：R2 不重入，后续由常规 ICP 处理（R1 本回合被 after_r2 挡掉）
    EXPECT_EQ(s.state, State::DEGRADED);
    EXPECT_EQ(h.EvaluateR2(t + 6.2).reason, "state_not_lost");
}

// F3：R2 提交后（含确认窗超时）R1 不得再回滚——last_good 已被抬到 R2 候选，
// 回滚是几何 no-op，只会清 accept_streak_ 并抢确认窗/OK 出口。
TEST(R2, R1DeniedAfterR2Commit)
{
    HealthMonitor h;
    h.Configure(R2Cfg());
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareLost(h, t, odom, odom, odom);
    ASSERT_TRUE(h.EvaluateR2(t).ok);
    ASSERT_GT(h.BeginR2Window(t), 0.0);
    ASSERT_TRUE(h.BeginR2Draw(false, t));
    h.OnR2Committed(odom, odom, 2, t);

    // 确认窗内：先报 r2_confirming
    EXPECT_EQ(h.EvaluateR1(odom, 2, t + 0.1).reason, "r2_confirming");

    // 窗超时结算后：仍 DEGRADED，R1 报 after_r2（不是 no_last_good / odom_stale）
    h.Evaluate(t + 6.1);
    ASSERT_EQ(h.Get(t + 6.1, true, 2).state, State::DEGRADED);
    const R1Decision d = h.EvaluateR1(odom, 2, t + 6.2);
    EXPECT_FALSE(d.ok);
    EXPECT_EQ(d.reason, "after_r2");
    EXPECT_EQ(h.Get(t + 6.2, true, 2).state, State::DEGRADED);

    // R3 准入不被 r1_not_tried 挡死：after_r2 等价于「R1 本回合已试过」。
    // 驱到 LOST（再连拒 4 次）后，R3 应停在台阶顺序的下一道（本回合 R2 窗口
    // 还没到点），而不是顶层的 r1_not_tried（不修 F3 时会停在这里）。
    FeedStill(h, odom, t + 6.05, 13); // t+6.05..t+7.25 静止窗 + 新鲜 odom
    h.OnAttempt(false, 0.20, 0.0, 0.0, t + 7.3);
    h.OnAttempt(false, 0.20, 0.0, 0.0, t + 7.4);
    h.OnAttempt(false, 0.20, 0.0, 0.0, t + 7.5);
    h.OnAttempt(false, 0.20, 0.0, 0.0, t + 7.6); // streak 4 -> LOST
    ASSERT_EQ(h.Get(t + 7.6, true, 2).state, State::LOST);
    EXPECT_EQ(h.EvaluateR3(t + 7.6).reason, "r2_window_pending");
}

// F3 反例：回 OK 后开启新 episode，r2_committed_ 清除，R1 重新可用
TEST(R2, R1AllowedAgainAfterOk)
{
    HealthMonitor h;
    h.Configure(R2Cfg());
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareLost(h, t, odom, odom, odom);
    ASSERT_TRUE(h.EvaluateR2(t).ok);
    ASSERT_GT(h.BeginR2Window(t), 0.0);
    ASSERT_TRUE(h.BeginR2Draw(false, t));
    h.OnR2Committed(odom, odom, 2, t);

    // 3 连接受 -> OK（新 episode，r2_committed_ 清）
    h.OnAttempt(true, 0.95, 0.0, 0.0, t + 0.1);
    h.OnAttempt(true, 0.95, 0.0, 0.0, t + 0.2);
    h.OnAttempt(true, 0.95, 0.0, 0.0, t + 0.3);
    ASSERT_EQ(h.Get(t + 0.3, true, 2).state, State::OK);

    // 再布置一次 DEGRADED（静止 odom 保持新鲜 + 两次拒收）
    FeedStill(h, odom, t + 0.4, 13); // t+0.4 .. t+1.6
    h.OnAttempt(false, 0.20, 0.0, 0.0, t + 1.7);
    h.OnAttempt(false, 0.20, 0.0, 0.0, t + 1.8);
    ASSERT_EQ(h.Get(t + 1.8, true, 2).state, State::DEGRADED);

    const R1Decision d = h.EvaluateR1(odom, 2, t + 1.8);
    EXPECT_TRUE(d.ok) << d.reason; // 不再是 after_r2
}
// ============================ 盲区观测（marginal_accept_frac） ============================
// 只观测不迁移：边缘接受占比应为 accepts 中 fitness ∈ (threshold, threshold+margin] 的比例
TEST(Observe, MarginalAcceptFraction)
{
    HealthMonitor h;
    h.Configure(MakeCfg());
    h.Arm(100.0);
    h.OnOdom(0, 0, 0, 0, 0, 0, 100.1);
    h.OnAttempt(true, 0.78, 0.0, 0.0, 100.2);  // 边缘（≤0.80）
    h.OnAttempt(true, 0.95, 0.0, 0.0, 100.3);  // 明确
    h.OnAttempt(true, 0.77, 0.0, 0.0, 100.4);  // 边缘
    h.OnAttempt(false, 0.10, 0.0, 0.0, 100.5); // 拒收不计入分母
    const Snapshot s = h.Get(100.5, true, 1);
    EXPECT_EQ(s.accept_count, 3);
    EXPECT_NEAR(s.marginal_accept_frac, 2.0 / 3.0, 1e-9);
    EXPECT_EQ(s.state, State::OK); // 观测项不触发迁移
}

// 窗口内抽取次数不限（只记录、不做预算）：连着失败也还能续抽
TEST(R2, WindowDrawsUnlimited)
{
    HealthMonitor h;
    h.Configure(R2Cfg());
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareLost(h, t, odom, odom, odom);
    FeedStill(h, odom, t + 0.1, 80); // 窗口期 odom 保持新鲜

    ASSERT_TRUE(h.EvaluateR2(t).ok);
    ASSERT_GT(h.BeginR2Window(t), 0.0);
    for (int i = 0; i < 5; ++i)
    {
        ASSERT_TRUE(h.BeginR2Draw(i > 0, t + 0.2 * i)) << "draw " << i;
        h.OnR2AttemptFailed("icp_verify_below_threshold");
    }
    EXPECT_EQ(h.R2DrawCount(), 5);

    // 窗口仍在、未到点：判决仍是 window_continue
    const R2Decision d = h.EvaluateR2(t + 1.1);
    ASSERT_TRUE(d.ok) << d.reason;
    EXPECT_EQ(d.reason, "window_continue");

    ASSERT_TRUE(h.BeginR2Draw(true, t + 1.2));
    const Snapshot s = h.Get(t + 1.2, true, 2);
    EXPECT_EQ(s.recovery_stage, "r2_global");
    EXPECT_EQ(s.r2_draws, 6);
    EXPECT_EQ(s.r2_block_reason, "running");
    EXPECT_TRUE(s.r2_window_open);
    EXPECT_GT(s.r2_window_remaining_s, 0.0);
}

// 回到 OK 开新 episode：窗口、抽取计数、阶段一并重置
TEST(R2, ResetOnOk)
{
    HealthMonitor h;
    h.Configure(R2Cfg());
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareLost(h, t, odom, odom, odom);
    ASSERT_GT(h.BeginR2Window(t), 0.0);
    ASSERT_TRUE(h.BeginR2Draw(false, t));
    h.OnR2Committed(odom, odom, 2, t);

    // 3 连接受（fitness > threshold+0.05）回 OK
    h.OnAttempt(true, 0.95, 0.0, 0.0, t + 0.5);
    h.OnAttempt(true, 0.95, 0.0, 0.0, t + 1.0);
    h.OnAttempt(true, 0.95, 0.0, 0.0, t + 1.5);
    ASSERT_EQ(h.Get(t + 1.5, true, 2).state, State::OK);

    const Snapshot s = h.Get(t + 1.5, true, 2);
    EXPECT_FALSE(s.r2_window_open);
    EXPECT_EQ(s.r2_draws, 0);
    EXPECT_EQ(s.recovery_stage, "none");
    EXPECT_EQ(s.r2_block_reason, "not_evaluated");
    EXPECT_FALSE(h.TakeR2ConfirmFailed());
}
// ============================ R3（FAST-LIO 清图复位） ============================
// R3 = 清 FAST-LIO 局部图 + IMU 重初始化，不动位姿；复位后 suppress 窗内不迁移，
// 窗过后紧接一次 R2 local（阶梯 R1 → R2_local×2 → R3 → R2_local×1 → R2_global×1）。
namespace
{
// LOST + 静止 odom 新鲜（R1 由各测试自行 Evaluate 一次登记 r1_tried_）
void PrepareR3Ready(HealthMonitor &h, double &t, const Eigen::Matrix4d &odom_T_base)
{
    PrepareLost(h, t, odom_T_base, odom_T_base, odom_T_base);
    FeedStill(h, odom_T_base, 101.65, 10); // 到 102.55，保持静止 + odom 新鲜
    t = 102.55;
}

// 开 R2 窗口并把窗口时间走完（静止 odom 保持新鲜）：到点即可交接 R3
void ExpireR2Window(HealthMonitor &h, const Eigen::Matrix4d &odom_T_base, double t)
{
    ASSERT_NEAR(h.BeginR2Window(t), t + 15.0, 1e-9);
    FeedStill(h, odom_T_base, t + 0.1, 153); // 到 t + 15.3，越过截止时刻
}
} // namespace

// R3 只在 LOST：DEGRADED 是 R1/R2 的地盘
TEST(R3, RequiresLost)
{
    HealthMonitor h;
    h.Configure(R2Cfg());
    const Eigen::Matrix4d odom = PoseXY(1.0, 2.0, 0.0);
    double t = 0.0;
    PrepareDegraded(h, t, odom, odom, odom);
    ASSERT_EQ(h.Get(t, true, 1).state, State::DEGRADED);
    EXPECT_EQ(h.EvaluateR3(t).reason, "state_not_lost");
}

TEST(R3, DisabledBlocks)
{
    HealthMonitor h;
    Config c = R2Cfg();
    c.r3_enable = false;
    h.Configure(c);
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    double t = 0.0;
    PrepareR3Ready(h, t, odom);
    ASSERT_EQ(h.Get(t, true, 1).state, State::LOST);
    EXPECT_EQ(h.EvaluateR3(t).reason, "r3_disabled");
    EXPECT_FALSE(h.BeginR3Attempt(t));
}

// 台阶顺序：R1 未试 → R2 窗口未到点 都不得越级到 R3
TEST(R3, OrderAfterR1AndR2Window)
{
    HealthMonitor h;
    h.Configure(R2Cfg());
    const Eigen::Matrix4d odom = PoseXY(1.0, 2.0, 0.0);
    double t = 0.0;
    PrepareR3Ready(h, t, odom);

    EXPECT_EQ(h.EvaluateR3(t).reason, "r1_not_tried");

    // R1 判定可行（即使不实际提交，也算「R1 已试过」）
    const R1Decision r1 = h.EvaluateR1(odom, 1, t);
    ASSERT_TRUE(r1.ok) << r1.reason;
    EXPECT_EQ(h.EvaluateR3(t).reason, "r2_window_pending");

    // 窗口开着、还没到点：仍然不许进 R3
    ExpireR2Window(h, odom, t);
    EXPECT_EQ(h.EvaluateR3(t + 5.0).reason, "r2_window_pending");

    // 到点后准入
    const R3Decision d = h.EvaluateR3(t + 15.3);
    EXPECT_TRUE(d.ok) << d.reason;
    EXPECT_EQ(d.reason, "ok");
}

// R2 窗口到点后准入；开始即扣预算、置阶段；每个 episode 只跑一次
TEST(R3, AdmitsAfterWindowExpiryAndRunsOnce)
{
    HealthMonitor h;
    h.Configure(R2Cfg());
    const Eigen::Matrix4d odom = PoseXY(1.0, 2.0, 0.0);
    double t = 0.0;
    PrepareR3Ready(h, t, odom);
    ASSERT_TRUE(h.EvaluateR1(odom, 1, t).ok);
    ExpireR2Window(h, odom, t);

    const R3Decision d = h.EvaluateR3(t + 15.3);
    ASSERT_TRUE(d.ok) << d.reason;

    Snapshot s = h.Get(t + 15.3, true, 1);
    EXPECT_TRUE(s.r3_enabled);
    EXPECT_EQ(s.r3_attempts, 0);
    EXPECT_LT(s.last_r3_age_s, 0.0);
    EXPECT_EQ(s.r3_block_reason, "ok");
    EXPECT_FALSE(s.reset_suppressed);

    ASSERT_TRUE(h.BeginR3Attempt(t + 15.3));
    s = h.Get(t + 15.3, true, 1);
    EXPECT_EQ(s.recovery_stage, "r3");
    EXPECT_EQ(s.r3_attempts, 1);
    EXPECT_EQ(s.r3_block_reason, "running");
    EXPECT_NEAR(s.last_r3_age_s, 0.0, 1e-9);

    EXPECT_FALSE(h.BeginR3Attempt(t + 15.4));
    EXPECT_EQ(h.EvaluateR3(t + 15.4).reason, "attempts_exhausted");
}

// 复位成功：suppress 窗内 R1/R2/R3 全部按住、超时类迁移也延后；窗过后自动放开
TEST(R3, SuppressWindowBlocksAndExpires)
{
    HealthMonitor h;
    h.Configure(R2Cfg());
    const Eigen::Matrix4d odom = PoseXY(1.0, 2.0, 0.0);
    double t = 0.0;
    PrepareR3Ready(h, t, odom);
    ASSERT_TRUE(h.EvaluateR1(odom, 1, t).ok);
    ExpireR2Window(h, odom, t);
    ASSERT_TRUE(h.EvaluateR3(t + 15.3).ok);
    ASSERT_TRUE(h.BeginR3Attempt(t + 15.3));

    h.OnR3Committed(t + 15.3); // suppress_until = t + 17.3
    Snapshot s = h.Get(t + 15.4, true, 1);
    EXPECT_TRUE(s.reset_suppressed);
    EXPECT_NEAR(s.reset_suppress_remaining_s, 1.9, 1e-9);
    EXPECT_EQ(s.r3_block_reason, "committed");
    EXPECT_EQ(s.state, State::LOST); // 复位不改状态

    EXPECT_EQ(h.EvaluateR1(odom, 1, t + 15.4).reason, "after_r3");
    EXPECT_EQ(h.EvaluateR2(t + 15.4).reason, "suppressed");
    EXPECT_EQ(h.EvaluateR3(t + 15.4).reason, "suppressed");
    h.Evaluate(t + 15.4);
    EXPECT_EQ(h.Get(t + 15.4, true, 1).state, State::LOST);

    // 窗内持续喂静止 odom（扫描恢复后的正常流）
    FeedStill(h, odom, t + 15.5, 17); // 到 t + 17.1
    EXPECT_EQ(h.EvaluateR2(t + 17.1).reason, "suppressed");

    FeedStill(h, odom, t + 17.4, 3); // 到 t + 17.6，窗已过
    s = h.Get(t + 17.6, true, 1);
    EXPECT_FALSE(s.reset_suppressed);
    EXPECT_LT(s.reset_suppress_remaining_s, 0.0);
}

// 复位成功清窗口：抑制窗过后 R2 可开一个新窗口（清图后用整图重抽）
TEST(R3, NewR2WindowAfterCommit)
{
    HealthMonitor h;
    h.Configure(R2Cfg());
    const Eigen::Matrix4d odom = PoseXY(1.0, 2.0, 0.0);
    double t = 0.0;
    PrepareR3Ready(h, t, odom);
    ASSERT_TRUE(h.EvaluateR1(odom, 1, t).ok);
    ExpireR2Window(h, odom, t);
    ASSERT_TRUE(h.EvaluateR3(t + 15.3).ok);
    ASSERT_TRUE(h.BeginR3Attempt(t + 15.3));
    h.OnR3Committed(t + 15.3);
    FeedStill(h, odom, t + 15.4, 21); // 到 t + 17.4（> 抑制窗 t + 17.3）

    const R2Decision d = h.EvaluateR2(t + 17.4);
    ASSERT_TRUE(d.ok) << d.reason;
    EXPECT_EQ(d.reason, "ok");
    EXPECT_NEAR(h.BeginR2Window(t + 17.4), t + 32.4, 1e-9);
    ASSERT_TRUE(h.BeginR2Draw(true, t + 17.5)); // 清图后首选整图
    const Snapshot s = h.Get(t + 17.5, true, 1);
    EXPECT_EQ(s.recovery_stage, "r2_global");
    EXPECT_EQ(s.r2_draws, 1);
    EXPECT_TRUE(s.r2_window_open);
    EXPECT_NEAR(s.r2_window_remaining_s, 14.9, 1e-9);
    // R3 本回合预算已用尽，不再准入
    EXPECT_EQ(h.EvaluateR3(t + 17.5).reason, "attempts_exhausted");
}

// 服务返回 moving：R3 记失败、预算不退、不重开 R2 窗口，出口只剩主 ICP
TEST(R3, FailureEndsLadder)
{
    HealthMonitor h;
    h.Configure(R2Cfg());
    const Eigen::Matrix4d odom = PoseXY(1.0, 2.0, 0.0);
    double t = 0.0;
    PrepareR3Ready(h, t, odom);
    ASSERT_TRUE(h.EvaluateR1(odom, 1, t).ok);
    ExpireR2Window(h, odom, t);
    ASSERT_TRUE(h.EvaluateR3(t + 15.3).ok);
    ASSERT_TRUE(h.BeginR3Attempt(t + 15.3));
    h.OnR3AttemptFailed("moving");

    Snapshot s = h.Get(t + 15.4, true, 1);
    EXPECT_EQ(s.r3_attempts, 1);
    EXPECT_EQ(s.r3_block_reason, "moving");
    EXPECT_EQ(s.recovery_stage, "none");
    EXPECT_EQ(h.EvaluateR3(t + 15.4).reason, "attempts_exhausted");
    EXPECT_EQ(h.EvaluateR1(odom, 1, t + 15.4).reason, "after_r3");
    // 新窗口只由 R3 成功授予：失败不重开，本回合窗口仍是「已用尽」
    EXPECT_EQ(h.EvaluateR2(t + 15.4).reason, "window_used");
}

// 新 episode（回 OK / 操作员重定位）：R2 窗口、R3 预算、抑制窗一并重置
TEST(R3, ResetOnOk)
{
    HealthMonitor h;
    h.Configure(R2Cfg());
    const Eigen::Matrix4d odom = PoseXY(1.0, 2.0, 0.0);
    double t = 0.0;
    PrepareR3Ready(h, t, odom);
    ASSERT_TRUE(h.EvaluateR1(odom, 1, t).ok);
    ExpireR2Window(h, odom, t);
    ASSERT_TRUE(h.EvaluateR3(t + 15.3).ok);
    ASSERT_TRUE(h.BeginR3Attempt(t + 15.3));
    h.OnR3Committed(t + 15.3);

    h.ForceOk(t + 15.5, "initialpose");
    const Snapshot s = h.Get(t + 15.5, true, 1);
    EXPECT_EQ(s.state, State::OK);
    EXPECT_EQ(s.r3_attempts, 0);
    EXPECT_EQ(s.r3_block_reason, "not_evaluated");
    EXPECT_FALSE(s.reset_suppressed);
    EXPECT_LT(s.reset_suppress_remaining_s, 0.0);
    EXPECT_FALSE(s.r2_window_open);
    EXPECT_EQ(s.r2_draws, 0);
    EXPECT_FALSE(h.BeginR3Attempt(t + 15.6));
}

// ===========================================================================
// Δ4 桥侧锁零回执（/loc_stop_applied -> still_hold）
// ===========================================================================

// 幽灵 odom + nav2 仍在发非零指令（still_odom=false && still_cmd=false）时，
// 新鲜的桥侧锁零回执应独立点亮 still_hold 与 still，放行依赖静止的恢复准入。
TEST(StillHold, FreshAckUnlocksDespiteGhostOdomAndActiveCmd)
{
    HealthMonitor h;
    Config cfg = R2Cfg();
    cfg.hold_still_enable = true;
    cfg.hold_fresh_s = 1.0;
    h.Configure(cfg);
    h.Arm(0.0);

    for (int i = 0; i < 15; ++i)
    {
        const double t = 0.1 * i;
        h.OnCmd(0.25, 0.0, t);
        h.OnOdom(0.3 * t, 0.0, 0.0, 0.3 * t, 0.0, 0.0, t);
    }
    Snapshot s = h.Get(1.4, true, 1);
    EXPECT_FALSE(s.still_odom);
    EXPECT_FALSE(s.still_cmd);
    EXPECT_FALSE(s.still_hold);
    EXPECT_FALSE(s.still);

    h.SetHoldApplied(true, 1.45);
    s = h.Get(1.5, true, 1);
    EXPECT_TRUE(s.hold_applied);
    EXPECT_NEAR(s.hold_ack_age_s, 0.05, 1e-9);
    EXPECT_TRUE(s.still_hold);
    EXPECT_TRUE(s.still);
}

// 回执停发超过 hold_fresh_s（桥进程失活）时，still_hold 必须自动失效。
TEST(StillHold, StaleAckExpiresAndBlocks)
{
    HealthMonitor h;
    Config cfg = R2Cfg();
    cfg.hold_still_enable = true;
    cfg.hold_fresh_s = 1.0;
    h.Configure(cfg);
    h.Arm(0.0);

    for (int i = 0; i < 12; ++i)
    {
        const double t = 0.1 * i;
        h.OnCmd(0.2, 0.0, t);
        h.OnOdom(0.3 * t, 0.0, 0.0, 0.3 * t, 0.0, 0.0, t);
    }
    h.SetHoldApplied(true, 1.1);
    EXPECT_TRUE(h.Get(1.1, true, 1).still_hold);

    h.OnOdom(0.7, 0.0, 0.0, 0.7, 0.0, 0.0, 2.3);
    const Snapshot s = h.Get(2.3, true, 1);
    EXPECT_TRUE(s.hold_applied);
    EXPECT_GT(s.hold_ack_age_s, 1.0);
    EXPECT_FALSE(s.still_hold);
    EXPECT_FALSE(s.still);
}

// 显式收到 false 立即清除锁零回执静止支路。
TEST(StillHold, ExplicitFalseClearsHold)
{
    HealthMonitor h;
    Config cfg = R2Cfg();
    cfg.hold_still_enable = true;
    cfg.hold_fresh_s = 1.0;
    h.Configure(cfg);
    h.Arm(0.0);

    h.SetHoldApplied(true, 1.0);
    EXPECT_TRUE(h.Get(1.0, true, 1).still_hold);

    h.SetHoldApplied(false, 1.1);
    const Snapshot s = h.Get(1.1, true, 1);
    EXPECT_FALSE(s.hold_applied);
    EXPECT_LT(s.hold_ack_age_s, 0.0);
    EXPECT_FALSE(s.still_hold);
    EXPECT_FALSE(s.still);
}

// hold_still_enable=false 时关闭该支路；健康总开关关闭时 SetHoldApplied 必须空转。
TEST(StillHold, CfgDisableAndMonitorDisableInert)
{
    {
        HealthMonitor h;
        Config cfg = R2Cfg();
        cfg.hold_still_enable = false;
        h.Configure(cfg);
        h.Arm(0.0);
        h.SetHoldApplied(true, 1.0);
        const Snapshot s = h.Get(1.0, true, 1);
        EXPECT_TRUE(s.hold_applied);
        EXPECT_FALSE(s.still_hold);
        EXPECT_FALSE(s.still);
    }
    {
        HealthMonitor h;
        Config cfg = R2Cfg();
        cfg.enable = false;
        h.Configure(cfg);
        h.Arm(0.0);
        h.SetHoldApplied(true, 1.0);
        const Snapshot s = h.Get(1.0, true, 1);
        EXPECT_FALSE(s.hold_applied);
        EXPECT_FALSE(s.still_hold);
        EXPECT_FALSE(s.still);
    }
}

// ===========================================================================
// Δ4 R3 重锚提交与主 ICP 确认宽限
// ===========================================================================

// R3 重锚提交后：刷新 last_good、不扣 R1 预算、开确认宽限窗内挡住 R2/R3（reanchor_confirm），
// 宽限窗过后若仍 LOST，新 R2 窗口才允许接管。
TEST(R3Reanchor, ReanchorOpensConfirmGraceThenAllowsR2)
{
    HealthMonitor h;
    Config cfg = R2Cfg();
    cfg.suppress_after_reset_s = 2.0;
    cfg.r3_reanchor_confirm_s = 5.0;
    h.Configure(cfg);

    const Eigen::Matrix4d odom = PoseXY(1.0, 2.0, 0.0);
    const Eigen::Matrix4d map_good = PoseXY(5.0, -1.0, 0.2);
    double t = 0.0;
    PrepareR3Ready(h, t, odom);
    h.OnAcceptedPose(map_good, odom, 1, t);
    const LastGood g0 = h.GetLastGood();
    ASSERT_TRUE(g0.valid);
    EXPECT_NEAR(g0.map_T_base(0, 3), 5.0, 1e-9);
    EXPECT_NEAR(g0.map_T_base(1, 3), -1.0, 1e-9);

    ASSERT_TRUE(h.EvaluateR1(odom, 1, t).ok);
    ExpireR2Window(h, odom, t);
    ASSERT_TRUE(h.EvaluateR3(t + 15.3).ok);
    ASSERT_TRUE(h.BeginR3Attempt(t + 15.3));

    const Eigen::Matrix4d odom_post = PoseXY(0.0, 0.0, 0.0);
    h.OnR3ReanchorCommitted(map_good, odom_post, 2, t + 15.3);
    h.OnR3Committed(t + 15.3);

    // 1) 抑制窗内（t+15.3 .. t+17.3）：R2 返回 suppressed
    Snapshot s = h.Get(t + 16.0, true, 2);
    EXPECT_TRUE(s.r3_reanchored);
    EXPECT_EQ(s.r1_attempts, 0);
    EXPECT_EQ(s.r3_block_reason, "reanchored");
    EXPECT_TRUE(s.reset_suppressed);
    EXPECT_NEAR(s.r3_reanchor_confirm_remaining_s, 4.3, 1e-9);
    EXPECT_EQ(h.EvaluateR2(t + 16.0).reason, "suppressed");

    // 2) 抑制窗已过、确认宽限窗内（t+17.3 .. t+20.3）：R2/R3 被 reanchor_confirm 挡住
    FeedStill(h, odom_post, t + 17.4, 12); // 到 t + 18.5
    s = h.Get(t + 18.5, true, 2);
    EXPECT_FALSE(s.reset_suppressed);
    EXPECT_NEAR(s.r3_reanchor_confirm_remaining_s, 1.8, 1e-9);
    EXPECT_EQ(h.EvaluateR2(t + 18.5).reason, "reanchor_confirm");
    EXPECT_EQ(h.EvaluateR3(t + 18.5).reason, "reanchor_confirm");

    // 3) 确认宽限窗过后（> t+20.3）仍处于 LOST：允许开启新 R2 窗口，R3 预算已用尽
    FeedStill(h, odom_post, t + 19.6, 10); // 到 t + 20.5
    s = h.Get(t + 20.5, true, 2);
    EXPECT_LT(s.r3_reanchor_confirm_remaining_s, 0.0);
    const R2Decision d2 = h.EvaluateR2(t + 20.5);
    ASSERT_TRUE(d2.ok) << d2.reason;
    EXPECT_EQ(d2.reason, "ok");
    EXPECT_EQ(h.EvaluateR3(t + 20.5).reason, "attempts_exhausted");
}

// ===========================================================================
// 差分验收矩阵（Stream A）：默认关闭 / 仅健康 / 健康+恢复 三模式同轨对照
// ===========================================================================

namespace
{
Config MakeModeCfg(bool health_enable, bool recovery_enable)
{
    Config cfg = MakeCfg();
    cfg.enable = health_enable;
    cfg.recovery_enable = recovery_enable;
    cfg.r1_enable = true;
    cfg.r2_enable = true;
    cfg.r3_enable = true;
    return cfg;
}
} // namespace

// 健康轨迹三模式对照：匀速行走 + 驻停，三模式均须 0 误触发、0 恢复、ICP 节拍不变。
TEST(DifferentialAcceptance, HealthyTrajectoryThreeModes)
{
    const Config cfgs[3] = {
        MakeModeCfg(false, false), // Mode 0: 默认关闭
        MakeModeCfg(true, false),  // Mode 1: 仅健康
        MakeModeCfg(true, true),   // Mode 2: 健康 + 恢复
    };

    for (int mode = 0; mode < 3; ++mode)
    {
        HealthMonitor h;
        h.Configure(cfgs[mode]);
        h.Arm(0.0);

        for (int i = 0; i <= 100; ++i)
        {
            const double t = 0.1 * i;
            const double x = 0.30 * t;
            const Eigen::Matrix4d odom = PoseXY(x, 0.0, 0.0);
            h.OnCmd(0.30, 0.0, t);
            h.OnOdom(x, 0.0, 0.0, x, 0.0, 0.0, t);
            if (i % 4 == 0)
            {
                h.OnAttempt(true, 0.96, 0.02, 0.3, t);
                h.OnAcceptedPose(odom, odom, static_cast<uint64_t>(i / 4 + 1), t);
            }
            if (i % 5 == 0)
                h.Evaluate(t);
            EXPECT_DOUBLE_EQ(h.PeriodHint(2.5), 2.5) << "mode=" << mode << " t=" << t;
        }
        for (int i = 101; i <= 150; ++i)
        {
            const double t = 0.1 * i;
            const Eigen::Matrix4d odom = PoseXY(3.0, 0.0, 0.0);
            h.OnCmd(0.0, 0.0, t);
            h.OnOdom(3.0, 0.0, 0.0, 3.0, 0.0, 0.0, t);
            if (i % 4 == 0)
            {
                h.OnAttempt(true, 0.97, 0.01, 0.1, t);
                h.OnAcceptedPose(odom, odom, static_cast<uint64_t>(i / 4 + 1), t);
            }
            if (i % 5 == 0)
                h.Evaluate(t);
        }

        const Snapshot s = h.Get(15.0, true, 38);
        EXPECT_EQ(s.state, State::OK) << "mode=" << mode;
        EXPECT_TRUE(h.DrainTransitions().empty()) << "mode=" << mode;
        EXPECT_FALSE(h.EvaluateR1(PoseXY(3.0, 0.0, 0.0), 38, 15.0).ok) << "mode=" << mode;
        EXPECT_FALSE(h.EvaluateR2(15.0).ok) << "mode=" << mode;
        EXPECT_FALSE(h.EvaluateR3(15.0).ok) << "mode=" << mode;
        EXPECT_EQ(s.r1_attempts, 0) << "mode=" << mode;
        EXPECT_EQ(s.r2_draws, 0) << "mode=" << mode;
        EXPECT_EQ(s.r3_attempts, 0) << "mode=" << mode;
    }
}

// 故障轨迹三模式对照：连续 ICP 拒收进入 DEGRADED -> LOST。
TEST(DifferentialAcceptance, FaultTrajectoryThreeModes)
{
    const Eigen::Matrix4d odom = PoseXY(2.0, 1.0, 0.0);

    auto run_until_lost = [&](HealthMonitor &h) {
        h.Arm(0.0);
        FeedStill(h, odom, 0.0, 12); // 0.0 .. 1.1 s 静止
        h.OnAcceptedPose(odom, odom, 1, 1.1);
        h.OnAttempt(true, 0.96, 0.01, 0.1, 1.1);
        for (int k = 1; k <= 4; ++k)
        {
            const double t_end = 1.1 + 0.5 * k;
            for (int j = 1; j <= 5; ++j)
            {
                const double t_odom = 1.1 + 0.5 * (k - 1) + 0.1 * j;
                h.OnOdom(2.0, 1.0, 0.0, 2.0, 1.0, 0.0, t_odom);
            }
            h.OnAttempt(false, 0.35, 1.5, 25.0, t_end);
        }
    };

    // Mode 0: Default OFF
    {
        HealthMonitor h;
        h.Configure(MakeModeCfg(false, false));
        run_until_lost(h);
        const Snapshot s = h.Get(3.1, true, 1);
        EXPECT_EQ(s.state, State::OK);
        EXPECT_TRUE(h.DrainTransitions().empty());
        EXPECT_DOUBLE_EQ(h.PeriodHint(2.5), 2.5);
        EXPECT_EQ(h.EvaluateR1(odom, 1, 3.1).reason, "disabled");
        EXPECT_EQ(h.EvaluateR2(3.1).reason, "disabled");
        EXPECT_EQ(h.EvaluateR3(3.1).reason, "disabled");
    }

    // Mode 1: Health-only
    {
        HealthMonitor h;
        h.Configure(MakeModeCfg(true, false));
        run_until_lost(h);
        const Snapshot s = h.Get(3.1, true, 1);
        EXPECT_EQ(s.state, State::LOST);
        const auto tr = h.DrainTransitions();
        ASSERT_EQ(tr.size(), 2u);
        EXPECT_EQ(tr[0].to, State::DEGRADED);
        EXPECT_EQ(tr[1].to, State::LOST);
        EXPECT_FALSE(s.recovering);
        EXPECT_EQ(h.EvaluateR1(odom, 1, 3.1).reason, "recovery_disabled");
        EXPECT_EQ(h.EvaluateR2(3.1).reason, "recovery_disabled");
        EXPECT_EQ(h.EvaluateR3(3.1).reason, "recovery_disabled");
    }

    // Mode 2: Health + Recovery
    {
        HealthMonitor h;
        h.Configure(MakeModeCfg(true, true));
        run_until_lost(h);
        const Snapshot s = h.Get(3.1, true, 1);
        EXPECT_EQ(s.state, State::LOST);
        EXPECT_TRUE(s.recovering);
        EXPECT_TRUE(h.EvaluateR1(odom, 1, 3.1).ok);
        EXPECT_TRUE(h.EvaluateR2(3.1).ok);
    }
}

// 默认关闭路径全入口空转校验（含 Δ4 新增 OnCmd / SetHoldApplied）。
TEST(DifferentialAcceptance, DefaultOffInertAcrossAllDelta4Inputs)
{
    HealthMonitor h;
    h.Configure(MakeModeCfg(false, false));
    h.Arm(0.0);

    for (int i = 0; i < 40; ++i)
    {
        const double t = 0.1 * i;
        h.OnCmd(0.0, 0.0, t);
        h.SetHoldApplied(true, t);
        h.OnOdom(2.0 * t, 0.0, 0.0, 2.0 * t, 0.0, 0.0, t);
        h.OnAttempt(false, 0.10, 5.0, 90.0, t);
        h.Evaluate(t);
    }

    const Snapshot s = h.Get(4.0, true, 1);
    EXPECT_FALSE(s.enabled);
    EXPECT_EQ(s.state, State::OK);
    EXPECT_FALSE(s.still);
    EXPECT_FALSE(s.still_odom);
    EXPECT_FALSE(s.still_cmd);
    EXPECT_FALSE(s.still_hold);
    EXPECT_FALSE(s.hold_applied);
    EXPECT_LT(s.cmd_quiet_s, 0.0);
    EXPECT_EQ(s.reject_streak, 0);
    EXPECT_DOUBLE_EQ(h.PeriodHint(2.5), 2.5);
    EXPECT_TRUE(h.DrainTransitions().empty());
}

// ===========================================================================
// P0/P1：归零复位滑窗清零 + R2 大幅纠偏后的静止窗主动清图
// ===========================================================================

// P0：R3 归零复位后（odom 从 (-326,-53) 回到 (0,0)），OnR3Committed 必须清空
// odom_hist_/has_odom_/pending_clean_reset，不能把坐标系归零误判为 330 m 跳变或高速度。
TEST(CleanResetAndOriginRebase, R3OriginRebaseClearsOdomHistoryNoFakeSpike)
{
    HealthMonitor h;
    Config cfg = R2Cfg();
    cfg.suppress_after_reset_s = 2.0;
    h.Configure(cfg);

    const Eigen::Matrix4d odom_far = PoseXY(-326.47, -53.17, 0.0);
    double t = 0.0;
    PrepareR3Ready(h, t, odom_far);
    ASSERT_TRUE(h.EvaluateR1(odom_far, 1, t).ok);
    ExpireR2Window(h, odom_far, t);
    ASSERT_TRUE(h.EvaluateR3(t + 15.3).ok);
    ASSERT_TRUE(h.BeginR3Attempt(t + 15.3));

    const Eigen::Matrix4d odom_origin = PoseXY(0.0, 0.0, 0.0);
    const Eigen::Matrix4d map_good = PoseXY(0.47, 1.83, 0.0);
    h.OnR3ReanchorCommitted(map_good, odom_origin, 2, t + 15.3);
    h.OnR3Committed(t + 15.3);

    // 紧接着在原点 (0,0) 喂入 15 帧 10 Hz 静止 odom：不得出现 330 m 假跳变或假高速
    FeedStill(h, odom_origin, t + 15.6, 15);
    const Snapshot s = h.Get(t + 17.0, true, 2);
    EXPECT_LT(s.odom_jump_m, 0.01);
    EXPECT_LT(s.odom_phys_peak_m, 0.01);
    EXPECT_LT(s.odom_speed_mps, 0.01);
    EXPECT_TRUE(s.still_odom);
    EXPECT_FALSE(s.pending_clean_reset);
}

// P1 阈值判定：单次 R2 提交纠偏幅度 < 1.0 m 且 < 15° 不触发待清图；
// ≥ 1.0 m 或 ≥ 15°（任一成立）均置 pending_clean_reset=true。
TEST(CleanResetAndOriginRebase, R2CorrectionThresholdSetsPendingFlag)
{
    const Eigen::Matrix4d odom = PoseXY(1.0, 2.0, 0.0);
    const Eigen::Matrix4d map_p = PoseXY(3.0, 0.0, 0.0);

    // 1) 小幅纠偏（0.5 m / 5°）：不置待清图
    {
        HealthMonitor h;
        h.Configure(R2Cfg());
        h.Arm(0.0);
        h.OnR2Committed(map_p, odom, 2, 1.0, 0.5, 5.0);
        EXPECT_FALSE(h.Get(1.0, true, 2).pending_clean_reset);
    }
    // 2) 平移纠偏 ≥ 1.0 m：置待清图
    {
        HealthMonitor h;
        h.Configure(R2Cfg());
        h.Arm(0.0);
        h.OnR2Committed(map_p, odom, 2, 1.0, 1.05, 2.0);
        EXPECT_TRUE(h.Get(1.0, true, 2).pending_clean_reset);
    }
    // 3) 偏航纠偏 ≥ 15°（即使平移很小）：置待清图
    {
        HealthMonitor h;
        h.Configure(R2Cfg());
        h.Arm(0.0);
        h.OnR2Committed(map_p, odom, 2, 1.0, 0.2, -16.0);
        EXPECT_TRUE(h.Get(1.0, true, 2).pending_clean_reset);
    }
}

// P1 准入门控：仅在 OK + 物理静止（still_odom）+ 无活跃指令（!has_cmd || still_cmd）
// + 非抑制窗 + 冷却期满时才放行，不打断行进中的导航。
TEST(CleanResetAndOriginRebase, EvaluateCleanResetGatesAndAdmits)
{
    HealthMonitor h;
    Config cfg = R2Cfg();
    cfg.r2_clean_reset_cooldown_s = 30.0;
    h.Configure(cfg);
    h.Arm(0.0);

    const Eigen::Matrix4d odom = PoseXY(2.0, 0.0, 0.0);
    const Eigen::Matrix4d map_p = PoseXY(4.0, 0.0, 0.0);

    // 无待清图标志：not_pending
    EXPECT_EQ(h.EvaluateCleanReset(1.0).reason, "not_pending");

    // 触发一次大幅 R2 提交（当前状态转为 DEGRADED）
    h.OnR2Committed(map_p, odom, 2, 1.0, 2.1, 0.0);
    EXPECT_EQ(h.EvaluateCleanReset(1.1).reason, "state_not_ok");

    // 连续 3 次高质量接受回到 OK（期间仍在走动，odom 非静止）
    for (int i = 0; i < 15; ++i)
    {
        const double t = 1.2 + 0.1 * i;
        h.OnCmd(0.3, 0.0, t);
        h.OnOdom(2.0 + 0.3 * (t - 1.2), 0.0, 0.0, 4.0 + 0.3 * (t - 1.2), 0.0, 0.0, t);
    }
    h.OnAttempt(true, 0.97, 0.01, 0.1, 2.0);
    h.OnAttempt(true, 0.97, 0.01, 0.1, 2.3);
    h.OnAttempt(true, 0.97, 0.01, 0.1, 2.6);
    ASSERT_EQ(h.Get(2.6, true, 2).state, State::OK);
    EXPECT_EQ(h.EvaluateCleanReset(2.6).reason, "odom_not_still");

    // 机器人停稳（still_odom=true），但 /cmd_vel 仍在发非零指令（still_cmd=false）：拒绝
    for (int i = 0; i < 15; ++i)
    {
        const double t = 2.7 + 0.1 * i;
        h.OnCmd(0.2, 0.0, t);
        h.OnOdom(2.45, 0.0, 0.0, 4.45, 0.0, 0.0, t);
    }
    EXPECT_EQ(h.EvaluateCleanReset(4.1).reason, "cmd_active");

    // /cmd_vel 静默满 static_cmd_hold_s (2.5 s) 且保持静止：放行！
    for (int i = 1; i <= 26; ++i)
    {
        const double t = 4.1 + 0.1 * i;
        h.OnCmd(0.0, 0.0, t);
        h.OnOdom(2.45, 0.0, 0.0, 4.45, 0.0, 0.0, t);
    }
    const R3Decision d = h.EvaluateCleanReset(6.7);
    ASSERT_TRUE(d.ok) << d.reason;
    EXPECT_EQ(d.reason, "ok");
}

// P1 提交行为：清 pending_clean_reset、计数+1、开抑制窗、清 odom_hist_、不扣 R3 预算。
TEST(CleanResetAndOriginRebase, CleanResetCommitUpdatesStateAndPreservesR3Budget)
{
    HealthMonitor h;
    Config cfg = R2Cfg();
    cfg.suppress_after_reset_s = 2.0;
    cfg.r2_clean_reset_cooldown_s = 30.0;
    h.Configure(cfg);
    h.Arm(0.0);

    const Eigen::Matrix4d odom_far = PoseXY(-50.0, 10.0, 0.0);
    const Eigen::Matrix4d map_p = PoseXY(1.0, 2.0, 0.0);
    h.OnR2Committed(map_p, odom_far, 2, 1.0, 3.0, 0.0);
    FeedStill(h, odom_far, 1.1, 15); // 到 2.5
    h.OnAttempt(true, 0.97, 0.01, 0.1, 1.5);
    h.OnAttempt(true, 0.97, 0.01, 0.1, 2.0);
    h.OnAttempt(true, 0.97, 0.01, 0.1, 2.5);
    ASSERT_EQ(h.Get(2.5, true, 2).state, State::OK);
    ASSERT_TRUE(h.EvaluateCleanReset(2.5).ok);

    const Eigen::Matrix4d odom_origin = PoseXY(0.0, 0.0, 0.0);
    h.OnCleanResetCommitted(map_p, odom_origin, 3, 2.5);

    Snapshot s = h.Get(3.0, true, 3);
    EXPECT_FALSE(s.pending_clean_reset);
    EXPECT_EQ(s.clean_reset_count, 1);
    EXPECT_EQ(s.r3_attempts, 0);
    EXPECT_TRUE(s.reset_suppressed);
    EXPECT_NEAR(s.reset_suppress_remaining_s, 1.5, 1e-9);

    // 紧接着在原点 (0,0) 喂入静止 odom：不因 (-50,10)->(0,0) 触发假跳变
    FeedStill(h, odom_origin, 3.0, 15); // 到 4.4
    s = h.Get(4.4, true, 3);
    EXPECT_LT(s.odom_jump_m, 0.01);
    EXPECT_LT(s.odom_phys_peak_m, 0.01);
    EXPECT_TRUE(s.still_odom);

    // 冷却期内即使再次大幅 R2 回 OK，也不得重复清图
    h.OnR2Committed(map_p, odom_origin, 4, 5.0, 2.0, 0.0);
    FeedStill(h, odom_origin, 5.1, 15);
    h.OnAttempt(true, 0.97, 0.01, 0.1, 5.5);
    h.OnAttempt(true, 0.97, 0.01, 0.1, 6.0);
    h.OnAttempt(true, 0.97, 0.01, 0.1, 6.5);
    EXPECT_EQ(h.EvaluateCleanReset(6.5).reason, "cooldown");
}

// P1 失败冷却与开关关闭：失败保留 pending 并走冷却；r2_clean_reset_enable=false 完全禁用。
TEST(CleanResetAndOriginRebase, CleanResetFailureCooldownAndDisableSwitch)
{
    const Eigen::Matrix4d odom = PoseXY(0.0, 0.0, 0.0);
    const Eigen::Matrix4d map_p = PoseXY(1.0, 0.0, 0.0);

    // 1) 失败保留 pending_clean_reset 且进入冷却
    {
        HealthMonitor h;
        Config cfg = R2Cfg();
        cfg.r2_clean_reset_cooldown_s = 30.0;
        h.Configure(cfg);
        h.Arm(0.0);
        h.OnR2Committed(map_p, odom, 2, 1.0, 2.0, 0.0);
        FeedStill(h, odom, 1.1, 15);
        h.OnAttempt(true, 0.97, 0.01, 0.1, 1.5);
        h.OnAttempt(true, 0.97, 0.01, 0.1, 2.0);
        h.OnAttempt(true, 0.97, 0.01, 0.1, 2.5);
        ASSERT_TRUE(h.EvaluateCleanReset(2.5).ok);

        h.OnCleanResetFailed(2.5);
        EXPECT_TRUE(h.Get(2.6, true, 2).pending_clean_reset);
        FeedStill(h, odom, 8.9, 12); // 到 10.0，保证 odom 新鲜
        EXPECT_EQ(h.EvaluateCleanReset(10.0).reason, "cooldown");

        FeedStill(h, odom, 32.0, 12); // 到 33.1 (> 2.5 + 30.0)
        EXPECT_TRUE(h.EvaluateCleanReset(33.1).ok);
    }

    // 2) r2_clean_reset_enable=false 时不置待清图且 EvaluateCleanReset 返回 clean_reset_disabled
    {
        HealthMonitor h;
        Config cfg = R2Cfg();
        cfg.r2_clean_reset_enable = false;
        h.Configure(cfg);
        h.Arm(0.0);
        h.OnR2Committed(map_p, odom, 2, 1.0, 5.0, 45.0);
        EXPECT_FALSE(h.Get(1.0, true, 2).pending_clean_reset);
        EXPECT_EQ(h.EvaluateCleanReset(1.0).reason, "clean_reset_disabled");
    }
}
