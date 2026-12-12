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