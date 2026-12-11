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