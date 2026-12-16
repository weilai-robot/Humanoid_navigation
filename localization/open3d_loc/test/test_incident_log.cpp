// 定位事件留证单测（纯 C++，不依赖 ROS/ICP）
// 覆盖：JSON 转义、必填字段、poses null/矩阵、.tmp+rename、按天目录、
//       文件名格式、seq 递增、递归 mkdir、关闭时零写入。
#include <gtest/gtest.h>

#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

#include <open3d_loc/incident_log.hpp>

using namespace loc_incident;

namespace
{

std::string MakeTempDir()
{
    char tmpl[] = "/tmp/loc_incident_test_XXXXXX";
    char *p = ::mkdtemp(tmpl);
    if (!p)
        return std::string();
    return std::string(p);
}

void RemoveTree(const std::string &path)
{
    std::string cmd = "rm -rf '" + path + "'";
    if (std::system(cmd.c_str()) != 0)
    {
        // 单测清理失败不致命，交给 /tmp 生命周期
    }
}

bool IsDir(const std::string &path)
{
    struct stat st;
    return ::stat(path.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

std::vector<std::string> ListDir(const std::string &path)
{
    std::vector<std::string> out;
    DIR *d = ::opendir(path.c_str());
    if (!d)
        return out;
    while (struct dirent *e = ::readdir(d))
    {
        const std::string name = e->d_name;
        if (name == "." || name == "..")
            continue;
        out.push_back(name);
    }
    ::closedir(d);
    std::sort(out.begin(), out.end());
    return out;
}

std::string ReadFile(const std::string &path)
{
    std::ifstream in(path, std::ios::binary);
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

/// 递归列出 path 下所有 .json（相对路径）
std::vector<std::string> ListJsonFilesRecursive(const std::string &root)
{
    std::vector<std::string> out;
    for (const auto &day : ListDir(root))
    {
        const std::string day_path = root + "/" + day;
        if (!IsDir(day_path))
            continue;
        for (const auto &f : ListDir(day_path))
        {
            if (f.size() > 5 && f.substr(f.size() - 5) == ".json")
                out.push_back(day + "/" + f);
        }
    }
    return out;
}

Event MakeEvent()
{
    return Event("DEGRADED_ENTER", "DEGRADED", "reject_streak", 123.456);
}

} // namespace

TEST(LocIncident, EscapesJsonSpecialChars)
{
    EXPECT_EQ(Event::Escape("a\"b\\c"), "a\\\"b\\\\c");
    EXPECT_EQ(Event::Escape("l1\nl2\tend"), "l1\\nl2\\tend");
    EXPECT_EQ(Event::Escape("\x01"), "\\u0001");
    // UTF-8 中文原样保留
    EXPECT_EQ(Event::Escape("中文"), "中文");
    EXPECT_EQ(Event::Quote("x"), "\"x\"");
}

TEST(LocIncident, ResolveDirDefaultsAndTrims)
{
    const char *home = std::getenv("HOME");
    ASSERT_NE(home, nullptr);
    EXPECT_EQ(Writer::ResolveDir(""), std::string(home) + "/.ros/loc_incidents");
    EXPECT_EQ(Writer::ResolveDir("/a/b///"), "/a/b");
    EXPECT_EQ(Writer::ResolveDir("/"), "/");
    EXPECT_EQ(Writer::ResolveDir("/x"), "/x");
}

TEST(LocIncident, DisabledWriterWritesNothing)
{
    const std::string root = MakeTempDir();
    ASSERT_FALSE(root.empty());

    Writer w;
    w.Configure(root, false);
    EXPECT_FALSE(w.enabled());
    std::string err;
    EXPECT_TRUE(w.Write(MakeEvent(), &err));
    EXPECT_TRUE(err.empty());
    EXPECT_TRUE(ListDir(root).empty());

    RemoveTree(root);
}

TEST(LocIncident, WritesCompleteEventAtomically)
{
    const std::string root = MakeTempDir();
    ASSERT_FALSE(root.empty());

    Writer w;
    w.Configure(root, true);
    ASSERT_TRUE(w.enabled());

    Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
    m(0, 3) = 1.5;
    Poses poses;
    poses.map_T_odom_valid = true;
    poses.map_T_odom = m;

    const std::string reason = "r\"e\\ason\nline";
    Event ev("LOST_ENTER", "LOST", reason, 77.25);
    ev.Num("missing", 0.6, 3).Num("nan", std::nan("")).Int("n", 42)
        .Bool("still", true).Str("stage", "R2_local").LegId("leg-7")
        .SetPoses(poses);

    std::string err;
    ASSERT_TRUE(w.Write(ev, &err)) << err;

    const auto files = ListJsonFilesRecursive(root);
    ASSERT_EQ(files.size(), 1u);
    const std::string &rel = files.front();
    EXPECT_TRUE(std::regex_match(rel,
        std::regex("^[0-9]{8}/[0-9]+_[0-9]{6}_LOST_ENTER\\.json$"))) << rel;

    const std::string full = root + "/" + rel;
    const std::string body = ReadFile(full);
    ASSERT_FALSE(body.empty());

    // 任何残留 .tmp 都是原子性失败
    for (const auto &name : ListDir(root + "/" + rel.substr(0, 8)))
    {
        const bool is_tmp =
            name.size() > 4 && name.substr(name.size() - 4) == ".tmp";
        EXPECT_FALSE(is_tmp) << name;
    }

    // 只允许末尾一个换行；串内换行必须已转义
    EXPECT_EQ(std::count(body.begin(), body.end(), '\n'), 1);
    EXPECT_EQ(body.back(), '\n');

    // 必填字段
    EXPECT_NE(body.find("\"schema\":1"), std::string::npos);
    EXPECT_NE(body.find("\"task\":\"loc-robustness-20261210\""), std::string::npos);
    EXPECT_NE(body.find("\"t_wall\":"), std::string::npos);
    EXPECT_NE(body.find("\"t_wall_iso\":\""), std::string::npos);
    EXPECT_NE(body.find("\"t_ros\":77.250000"), std::string::npos);
    EXPECT_NE(body.find("\"leg_id\":\"leg-7\""), std::string::npos);
    EXPECT_NE(body.find("\"event\":\"LOST_ENTER\""), std::string::npos);
    EXPECT_NE(body.find("\"state\":\"LOST\""), std::string::npos);
    EXPECT_NE(body.find("\"reason\":\"r\\\"e\\\\ason\\nline\""), std::string::npos);

    // metrics：数字精度、非有限值 null、整数/布尔/字符串
    EXPECT_NE(body.find("\"missing\":0.600"), std::string::npos);
    EXPECT_NE(body.find("\"nan\":null"), std::string::npos);
    EXPECT_NE(body.find("\"n\":42"), std::string::npos);
    EXPECT_NE(body.find("\"still\":true"), std::string::npos);
    EXPECT_NE(body.find("\"stage\":\"R2_local\""), std::string::npos);

    // poses：已知矩阵写入、未知矩阵 null
    EXPECT_NE(body.find("\"map_T_odom\":[[1.000000000,0.000000000,0.000000000,"
                        "1.500000000]"), std::string::npos);
    EXPECT_NE(body.find("\"map_T_base\":null"), std::string::npos);
    EXPECT_NE(body.find("\"odom_T_base\":null"), std::string::npos);

    RemoveTree(root);
}

TEST(LocIncident, SeqIncrementsAndNoOverwrite)
{
    const std::string root = MakeTempDir();
    ASSERT_FALSE(root.empty());

    Writer w;
    w.Configure(root, true);
    std::string err;
    ASSERT_TRUE(w.Write(MakeEvent(), &err)) << err;
    ASSERT_TRUE(w.Write(MakeEvent(), &err)) << err;

    const auto files = ListJsonFilesRecursive(root);
    ASSERT_EQ(files.size(), 2u);
    EXPECT_NE(files[0], files[1]);
    for (const auto &rel : files)
        EXPECT_TRUE(std::regex_match(rel,
            std::regex("^[0-9]{8}/[0-9]+_[0-9]{6}_DEGRADED_ENTER\\.json$"))) << rel;

    RemoveTree(root);
}

TEST(LocIncident, MakesNestedDirs)
{
    const std::string root = MakeTempDir();
    ASSERT_FALSE(root.empty());

    Writer w;
    w.Configure(root + "/a/b/c", true);
    std::string err;
    ASSERT_TRUE(w.Write(MakeEvent(), &err)) << err;
    EXPECT_TRUE(IsDir(root + "/a/b/c"));
    EXPECT_EQ(ListJsonFilesRecursive(root + "/a/b/c").size(), 1u);

    RemoveTree(root);
}

TEST(LocIncident, ErrorUnwritableDir)
{
    Writer w;
    w.Configure("/proc/definitely/not/writable", true);
    std::string err;
    EXPECT_FALSE(w.Write(MakeEvent(), &err));
    EXPECT_FALSE(err.empty());
}