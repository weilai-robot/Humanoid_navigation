#include <rclcpp/rclcpp.hpp>
#include <rclcpp/wait_for_message.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <fast_lio/srv/reset_pose.hpp>

#include <tf2_eigen/tf2_eigen.hpp>
#include <queue>
#include <deque>
#include <mutex>
#include <string>
#include <vector>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
// #include <pcl/common/transforms.h>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <open3d/Open3D.h>

#include "open3d_registration/open3d_registration.h"
#include "open3d_conversions/open3d_conversions.h"

#define PI 3.1415926

// 定位健康监测（L2）：状态机 + 检测信号，实现在 include/open3d_loc/loc_health.hpp
// 默认关闭：loc_health_enable=false 时不建 publisher/timer、不订阅 /cmd_vel、
// 不改变 ICP 周期与任何现有输出，只在回调里走几个常量 false 分支。
// 开启时订阅 /cmd_vel（Δ4 静止证据：持续零指令与 odom 静止取 OR）。
#include "open3d_loc/loc_health.hpp"

// 定位事件留证（P3）：状态迁移 / 恢复 / 操作员重定位 / odom 跳变，逐条 JSON
// 落盘（默认目录 $HOME/.ros/loc_incidents，按天分目录，.tmp+rename 原子可见）。
// 仅在 loc_health_enable=true 时启用；关闭时 WriteIncident 直接返回。
#include "open3d_loc/incident_log.hpp"

class KalmanFilter
{
public:
    KalmanFilter() : processVar_(0.0), estimatedMeasVar_(0.0),
                     posteriEstimate_(0.0), posteriErrorEstimate_(1.0)
    {
    }

    void KalmanFilterInit(double processVar, double estimatedMeasVar, double posteriEstimate = 0.0, double posteriErrorEstimate = 1.0)
    {
        processVar_ = processVar;
        estimatedMeasVar_ = estimatedMeasVar;
        posteriEstimate_ = posteriEstimate;
        posteriErrorEstimate_ = posteriErrorEstimate;
    }
    void inputLatestNoisyMeasurement(double measurement)
    {
        double prioriEstimate = posteriEstimate_;
        double prioriErrorEstimate = posteriErrorEstimate_ + processVar_;

        double denominator = prioriErrorEstimate + estimatedMeasVar_;

        // 防止除零导致 NaN
        if (std::abs(denominator) < 1e-10)
        {
            // 如果分母接近零，直接使用测量值
            posteriEstimate_ = measurement;
            posteriErrorEstimate_ = 1.0;
            return;
        }

        double blendingFactor = prioriErrorEstimate / denominator;
        posteriEstimate_ = prioriEstimate + blendingFactor * (measurement - prioriEstimate);
        posteriErrorEstimate_ = (1 - blendingFactor) * prioriErrorEstimate;
    }

    double getLatestEstimatedMeasurement()
    {
        return posteriEstimate_;
    }

private:
    double processVar_;
    double estimatedMeasVar_;
    double posteriEstimate_;
    double posteriErrorEstimate_;
};

class GloabalLocalization : public rclcpp::Node
{
private:
    /* data */
public:
    GloabalLocalization();
    ~GloabalLocalization();

    /// @brief 初始化定位
    void LocalizationInitialize();

    /// @brief 订阅fast_lio里程计信息
    void CallbackBaselink2Odom(const nav_msgs::msg::Odometry::SharedPtr baselink2odom);
    /// @brief 订阅 FastLIO `/cloud_registered`（camera_init / odom 系，非 baselink）
    void CallbackScan(const sensor_msgs::msg::PointCloud2::SharedPtr scan_in_baselink);

    /// @brief 订阅 /cmd_vel：仅作 Δ4 静止证据（持续零指令），不改变控制流
    void CallbackCmdVel(const geometry_msgs::msg::Twist::SharedPtr cmd);

    /// @brief 订阅 /loc_stop_applied：桥侧锁零回执（第三条独立静止证据）
    void CallbackLocStopApplied(const std_msgs::msg::Bool::SharedPtr msg);

    /// @brief 订阅在初始位姿
    void CallbackInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr initialpose);

    void StartLoc();

    void Localization();

    /// @brief 2 Hz 健康状态输出 + 迁移事件日志（仅 loc_health_enable=true 时创建）
    void PublishLocStatus();

    /// @brief 恢复梯子调度（plan 附录 B.2）：R1 → R3 → R2（各级自带准入）
    ///        （仅在定位线程调用；R2 会阻塞数秒，R3 最多等一个服务超时）
    void MaybeRunRecovery(double now);

    /// @brief R1：静止窗内回 last_good 位姿（仅在定位线程调用）
    /// @return true = 已提交（本拍不再评估后续梯级）
    bool TryRecoveryR1(double now);

    /// @brief R3：经 /fastlio/reset_pose 归零复位 FAST-LIO（pos/rot/vel/ba/bg/ikd-Tree）
    ///        并同步时间戳闸门 + 原子重锚 map->odom（零旧包错配、零甩飞）
    /// @return true = 已发起一次 R3（成功或失败，本拍不再评估 R2）
    bool TryRecoveryR3(double now);

    /// @brief P1：R2 大幅纠偏回到 OK 且物理停稳后，执行一次 0.2 s 归零清图（打断重影正反馈）
    /// @return true = 已发起一次主动清图
    bool TryCleanResetAfterR2(double now);

    /// @brief 清空 /cloud_registered 滑动累积队列（防止归零复位后混入复位前旧坐标系点云）
    void ClearScanBuffer();

    /// @brief R2：LOST 重定位窗口（粗 FPFH -> 粗 ICP 复核 -> 精 ICP 确认）
    ///        整窗背靠背重抽、主线 ICP 让位；窗口到点即止
    void TryRecoveryR2(double now);

    /// @brief R2 窗口内一次抽取（首抽贴 odom 局部裁图，之后整图）
    /// @return true = 已提交（进入确认窗）；false = 本次被拒，窗口内继续
    bool RunR2Draw(bool global, double now, int draw_index);

    /// @brief R2 取图：以 T_map_base 为心裁 OBB（radius*2 见方、10 m 高）
    /// @param raw_points 返回裁剪前点数（用于局部->全局降级判据）
    std::shared_ptr<open3d::geometry::PointCloud> CropMapAround(
        const std::shared_ptr<open3d::geometry::PointCloud> &map,
        const Eigen::Matrix4d &T_map_base, double radius_m, int &raw_points);

    /// @brief R2 源点云：扫描按 odom 位姿裁 20x20x10 -> 精体素 -> 限点
    std::shared_ptr<open3d::geometry::PointCloud> MakeR2Source(
        const std::shared_ptr<open3d::geometry::PointCloud> &scan,
        const Eigen::Matrix4d &odom_T_base);

    /// @brief R2 位姿合理性：map->base 绝对直立（≤30°）、候选旋转本身不翻（≤60°）、
    ///        平移在整图 AABB + margin 内
    bool R2PoseSane(const Eigen::Matrix4d &map_T_base,
                    const Eigen::Matrix4d &candidate_map_T_odom,
                    std::string &why) const;

    /// @brief 恢复提交契约（plan §5.7）：版本校验 -> 写 odom2map[两个] -> 版本+1
    ///        -> 重设 KF -> 强制下一轮重裁子图 -> 健康侧登记
    /// @param is_r2 true = R2 提交（进确认窗、LOST->DEGRADED），false = R1
    /// @param is_r3 true = R3 重锚提交（刷新 last_good、开主 ICP 确认宽限，不扣 R1 预算）
    /// @return false = 版本已被别的写入者改变，本次放弃
    /// 提交时刻的钟在函数内重取：R2 是阻塞数秒的调用，调用方手里的 now 可能
    /// 比真实提交时刻早 3 s 以上（F2：degraded_since_ 回退 -> lost_hold 提前满）。
    bool CommitRecoveryPose(const Eigen::Matrix4d &map_T_odom_new,
                            const Eigen::Matrix4d &odom_T_base,
                            const std::string &reason,
                            uint64_t expected_version,
                            bool is_r2 = false,
                            bool is_r3 = false,
                            bool is_clean_reset = false,
                            double r2_corr_m = 0.0,
                            double r2_corr_deg = 0.0,
                            double reset_barrier_stamp = -1e9);

    /// @brief 调试注错（仅 loc_debug_enable=true 时订阅）：向 odom2map 平移/偏航叠加偏移
    ///        消息 = [dx, dy, dyaw_deg]；不动 pose_version（R1 版本校验才能通过）
    void CallbackDebugCorruptPose(const std_msgs::msg::Float64MultiArray::SharedPtr msg);

    /// @brief 事件留证：当前位姿快照（与 ICP 接受 / 恢复提交同一把锁）
    ///        loc_initialized_=false 时三个矩阵全部写 null，不伪造单位阵
    loc_incident::Poses IncidentPoses();

    /// @brief 事件留证：按当前健康快照构造 Event（state 取此刻状态）
    loc_incident::Event MakeIncident(const std::string &event,
                                     const std::string &reason, double t_ros);
    /// @brief 事件留证：显式指定事件状态（迁移事件用 tr.to，避免与「此刻状态」混淆）
    loc_incident::Event MakeIncident(const std::string &event, loc_health::State state,
                                     const std::string &reason, double t_ros);

    /// @brief 事件留证：补 poses 并落盘；未启用时零写入，IO 失败只节流告警
    void WriteIncident(loc_incident::Event ev);

    /// @brief 欧拉角转mat3x3（度；R = Rx(roll)*Ry(pitch)*Rz(yaw)）
    /// @param euler
    /// @return
    Eigen::Matrix3d Euler2Matrix3d(const Eigen::Vector3d euler);

    /// @brief mat3x3 转欧拉角（度；与 Euler2Matrix3d 互逆）
    /// @param rotation
    /// @return [roll, pitch, yaw] degrees
    Eigen::Vector3d Matrix3dToEulerDeg(const Eigen::Matrix3d &rotation);

    /// @brief 获取tf关系到矩阵
    /// @param frame_id
    /// @param child_frame_id
    /// @param matrix
    /// @return
    bool GetTfTransformToMatrix(
        std::string frame_id, std::string child_frame_id, Eigen::Matrix4d &matrix);

    /// @brief compute 3d distance between two points
    /// @param a
    /// @param b
    /// @return 距离值
    double ComputeMotionDis(const Eigen::Vector3d &a, const Eigen::Vector3d &b);

private:
    /// @brief 订阅baselink2odom,即fast_lio的里程计信息
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_baselink2odom_;

    /// @brief 订阅当前帧点云
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_scan_cur_;

    /// @brief 订阅初始位姿
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_initialpose_;

    /// @brief baselink到odom的pose表达
    nav_msgs::msg::Odometry pose_baselink2odom_;

    /// @brief bselink到odom的变换矩阵表达
    Eigen::Matrix4d mat_baselink2odom_;
    /// @brief odom到map的矩阵
    Eigen::Matrix4d mat_odom2map_;
    Eigen::Matrix4d mat_odom2map_kalman_;
    /// @brief baselink到map = mat_odom2map * mat_baselink2odom
    Eigen::Matrix4d mat_baselink2map_;
    /// @brief initialpose初始位姿
    Eigen::Matrix4d mat_initialpose_;

    std::mutex lock_mat_odom2map_;

    /// @brief baselink和运动中心
    Eigen::Matrix4d mat_baselink2motionlink_;

    /// @brief imulink到baselink
    Eigen::Matrix4d mat_imulink2baselink_;

    /// @brief 初始位姿, x, y, z, roll, pitch, yaw (单位:度degrees)
    std::vector<double> initialpose_;

    /// @brief 原始地图点云
    std::shared_ptr<open3d::geometry::PointCloud> pcd_map_ori_;
    std::shared_ptr<open3d::geometry::PointCloud> pcd_map_coarse_;
    std::shared_ptr<open3d::geometry::PointCloud> pcd_map_fine_;
    std::shared_ptr<open3d::geometry::PointCloud> pcd_map_cur_;
    std::shared_ptr<open3d::geometry::PointCloud> pcd_scan_cur_;

    std::queue<open3d::geometry::PointCloud> que_pcd_scan_;
    int queue_maxsize_;
    double voxelsize_coarse_;
    double voxelsize_fine_;

    /// @brief 定位配准fitness(overlap)阈值
    double threshold_fitness_;
    /// @brief 配准fitness(overlap)阈值
    double threshold_fitness_init_;
    /// @brief 初始化锁定前允许的最大 |roll|（相对 initialpose，单位:度）
    double max_init_roll_deg_ = 30.0;
    /// @brief 初始化锁定前允许的最大 |pitch|（相对 initialpose，单位:度）
    double max_init_pitch_deg_ = 30.0;
    /// @brief 初始化丢弃达到该次数后打 ERROR（仍继续重试）
    int max_init_retries_ = 20;

    std::thread thread_loc_;
    std::mutex lock_scan_;
    std::mutex lock_exit_;
    bool flag_exit_;

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_baselink2map_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_baselink2map_kalman_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_motionlink2map_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom2map_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom2map_kalman_;
    rclcpp::Time timestamp_odom_;
    std::mutex lock_timestamp_;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_map_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_scan_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_scan2map_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_submap_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_localization_3d_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_localization_3d_confidence_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_localization_3d_delay_ms_;

    geometry_msgs::msg::PoseStamped localization_3d_;
    std_msgs::msg::Float32 localization_3d_confidence_;
    std_msgs::msg::Float32 localization_3d_delay_ms_;

    std::shared_ptr<tf2_ros::TransformBroadcaster> br_odom2map_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;

    bool save_scan_;

    /// @brief 定位频率(定位间隔时间，多少秒1次)
    double loc_frequence_;

    /// @brief source点云最大点数量
    int maxpoints_source_ = 50000;
    /// @brief target点云最大点数量
    int maxpoints_target_ = 200000;

    /// @brief 初始化成功标志
    bool loc_initialized_ = false;

    /// @brief 定位健康监测（默认关闭；开启时不改变 ICP 与发布语义）
    loc_health::HealthMonitor health_;
    bool loc_health_enable_ = false;
    /// @brief 恢复梯子 master（默认关闭；即使 loc_health_enable=true 也不恢复）
    bool loc_recovery_enable_ = false;
    /// @brief R2 配准级阈值（0 输入时在参数解析处替换为启动/常规 ICP 同源阈值）
    double loc_recovery_r2_fpfh_fitness_ = 0.0;
    double loc_recovery_r2_icp_fitness_ = 0.0;
    /// @brief R2 裁图半径：粗图（局部候选）与精图（确认级）
    double loc_recovery_r2_target_radius_m_ = 30.0;
    double loc_recovery_r2_fine_radius_m_ = 12.0;
    /// @brief R2 候选位姿允许逸出整图 AABB 的余量
    double loc_recovery_r2_map_margin_m_ = 1.0;
    /// @brief R2 重定位窗口时长（单次 LOST 回合；窗口内背靠背重抽）
    double loc_recovery_r2_window_s_ = 15.0;
    /// @brief R2 提交后确认窗（等一次主 ICP 接受；仅用于日志）
    double loc_recovery_r2_confirm_s_ = 6.0;
    /// @brief R3：FAST-LIO 清图复位服务客户端（恢复开启且 R3 开启时创建）
    rclcpp::Client<fast_lio::srv::ResetPose>::SharedPtr cli_fastlio_reset_pose_;
    /// @brief R3 单次服务等待上限（ICP 各段不抢占；只等这一个异步 future）
    double loc_recovery_r3_timeout_s_ = 5.0;
    /// @brief R3 重锚：复位成功后把 map 位姿拉回 last_good（只改 map->odom，不动 LIO 内部）
    bool loc_recovery_r3_reanchor_enable_ = true;
    /// @brief 重锚后主 ICP 确认宽限（此窗内 R2/R3 让位，避免把正确重锚判成失败）
    double loc_recovery_r3_reanchor_confirm_s_ = 5.0;
    /// @brief 桥侧锁零（/loc_stop）：LOST 持续后关执行层速度门，nav2 仍可发速度
    bool loc_stop_enable_ = true;
    /// @brief LOST 持续多久才发锁零（先让 nav2/门控自己响应，避免抢拍）
    double loc_stop_after_s_ = 3.0;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_loc_stop_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_loc_stop_applied_;
    /// @brief 已发布的锁零状态（-1 未知）：只在变化沿写日志
    int loc_stop_published_ = -1;
    /// @brief 调试注错（默认关闭；仅默认关闭语义下不建订阅）
    bool loc_debug_enable_ = false;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_loc_debug_corrupt_;
    /// @brief Δ4 静止证据：/cmd_vel 订阅（仅 loc_health_enable 且 static_cmd_enable 时创建）
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_vel_;
    std::string loc_health_cmd_topic_ = "/cmd_vel";
    std::string loc_stop_applied_topic_ = "/loc_stop_applied";
    double loc_status_period_s_ = 0.5;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_loc_status_;
    rclcpp::TimerBase::SharedPtr timer_loc_status_;
    /// @brief 位姿版本号：每次接受 ICP / 操作员重定位 +1（供事件取证对账）
    std::atomic<uint64_t> pose_version_{0};
    /// @brief 归零复位时间戳闸门：复位成功后丢弃 stamp <= 该值的在途旧 /Odometry 与 /cloud_registered
    std::atomic<double> reset_min_stamp_{-1e9};

    /// @brief 事件留证写入器（loc_health_enable=true 时启用；关闭时零写入）
    loc_incident::Writer incident_;
    std::string loc_incident_dir_;
    /// @brief 单帧 odom 跳变阈值（与健康机 single_frame_jump_m 同源，用于 JUMP_SUSPECT）
    double single_frame_jump_m_ = 0.30;
    double last_jump_incident_t_ = -1e9;
    double last_deferred_incident_t_ = -1e9;
    double last_incident_write_warn_t_ = -1e9;

    /// @brief 当前定位overlap，confidence
    double loc_fitness_;

    /// @brief 定位置信度阈值
    double confidence_loc_th_;

    /// 卡尔曼滤波器
    KalmanFilter kf_baselink_x_;
    KalmanFilter kf_baselink_y_;
    KalmanFilter kf_baselink_z_;
    KalmanFilter kalman_filter_odom2map_;

    // 0:kf_processVar 1:kf_estimatedMeasVar
    std::vector<double> kf_param_x_;
    std::vector<double> kf_param_y_;
    std::vector<double> kf_param_z_;

    /// @brief 对odom2map进行kalman滤波
    bool filter_odom2map_ = false;
    double kalman_processVar2_ = 0.0;
    double kalman_estimatedMeasVar2_ = 0.0;

    /// 1202
    /// @brief 上次更新定位时的定位值
    Eigen::Vector3d last_loc_;
    // Eigen::Vector3d cur_loc_;
    /// @brief 更新地图子图的距离,超过则更新地图子图
    double dis_updatemap_;

    tf2_ros::Buffer tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

GloabalLocalization::GloabalLocalization() : Node("global_loc_node"),
                                             tf_buffer_(this->get_clock()),
                                             tf_listener_(std::make_shared<tf2_ros::TransformListener>(tf_buffer_))
{
    flag_exit_ = false;
    loc_initialized_ = false;
    mat_baselink2odom_ = Eigen::Matrix4d::Identity();
    mat_odom2map_ = Eigen::Matrix4d::Identity();
    mat_initialpose_ = Eigen::Matrix4d::Identity();
    last_loc_ = Eigen::Vector3d(0, 0, -5000);

    pcd_map_ori_.reset(new open3d::geometry::PointCloud);
    pcd_map_coarse_.reset(new open3d::geometry::PointCloud);
    pcd_map_cur_.reset(new open3d::geometry::PointCloud);
    pcd_scan_cur_.reset(new open3d::geometry::PointCloud);
    pcd_map_fine_.reset(new open3d::geometry::PointCloud);
    queue_maxsize_ = 5;

    pub_baselink2map_ = this->create_publisher<nav_msgs::msg::Odometry>("/baselink2map", 100000);
    pub_baselink2map_kalman_ = this->create_publisher<nav_msgs::msg::Odometry>("/baselink2map_kalman", 100000);
    pub_motionlink2map_ = this->create_publisher<nav_msgs::msg::Odometry>("/motionlink2map", 100000);
    pub_odom2map_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom2map", 100000);
    pub_odom2map_kalman_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom2map_kalman", 100000);

    // pub_map_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/map", 1);
    // TRANSIENT_LOCAL：等效于 ROS1 的 latch，让后来的订阅者（如RViz）也能收到全局地图
    auto qos_map = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    pub_map_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/map_3d", qos_map);

    pub_submap_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/submap", 1);
    pub_scan2map_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/scan2map", 1);
    pub_scan_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/scan_3d", 1);
    pub_localization_3d_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/localization_3d", 1);
    pub_localization_3d_confidence_ = this->create_publisher<std_msgs::msg::Float32>("/localization_3d_confidence", 1);
    pub_localization_3d_delay_ms_ = this->create_publisher<std_msgs::msg::Float32>("/localization_3d_delay_ms", 1);

    loc_frequence_ = 2.0; //
    loc_fitness_ = 0.0;
    // 注册回调函数
    sub_baselink2odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/Odometry", 50, std::bind(&GloabalLocalization::CallbackBaselink2Odom, this, std::placeholders::_1));
    sub_scan_cur_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/cloud_registered", 50, std::bind(&GloabalLocalization::CallbackScan, this, std::placeholders::_1));
    sub_initialpose_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", 50, std::bind(&GloabalLocalization::CallbackInitialPose, this, std::placeholders::_1));

    pose_baselink2odom_ = nav_msgs::msg::Odometry();
    pose_baselink2odom_.header.frame_id = "camera_init";
    pose_baselink2odom_.child_frame_id = "base_link";
    // geometry_msgs的Quaternion会被初始化为0,0,0,0,而不是正确的0,0,0,1
    pose_baselink2odom_.pose.pose.orientation.w = 1;
    RCLCPP_INFO(this->get_logger(), "pose baselink2odom:\nx: %f, y: %f, z: %f, qx: %f, \
                            qy: %f, qz: %f, qw: %f",
                pose_baselink2odom_.pose.pose.position.x,
                pose_baselink2odom_.pose.pose.position.y,
                pose_baselink2odom_.pose.pose.position.z,
                pose_baselink2odom_.pose.pose.orientation.x,
                pose_baselink2odom_.pose.pose.orientation.y,
                pose_baselink2odom_.pose.pose.orientation.z,
                pose_baselink2odom_.pose.pose.orientation.w);

    // 队列最大数量
    this->declare_parameter<int>("pcd_queue_maxsize", 5);
    this->declare_parameter<bool>("save_scan", false);
    /// 最大点数量限制
    this->declare_parameter<int>("maxpoints_source", 50000);
    this->declare_parameter<int>("maxpoints_target", 200000);

    // 定位间隔时间
    this->declare_parameter<double>("loc_frequence", 2.0);

    /// 定位阈值
    this->declare_parameter<double>("confidence_loc_th", 0.6);

    /// 卡尔曼参数
    this->declare_parameter<std::vector<double>>("kf_baselink2map/x", std::vector<double>(2));
    this->declare_parameter<std::vector<double>>("kf_baselink2map/y", std::vector<double>(2));
    this->declare_parameter<std::vector<double>>("kf_baselink2map/z", std::vector<double>(2));

    this->declare_parameter<bool>("filter_odom2map", false);
    this->declare_parameter<double>("kalman_processVar2", 0.02);
    this->declare_parameter<double>("kalman_estimatedMeasVar2", 0.04);
    // voxelsize
    this->declare_parameter<double>("voxelsize_coarse", 0.2);
    this->declare_parameter<double>("voxelsize_fine", 0.05);
    this->declare_parameter<double>("threshold_fitness_init", 0.9);
    this->declare_parameter<double>("threshold_fitness", 0.9);
    // 正立先验：挡掉 FPFH 偶发 roll≈180° 高分假峰（地面↔天花板）
    this->declare_parameter<double>("max_init_roll_deg", 30.0);
    this->declare_parameter<double>("max_init_pitch_deg", 30.0);
    // 初始化丢弃达到上限后打 ERROR（仍继续重试）
    this->declare_parameter<int>("max_init_retries", 20);
    this->declare_parameter<std::vector<double>>("initialpose", std::vector<double>());
    this->declare_parameter<double>("dis_updatemap", 1);

    this->get_parameter("pcd_queue_maxsize", queue_maxsize_);
    this->get_parameter("save_scan", save_scan_);
    this->get_parameter("maxpoints_source", maxpoints_source_);
    this->get_parameter("maxpoints_target", maxpoints_target_);
    this->get_parameter("loc_frequence", loc_frequence_);
    this->get_parameter("confidence_loc_th", confidence_loc_th_);
    this->get_parameter("kf_baselink2map/x", kf_param_x_);
    this->get_parameter("kf_baselink2map/y", kf_param_y_);
    this->get_parameter("kf_baselink2map/z", kf_param_z_);
    this->get_parameter("filter_odom2map", filter_odom2map_);
    this->get_parameter("kalman_processVar2", kalman_processVar2_);
    this->get_parameter("kalman_estimatedMeasVar2", kalman_estimatedMeasVar2_);

    RCLCPP_INFO(this->get_logger(), "Kalman filter parameters:");
    RCLCPP_INFO(this->get_logger(), "  kf_x: [%.6f, %.6f], size: %zu",
                kf_param_x_.size() >= 1 ? kf_param_x_[0] : 0.0,
                kf_param_x_.size() >= 2 ? kf_param_x_[1] : 0.0,
                kf_param_x_.size());
    RCLCPP_INFO(this->get_logger(), "  kf_y: [%.6f, %.6f], size: %zu",
                kf_param_y_.size() >= 1 ? kf_param_y_[0] : 0.0,
                kf_param_y_.size() >= 2 ? kf_param_y_[1] : 0.0,
                kf_param_y_.size());
    RCLCPP_INFO(this->get_logger(), "  kf_z: [%.6f, %.6f], size: %zu",
                kf_param_z_.size() >= 1 ? kf_param_z_[0] : 0.0,
                kf_param_z_.size() >= 2 ? kf_param_z_[1] : 0.0,
                kf_param_z_.size());
    RCLCPP_INFO(this->get_logger(), "  filter_odom2map: %s", filter_odom2map_ ? "true" : "false");
    this->get_parameter("voxelsize_coarse", voxelsize_coarse_);
    this->get_parameter("voxelsize_fine", voxelsize_fine_);
    this->get_parameter("threshold_fitness_init", threshold_fitness_init_);
    this->get_parameter("threshold_fitness", threshold_fitness_);
    this->get_parameter("max_init_roll_deg", max_init_roll_deg_);
    this->get_parameter("max_init_pitch_deg", max_init_pitch_deg_);
    this->get_parameter("max_init_retries", max_init_retries_);
    this->get_parameter("initialpose", initialpose_);
    this->get_parameter("dis_updatemap", dis_updatemap_);
    if (max_init_retries_ < 1)
    {
        max_init_retries_ = 1;
    }

    // ---- 定位健康监测（默认关闭）----
    loc_health::Config health_cfg;
    this->declare_parameter<bool>("loc_health_enable", false);
    this->declare_parameter<double>("loc_status_period_s", 0.5);
    this->declare_parameter<int>("loc_degraded_reject_streak", 2);
    this->declare_parameter<int>("loc_lost_reject_streak", 4);
    this->declare_parameter<double>("loc_health_window_s", 20.0);
    this->declare_parameter<int>("loc_health_window_min_attempts", 6);
    this->declare_parameter<double>("loc_degraded_accept_rate", 0.5);
    this->declare_parameter<double>("loc_lost_hold_s", 10.0);
    this->declare_parameter<double>("loc_lost_no_accept_s", 10.0);
    this->declare_parameter<int>("loc_ok_accept_streak", 3);
    this->declare_parameter<double>("loc_ok_fitness_margin", 0.05);
    this->declare_parameter<double>("loc_degraded_odom_window_s", 0.6);
    this->declare_parameter<double>("loc_degraded_odom_window_vmax_mps", 0.5);
    this->declare_parameter<double>("loc_degraded_odom_window_margin_m", 0.10);
    this->declare_parameter<double>("loc_degraded_odom_jump_m", 0.30);
    this->declare_parameter<double>("loc_health_retry_period_s", 0.5);
    this->declare_parameter<int>("loc_health_fast_retry_max", 4);
    this->declare_parameter<double>("loc_ok_innovation_max_m", 0.0);
    this->declare_parameter<double>("loc_ok_innovation_max_deg", 0.0);

    // ---- 恢复梯子 / R1（默认关闭；loc_recovery_enable 为 master）----
    this->declare_parameter<bool>("loc_recovery_enable", false);
    this->declare_parameter<bool>("loc_recovery_r1_enable", true);
    this->declare_parameter<double>("loc_recovery_r1_max_age_s", 10.0);
    this->declare_parameter<double>("loc_recovery_r1_max_odom_net_m", 0.10);
    this->declare_parameter<double>("loc_recovery_r1_max_odom_travel_m", 0.20);
    this->declare_parameter<double>("loc_recovery_r1_max_rot_deg", 5.0);
    this->declare_parameter<int>("loc_recovery_r1_max_attempts", 2);
    this->declare_parameter<double>("loc_recovery_r1_min_interval_s", 1.5);
    this->declare_parameter<double>("loc_recovery_odom_fresh_s", 0.5);
    this->declare_parameter<double>("loc_recovery_static_speed_mps", 0.05);
    this->declare_parameter<double>("loc_recovery_static_hold_s", 1.0);
    this->declare_parameter<double>("loc_recovery_static_path_m", 0.10);
    this->declare_parameter<int>("loc_recovery_static_min_samples", 8);
    // ---- Δ4：/cmd_vel 静默（与 odom 静止 OR；默认开，话题缺失时自动不生效）----
    this->declare_parameter<bool>("loc_recovery_static_cmd_enable", true);
    this->declare_parameter<double>("loc_recovery_static_cmd_hold_s", 2.5);
    this->declare_parameter<double>("loc_recovery_static_cmd_eps_mps", 0.01);
    this->declare_parameter<double>("loc_recovery_static_cmd_eps_rps", 0.02);
    this->declare_parameter<std::string>("loc_health_cmd_topic", "/cmd_vel");
    // ---- R2：LOST 重定位窗口（粗 FPFH -> 粗 ICP 复核 -> 精 ICP 确认）----
    this->declare_parameter<bool>("loc_recovery_r2_enable", true);
    this->declare_parameter<double>("loc_recovery_r2_fpfh_fitness", 0.0); // 0 => threshold_fitness_init
    this->declare_parameter<double>("loc_recovery_r2_icp_fitness", 0.0);  // 0 => threshold_fitness
    this->declare_parameter<double>("loc_recovery_r2_target_radius_m", 30.0);
    this->declare_parameter<double>("loc_recovery_r2_fine_radius_m", 12.0);
    this->declare_parameter<double>("loc_recovery_r2_confirm_s", 6.0);
    this->declare_parameter<double>("loc_recovery_r2_window_s", 15.0);
    this->declare_parameter<double>("loc_recovery_r2_map_margin_m", 1.0);
    // ---- R3：FAST-LIO 清图复位（仅 LOST、局部预算用尽、last_good 够新且静止）----
    this->declare_parameter<bool>("loc_recovery_enable_r3", true);
    this->declare_parameter<double>("loc_recovery_r3_max_age_s", 10.0);
    this->declare_parameter<int>("loc_recovery_r3_max_attempts", 1);
    this->declare_parameter<double>("loc_recovery_r3_min_interval_s", 5.0);
    this->declare_parameter<double>("loc_recovery_r3_timeout_s", 5.0);
    // ---- R3 重锚 + P1 主动清图 + 桥侧锁零 ----
    this->declare_parameter<bool>("loc_recovery_r3_reanchor_enable", true);
    this->declare_parameter<double>("loc_recovery_r3_reanchor_confirm_s", 5.0);
    this->declare_parameter<bool>("loc_recovery_r2_clean_reset_enable", true);
    this->declare_parameter<double>("loc_recovery_r2_clean_reset_trans_m", 1.0);
    this->declare_parameter<double>("loc_recovery_r2_clean_reset_yaw_deg", 15.0);
    this->declare_parameter<double>("loc_recovery_r2_clean_reset_cooldown_s", 30.0);
    this->declare_parameter<bool>("loc_stop_enable", true);
    this->declare_parameter<double>("loc_stop_after_s", 3.0);
    this->declare_parameter<double>("loc_hold_fresh_s", 1.0);
    this->declare_parameter<std::string>("loc_stop_applied_topic", "/loc_stop_applied");
    this->declare_parameter<double>("loc_health_suppress_after_reset_s", 2.0);
    this->declare_parameter<bool>("loc_debug_enable", false);
    // 事件留证目录（空 => $HOME/.ros/loc_incidents；按天分目录，.tmp+rename 原子可见）
    this->declare_parameter<std::string>("loc_incident_dir", "");

    this->get_parameter("loc_health_enable", health_cfg.enable);
    this->get_parameter("loc_status_period_s", loc_status_period_s_);
    this->get_parameter("loc_degraded_reject_streak", health_cfg.degraded_reject_streak);
    this->get_parameter("loc_lost_reject_streak", health_cfg.lost_reject_streak);
    this->get_parameter("loc_health_window_s", health_cfg.window_s);
    this->get_parameter("loc_health_window_min_attempts", health_cfg.window_min_attempts);
    this->get_parameter("loc_degraded_accept_rate", health_cfg.degraded_accept_rate);
    this->get_parameter("loc_lost_hold_s", health_cfg.lost_hold_s);
    this->get_parameter("loc_lost_no_accept_s", health_cfg.lost_no_accept_s);
    this->get_parameter("loc_ok_accept_streak", health_cfg.ok_accept_streak);
    this->get_parameter("loc_ok_fitness_margin", health_cfg.ok_fitness_margin);
    this->get_parameter("loc_degraded_odom_window_s", health_cfg.phys_window_s);
    this->get_parameter("loc_degraded_odom_window_vmax_mps", health_cfg.phys_vmax_mps);
    this->get_parameter("loc_degraded_odom_window_margin_m", health_cfg.phys_margin_m);
    this->get_parameter("loc_degraded_odom_jump_m", health_cfg.single_frame_jump_m);
    this->get_parameter("loc_health_retry_period_s", health_cfg.fast_retry_period_s);
    this->get_parameter("loc_health_fast_retry_max", health_cfg.fast_retry_max);
    this->get_parameter("loc_ok_innovation_max_m", health_cfg.ok_innovation_max_m);
    this->get_parameter("loc_ok_innovation_max_deg", health_cfg.ok_innovation_max_deg);

    this->get_parameter("loc_recovery_enable", loc_recovery_enable_);
    this->get_parameter("loc_recovery_r1_enable", health_cfg.r1_enable);
    this->get_parameter("loc_recovery_r1_max_age_s", health_cfg.r1_max_age_s);
    this->get_parameter("loc_recovery_r1_max_odom_net_m", health_cfg.r1_max_odom_net_m);
    this->get_parameter("loc_recovery_r1_max_odom_travel_m", health_cfg.r1_max_odom_travel_m);
    this->get_parameter("loc_recovery_r1_max_rot_deg", health_cfg.r1_max_rot_deg);
    this->get_parameter("loc_recovery_r1_max_attempts", health_cfg.r1_max_attempts);
    this->get_parameter("loc_recovery_r1_min_interval_s", health_cfg.r1_min_interval_s);
    this->get_parameter("loc_recovery_odom_fresh_s", health_cfg.r1_odom_fresh_s);
    this->get_parameter("loc_recovery_static_speed_mps", health_cfg.static_speed_mps);
    this->get_parameter("loc_recovery_static_hold_s", health_cfg.static_hold_s);
    this->get_parameter("loc_recovery_static_path_m", health_cfg.static_path_m);
    this->get_parameter("loc_recovery_static_min_samples", health_cfg.static_min_samples);
    this->get_parameter("loc_recovery_static_cmd_enable", health_cfg.static_cmd_enable);
    this->get_parameter("loc_recovery_static_cmd_hold_s", health_cfg.static_cmd_hold_s);
    this->get_parameter("loc_recovery_static_cmd_eps_mps", health_cfg.static_cmd_eps_mps);
    this->get_parameter("loc_recovery_static_cmd_eps_rps", health_cfg.static_cmd_eps_rps);
    this->get_parameter("loc_health_cmd_topic", loc_health_cmd_topic_);
    this->get_parameter("loc_recovery_r2_enable", health_cfg.r2_enable);
    this->get_parameter("loc_recovery_r2_fpfh_fitness", loc_recovery_r2_fpfh_fitness_);
    this->get_parameter("loc_recovery_r2_icp_fitness", loc_recovery_r2_icp_fitness_);
    this->get_parameter("loc_recovery_r2_target_radius_m", loc_recovery_r2_target_radius_m_);
    this->get_parameter("loc_recovery_r2_fine_radius_m", loc_recovery_r2_fine_radius_m_);
    this->get_parameter("loc_recovery_r2_confirm_s", health_cfg.r2_confirm_s);
    this->get_parameter("loc_recovery_r2_window_s", health_cfg.r2_window_s);
    this->get_parameter("loc_recovery_r2_map_margin_m", loc_recovery_r2_map_margin_m_);
    this->get_parameter("loc_recovery_enable_r3", health_cfg.r3_enable);
    this->get_parameter("loc_recovery_r3_max_age_s", health_cfg.r3_max_age_s);
    this->get_parameter("loc_recovery_r3_max_attempts", health_cfg.r3_max_attempts);
    this->get_parameter("loc_recovery_r3_min_interval_s", health_cfg.r3_min_interval_s);
    this->get_parameter("loc_recovery_r3_timeout_s", loc_recovery_r3_timeout_s_);
    this->get_parameter("loc_recovery_r3_reanchor_enable", loc_recovery_r3_reanchor_enable_);
    this->get_parameter("loc_recovery_r3_reanchor_confirm_s", loc_recovery_r3_reanchor_confirm_s_);
    this->get_parameter("loc_recovery_r2_clean_reset_enable", health_cfg.r2_clean_reset_enable);
    this->get_parameter("loc_recovery_r2_clean_reset_trans_m", health_cfg.r2_clean_reset_trans_m);
    this->get_parameter("loc_recovery_r2_clean_reset_yaw_deg", health_cfg.r2_clean_reset_yaw_deg);
    this->get_parameter("loc_recovery_r2_clean_reset_cooldown_s", health_cfg.r2_clean_reset_cooldown_s);
    this->get_parameter("loc_stop_enable", loc_stop_enable_);
    this->get_parameter("loc_stop_after_s", loc_stop_after_s_);
    this->get_parameter("loc_hold_fresh_s", health_cfg.hold_fresh_s);
    this->get_parameter("loc_stop_applied_topic", loc_stop_applied_topic_);
    this->get_parameter("loc_health_suppress_after_reset_s", health_cfg.suppress_after_reset_s);
    this->get_parameter("loc_debug_enable", loc_debug_enable_);
    this->get_parameter("loc_incident_dir", loc_incident_dir_);
    health_cfg.recovery_enable = loc_recovery_enable_;

    // R2 参数兜底：0 = 沿用与启动/常规 ICP 同源的阈值（避免两套阈值漂移）；
    // 半径/窗长给下限，防止配置错误把恢复梯子降级成空操作
    // （单抽 2–3.5 s，5 s 窗至少保证有一次完整抽取的机会）。
    if (loc_recovery_r2_fpfh_fitness_ <= 0.0)
        loc_recovery_r2_fpfh_fitness_ = threshold_fitness_init_;
    if (loc_recovery_r2_icp_fitness_ <= 0.0)
        loc_recovery_r2_icp_fitness_ = threshold_fitness_;
    loc_recovery_r2_fpfh_fitness_ = std::min(1.0, loc_recovery_r2_fpfh_fitness_);
    loc_recovery_r2_icp_fitness_ = std::min(1.0, loc_recovery_r2_icp_fitness_);
    loc_recovery_r2_target_radius_m_ = std::max(5.0, loc_recovery_r2_target_radius_m_);
    loc_recovery_r2_fine_radius_m_ = std::max(4.0, loc_recovery_r2_fine_radius_m_);
    loc_recovery_r2_map_margin_m_ = std::max(0.0, loc_recovery_r2_map_margin_m_);
    if (health_cfg.r2_confirm_s < 1.0)
        health_cfg.r2_confirm_s = 1.0;
    if (health_cfg.r2_window_s < 5.0)
        health_cfg.r2_window_s = 5.0;
    loc_recovery_r2_window_s_ = health_cfg.r2_window_s;
    loc_recovery_r2_confirm_s_ = health_cfg.r2_confirm_s;

    // R3 参数兜底：龄期/超时必须为正（否则 R3 永远不可达或立即判超时）；
    // 次数/间隔给下限；suppress 窗覆盖 FAST-LIO 复位后约 2 帧无扫描（0.2–0.4 s）。
    if (health_cfg.r3_max_age_s <= 0.0)
        health_cfg.r3_max_age_s = 10.0;
    if (health_cfg.r3_max_attempts < 0)
        health_cfg.r3_max_attempts = 0;
    if (health_cfg.r3_min_interval_s < 0.0)
        health_cfg.r3_min_interval_s = 0.0;
    if (loc_recovery_r3_timeout_s_ < 0.5)
        loc_recovery_r3_timeout_s_ = 5.0;
    if (health_cfg.suppress_after_reset_s < 0.0)
        health_cfg.suppress_after_reset_s = 0.0;

    // 重锚宽限 / 锁零延时兜底：负值归零（= 关掉该行为），回执新鲜度给下限 0.3 s
    // （桥以 20 Hz 刷新回执，0.3 s 允许两次丢包，但死链不会点亮静止）。
    if (loc_recovery_r3_reanchor_confirm_s_ < 0.0)
        loc_recovery_r3_reanchor_confirm_s_ = 0.0;
    if (loc_stop_after_s_ < 0.0)
        loc_stop_after_s_ = 0.0;
    if (health_cfg.hold_fresh_s < 0.3)
        health_cfg.hold_fresh_s = 0.3;
    health_cfg.r3_reanchor_enable = loc_recovery_r3_reanchor_enable_;
    health_cfg.r3_reanchor_confirm_s = loc_recovery_r3_reanchor_confirm_s_;
    health_cfg.hold_still_enable = loc_stop_enable_;

    // 恢复隐含要求健康状态机在跑：loc_recovery_enable=true 时即使
    // loc_health_enable=false 也启用健康监测（否则 R1 没有准入信号）。
    if (loc_recovery_enable_ && !health_cfg.enable)
    {
        RCLCPP_WARN(this->get_logger(),
                    "loc_recovery_enable=true implies loc_health_enable=true (implicit)");
        health_cfg.enable = true;
    }
    if (health_cfg.static_hold_s < 0.5)
        health_cfg.static_hold_s = 0.5;
    if (health_cfg.static_min_samples < 2)
        health_cfg.static_min_samples = 2;
    health_cfg.fitness_threshold = threshold_fitness_;

    if (loc_status_period_s_ < 0.1)
        loc_status_period_s_ = 0.5;
    if (health_cfg.lost_reject_streak < health_cfg.degraded_reject_streak)
        health_cfg.lost_reject_streak = health_cfg.degraded_reject_streak;
    if (health_cfg.ok_accept_streak < 1)
        health_cfg.ok_accept_streak = 1;
    health_.Configure(health_cfg);
    loc_health_enable_ = health_cfg.enable;
    single_frame_jump_m_ = health_cfg.single_frame_jump_m;
    // 事件留证随健康状态机开关：关闭时 WriteIncident 直接返回，零文件、零 IO。
    incident_.Configure(loc_incident_dir_, loc_health_enable_);

    /// R3 客户端：恢复与 R3 都开启时创建。服务不在（FAST-LIO 未起 / 未装新包）时
    /// TryRecoveryR3 按「服务未就绪」跳过且不扣预算，R2 全局仍可用。
    if (loc_recovery_enable_ && health_cfg.r3_enable)
    {
        cli_fastlio_reset_pose_ = this->create_client<fast_lio::srv::ResetPose>("fastlio/reset_pose");
        RCLCPP_WARN(this->get_logger(),
                    "loc recovery R3 ENABLED: service %s timeout=%.1fs suppress_after_reset=%.1fs",
                    cli_fastlio_reset_pose_->get_service_name(), loc_recovery_r3_timeout_s_,
                    health_cfg.suppress_after_reset_s);
    }

    if (loc_debug_enable_)
    {
        sub_loc_debug_corrupt_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/loc/debug/corrupt_pose", 10,
            std::bind(&GloabalLocalization::CallbackDebugCorruptPose, this, std::placeholders::_1));
        RCLCPP_WARN(this->get_logger(),
                    "loc debug ENABLED: /loc/debug/corrupt_pose (Float64MultiArray [dx,dy,dyaw_deg])");
    }

    if (loc_health_enable_)
    {
        pub_loc_status_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/loc_status", 10);
        timer_loc_status_ = this->create_wall_timer(
            std::chrono::duration<double>(loc_status_period_s_),
            std::bind(&GloabalLocalization::PublishLocStatus, this));
        /// Δ4 静止证据：/cmd_vel 静默与 odom 静止取 OR。话题不在时只是不生效，
        /// 不会让 still 永久为真（has_cmd_ 只在收到消息后置位）。
        if (health_cfg.static_cmd_enable)
        {
            sub_cmd_vel_ = this->create_subscription<geometry_msgs::msg::Twist>(
                loc_health_cmd_topic_, 10,
                std::bind(&GloabalLocalization::CallbackCmdVel, this, std::placeholders::_1));
            RCLCPP_WARN(this->get_logger(),
                        "loc health still = odom_ok OR cmd_quiet: %s hold=%.1fs eps=%.3fm/s %.3frad/s",
                        loc_health_cmd_topic_.c_str(), health_cfg.static_cmd_hold_s,
                        health_cfg.static_cmd_eps_mps, health_cfg.static_cmd_eps_rps);
        }
        /// 桥侧锁零：LOST 持续 loc_stop_after_s 后置 true，桥把执行层速度目标压到零
        /// （nav2 仍可发速度，只是被关在门外）；恢复非 LOST 立即置 false 交还 nav2。
        if (loc_stop_enable_)
        {
            pub_loc_stop_ = this->create_publisher<std_msgs::msg::Bool>("/loc_stop", 10);
            sub_loc_stop_applied_ = this->create_subscription<std_msgs::msg::Bool>(
                loc_stop_applied_topic_, 10,
                std::bind(&GloabalLocalization::CallbackLocStopApplied, this, std::placeholders::_1));
            RCLCPP_WARN(this->get_logger(),
                        "loc stop interlock ENABLED: /loc_stop after LOST %.1fs; ack=%s fresh=%.2fs",
                        loc_stop_after_s_, loc_stop_applied_topic_.c_str(), health_cfg.hold_fresh_s);
        }
        RCLCPP_WARN(this->get_logger(),
                    "loc health ENABLED: status=%.1fs window=%.1fs reject_streak=%d/%d "
                    "phys=%.2fs*%.2fm/s+%.2fm lost_hold=%.1fs fast_retry=%.2fs x%d",
                    loc_status_period_s_, health_cfg.window_s,
                    health_cfg.degraded_reject_streak, health_cfg.lost_reject_streak,
                    health_cfg.phys_window_s, health_cfg.phys_vmax_mps, health_cfg.phys_margin_m,
                    health_cfg.lost_hold_s, health_cfg.fast_retry_period_s, health_cfg.fast_retry_max);
        RCLCPP_WARN(this->get_logger(),
                    "loc recovery %s: R1 %s (max_age=%.1fs net=%.2fm travel=%.2fm rot=%.1fdeg "
                    "attempts=%d interval=%.1fs still_odom=%.2fm/s %.1fs %.2fm n>=%d)",
                    loc_recovery_enable_ ? "ENABLED" : "disabled (health only)",
                    (loc_recovery_enable_ && health_cfg.r1_enable) ? "enabled" : "disabled",
                    health_cfg.r1_max_age_s, health_cfg.r1_max_odom_net_m,
                    health_cfg.r1_max_odom_travel_m, health_cfg.r1_max_rot_deg,
                    health_cfg.r1_max_attempts, health_cfg.r1_min_interval_s,
                    health_cfg.static_speed_mps, health_cfg.static_hold_s,
                    health_cfg.static_path_m, health_cfg.static_min_samples);
        RCLCPP_WARN(this->get_logger(),
                    "loc recovery R2 %s: window=%.1fs confirm=%.1fs fpfh>%.2f icp>%.2f "
                    "crop=%.0fm/%.0fm margin=%.1fm",
                    (loc_recovery_enable_ && health_cfg.r2_enable) ? "enabled" : "disabled",
                    health_cfg.r2_window_s, health_cfg.r2_confirm_s,
                    loc_recovery_r2_fpfh_fitness_, loc_recovery_r2_icp_fitness_,
                    loc_recovery_r2_target_radius_m_, loc_recovery_r2_fine_radius_m_,
                    loc_recovery_r2_map_margin_m_);
        if (loc_recovery_enable_ && health_cfg.r3_enable)
            RCLCPP_WARN(this->get_logger(),
                        "loc recovery R3 enabled: ladder R1 -> R2 window (once per LOST) -> R3 "
                        "-> R2 new window; max_age=%.1fs interval=%.1fs",
                        health_cfg.r3_max_age_s, health_cfg.r3_min_interval_s);
        RCLCPP_WARN(this->get_logger(),
                    "loc incident log ENABLED: dir=%s (per-day subdir, .tmp+rename)",
                    incident_.directory().c_str());
    }
    else
    {
        RCLCPP_INFO(this->get_logger(),
                    "loc health disabled (default): no /loc_status, ICP/publish unchanged");
    }

    RCLCPP_INFO(this->get_logger(),
                "init upright gate: max_roll=%.1fdeg max_pitch=%.1fdeg max_retries=%d",
                max_init_roll_deg_, max_init_pitch_deg_, max_init_retries_);

    for (auto i : initialpose_)
    {
        std::cout << i << " ";
    }
    std::cout << std::endl;
    mat_initialpose_.block<3, 3>(0, 0) = Euler2Matrix3d(Eigen::Vector3d(initialpose_[3], initialpose_[4], initialpose_[5]));
    mat_initialpose_.block<3, 1>(0, 3) = Eigen::Vector3d(initialpose_[0], initialpose_[1], initialpose_[2]);

    // 读取地图
    std::string path_map = "";
    this->declare_parameter<std::string>("path_map", "");
    this->get_parameter("path_map", path_map);
    open3d::io::ReadPointCloud(path_map, *pcd_map_ori_);
    if (pcd_map_ori_ == nullptr || pcd_map_ori_->IsEmpty())
    {
        RCLCPP_ERROR(this->get_logger(), "read map from path: %s failed", path_map.c_str());
        rclcpp::shutdown();
    }

    if (!pcd_map_ori_->HasColors())
    {
        pcd_map_ori_->PaintUniformColor({1, 0, 0});
    }
    // pcd_map_ori_->PaintUniformColor({1, 0, 0});

    pcd_map_coarse_ = pcd_map_ori_->VoxelDownSample(voxelsize_coarse_);
    pcd_map_coarse_->EstimateNormals(open3d::geometry::KDTreeSearchParamHybrid(voxelsize_coarse_ * 2, 30));

    /// publish map, 用粗地图可视化，减少资源占用
    sensor_msgs::msg::PointCloud2 pc2_map;
    open3d_conversions::open3dToRos(*pcd_map_coarse_, pc2_map);
    pc2_map.header.frame_id = "map";
    pc2_map.header.stamp = this->now();
    pub_map_->publish(pc2_map);

    pcd_map_fine_ = pcd_map_ori_->VoxelDownSample(voxelsize_fine_);
    pcd_map_fine_->EstimateNormals(open3d::geometry::KDTreeSearchParamHybrid(voxelsize_fine_ * 2, 30));

    GetTfTransformToMatrix("base_link", "imu_link", mat_imulink2baselink_);
    std::cout << "mat_imulink2baselink_:\n"
              << mat_imulink2baselink_ << std::endl;

    GetTfTransformToMatrix("motion_link", "base_link", mat_baselink2motionlink_);
    std::cout << "mat_baselink2motionlink_:\n"
              << mat_baselink2motionlink_ << std::endl;

    RCLCPP_WARN(this->get_logger(), "initialize finished");

    br_odom2map_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

    StartLoc();
}

GloabalLocalization::~GloabalLocalization()
{
    lock_exit_.lock();
    flag_exit_ = true;
    lock_exit_.unlock();
}

Eigen::Matrix3d GloabalLocalization::Euler2Matrix3d(const Eigen::Vector3d euler)
{
    Eigen::Matrix3d mat3d;
    // convert degrees to radians
    auto eulerAngle = euler / 180 * M_PI;
    Eigen::AngleAxisd rollAngle(Eigen::AngleAxisd(eulerAngle[0], Eigen::Vector3d::UnitX()));
    Eigen::AngleAxisd pitchAngle(Eigen::AngleAxisd(eulerAngle[1], Eigen::Vector3d::UnitY()));
    Eigen::AngleAxisd yawAngle(Eigen::AngleAxisd(eulerAngle[2], Eigen::Vector3d::UnitZ()));
    mat3d = rollAngle * pitchAngle * yawAngle;
    return mat3d;
}

Eigen::Vector3d GloabalLocalization::Matrix3dToEulerDeg(const Eigen::Matrix3d &rotation)
{
    // Inverse of Euler2Matrix3d: R = Rx(roll) * Ry(pitch) * Rz(yaw)
    const double pitch = std::asin(std::max(-1.0, std::min(1.0, rotation(0, 2))));
    const double cp = std::cos(pitch);
    double roll = 0.0;
    double yaw = 0.0;
    if (std::abs(cp) > 1e-6)
    {
        roll = std::atan2(-rotation(1, 2), rotation(2, 2));
        yaw = std::atan2(-rotation(0, 1), rotation(0, 0));
    }
    else
    {
        // gimbal lock: pitch ≈ ±90°
        roll = std::atan2(rotation(2, 1), rotation(1, 1));
        yaw = 0.0;
    }
    return Eigen::Vector3d(roll, pitch, yaw) * 180.0 / M_PI;
}

bool GloabalLocalization::GetTfTransformToMatrix(std::string frame_id, std::string child_frame_id, Eigen::Matrix4d &matrix)
{
    // 获取pose
    geometry_msgs::msg::TransformStamped pose_;
    try
    {
        pose_ = tf_buffer_.lookupTransform(frame_id, child_frame_id, rclcpp::Time(0));
    }
    catch (tf2::TransformException &e)
    {
        RCLCPP_ERROR(this->get_logger(), "[GetTransformMatrix]: %s", e.what());
        matrix = Eigen::Matrix4d::Identity();
        return false;
    }

    Eigen::Vector3d translation = Eigen::Vector3d(pose_.transform.translation.x, pose_.transform.translation.y, pose_.transform.translation.z);
    Eigen::Quaterniond quat = Eigen::Quaterniond::Identity();

    quat = Eigen::Quaterniond(pose_.transform.rotation.w,
                              pose_.transform.rotation.x,
                              pose_.transform.rotation.y,
                              pose_.transform.rotation.z);
    Eigen::Matrix3d rotation = quat.matrix();

    matrix = Eigen::Matrix4d::Identity();
    matrix.block<3, 3>(0, 0) = rotation;
    matrix.matrix().block<3, 1>(0, 3) = translation;
    return true;
}

void GloabalLocalization::CallbackBaselink2Odom(const nav_msgs::msg::Odometry::SharedPtr baselink2odom)
{
    // 归零复位时间戳闸门：丢弃复位前在途的旧 /Odometry，防旧坐标撞上新 map_T_odom 甩飞
    const double odom_stamp_s = rclcpp::Time(baselink2odom->header.stamp).seconds();
    if (odom_stamp_s <= reset_min_stamp_.load())
        return;

    auto odom_cbk_s = std::chrono::high_resolution_clock::now();
    lock_timestamp_.lock();
    timestamp_odom_ = baselink2odom->header.stamp;
    lock_timestamp_.unlock();
    Eigen::Isometry3d mat_current = Eigen::Isometry3d::Identity();
    tf2::fromMsg(baselink2odom->pose.pose, mat_current);
    auto mat_imulink2odom = mat_current.matrix();

    const Eigen::Matrix4d odom_T_base_cur = mat_imulink2odom * mat_imulink2baselink_.inverse();
    Eigen::Matrix4d odom2map_snap;
    Eigen::Matrix4d baselink2map_snap;
    {
        std::lock_guard<std::mutex> lk(lock_mat_odom2map_);
        // 锁内再复查一次闸门：防止在获锁前恰好发生归零复位
        if (odom_stamp_s <= reset_min_stamp_.load())
            return;
        mat_baselink2odom_ = odom_T_base_cur;
        odom2map_snap = mat_odom2map_;
        baselink2map_snap = odom2map_snap * odom_T_base_cur;
        mat_baselink2map_ = baselink2map_snap;
    }

    Eigen::Isometry3d Isometry3d_baselink2map;
    Isometry3d_baselink2map.matrix() = baselink2map_snap;

    /// 健康监测：只用本回调局部矩阵（odom/map 两套位姿都从局部量算），不再加锁读共享状态
    if (loc_health_enable_)
    {
        const double health_x = odom_T_base_cur(0, 3);
        const double health_y = odom_T_base_cur(1, 3);
        const double health_yaw = std::atan2(odom_T_base_cur(1, 0), odom_T_base_cur(0, 0));
        const double health_map_x = baselink2map_snap(0, 3);
        const double health_map_y = baselink2map_snap(1, 3);
        const double health_map_yaw = std::atan2(baselink2map_snap(1, 0), baselink2map_snap(0, 0));
        health_.OnOdom(health_x, health_y, health_yaw,
                       health_map_x, health_map_y, health_map_yaw, this->now().seconds());
        if (health_.HasPendingTransition())
            PublishLocStatus();
    }

    nav_msgs::msg::Odometry baselink2map;
    baselink2map.pose.pose = tf2::toMsg(Isometry3d_baselink2map);
    baselink2map.header.frame_id = "map";
    baselink2map.child_frame_id = "base_link";
    baselink2map.header.stamp = baselink2odom->header.stamp;
    pub_baselink2map_->publish(baselink2map);

    Eigen::Isometry3d Isometry3d_odom2map;
    Isometry3d_odom2map.matrix() = odom2map_snap;
    nav_msgs::msg::Odometry odom2map;
    odom2map.pose.pose = tf2::toMsg(Isometry3d_odom2map);
    odom2map.header.frame_id = "map";
    odom2map.child_frame_id = "camera_init";
    odom2map.header.stamp = baselink2odom->header.stamp;
    pub_odom2map_->publish(odom2map);

    /// 发布tf关系
    /// 注意: 使用 this->now() 而非 baselink2odom->header.stamp
    /// 原因: FastLIO2的消息时间戳是传感器采集时刻,经传输和处理后已滞后当前时间数百ms
    /// Nav2控制器用当前时间查询map->odom TF,若TF时间戳过旧则报"Transform data too old"
    geometry_msgs::msg::TransformStamped transform_odom2map;
    transform_odom2map.header.frame_id = "map";
    transform_odom2map.child_frame_id = "camera_init";
    // transform_odom2map.header.stamp = baselink2odom->header.stamp;
    transform_odom2map.header.stamp = this->now();
    transform_odom2map.transform.translation.x = odom2map.pose.pose.position.x;
    transform_odom2map.transform.translation.y = odom2map.pose.pose.position.y;
    transform_odom2map.transform.translation.z = odom2map.pose.pose.position.z;
    transform_odom2map.transform.rotation = odom2map.pose.pose.orientation;
    br_odom2map_->sendTransform(transform_odom2map);

    /// 同步发布 map->odom，保持 Nav2 所需的 map->odom->base_footprint 链路
    geometry_msgs::msg::TransformStamped transform_map2odom;
    transform_map2odom.header.frame_id = "map";
    transform_map2odom.child_frame_id = "odom";
    transform_map2odom.header.stamp = this->now();
    transform_map2odom.transform.translation.x = odom2map.pose.pose.position.x;
    transform_map2odom.transform.translation.y = odom2map.pose.pose.position.y;
    transform_map2odom.transform.translation.z = odom2map.pose.pose.position.z;
    transform_map2odom.transform.rotation = odom2map.pose.pose.orientation;
    br_odom2map_->sendTransform(transform_map2odom);

    /// 卡尔曼滤波 - 只在定位初始化完成后执行
    if (loc_initialized_)
    {
        Eigen::Matrix4d mat_baselink2map_kalman = Eigen::Matrix4d::Identity();

        if (filter_odom2map_)
        {
            Eigen::Isometry3d Isometry3d_odom2map_kalman;
            Isometry3d_odom2map_kalman.matrix() = mat_odom2map_kalman_;
            nav_msgs::msg::Odometry odom2map_kalman;
            odom2map_kalman.pose.pose = tf2::toMsg(Isometry3d_odom2map_kalman);
            odom2map_kalman.header.frame_id = "map";
            odom2map_kalman.child_frame_id = "odom_kalman";
            odom2map_kalman.header.stamp = baselink2odom->header.stamp;
            pub_odom2map_kalman_->publish(odom2map_kalman);

            kf_baselink_z_.inputLatestNoisyMeasurement((mat_odom2map_kalman_ * mat_baselink2odom_)(2, 3));
            mat_baselink2map_kalman = mat_odom2map_kalman_ * mat_baselink2odom_;
        }
        else
        {
            double input_x = mat_baselink2map_(0, 3);
            double input_y = mat_baselink2map_(1, 3);
            double input_z = mat_baselink2map_(2, 3);

            kf_baselink_x_.inputLatestNoisyMeasurement(input_x);
            kf_baselink_y_.inputLatestNoisyMeasurement(input_y);
            kf_baselink_z_.inputLatestNoisyMeasurement(input_z);
            mat_baselink2map_kalman = mat_baselink2map_;

            RCLCPP_DEBUG(this->get_logger(), "KF input: x=%.3f, y=%.3f, z=%.3f", input_x, input_y, input_z);
        }

        double filtered_z = kf_baselink_z_.getLatestEstimatedMeasurement();

        // 验证结果是否有效（检查 NaN）
        if (std::isnan(filtered_z))
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                 "Kalman filter returned NaN (input was: %.3f), using unfiltered value",
                                 mat_baselink2map_kalman(2, 3));
            mat_baselink2map_kalman(2, 3) = mat_baselink2map_(2, 3);
        }
        else
        {
            mat_baselink2map_kalman(2, 3) = filtered_z;
        }
        Eigen::Isometry3d Isometry3d_baselink2map_kalman;
        Isometry3d_baselink2map_kalman.matrix() = mat_baselink2map_kalman;
        nav_msgs::msg::Odometry baselink2map_kalman;
        baselink2map_kalman.pose.pose = tf2::toMsg(Isometry3d_baselink2map_kalman);
        baselink2map_kalman.header.frame_id = "map";
        // baselink2map_kalman.child_frame_id = "base_link_kalman";
        baselink2map_kalman.header.stamp = baselink2odom->header.stamp;
        pub_baselink2map_kalman_->publish(baselink2map_kalman);

        Eigen::Matrix4d mat_motionlink2map = mat_baselink2map_kalman * mat_baselink2motionlink_.inverse();
        Eigen::Isometry3d Isometry3d_motionlink2map;
        Isometry3d_motionlink2map.matrix() = mat_motionlink2map;
        nav_msgs::msg::Odometry motionlink2map;
        motionlink2map.pose.pose = tf2::toMsg(Isometry3d_motionlink2map);
        motionlink2map.header.frame_id = "map";
        // baselink2map_kalman.child_frame_id = "base_link_kalman";
        motionlink2map.header.stamp = baselink2odom->header.stamp;
        pub_motionlink2map_->publish(motionlink2map);

        /// 发布tf关系
        geometry_msgs::msg::TransformStamped transform;
        transform.header.frame_id = "map";
        transform.child_frame_id = "motion_link";
        transform.header.stamp = baselink2odom->header.stamp;
        transform.transform.translation.x = motionlink2map.pose.pose.position.x;
        transform.transform.translation.y = motionlink2map.pose.pose.position.y;
        transform.transform.translation.z = motionlink2map.pose.pose.position.z;
        transform.transform.rotation = motionlink2map.pose.pose.orientation;
        br_odom2map_->sendTransform(transform);

        localization_3d_confidence_.data = loc_fitness_;
        pub_localization_3d_confidence_->publish(localization_3d_confidence_);
        localization_3d_delay_ms_.data = (this->now() - baselink2odom->header.stamp).seconds() * 1000.0;
        pub_localization_3d_delay_ms_->publish(localization_3d_delay_ms_);
        localization_3d_.header.frame_id = "map";
        localization_3d_.header.stamp = baselink2odom->header.stamp;
        localization_3d_.pose = motionlink2map.pose.pose;
        pub_localization_3d_->publish(localization_3d_);
    }
}
void GloabalLocalization::ClearScanBuffer()
{
    std::lock_guard<std::mutex> lk(lock_scan_);
    while (!que_pcd_scan_.empty())
        que_pcd_scan_.pop();
    if (pcd_scan_cur_)
        pcd_scan_cur_->Clear();
}

void GloabalLocalization::CallbackScan(
    const sensor_msgs::msg::PointCloud2::SharedPtr scan_in_baselink)
{
    // 归零复位时间戳闸门：丢弃复位前在途的旧坐标系点云，防止污染滑动队列
    const double scan_stamp_s = rclcpp::Time(scan_in_baselink->header.stamp).seconds();
    if (scan_stamp_s <= reset_min_stamp_.load())
        return;

    // 入参名历史遗留：实际订阅 /cloud_registered，点在 camera_init（odom）系
    auto cbk_s = std::chrono::high_resolution_clock::now();
    open3d::geometry::PointCloud pcd_recieved;
    // 单帧转换为open3d，几百us
    sensor_msgs::msg::PointCloud2::ConstSharedPtr const_scan_ptr = scan_in_baselink;
    open3d_conversions::rosToOpen3d(const_scan_ptr, pcd_recieved);
    // 入队列（全程由 lock_scan_ 保护，与 ClearScanBuffer / 定位线程互斥）
    std::lock_guard<std::mutex> lk(lock_scan_);
    if (scan_stamp_s <= reset_min_stamp_.load())
        return;
    if (que_pcd_scan_.size() >= static_cast<size_t>(queue_maxsize_))
    {
        std::queue<open3d::geometry::PointCloud> que_temp;
        pcd_scan_cur_->Clear();
        while (!que_pcd_scan_.empty())
        {
            *pcd_scan_cur_ += que_pcd_scan_.front();
            que_temp.push(que_pcd_scan_.front());
            que_pcd_scan_.pop();
        }
        while (!que_temp.empty())
        {
            que_pcd_scan_.push(que_temp.front());
            que_temp.pop();
        }
        // 丢弃一个最旧的数据
        que_pcd_scan_.pop();
    }
    // 放入最新数据
    que_pcd_scan_.push(pcd_recieved);

    auto cbk_e = std::chrono::high_resolution_clock::now();
}

void GloabalLocalization::LocalizationInitialize()
{
    /// 初始化策略（避免独立 FPFH「连续两次」导致平方级拖延，并防止低分刷 TF 搞乱 costmap）：
    /// 1) FPFH+ICP 全局搜：fitness <= threshold_fitness_init_ → 不写 mat_odom2map_/TF
    /// 2) 过阈后，以该矩阵为初值仅跑 ICP（关闭 FPFH）复核；复核 fitness > threshold_fitness_
    ///    且相对候选位姿位移/yaw 足够近、且相对 initialpose 正立 → 才写入 TF 并锁定
    /// 3) 连续丢弃达到上限后打 ERROR；流程保持重试（不永久停死）
    std::shared_ptr<open3d::geometry::PointCloud> pcd_scan(new open3d::geometry::PointCloud);
    std::shared_ptr<open3d::geometry::PointCloud> source(new open3d::geometry::PointCloud);
    std::shared_ptr<open3d::geometry::PointCloud> target(new open3d::geometry::PointCloud);

    const double verify_max_trans_m = 0.5;
    const double verify_max_yaw_rad = 15.0 * PI / 180.0;
    const float reg_voxel = static_cast<float>(voxelsize_fine_ > 0.2 ? voxelsize_fine_ : 0.2);
    int retry_count = 0;

    auto bump_retry = [this, &retry_count](const char *reason) {
        ++retry_count;
        if (retry_count >= max_init_retries_)
        {
            RCLCPP_ERROR_THROTTLE(
                this->get_logger(), *this->get_clock(), 5000,
                "global init discarded %d times (latest: %s). "
                "Possible inverted map vs camera_init, or persistent false peak while robot is still. "
                "Try moving the robot slightly and check extrinsic/gravity alignment.",
                retry_count, reason);
        }
    };

    while (rclcpp::ok())
    {
        auto loc_s = std::chrono::high_resolution_clock::now();
        lock_scan_.lock();
        if (pcd_scan_cur_->IsEmpty())
        {
            lock_scan_.unlock();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }

        *pcd_scan = *pcd_scan_cur_;
        lock_scan_.unlock();

        *source = *pcd_scan;
        *target = *pcd_map_coarse_;
        open3d::utility::LogInfo("global init source size: {}, target size: {}",
                                 source->points_.size(), target->points_.size());
        if (source->points_.size() > static_cast<size_t>(maxpoints_source_))
        {
            source = source->RandomDownSample(double(maxpoints_source_) / source->points_.size());
        }
        if (target->points_.size() > static_cast<size_t>(maxpoints_target_))
        {
            target = target->RandomDownSample(double(maxpoints_target_) / target->points_.size());
        }

        if (source->IsEmpty() || target->IsEmpty())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }

        // ---- Stage A: FPFH 全局粗配准 + ICP ----
        pcd_tools::Open3dRegistration registration;
        registration.source_ori = source;
        registration.target_ori = target;
        registration.initial_matrix = mat_initialpose_;
        registration.voxel_size = reg_voxel;
        registration.icp_method = 1;
        registration.icp_iteration = 50;
        registration.use_fpfh = true;
        bool registration_ok = registration.RegistrationPipeline();
        double fitness_fpfh = registration_ok ? registration.overlap : 0.0;
        open3d::utility::LogInfo("global init FPFH fitness: {}", fitness_fpfh);

        auto loc_e = std::chrono::high_resolution_clock::now();
        double loc_cost =
            std::chrono::duration_cast<std::chrono::microseconds>(loc_e - loc_s).count() / 1000.0;
        RCLCPP_INFO(this->get_logger(), "global init FPFH cost: %f ms (retry=%d)",
                    loc_cost, retry_count);

        // 低分不写 TF（mat_odom2map_ 保持上一合格值或 initialpose）
        if (!registration_ok || fitness_fpfh <= threshold_fitness_init_)
        {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "FPFH below init threshold (%.3f <= %.3f), skip TF write",
                                 fitness_fpfh, threshold_fitness_init_);
            bump_retry("fpfh_below_threshold");
            continue;
        }

        Eigen::Matrix4d candidate = registration.GetFinalMatrix();
        RCLCPP_INFO(this->get_logger(),
                    "FPFH passed (fitness=%.3f), ICP-only verify with candidate as init...",
                    fitness_fpfh);

        // ---- Stage B: 关闭 FPFH，仅用候选矩阵做 ICP 复核 ----
        auto verify_s = std::chrono::high_resolution_clock::now();
        pcd_tools::Open3dRegistration verify_reg;
        verify_reg.source_ori = source;
        verify_reg.target_ori = target;
        verify_reg.initial_matrix = candidate;
        verify_reg.voxel_size = reg_voxel;
        verify_reg.icp_method = 1;
        verify_reg.icp_iteration = 50;
        verify_reg.use_fpfh = false; // 关键：不做全局重搜

        bool verify_ok = verify_reg.RegistrationPipeline();
        double fitness_verify = verify_ok ? verify_reg.overlap : 0.0;
        Eigen::Matrix4d verified = verify_ok ? verify_reg.GetFinalMatrix() : Eigen::Matrix4d::Identity();

        auto verify_e = std::chrono::high_resolution_clock::now();
        double verify_cost =
            std::chrono::duration_cast<std::chrono::microseconds>(verify_e - verify_s).count() / 1000.0;
        open3d::utility::LogInfo("global init ICP-verify fitness: {}", fitness_verify);
        RCLCPP_INFO(this->get_logger(), "global init ICP-verify cost: %f ms", verify_cost);

        if (!verify_ok || fitness_verify <= threshold_fitness_)
        {
            RCLCPP_WARN(this->get_logger(),
                        "ICP verify failed (fitness=%.3f <= %.3f), discard candidate, continue FPFH",
                        fitness_verify, threshold_fitness_);
            bump_retry("icp_verify_failed");
            continue;
        }

        // 位姿一致性：复核结果应落在候选附近（挡掉 ICP 漂到另一个局部最优）
        Eigen::Matrix4d delta = candidate.inverse() * verified;
        const double dx = delta(0, 3);
        const double dy = delta(1, 3);
        const double dist_xy = std::hypot(dx, dy);
        const double yaw_delta = std::atan2(delta(1, 0), delta(0, 0));
        if (dist_xy > verify_max_trans_m || std::fabs(yaw_delta) > verify_max_yaw_rad)
        {
            RCLCPP_WARN(this->get_logger(),
                        "ICP verify pose jumped (dxy=%.3fm yaw=%.1fdeg), discard candidate",
                        dist_xy, yaw_delta * 180.0 / PI);
            bump_retry("pose_jump");
            continue;
        }

        // 正立门限：相对 initialpose（默认正立）限制 roll/pitch，挡掉 roll≈180° 高分假峰
        // 室内地面导航下 map / camera_init 均应为 Z 朝上；倒立解会出现地面↔天花板、Y 向表象反向
        const Eigen::Matrix3d R_err =
            mat_initialpose_.block<3, 3>(0, 0).transpose() * verified.block<3, 3>(0, 0);
        const Eigen::Vector3d rpy_err_deg = Matrix3dToEulerDeg(R_err);
        const Eigen::Vector3d rpy_abs_deg = Matrix3dToEulerDeg(verified.block<3, 3>(0, 0));
        if (std::fabs(rpy_err_deg(0)) > max_init_roll_deg_ ||
            std::fabs(rpy_err_deg(1)) > max_init_pitch_deg_)
        {
            RCLCPP_WARN(this->get_logger(),
                        "ICP verify not upright (roll=%.1fdeg pitch=%.1fdeg yaw=%.1fdeg, "
                        "err_roll=%.1fdeg err_pitch=%.1fdeg; max_roll=%.1f max_pitch=%.1f), discard",
                        rpy_abs_deg(0), rpy_abs_deg(1), rpy_abs_deg(2),
                        rpy_err_deg(0), rpy_err_deg(1),
                        max_init_roll_deg_, max_init_pitch_deg_);
            bump_retry("not_upright");
            continue;
        }

        // 仅在复核通过后写入 TF / 锁定
        lock_mat_odom2map_.lock();
        mat_odom2map_ = verified;
        lock_mat_odom2map_.unlock();
        RCLCPP_INFO(this->get_logger(),
                    "global init locked: FPFH=%.3f verify=%.3f dxy=%.3fm dyaw=%.1fdeg "
                    "rpy=(%.1f, %.1f, %.1f)deg retries=%d",
                    fitness_fpfh, fitness_verify, dist_xy, yaw_delta * 180.0 / PI,
                    rpy_abs_deg(0), rpy_abs_deg(1), rpy_abs_deg(2),
                    retry_count);
        break;
    }

    open3d::utility::LogInfo("\n\n\nlocalization initialize success!!!!\n\n\n");
}

void GloabalLocalization::Localization()
{
    RCLCPP_INFO(this->get_logger(), "wait for Odometry_loc");
    // 等待接收到第一条里程计消息（通过检查timestamp是否有效）
    while (rclcpp::ok() && timestamp_odom_.seconds() == 0.0)
    {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Waiting for Odometry_loc...");
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    RCLCPP_INFO(this->get_logger(), "Received Odometry_loc");

    RCLCPP_INFO(this->get_logger(), "wait for cloud_registered_1");
    // 等待接收到第一条点云消息（通过检查pcd_scan_cur_是否为空）
    while (rclcpp::ok())
    {
        lock_scan_.lock();
        bool has_scan = !pcd_scan_cur_->IsEmpty();
        lock_scan_.unlock();
        if (has_scan)
        {
            break;
        }
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Waiting for cloud_registered_1...");
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    RCLCPP_INFO(this->get_logger(), "Received cloud_registered_1");

    // initialize
    /****初始化定位****/
    mat_odom2map_ = mat_initialpose_; /// 初始位姿，从目前是从配置文件给
    LocalizationInitialize();

    /// 卡尔曼滤波初始化
    /// 使用当前 baselink2map 位置初始化卡尔曼滤波器
    Eigen::Matrix4d init_baselink2map = mat_odom2map_ * mat_baselink2odom_;
    double init_x = init_baselink2map(0, 3);
    double init_y = init_baselink2map(1, 3);
    double init_z = init_baselink2map(2, 3);

    RCLCPP_INFO(this->get_logger(), "Initializing Kalman filters with position: x=%.3f, y=%.3f, z=%.3f",
                init_x, init_y, init_z);

    // 检查参数数组大小是否有效
    if (kf_param_x_.size() >= 2 && kf_param_y_.size() >= 2 && kf_param_z_.size() >= 2)
    {
        kf_baselink_x_.KalmanFilterInit(kf_param_x_[0], kf_param_x_[1], init_x, 1);
        kf_baselink_y_.KalmanFilterInit(kf_param_y_[0], kf_param_y_[1], init_y, 1);
        kf_baselink_z_.KalmanFilterInit(kf_param_z_[0], kf_param_z_[1], init_z, 1);
        RCLCPP_INFO(this->get_logger(), "Kalman filters initialized: x[%.6f,%.6f], y[%.6f,%.6f], z[%.6f,%.6f]",
                    kf_param_x_[0], kf_param_x_[1], kf_param_y_[0], kf_param_y_[1],
                    kf_param_z_[0], kf_param_z_[1]);
    }
    else
    {
        RCLCPP_ERROR(this->get_logger(), "Invalid Kalman filter parameters! x_size=%zu, y_size=%zu, z_size=%zu",
                     kf_param_x_.size(), kf_param_y_.size(), kf_param_z_.size());
        RCLCPP_ERROR(this->get_logger(), "Kalman filters will NOT be initialized - using default values");
    }

    kalman_filter_odom2map_.KalmanFilterInit(kalman_processVar2_, kalman_estimatedMeasVar2_, init_z, 1);

    loc_initialized_ = true; /// 初始化成功

    /// 健康监测武装：v4.1 从 OK 起跑（启动位姿由 initialpose 人工给定）
    if (loc_health_enable_)
        health_.Arm(this->now().seconds());

    RCLCPP_INFO(this->get_logger(), "Localization initialization complete, Kalman filters ready");

    double fitness = 0;
    auto coordinate_ori = open3d::geometry::TriangleMesh::CreateCoordinateFrame(2.0);
    auto coordinate_loc = open3d::geometry::TriangleMesh::CreateCoordinateFrame(2.0);
    auto coordinate_OBB_scan = open3d::geometry::TriangleMesh::CreateCoordinateFrame(2.0);
    std::shared_ptr<open3d::geometry::PointCloud> pcd_scan(new open3d::geometry::PointCloud);
    std::shared_ptr<open3d::geometry::PointCloud> pcd_scancrop(new open3d::geometry::PointCloud);
    std::shared_ptr<open3d::geometry::PointCloud> pcd_scan2map(new open3d::geometry::PointCloud);
    std::shared_ptr<open3d::geometry::PointCloud> source(new open3d::geometry::PointCloud);
    std::shared_ptr<open3d::geometry::PointCloud> target(new open3d::geometry::PointCloud);
    std::shared_ptr<open3d::geometry::PointCloud> map_coarse_crop(new open3d::geometry::PointCloud);
    std::shared_ptr<open3d::geometry::PointCloud> map_fine_crop(new open3d::geometry::PointCloud);
    std::shared_ptr<open3d::geometry::PointCloud> pcd_submap(new open3d::geometry::PointCloud);
    std::shared_ptr<open3d::geometry::OrientedBoundingBox> OBB_map(new open3d::geometry::OrientedBoundingBox);
    std::shared_ptr<open3d::geometry::OrientedBoundingBox> OBB_scan(new open3d::geometry::OrientedBoundingBox);
    OBB_map->color_ = Eigen::Vector3d(1, 0.5, 0);
    OBB_map->extent_ = Eigen::Vector3d(20, 20, 10);

    OBB_scan->extent_ = Eigen::Vector3d(20, 20, 10);
    OBB_scan->color_ = Eigen::Vector3d(0, 1, 0);
    rclcpp::Time time_current = timestamp_odom_;
    rclcpp::Time time_last = time_current - rclcpp::Duration(3, 0);

    RCLCPP_INFO(this->get_logger(), "time_last: %f", time_last.seconds());
    RCLCPP_INFO(this->get_logger(), "time_current: %f", time_current.seconds());
    int scan_count = 0;

    std::string save_path = "/home/carlos/mount/E/lixin/data/yq_bag/scan_submap/";

    double time_diff_loc = 5;                                     /// 前后两次定位的时间差(s)
    std::chrono::high_resolution_clock::time_point time_last_loc; /// 上次定位的完成时间点
    std::chrono::high_resolution_clock::time_point time_this_loc; /// 当前定位的开始时间点
    double loc_cost = 0;                                          /// 定位耗时(ms)
    while (rclcpp::ok())
    {

        lock_timestamp_.lock();
        time_current = timestamp_odom_;
        lock_timestamp_.unlock();
        auto time_diff_frame = time_current.seconds() - time_last.seconds();
        time_last = time_current;
        if (std::fabs(time_diff_frame) < 1e-6)
        {
            loc_cost = 0.0;
            continue;
        }

        time_this_loc = std::chrono::high_resolution_clock::now();
        time_diff_loc = std::chrono::duration_cast<std::chrono::microseconds>(time_this_loc - time_last_loc).count() / 1000000.0 + loc_cost / 1000.0;

        /// 健康开启且上一拍被拒时缩短等待（只影响节拍，不改变 ICP 逻辑）
        const double loc_period_this = loc_health_enable_ ? health_.PeriodHint(loc_frequence_) : loc_frequence_;
        if (time_diff_loc < loc_period_this)
        {
            int wait_time = int((loc_period_this - time_diff_loc) * 1000);
            open3d::utility::LogInfo("\n\ntime_this_loc: {}, time_last: {},\ntime_diff: {} s, sleep {} ms",
                                     std::chrono::duration_cast<std::chrono::milliseconds>(time_this_loc.time_since_epoch()).count() / 1000.0,
                                     std::chrono::duration_cast<std::chrono::milliseconds>(time_last_loc.time_since_epoch()).count() / 1000.0, time_diff_loc, wait_time);
            std::this_thread::sleep_for(std::chrono::milliseconds(wait_time));
        }
        else
        {
            open3d::utility::LogInfo("\n\ntime_diff:{} s, localization right now", time_diff_loc);
        }
        auto loc_s = std::chrono::high_resolution_clock::now(); /// 开始定位计时

        /// 恢复梯子：每拍 ICP 前尝试一次（准入全部在 health 内判定；
        /// 只在定位线程执行提交，避免与 ICP/initialpose 的写序竞争）。
        /// DEGRADED 走 R1（回 last_good）；LOST 走 R2（有界重定位，会阻塞数秒）。
        if (loc_health_enable_ && loc_recovery_enable_)
            MaybeRunRecovery(this->now().seconds());

        lock_scan_.lock();
        if (pcd_scan_cur_->IsEmpty())
        {
            lock_scan_.unlock();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }
        else
        {
            /// 是否对odom2map进行kalman滤波
            if (filter_odom2map_)
            {
                kalman_filter_odom2map_.inputLatestNoisyMeasurement(mat_odom2map_(2, 3));
                kalman_filter_odom2map_.inputLatestNoisyMeasurement(mat_odom2map_(2, 3)); /// 两次
                mat_odom2map_kalman_ = mat_odom2map_;
                mat_odom2map_kalman_(2, 3) = kalman_filter_odom2map_.getLatestEstimatedMeasurement();
            }
            Eigen::Matrix4d mat_baselink2odom_cur = Eigen::Matrix4d::Identity();
            Eigen::Matrix4d mat_baselink2map_cur = Eigen::Matrix4d::Identity();

            mat_baselink2odom_cur = mat_baselink2odom_;
            mat_baselink2map_cur = mat_baselink2map_;
            *pcd_scan = *pcd_scan_cur_;
            lock_scan_.unlock();
            Eigen::Vector3d cur_loc(mat_baselink2map_cur(0, 3), mat_baselink2map_cur(1, 3), mat_baselink2map_cur(2, 3));
            auto dis_motion = ComputeMotionDis(last_loc_, cur_loc);
            if (dis_motion > dis_updatemap_)
            {
                auto submap_s = std::chrono::high_resolution_clock::now();

                open3d::utility::LogInfo("\n***\n****\n***\n\n\nlast map update loc: x: {}, y: {}, z{},\n\
                now loc: x: {}, y: {}, z{}, 3d distance: {}, now needpdate submap",
                                         last_loc_.x(), last_loc_.y(), last_loc_.z(), cur_loc.x(), cur_loc.y(), cur_loc.z(), dis_motion);
                last_loc_ = cur_loc;
                OBB_map->center_ = mat_baselink2map_cur.block<3, 1>(0, 3);
                OBB_map->R_ = mat_baselink2map_cur.block<3, 3>(0, 0);

                /// 粗地图和精地图
                *map_fine_crop = *pcd_map_fine_->Crop(*OBB_map);

                auto submap_e = std::chrono::high_resolution_clock::now();
                auto submap_cost = std::chrono::duration_cast<std::chrono::microseconds>(submap_e - submap_s).count() / 1000.0;
                RCLCPP_INFO(this->get_logger(), "submap_cost: %f ms", submap_cost);
            }

            OBB_scan->center_ = mat_baselink2odom_cur.block<3, 1>(0, 3);
            OBB_scan->R_ = mat_baselink2odom_cur.block<3, 3>(0, 0);

            auto reg0_s = std::chrono::high_resolution_clock::now();

            Eigen::Matrix4d reg_matrix = Eigen::Matrix4d::Identity();

            lock_mat_odom2map_.lock();
            reg_matrix = mat_odom2map_;
            const Eigen::Matrix4d reg_matrix_seed = reg_matrix; /// 本拍 ICP 种子（算 innovation 用）

            *target = *map_fine_crop;
            open3d::utility::LogInfo("before sample, target size: {}, has normal: {}", target->points_.size(), target->HasNormals() ? "true" : "false");
            if (target->points_.size() > static_cast<size_t>(maxpoints_target_))
            {
                target = target->RandomDownSample(double(maxpoints_target_) / target->points_.size());
            }
            open3d::utility::LogInfo("after sample, target size: {}, has normal: {}", target->points_.size(), target->HasNormals() ? "true" : "false");

            source = pcd_scan->Crop(*OBB_scan);
            open3d::utility::LogInfo("source size: {}, maxpoints_source_: {}", source->points_.size(), maxpoints_source_);
            source = source->VoxelDownSample(voxelsize_fine_);
            open3d::utility::LogInfo("source size after voxel downsample: {}", source->points_.size());
            if (source->points_.size() > static_cast<size_t>(maxpoints_source_))
            {
                source = source->RandomDownSample(double(maxpoints_source_) / source->points_.size());
            }
            open3d::utility::LogInfo("after prerpocess: {}", source->points_.size());
            
            /// Guard 1: target为空说明机器人估计位置漂移出地图范围，跳过本帧
            if (target->IsEmpty())
            {
                open3d::utility::LogWarning("target submap is empty, robot position may be outside map bounds, skip ICP");
                lock_mat_odom2map_.unlock();
                if (loc_health_enable_)
                    health_.OnAttempt(false, 0.0, 0.0, 0.0, this->now().seconds()); // G1 = reject
                time_last_loc = std::chrono::high_resolution_clock::now();
                continue;
            }
            /// Guard 2: source为空则无法配准，跳过本帧
            if (source->IsEmpty())
            {
                open3d::utility::LogWarning("source scan is empty, skip ICP");
                lock_mat_odom2map_.unlock();
                if (loc_health_enable_)
                    health_.OnVoid(this->now().seconds()); // G2 = void（不迁移状态）
                time_last_loc = std::chrono::high_resolution_clock::now();
                continue;
            }
            /// Guard 3: PointToPlane ICP要求target有法向量，缺失时重新估计
            if (!target->HasNormals())
            {
                open3d::utility::LogWarning("target has no normals, re-estimating...");
                target->EstimateNormals(open3d::geometry::KDTreeSearchParamHybrid(voxelsize_fine_ * 2, 30));
            }

            auto reg_result2 = pcd_tools::RegistrationIcp(source, target, voxelsize_fine_ * 2, reg_matrix, 1);
            reg_matrix = reg_result2.transformation_ * reg_matrix;
            auto eva_result2 = open3d::pipelines::registration::EvaluateRegistration(*source, *target, voxelsize_fine_ * 4, reg_matrix);
            /// 给发布的置信度赋值
            loc_fitness_ = eva_result2.fitness_;
            open3d::utility::LogInfo("reg_result.fitness: {}, eva fitness: {}", reg_result2.fitness_, eva_result2.fitness_);
            /// 超过阈值才更新,防止因配准结果有问题而导致定位出问题
            const bool loc_accepted = (loc_fitness_ > threshold_fitness_);
            if (loc_accepted)
            {
                mat_odom2map_ = reg_matrix;
                pose_version_.fetch_add(1);
            }
            lock_mat_odom2map_.unlock();

            /// 健康监测：本拍 attempt 结算（accept/reject），innovation 只记录
            if (loc_health_enable_)
            {
                double innov_m = 0.0;
                double innov_deg = 0.0;
                const Eigen::Matrix4d innov = reg_matrix_seed.inverse() * reg_matrix;
                innov_m = innov.block<3, 1>(0, 3).norm();
                innov_deg = std::fabs(std::atan2(innov(1, 0), innov(0, 0)) * 180.0 / PI);
                health_.OnAttempt(loc_accepted, loc_fitness_, innov_m, innov_deg, this->now().seconds());
                /// R2 确认窗：提交后的第一次主 ICP 接受即为“候选被上游验证”
                health_.OnR2ConfirmAttempt(loc_accepted, this->now().seconds());
                if (loc_accepted)
                {
                    /// last_good = 本拍接受后的 map 位姿（R1 唯一可信回退点）
                    health_.OnAcceptedPose(reg_matrix * mat_baselink2odom_cur,
                                           mat_baselink2odom_cur,
                                           pose_version_.load(), this->now().seconds());
                }
            }

            // save_path
            if (save_scan_)
            {
                pcd_scan->Transform(mat_baselink2odom_cur.inverse());
                pcd_scan2map->Transform(mat_baselink2map_cur.inverse());
                open3d::io::WritePointCloud(save_path + std::to_string(scan_count) + "_ori.ply", *pcd_scan);
                open3d::io::WritePointCloud(save_path + std::to_string(scan_count) + "_crop.ply", *pcd_scan2map);
                scan_count += 1;
            }

            auto loc_e = std::chrono::high_resolution_clock::now(); /// 结束定位计时
            time_last_loc = loc_e;
            loc_cost = std::chrono::duration_cast<std::chrono::microseconds>(loc_e - loc_s).count() / 1000.0;
            RCLCPP_INFO(this->get_logger(), "localization cost: %f ms", loc_cost);
        }
    }
}

void GloabalLocalization::StartLoc()
{
    thread_loc_ = std::thread(&GloabalLocalization::Localization, this);
}

void GloabalLocalization::CallbackCmdVel(const geometry_msgs::msg::Twist::SharedPtr cmd)
{
    if (!loc_health_enable_)
        return;
    /// 只看平面线速度模长与偏航角速度；这里不消费指令、不改变任何控制流，
    /// 只是给健康机一个「车已被命令停住」的独立证据（Δ4）。
    const double lin = std::hypot(cmd->linear.x, cmd->linear.y);
    const double ang = std::fabs(cmd->angular.z);
    health_.OnCmd(lin, ang, this->now().seconds());
}

void GloabalLocalization::CallbackLocStopApplied(const std_msgs::msg::Bool::SharedPtr msg)
{
    if (!loc_health_enable_)
        return;
    /// 桥侧回执只喂健康机的第三条静止支路，不改变任何控制流。
    /// 桥未升级（无 /loc_stop_applied）时该回调永不触发，支路恒 false。
    health_.SetHoldApplied(msg->data, this->now().seconds());
}

void GloabalLocalization::CallbackInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr initialpose)
{
    Eigen::Quaterniond rotation_q(
        initialpose->pose.pose.orientation.w,
        initialpose->pose.pose.orientation.x,
        initialpose->pose.pose.orientation.y,
        initialpose->pose.pose.orientation.z);
    if (rotation_q.norm() < 1e-6)
    {
        RCLCPP_WARN(this->get_logger(), "initialpose quaternion near-zero, keep previous orientation");
        rotation_q = Eigen::Quaterniond(mat_baselink2map_.block<3, 3>(0, 0));
    }
    rotation_q.normalize();

    // /initialpose = map_T_baselink；mat_odom2map_ = map_T_odom
    // map_T_odom = map_T_baselink * inv(odom_T_baselink)
    mat_initialpose_.setIdentity();
    mat_initialpose_.block<3, 3>(0, 0) = rotation_q.matrix();
    mat_initialpose_.block<3, 1>(0, 3) = Eigen::Vector3d(
        initialpose->pose.pose.position.x,
        initialpose->pose.pose.position.y,
        initialpose->pose.pose.position.z);
    // 2D Pose Estimate 常把 z 置 0：保留当前定位高度
    if (std::fabs(mat_initialpose_(2, 3)) < 1e-3 && std::fabs(mat_baselink2map_(2, 3)) > 1e-3)
    {
        mat_initialpose_(2, 3) = mat_baselink2map_(2, 3);
    }

    const Eigen::Matrix4d mat_baselink2odom_snap = mat_baselink2odom_;
    const Eigen::Matrix4d mat_odom2map_new = mat_initialpose_ * mat_baselink2odom_snap.inverse();

    const uint64_t old_version = pose_version_.load();
    Eigen::Matrix4d old_map_T_odom;
    Eigen::Matrix4d old_map_T_base;
    {
        // 留证用的旧 map_T_base 也必须与 R2 提交（CommitRecoveryPose）互斥后再读，
        // 否则并发提交时 Eigen 矩阵可能读到半写状态，留证字段被撕裂。
        std::lock_guard<std::mutex> lk(lock_mat_odom2map_);
        old_map_T_odom = mat_odom2map_;
        old_map_T_base = mat_baselink2map_;
        mat_odom2map_ = mat_odom2map_new;
        mat_odom2map_kalman_ = mat_odom2map_new;
        mat_baselink2map_ = mat_initialpose_;
    }
    last_loc_ = Eigen::Vector3d(0, 0, -5000); // 强制下一轮重裁 submap

    /// 人工重定位 = 已知真值：位姿版本 +1，健康态回到 OK（此前为 DEGRADED/LOST 时同样解除）
    pose_version_.fetch_add(1);
    if (loc_health_enable_)
    {
        /// 留证：点击位姿 + 新旧 map_T_odom / map_T_base（poses{} 里是新值）
        auto ev = MakeIncident("OPERATOR_INITIALPOSE", "manual_initialpose",
                               this->now().seconds());
        ev.Num("click_x", mat_initialpose_(0, 3), 3)
            .Num("click_y", mat_initialpose_(1, 3), 3)
            .Num("click_z", mat_initialpose_(2, 3), 3)
            .Num("click_yaw_deg",
                 std::atan2(mat_initialpose_(1, 0), mat_initialpose_(0, 0)) * 180.0 / PI, 2)
            .Num("old_map_T_odom_x", old_map_T_odom(0, 3), 3)
            .Num("old_map_T_odom_y", old_map_T_odom(1, 3), 3)
            .Num("old_map_T_odom_yaw_deg",
                 std::atan2(old_map_T_odom(1, 0), old_map_T_odom(0, 0)) * 180.0 / PI, 2)
            .Num("old_map_T_base_x", old_map_T_base(0, 3), 3)
            .Num("old_map_T_base_y", old_map_T_base(1, 3), 3)
            .Num("old_map_T_base_yaw_deg",
                 std::atan2(old_map_T_base(1, 0), old_map_T_base(0, 0)) * 180.0 / PI, 2)
            .Int("pose_version_old", static_cast<long long>(old_version))
            .Int("pose_version_new", static_cast<long long>(pose_version_.load()));
        WriteIncident(ev);

        health_.ForceOk(this->now().seconds(), "initialpose");
        PublishLocStatus();
    }

    if (loc_initialized_)
    {
        const double new_x = mat_initialpose_(0, 3);
        const double new_y = mat_initialpose_(1, 3);
        const double new_z = mat_initialpose_(2, 3);
        if (kf_param_x_.size() >= 2 && kf_param_y_.size() >= 2 && kf_param_z_.size() >= 2)
        {
            kf_baselink_x_.KalmanFilterInit(kf_param_x_[0], kf_param_x_[1], new_x, 1);
            kf_baselink_y_.KalmanFilterInit(kf_param_y_[0], kf_param_y_[1], new_y, 1);
            kf_baselink_z_.KalmanFilterInit(kf_param_z_[0], kf_param_z_[1], new_z, 1);
        }
        if (filter_odom2map_)
        {
            kalman_filter_odom2map_.KalmanFilterInit(
                kalman_processVar2_, kalman_estimatedMeasVar2_, mat_odom2map_new(2, 3), 1);
        }
    }

    // 以下仅日志：check = map_T_odom * odom_T_base，应≈click
    const Eigen::Matrix4d check = mat_odom2map_new * mat_baselink2odom_snap;
    RCLCPP_INFO(this->get_logger(),
                "manual reset /initialpose: fitness=%.3f (th=%.3f)  "
                "click=[%.3f %.3f %.3f yaw=%.1fdeg] qxyzw=[%.3f %.3f %.3f %.3f]  "
                "odom_T_base=[%.3f %.3f %.3f]  map_T_odom=[%.3f %.3f %.3f]  "
                "check_base=[%.3f %.3f %.3f]",
                loc_fitness_, confidence_loc_th_,
                mat_initialpose_(0, 3), mat_initialpose_(1, 3), mat_initialpose_(2, 3),
                std::atan2(mat_initialpose_(1, 0), mat_initialpose_(0, 0)) * 180.0 / PI,
                rotation_q.x(), rotation_q.y(), rotation_q.z(), rotation_q.w(),
                mat_baselink2odom_snap(0, 3), mat_baselink2odom_snap(1, 3), mat_baselink2odom_snap(2, 3),
                mat_odom2map_new(0, 3), mat_odom2map_new(1, 3), mat_odom2map_new(2, 3),
                check(0, 3), check(1, 3), check(2, 3));
}

void GloabalLocalization::PublishLocStatus()
{
    if (!loc_health_enable_)
        return;

    const double now = this->now().seconds();
    health_.Evaluate(now);

    /// R2 提交后确认窗超时：候选位姿没被主 ICP 接受，如实升级为恢复失败
    if (health_.TakeR2ConfirmFailed())
    {
        RCLCPP_ERROR(this->get_logger(),
                     "[loc_health] RECOVERY_FAIL(NO_CONFIRM) R2 提交位姿在 %.1f s 窗内未被 ICP 接受，升级恢复失败",
                     loc_recovery_r2_confirm_s_);
        auto ev = MakeIncident("RECOVERY_FAIL", "NO_CONFIRM", now);
        ev.Str("stage", "r2_confirm").Num("confirm_window_s", loc_recovery_r2_confirm_s_, 1);
        WriteIncident(ev);
    }

    /// 迁移事件：立即落日志（DEGRADED=WARN / LOST=ERROR / 回 OK=INFO），并随后发一帧状态
    const auto transitions = health_.DrainTransitions();
    for (const auto &tr : transitions)
    {
        if (tr.to == loc_health::State::LOST)
        {
            RCLCPP_ERROR(this->get_logger(), "[loc_health] %s -> LOST (%s) t=%.3f",
                         loc_health::StateName(tr.from), tr.reason.c_str(), tr.t);
        }
        else if (tr.to == loc_health::State::DEGRADED)
        {
            RCLCPP_WARN(this->get_logger(), "[loc_health] %s -> DEGRADED (%s) t=%.3f",
                        loc_health::StateName(tr.from), tr.reason.c_str(), tr.t);
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "[loc_health] %s -> OK (%s) t=%.3f",
                        loc_health::StateName(tr.from), tr.reason.c_str(), tr.t);
        }

        /// 迁移事件留证：state 用 tr.to（不是「此刻状态」，避免同 tick 多次迁移被抹平）
        const char *ev_name = tr.to == loc_health::State::LOST
                                  ? "LOST_ENTER"
                                  : (tr.to == loc_health::State::DEGRADED ? "DEGRADED_ENTER" : "OK_ENTER");
        auto ev = MakeIncident(ev_name, tr.to, tr.reason, tr.t);
        ev.Str("from_state", loc_health::StateName(tr.from)).Num("t_event", tr.t, 3);
        WriteIncident(ev);
    }

    if (!pub_loc_status_)
        return;

    const loc_health::Snapshot s = health_.Get(now, loc_initialized_, pose_version_.load());

    /// odom 单帧跳变留证（5 s 节流：odom_jump_m 是 5 s 窗内最大值，不节流会连写数条）
    if (s.odom_jump_m > single_frame_jump_m_ && now - last_jump_incident_t_ > 5.0)
    {
        last_jump_incident_t_ = now;
        auto ev = MakeIncident("JUMP_SUSPECT", s.state, "odom_single_frame_jump", now);
        ev.Num("threshold_m", single_frame_jump_m_, 3)
            .Num("odom_net_m", s.odom_net_m, 3)
            .Num("odom_rot_deg", s.odom_rot_deg, 2);
        WriteIncident(ev);
    }

    /// 桥侧锁零（P0-3）：LOST 持续 loc_stop_after_s 才置 true——先给 nav2/门控自己
    /// 的响应机会；定位恢复（非 LOST）立即置 false 交还 nav2。
    /// 锁零期间每拍重发（桥可能晚于 LOST 启动，单边沿会丢）；解除只发一次下降沿。
    if (pub_loc_stop_)
    {
        const bool stop = (s.state == loc_health::State::LOST &&
                           s.state_age_s >= loc_stop_after_s_);
        const int flag = stop ? 1 : 0;
        const bool changed = (flag != loc_stop_published_);
        if (stop || changed)
        {
            std_msgs::msg::Bool m;
            m.data = stop;
            pub_loc_stop_->publish(m);
        }
        if (changed)
        {
            if (stop)
                RCLCPP_ERROR(this->get_logger(),
                             "[loc_stop] LOST held %.1fs -> bridge lock ON (actuator target zeroed; "
                             "nav2 keeps publishing until localization recovers)",
                             s.state_age_s);
            else
                RCLCPP_INFO(this->get_logger(),
                            "[loc_stop] localization %s -> bridge lock OFF (nav2 regained control)",
                            loc_health::StateName(s.state));
            loc_stop_published_ = flag;
        }
    }

    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = this->now();

    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = "open3d_loc/health";
    st.hardware_id = "open3d_loc";
    st.level = loc_health::StateLevel(s.state);

    char head[192];
    std::snprintf(head, sizeof(head), "%s:%s,fitness=%.3f",
                  loc_health::StateName(s.state), s.reason.c_str(), s.fitness);
    st.message = head;

    auto kv = [&st](const std::string &key, const std::string &val)
    {
        diagnostic_msgs::msg::KeyValue item;
        item.key = key;
        item.value = val;
        st.values.push_back(item);
    };
    auto kv_d = [&](const std::string &key, double v, int prec)
    {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%.*f", prec, v);
        kv(key, buf);
    };
    auto kv_i = [&](const std::string &key, long long v) { kv(key, std::to_string(v)); };

    kv("state", loc_health::StateName(s.state));
    kv("reason", s.reason);
    kv_i("armed", s.armed ? 1 : 0);
    kv_i("loc_initialized", s.loc_initialized ? 1 : 0);
    kv_i("data_ok", s.data_ok ? 1 : 0);
    kv_d("state_age_s", s.state_age_s, 3);
    kv_d("degraded_hold_s", s.degraded_hold_s, 3);
    kv_d("fitness", s.fitness, 4);
    kv_d("fitness_med", s.fitness_med, 4);
    kv_i("window_samples", s.window_samples);
    kv_d("accept_rate", s.accept_rate, 4);
    // 边缘接受占比（仅观测）：高值 = 接受棘轮，定位误差可能已在悄悄增长
    kv_d("marginal_accept_frac", s.marginal_accept_frac, 4);
    kv_i("accept_count", s.accept_count);
    kv_i("reject_count", s.reject_count);
    kv_i("reject_streak", s.reject_streak);
    kv_i("accept_streak", s.accept_streak);
    kv_i("fast_retry_count", s.fast_retry_count);
    kv_i("last_attempt_rejected", s.last_attempt_rejected ? 1 : 0);
    kv_d("last_accept_age_s", s.last_accept_age_s, 3);
    kv_d("innov_m", s.innov_m, 4);
    kv_d("innov_deg", s.innov_deg, 3);
    kv_d("odom_travel_m", s.odom_travel_m, 3);
    kv_d("odom_net_m", s.odom_net_m, 3);
    kv_d("odom_rot_deg", s.odom_rot_deg, 3);
    kv_d("odom_jump_m", s.odom_jump_m, 3);
    kv_d("odom_phys_peak_m", s.odom_phys_peak_m, 3);
    kv_d("odom_phys_thr_m", s.odom_phys_thr_m, 3);
    kv_d("odom_speed_mps", s.odom_speed_mps, 3);
    kv_i("still", s.still ? 1 : 0);
    // Δ4 静止两支路：便于现场区分「谁把恢复打开了」（幽灵速度时只会有 still_cmd）
    kv_i("still_odom", s.still_odom ? 1 : 0);
    kv_i("still_cmd", s.still_cmd ? 1 : 0);
    kv_d("cmd_quiet_s", s.cmd_quiet_s, 2);
    // 桥侧锁零回执：第三条独立静止证据（桥未升级则恒 false + age=-1）
    kv_i("still_hold", s.still_hold ? 1 : 0);
    kv_i("hold_applied", s.hold_applied ? 1 : 0);
    kv_d("hold_ack_age_s", s.hold_ack_age_s, 2);
    kv_i("pose_version", static_cast<long long>(s.pose_version));
    kv_d("map_T_base_x", s.map_T_base_x, 3);
    kv_d("map_T_base_y", s.map_T_base_y, 3);
    kv_d("map_T_base_yaw_deg", s.map_T_base_yaw_deg, 2);

    /// 恢复梯子（R1）可观测字段：为什么没恢复 / 恢复了几次 / last_good 多旧
    kv_i("recovery_enabled", s.recovery_enabled ? 1 : 0);
    kv_i("r1_enabled", s.r1_enabled ? 1 : 0);
    kv_i("recovering", s.recovering ? 1 : 0);
    kv_i("r1_attempts", s.r1_attempts);
    kv_i("last_good_valid", s.last_good_valid ? 1 : 0);
    kv_d("last_good_age_s", s.last_good_age_s, 3);
    kv_d("last_r1_age_s", s.last_r1_age_s, 3);
    kv("r1_block_reason", s.r1_block_reason);

    /// 恢复梯子（R2）可观测字段：窗口是否已用/剩余、抽取次数、确认窗与阻塞原因
    kv_i("r2_enabled", s.r2_enabled ? 1 : 0);
    kv("recovery_stage", s.recovery_stage);
    kv_i("r2_window_open", s.r2_window_open ? 1 : 0);
    kv_d("r2_window_remaining_s", s.r2_window_remaining_s, 2);
    kv_i("r2_draws", s.r2_draws);
    kv_d("r2_confirm_remaining_s", s.r2_confirm_remaining_s, 2);
    kv("r2_block_reason", s.r2_block_reason);

    /// 恢复梯子（R3）可观测字段：FAST-LIO 清图复位的次数/阻塞原因/复位后抑制窗
    kv_i("r3_enabled", s.r3_enabled ? 1 : 0);
    kv_i("r3_attempts", s.r3_attempts);
    kv_d("last_r3_age_s", s.last_r3_age_s, 2);
    kv("r3_block_reason", s.r3_block_reason);
    kv_i("reset_suppressed", s.reset_suppressed ? 1 : 0);
    kv_d("reset_suppress_remaining_s", s.reset_suppress_remaining_s, 2);
    kv_i("r3_reanchored", s.r3_reanchored ? 1 : 0);
    kv_d("r3_reanchor_confirm_remaining_s", s.r3_reanchor_confirm_remaining_s, 2);
    kv_i("pending_clean_reset", s.pending_clean_reset ? 1 : 0);
    kv_i("clean_reset_count", s.clean_reset_count);
    // 桥侧锁零当前发布值（观测用；-1=从未发布，桥未接锁）
    kv_i("loc_stop", loc_stop_published_);

    arr.status.push_back(st);
    pub_loc_status_->publish(arr);
}

bool GloabalLocalization::TryRecoveryR1(double now)
{
    /// 同一份 odom 快照既做准入判定又参与提交：避免两者之间 odom 变化，
    /// 导致“按 A 判定、按 B 计算”的位姿不一致。odom 回调与定位线程对
    /// mat_baselink2odom_ 的读写沿用现有模式（单写单读、8 字节对齐矩阵拷贝），
    /// 这里不引入新的锁序。
    const Eigen::Matrix4d odom_T_base = mat_baselink2odom_;
    const uint64_t ver = pose_version_.load();

    const loc_health::R1Decision d = health_.EvaluateR1(odom_T_base, ver, now);
    if (!d.ok)
        return false;

    {
        auto ev = MakeIncident("RECOVERY_ATTEMPT", "r1_last_good", now);
        ev.Str("stage", "r1")
            .Num("seed_map_T_odom_x", d.map_T_odom(0, 3), 3)
            .Num("seed_map_T_odom_y", d.map_T_odom(1, 3), 3)
            .Num("odom_T_base_x", odom_T_base(0, 3), 3)
            .Num("odom_T_base_y", odom_T_base(1, 3), 3)
            .Int("expected_version", static_cast<long long>(ver))
            .Num("last_good_age_s", health_.Get(now, loc_initialized_, ver).last_good_age_s, 2);
        WriteIncident(ev);
    }

    if (!CommitRecoveryPose(d.map_T_odom, odom_T_base, "R1", ver))
    {
        /// 版本在判定与提交之间被其他写入者（ICP 接受 / initialpose）改掉，
        /// 放弃本次提交；下一拍重新判定（通常是 version_changed）。
        RCLCPP_WARN(this->get_logger(),
                    "[loc_recovery] R1 commit skipped: pose_version changed (%llu -> %llu)",
                    (unsigned long long)ver, (unsigned long long)pose_version_.load());
        auto ev = MakeIncident("RECOVERY_FAIL", "commit_version_changed",
                               this->now().seconds());
        ev.Str("stage", "r1")
            .Int("expected_version", static_cast<long long>(ver))
            .Int("actual_version", static_cast<long long>(pose_version_.load()));
        WriteIncident(ev);
        return false;
    }

    {
        auto ev = MakeIncident("RECOVERY_COMMIT", "r1_last_good", this->now().seconds());
        ev.Str("stage", "r1")
            .Int("old_version", static_cast<long long>(ver))
            .Int("new_version", static_cast<long long>(pose_version_.load()))
            .Num("map_T_odom_x", d.map_T_odom(0, 3), 3)
            .Num("map_T_odom_y", d.map_T_odom(1, 3), 3);
        WriteIncident(ev);
    }
    return true;
}

bool GloabalLocalization::CommitRecoveryPose(const Eigen::Matrix4d &map_T_odom_new,
                                             const Eigen::Matrix4d &odom_T_base,
                                             const std::string &reason,
                                             uint64_t expected_version,
                                             bool is_r2,
                                             bool is_r3,
                                             bool is_clean_reset,
                                             double r2_corr_m,
                                             double r2_corr_deg,
                                             double reset_barrier_stamp)
{
    /// 提交契约（plan §5.7）：版本校验 -> 写两个 odom2map -> 派生 baselink2map
    /// -> 版本 +1 -> KF 重锚 -> 强制下一拍重裁子图 -> 健康侧登记。
    /// 全部在 lock_mat_odom2map_ 内完成，与 ICP 接受 / initialpose / odom 回调互斥。
    std::lock_guard<std::mutex> lk(lock_mat_odom2map_);
    if (pose_version_.load() != expected_version)
        return false;

    if (reset_barrier_stamp > -1e8)
    {
        reset_min_stamp_.store(reset_barrier_stamp);
        mat_baselink2odom_ = odom_T_base;
    }

    const Eigen::Matrix4d map_T_base_new = map_T_odom_new * odom_T_base;
    mat_odom2map_ = map_T_odom_new;
    mat_odom2map_kalman_ = map_T_odom_new;
    mat_baselink2map_ = map_T_base_new;
    const uint64_t new_version = pose_version_.fetch_add(1) + 1;

    /// KF 用新位姿重锚，否则过渡期会被旧锚点慢慢拉回旧位置
    if (loc_initialized_)
    {
        if (kf_param_x_.size() >= 2 && kf_param_y_.size() >= 2 && kf_param_z_.size() >= 2)
        {
            kf_baselink_x_.KalmanFilterInit(kf_param_x_[0], kf_param_x_[1], map_T_base_new(0, 3), 1);
            kf_baselink_y_.KalmanFilterInit(kf_param_y_[0], kf_param_y_[1], map_T_base_new(1, 3), 1);
            kf_baselink_z_.KalmanFilterInit(kf_param_z_[0], kf_param_z_[1], map_T_base_new(2, 3), 1);
        }
        if (filter_odom2map_)
        {
            kalman_filter_odom2map_.KalmanFilterInit(
                kalman_processVar2_, kalman_estimatedMeasVar2_, map_T_odom_new(2, 3), 1);
        }
    }

    /// 哨兵：下一拍定位循环必定判定“需要重裁子图”，恢复立即生效而非等机器人走动
    last_loc_ = Eigen::Vector3d(0, 0, -5000);

    const double t_commit = this->now().seconds();
    if (is_clean_reset)
        health_.OnCleanResetCommitted(map_T_base_new, odom_T_base, new_version, t_commit);
    else if (is_r3)
        /// R3 重锚：刷新 last_good + 开主 ICP 确认宽限；不扣 R1 预算、不置 r2_committed_。
        health_.OnR3ReanchorCommitted(map_T_base_new, odom_T_base, new_version, t_commit);
    else if (is_r2)
        health_.OnR2Committed(map_T_base_new, odom_T_base, new_version, t_commit,
                              r2_corr_m, r2_corr_deg);
    else
        health_.OnRecoveryCommitted(map_T_base_new, odom_T_base, new_version, t_commit);

    RCLCPP_WARN(this->get_logger(),
                "[loc_recovery] %s commit: map_T_base=[%.3f %.3f %.3f yaw=%.1fdeg] "
                "odom_T_base=[%.3f %.3f] pose_version %llu -> %llu",
                reason.c_str(),
                map_T_base_new(0, 3), map_T_base_new(1, 3), map_T_base_new(2, 3),
                std::atan2(map_T_base_new(1, 0), map_T_base_new(0, 0)) * 180.0 / PI,
                odom_T_base(0, 3), odom_T_base(1, 3),
                (unsigned long long)expected_version, (unsigned long long)new_version);
    return true;
}

void GloabalLocalization::MaybeRunRecovery(double now)
{
    /// 阶梯：R1（若可用）→ R2 窗口 → R3（若可用）→ R2 新窗口 → R4。
    /// 各级准入在 health 内判定：
    /// - R1 只在最后好位姿仍可信时成立；
    /// - R2 只在 LOST 开一次窗口（窗口内背靠背重抽，主线 ICP 整窗让位）；
    /// - R3 只在 R2 窗口已到点 + last_good 够新 + 静止时成立（服务不可用则跳过），
    ///   复位成功后 health 重开一个 R2 窗口。
    /// 本拍一旦 R1 提交或 R3 已发起，就不再评估后续梯级（R2 会阻塞数秒）。
    /// P1：若此前 R2 发生了大幅纠偏，且现已回到 OK 并物理停稳，先做一次 0.2 s 归零清图
    if (TryCleanResetAfterR2(now))
        return;
    if (TryRecoveryR1(now))
        return;
    if (TryRecoveryR3(now))
        return;
    TryRecoveryR2(now);

    /// LOST 但等不到静止窗：恢复梯子只能等机器停稳。10 s 节流留证一条，
    /// 复盘时能回答「为什么一直没恢复」而不是只看日志无从下手。
    const loc_health::Snapshot s = health_.Get(now, loc_initialized_, pose_version_.load());
    if (s.state == loc_health::State::LOST && !s.still &&
        now - last_deferred_incident_t_ > 10.0)
    {
        last_deferred_incident_t_ = now;
        auto ev = MakeIncident("DEFERRED_NO_STATIC", s.state,
                               "recovery_deferred_no_static_window", now);
        ev.Num("odom_speed_mps", s.odom_speed_mps, 3)
            .Num("odom_net_m", s.odom_net_m, 3)
            .Num("last_accept_age_s", s.last_accept_age_s, 2)
            .Num("last_good_age_s", s.last_good_age_s, 2)
            .Str("recovery_stage", s.recovery_stage);
        WriteIncident(ev);
    }
}

std::shared_ptr<open3d::geometry::PointCloud> GloabalLocalization::CropMapAround(
    const std::shared_ptr<open3d::geometry::PointCloud> &map,
    const Eigen::Matrix4d &T_map_base, double radius_m, int &raw_points)
{
    raw_points = 0;
    if (!map || map->IsEmpty())
        return std::make_shared<open3d::geometry::PointCloud>();

    open3d::geometry::OrientedBoundingBox obb;
    obb.center_ = T_map_base.block<3, 1>(0, 3);
    obb.R_ = T_map_base.block<3, 3>(0, 0);
    obb.extent_ = Eigen::Vector3d(2.0 * radius_m, 2.0 * radius_m, 10.0);
    raw_points = static_cast<int>(map->points_.size());
    return std::make_shared<open3d::geometry::PointCloud>(*map->Crop(obb));
}

std::shared_ptr<open3d::geometry::PointCloud> GloabalLocalization::MakeR2Source(
    const std::shared_ptr<open3d::geometry::PointCloud> &scan,
    const Eigen::Matrix4d &odom_T_base)
{
    if (!scan || scan->IsEmpty())
        return std::make_shared<open3d::geometry::PointCloud>();

    /// 与常规 ICP 的 source 同口径：odom 系下以机身为心裁 20x20x10（遮挡/杂点先切掉），
    /// 再用精体素降采样 + 限点，保证 R2 重定位的耗时与常规 ICP 同量级。
    open3d::geometry::OrientedBoundingBox obb;
    obb.center_ = odom_T_base.block<3, 1>(0, 3);
    obb.R_ = odom_T_base.block<3, 3>(0, 0);
    obb.extent_ = Eigen::Vector3d(20.0, 20.0, 10.0);

    auto source = std::make_shared<open3d::geometry::PointCloud>(*scan->Crop(obb));
    if (source->IsEmpty())
        return source;
    source = source->VoxelDownSample(voxelsize_fine_);
    if (source && source->points_.size() > static_cast<size_t>(maxpoints_source_))
        source = source->RandomDownSample(double(maxpoints_source_) / source->points_.size());
    return source;
}

bool GloabalLocalization::R2PoseSane(const Eigen::Matrix4d &map_T_base,
                                     const Eigen::Matrix4d &candidate_map_T_odom,
                                     std::string &why) const
{
    /// 室内地面导航的几何先验：map 与 odom 都是 Z 朝上。
    /// 1) 候选给出的机身绝对姿态必须近似直立（挡掉翻过来的高分假峰）；
    /// 2) 候选 map_T_odom 自身的 roll/pitch 不得超过 60°（挡掉“斜着贴上墙”的解）；
    /// 3) 候选机身位置必须落在整图 AABB 外扩 margin 之内（不把位姿送到图外）。
    auto rp_deg = [](const Eigen::Matrix3d &R, double &roll, double &pitch) {
        roll = std::atan2(R(2, 1), R(2, 2)) * 180.0 / PI;
        const double s = std::max(-1.0, std::min(1.0, -R(2, 0)));
        pitch = std::asin(s) * 180.0 / PI;
    };

    double roll = 0.0, pitch = 0.0;
    rp_deg(map_T_base.block<3, 3>(0, 0), roll, pitch);
    if (std::fabs(roll) > max_init_roll_deg_ || std::fabs(pitch) > max_init_pitch_deg_)
    {
        why = "not_upright(roll=" + std::to_string(roll) + ",pitch=" + std::to_string(pitch) + ")";
        return false;
    }

    rp_deg(candidate_map_T_odom.block<3, 3>(0, 0), roll, pitch);
    if (std::fabs(roll) > 60.0 || std::fabs(pitch) > 60.0)
    {
        why = "candidate_rotated(roll=" + std::to_string(roll) + ",pitch=" + std::to_string(pitch) + ")";
        return false;
    }

    if (!pcd_map_ori_ || pcd_map_ori_->IsEmpty())
    {
        why = "no_map";
        return false;
    }
    const open3d::geometry::AxisAlignedBoundingBox aabb = pcd_map_ori_->GetAxisAlignedBoundingBox();
    const Eigen::Vector3d p = map_T_base.block<3, 1>(0, 3);
    const double margin = loc_recovery_r2_map_margin_m_;
    if (p.x() < aabb.min_bound_.x() - margin || p.x() > aabb.max_bound_.x() + margin ||
        p.y() < aabb.min_bound_.y() - margin || p.y() > aabb.max_bound_.y() + margin)
    {
        why = "outside_map";
        return false;
    }
    return true;
}

void GloabalLocalization::TryRecoveryR2(double now)
{
    /// R2 = LOST 后的整窗重定位：
    /// 1) 准入：仅 LOST + 恢复/R2 开关 + 本回合窗口未用尽（health 内判定）；
    /// 2) 开窗：幂等——窗口已开且未到点时返回原截止时刻，跨拍续抽；
    /// 3) 窗口内背靠背抽取：首抽用贴 odom 的局部粗图（过小自动回退整图），
    ///    之后整图；每抽各取一次快照，任一配准级被拒立即重抽；
    /// 4) 到点即止、不按次数预算：LOST 下主线 innovation 闸关闭时会接受漂移位姿
    ///    假回 OK，故主线 ICP 整窗让位；窗口结束交接 R3。
    const loc_health::R2Decision d = health_.EvaluateR2(now);
    if (!d.ok)
        return;

    const double deadline = health_.BeginR2Window(now);
    if (deadline < 0.0)
        return;

    if (d.reason == "ok")
        RCLCPP_WARN(this->get_logger(),
                    "[loc_recovery] R2 window open: %.1fs (main ICP yields for the window)",
                    loc_recovery_r2_window_s_);

    int draws = 0;
    bool exhausted = false;
    while (rclcpp::ok())
    {
        const double t_draw = this->now().seconds();
        if (t_draw > deadline)
        {
            exhausted = true;
            break;
        }
        const bool global = draws > 0; // 首抽局部（快）；之后整图（免被漂移种子带偏）
        if (!health_.BeginR2Draw(global, t_draw))
            return; // 已提交 / 已离开 LOST：本回合结束
        ++draws;
        if (RunR2Draw(global, t_draw, draws))
            return; // 已提交，health 已进确认窗
    }
    if (!exhausted)
        return;

    health_.OnR2AttemptFailed("window_exhausted");
    RCLCPP_WARN(this->get_logger(),
                "[loc_recovery] R2 window exhausted (%d draws): hand over to R3",
                health_.R2DrawCount());
    auto ev = MakeIncident("RECOVERY_FAIL", "window_exhausted", this->now().seconds());
    ev.Str("stage", "r2_window")
        .Int("draws", health_.R2DrawCount())
        .Num("window_s", loc_recovery_r2_window_s_, 1);
    WriteIncident(ev);
}

bool GloabalLocalization::RunR2Draw(bool global, double now, int draw_index)
{
    /// 每抽各取一次快照：odom 位姿 / 版本 / 当前 map_T_odom / 扫描。长耗时配准
    /// 期间别的写入者（ICP 接受 / initialpose）若改了版本，提交前会放弃本次。
    const Eigen::Matrix4d odom_T_base = mat_baselink2odom_;
    const uint64_t ver = pose_version_.load();

    Eigen::Matrix4d map_T_odom0 = Eigen::Matrix4d::Identity();
    {
        std::lock_guard<std::mutex> lk(lock_mat_odom2map_);
        map_T_odom0 = mat_odom2map_;
    }
    const Eigen::Matrix4d map_T_base0 = map_T_odom0 * odom_T_base;

    const double t_start = this->now().seconds();

    std::shared_ptr<open3d::geometry::PointCloud> scan(new open3d::geometry::PointCloud);
    {
        std::lock_guard<std::mutex> lk(lock_scan_);
        if (pcd_scan_cur_->IsEmpty())
        {
            health_.OnR2AttemptFailed("no_scan");
            auto ev = MakeIncident("RECOVERY_FAIL", "no_scan", this->now().seconds());
            ev.Str("stage", "r2_precheck").Int("draw", draw_index);
            WriteIncident(ev);
            // 无扫描时不让窗口空转：让出一拍，下一拍再续抽
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            return false;
        }
        *scan = *pcd_scan_cur_;
    }

    std::shared_ptr<open3d::geometry::PointCloud> source = MakeR2Source(scan, odom_T_base);
    if (!source || source->points_.size() < 100)
    {
        health_.OnR2AttemptFailed("source_too_small");
        auto ev = MakeIncident("RECOVERY_FAIL", "source_too_small", this->now().seconds());
        ev.Str("stage", "r2_precheck").Int("draw", draw_index)
            .Int("source_points", source ? static_cast<long long>(source->points_.size()) : 0);
        WriteIncident(ev);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        return false;
    }

    bool mode_global = global;
    auto fail = [&](const std::string &reason) {
        health_.OnR2AttemptFailed(reason);
        const double elapsed = this->now().seconds() - t_start;
        RCLCPP_WARN(this->get_logger(),
                    "[loc_recovery] R2 %s draw #%d failed: %s (elapsed %.1fs)",
                    mode_global ? "GLOBAL" : "LOCAL", draw_index, reason.c_str(), elapsed);
        // 钟在阻塞后重取：now 是发起配准前的时刻（F2 审计口径）
        auto ev = MakeIncident("RECOVERY_FAIL", reason, this->now().seconds());
        ev.Str("stage", mode_global ? "r2_global" : "r2_local")
            .Int("draw", draw_index)
            .Num("elapsed_s", elapsed, 2);
        WriteIncident(ev);
        return false;
    };

    RCLCPP_WARN(this->get_logger(),
                "[loc_recovery] R2 %s start: source=%zu pts, seed map_T_base=[%.2f %.2f %.1fdeg]",
                mode_global ? "GLOBAL" : "LOCAL", source->points_.size(),
                map_T_base0(0, 3), map_T_base0(1, 3),
                std::atan2(map_T_base0(1, 0), map_T_base0(0, 0)) * 180.0 / PI);

    // ---- 粗图目标：局部以当前位姿为心裁图；裁出来太小（或本来走全局）就用整张粗图 ----
    std::shared_ptr<open3d::geometry::PointCloud> target;
    if (!mode_global)
    {
        int raw_points = 0;
        target = CropMapAround(pcd_map_coarse_, map_T_base0,
                               loc_recovery_r2_target_radius_m_, raw_points);
        if (target->points_.size() < 5000)
        {
            RCLCPP_WARN(this->get_logger(),
                        "[loc_recovery] R2 local crop too small (%zu pts from %d), fallback to full coarse map",
                        target->points_.size(), raw_points);
            mode_global = true;
        }
    }
    if (mode_global)
        target = std::make_shared<open3d::geometry::PointCloud>(*pcd_map_coarse_);
    if (target->points_.size() > static_cast<size_t>(maxpoints_target_))
        target = target->RandomDownSample(double(maxpoints_target_) / target->points_.size());

    if (target->IsEmpty())
        return fail("target_empty");

    /// 留证：真正开始配准（此时 mode_global 已是「局部裁图回退后」的有效档位）
    {
        auto ev = MakeIncident("RECOVERY_ATTEMPT", "r2_bounded", now);
        ev.Str("stage", mode_global ? "r2_global" : "r2_local")
            .Str("requested_mode", global ? "global" : "local")
            .Bool("fallback_to_global", !global && mode_global)
            .Int("draw", draw_index)
            .Num("seed_map_T_base_x", map_T_base0(0, 3), 3)
            .Num("seed_map_T_base_y", map_T_base0(1, 3), 3)
            .Num("seed_map_T_base_yaw_deg",
                 std::atan2(map_T_base0(1, 0), map_T_base0(0, 0)) * 180.0 / PI, 2)
            .Int("snap_version", static_cast<long long>(ver))
            .Int("source_points", static_cast<long long>(source->points_.size()))
            .Int("target_points", static_cast<long long>(target->points_.size()));
        WriteIncident(ev);
    }

    /// FPFH 的距离域和体素域要保持一致：跟启动全局搜索一样取 max(voxelsize_fine_, 0.2)
    const float reg_voxel = static_cast<float>(voxelsize_fine_ > 0.2 ? voxelsize_fine_ : 0.2);
    const double verify_max_trans_m = 0.5;
    const double verify_max_yaw_rad = 15.0 * PI / 180.0;

    // ---- 级 A：粗图 FPFH（全局搜索），门限 = 启动同源阈值 ----
    pcd_tools::Open3dRegistration reg_a;
    reg_a.source_ori = source;
    reg_a.target_ori = target;
    reg_a.initial_matrix = map_T_odom0; // odom->map 的当前估计（source 在 odom 系）
    reg_a.voxel_size = reg_voxel;
    reg_a.icp_method = 1;
    reg_a.icp_iteration = 50;
    reg_a.use_fpfh = true;
    reg_a.use_icp = true;
    const bool a_ok = reg_a.RegistrationPipeline();
    const double fit_a = a_ok ? reg_a.overlap : 0.0;
    const Eigen::Matrix4d M_a = reg_a.GetFinalMatrix();
    RCLCPP_INFO(this->get_logger(),
                "[loc_recovery] R2 A(FPFH): ok=%d fitness=%.3f gate=%.3f cost=%.0f ms",
                (int)a_ok, fit_a, loc_recovery_r2_fpfh_fitness_,
                (this->now().seconds() - t_start) * 1000.0);

    if (!a_ok || fit_a <= loc_recovery_r2_fpfh_fitness_)
        return fail("fpfh_below_threshold");

    // ---- 级 B：粗图 ICP-only 复核（不做全局重搜），排除 FPFH 抬起来的假峰 ----
    pcd_tools::Open3dRegistration reg_b;
    reg_b.source_ori = source;
    reg_b.target_ori = target;
    reg_b.initial_matrix = M_a;
    reg_b.voxel_size = reg_voxel;
    reg_b.icp_method = 1;
    reg_b.icp_iteration = 50;
    reg_b.use_fpfh = false;
    reg_b.use_icp = true;
    const bool b_ok = reg_b.RegistrationPipeline();
    const double fit_b = b_ok ? reg_b.overlap : 0.0;
    const Eigen::Matrix4d M_b = reg_b.GetFinalMatrix();
    RCLCPP_INFO(this->get_logger(),
                "[loc_recovery] R2 B(ICP verify): ok=%d fitness=%.3f gate=%.3f cost=%.0f ms",
                (int)b_ok, fit_b, loc_recovery_r2_icp_fitness_,
                (this->now().seconds() - t_start) * 1000.0);

    if (!b_ok || fit_b <= loc_recovery_r2_icp_fitness_)
        return fail("icp_verify_below_threshold");

    {
        const Eigen::Matrix4d delta = M_a.inverse() * M_b;
        const double dist_xy = std::hypot(delta(0, 3), delta(1, 3));
        const double yaw_delta = std::atan2(delta(1, 0), delta(0, 0));
        if (dist_xy > verify_max_trans_m || std::fabs(yaw_delta) > verify_max_yaw_rad)
        {
            char buf[128];
            std::snprintf(buf, sizeof(buf), "verify_pose_jump(dxy=%.2fm,yaw=%.1fdeg)",
                          dist_xy, yaw_delta * 180.0 / PI);
            return fail(buf);
        }
    }

    // ---- 级 C：精图 ICP 确认（A2 精度保证）：只有精图 + 精体素评分的候选才算数 ----
    const Eigen::Matrix4d map_T_base_b = M_b * odom_T_base;
    int raw_fine = 0;
    std::shared_ptr<open3d::geometry::PointCloud> target_fine =
        CropMapAround(pcd_map_fine_, map_T_base_b, loc_recovery_r2_fine_radius_m_, raw_fine);
    if (target_fine->IsEmpty())
        return fail("fine_crop_empty");
    if (target_fine->points_.size() > static_cast<size_t>(maxpoints_target_))
        target_fine = target_fine->RandomDownSample(double(maxpoints_target_) / target_fine->points_.size());

    pcd_tools::Open3dRegistration reg_c;
    reg_c.source_ori = source;
    reg_c.target_ori = target_fine;
    reg_c.initial_matrix = M_b;
    reg_c.voxel_size = static_cast<float>(voxelsize_fine_);
    reg_c.icp_method = 1;
    reg_c.icp_iteration = 30;
    reg_c.use_fpfh = false;
    reg_c.use_icp = true;
    const bool c_ok = reg_c.RegistrationPipeline();
    const Eigen::Matrix4d M_c = reg_c.GetFinalMatrix();
    /// 与常规 ICP 验收同口径：voxelsize_fine_*4 的 overlap 对 threshold_fitness_
    const auto ev_c = open3d::pipelines::registration::EvaluateRegistration(
        *source, *target_fine, voxelsize_fine_ * 4, M_c);
    const double fit_c = c_ok ? ev_c.fitness_ : 0.0;
    RCLCPP_INFO(this->get_logger(),
                "[loc_recovery] R2 C(fine ICP): ok=%d fitness=%.3f gate=%.3f crop=%zu/%d cost=%.0f ms",
                (int)c_ok, fit_c, threshold_fitness_, target_fine->points_.size(), raw_fine,
                (this->now().seconds() - t_start) * 1000.0);

    if (!c_ok || fit_c <= threshold_fitness_)
        return fail("fine_below_threshold");

    {
        const Eigen::Matrix4d delta = M_b.inverse() * M_c;
        const double dist_xy = std::hypot(delta(0, 3), delta(1, 3));
        const double yaw_delta = std::atan2(delta(1, 0), delta(0, 0));
        if (dist_xy > verify_max_trans_m || std::fabs(yaw_delta) > verify_max_yaw_rad)
        {
            char buf[128];
            std::snprintf(buf, sizeof(buf), "fine_pose_jump(dxy=%.2fm,yaw=%.1fdeg)",
                          dist_xy, yaw_delta * 180.0 / PI);
            return fail(buf);
        }
    }

    const Eigen::Matrix4d map_T_base_final = M_c * odom_T_base;
    std::string why;
    if (!R2PoseSane(map_T_base_final, M_c, why))
        return fail("pose_insane:" + why);

    /// 判定到提交之间可能被别的写入者（ICP 接受 / initialpose）改版本：放弃本次
    if (pose_version_.load() != ver)
        return fail("version_changed");

    /// 计算本次 R2 纠偏幅度（相对 R2 前的漂移位姿），用于 P1 判定是否需回 OK 停稳后主动清图
    Eigen::Matrix4d map_T_base_before;
    {
        std::lock_guard<std::mutex> lk(lock_mat_odom2map_);
        map_T_base_before = mat_baselink2map_;
    }
    const double corr_m = std::hypot(map_T_base_final(0, 3) - map_T_base_before(0, 3),
                                     map_T_base_final(1, 3) - map_T_base_before(1, 3));
    const double yaw_before = std::atan2(map_T_base_before(1, 0), map_T_base_before(0, 0));
    const double yaw_final = std::atan2(map_T_base_final(1, 0), map_T_base_final(0, 0));
    double corr_deg = (yaw_final - yaw_before) * 180.0 / PI;
    while (corr_deg > 180.0)
        corr_deg -= 360.0;
    while (corr_deg < -180.0)
        corr_deg += 360.0;
    corr_deg = std::fabs(corr_deg);

    if (!CommitRecoveryPose(M_c, odom_T_base, mode_global ? "R2_GLOBAL" : "R2_LOCAL",
                            ver, /*is_r2=*/true, /*is_r3=*/false, /*is_clean_reset=*/false,
                            corr_m, corr_deg))
    {
        health_.OnR2AttemptFailed("commit_version_changed");
        auto ev = MakeIncident("RECOVERY_FAIL", "commit_version_changed",
                               this->now().seconds());
        ev.Str("stage", mode_global ? "r2_global" : "r2_local")
            .Int("draw", draw_index)
            .Int("expected_version", static_cast<long long>(ver))
            .Int("actual_version", static_cast<long long>(pose_version_.load()));
        WriteIncident(ev);
        return false;
    }

    {
        auto ev = MakeIncident("RECOVERY_COMMIT", "r2_bounded", this->now().seconds());
        ev.Str("stage", mode_global ? "r2_global" : "r2_local")
            .Int("draw", draw_index)
            .Int("old_version", static_cast<long long>(ver))
            .Int("new_version", static_cast<long long>(pose_version_.load()))
            .Num("corr_m", corr_m, 3)
            .Num("corr_deg", corr_deg, 2)
            .Num("fitness_a", fit_a, 4)
            .Num("fitness_b", fit_b, 4)
            .Num("fitness_c", fit_c, 4)
            .Num("gate_a", loc_recovery_r2_fpfh_fitness_, 4)
            .Num("gate_b", loc_recovery_r2_icp_fitness_, 4)
            .Num("gate_c", threshold_fitness_, 4)
            .Num("map_T_base_x", map_T_base_final(0, 3), 3)
            .Num("map_T_base_y", map_T_base_final(1, 3), 3)
            .Num("map_T_base_yaw_deg",
                 std::atan2(map_T_base_final(1, 0), map_T_base_final(0, 0)) * 180.0 / PI, 2)
            .Num("elapsed_s", this->now().seconds() - t_start, 2)
            .Num("confirm_window_s", loc_recovery_r2_confirm_s_, 1);
        WriteIncident(ev);
    }

    RCLCPP_WARN(this->get_logger(),
                "[loc_recovery] R2 %s draw #%d committed in %.1fs: "
                "map_T_base=[%.3f %.3f yaw=%.1fdeg] "
                "fitness A=%.3f B=%.3f C=%.3f (confirm window %.1fs)",
                mode_global ? "GLOBAL" : "LOCAL", draw_index,
                this->now().seconds() - t_start,
                map_T_base_final(0, 3), map_T_base_final(1, 3),
                std::atan2(map_T_base_final(1, 0), map_T_base_final(0, 0)) * 180.0 / PI,
                fit_a, fit_b, fit_c, loc_recovery_r2_confirm_s_);
    return true;
}

bool GloabalLocalization::TryRecoveryR3(double now)
{
    /// 准入（plan §5.6）：LOST + 静止 + odom 新鲜 + R1 已试过 + R2_local 预算用尽 +
    /// last_good 龄期 ≤ loc_recovery_r3_max_age_s。全部在 health 内判定。
    const loc_health::R3Decision d = health_.EvaluateR3(now);
    if (!d.ok)
        return false;
    if (!cli_fastlio_reset_pose_)
        return false;

    if (!cli_fastlio_reset_pose_->service_is_ready())
    {
        /// 服务不在不扣预算：这不是「复位试过一次」，只是本轮暂时做不了。
        /// 返回 false 让 R2 全局梯级照常评估；下一拍仍会先判 R3。
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "[loc_recovery] R3 skipped: %s not ready "
                             "(FAST-LIO down or reset service missing)",
                             cli_fastlio_reset_pose_->get_service_name());
        return false;
    }

    if (!health_.BeginR3Attempt(now))
        return false;

    {
        auto ev = MakeIncident("RECOVERY_ATTEMPT", "r3_fastlio_reset", now);
        ev.Str("stage", "r3")
            .Bool("set_pose", true)
            .Bool("clear_map", true)
            .Num("timeout_s", loc_recovery_r3_timeout_s_, 1);
        WriteIncident(ev);
    }

    /// 归零复位：pos/rot/vel/ba/bg/ikd-Tree 全部清零到原点，避免在发散后的几百米外、
    /// 歪斜坐标系里重建局部图；同步在锁内升时间戳闸门并按 odom_post=I*T_imu2base^-1 重锚。
    auto req = std::make_shared<fast_lio::srv::ResetPose::Request>();
    req->set_pose = true;
    req->x = req->y = req->z = 0.0;
    req->roll = req->pitch = req->yaw = 0.0;
    req->clear_map = true;
    req->max_speed_mps = 0.0;

    RCLCPP_WARN(this->get_logger(),
                "[loc_recovery] R3 start: FAST-LIO origin reset+clear (set_pose=true -> 0, "
                "fastlio speed gate off; nav still window is the motion gate)");

    const double t_start = this->now().seconds();
    auto future = cli_fastlio_reset_pose_->async_send_request(req);
    const auto status = future.wait_for(std::chrono::duration<double>(loc_recovery_r3_timeout_s_));
    if (status != std::future_status::ready)
    {
        cli_fastlio_reset_pose_->remove_pending_request(future.request_id);
        health_.OnR3AttemptFailed("timeout");
        RCLCPP_ERROR(this->get_logger(),
                     "[loc_recovery] R3 timeout after %.1fs (%s); ladder continues "
                     "(no retry until still + cooldown)",
                     loc_recovery_r3_timeout_s_,
                     cli_fastlio_reset_pose_->get_service_name());
        auto ev = MakeIncident("RECOVERY_FAIL", "timeout", this->now().seconds());
        ev.Str("stage", "r3").Num("timeout_s", loc_recovery_r3_timeout_s_, 1);
        WriteIncident(ev);
        return true;
    }

    std::shared_ptr<fast_lio::srv::ResetPose::Response> resp;
    try
    {
        resp = future.get();
    }
    catch (const std::exception &e)
    {
        health_.OnR3AttemptFailed("service_exception");
        RCLCPP_ERROR(this->get_logger(), "[loc_recovery] R3 service exception: %s", e.what());
        auto ev = MakeIncident("RECOVERY_FAIL", "service_exception", this->now().seconds());
        ev.Str("stage", "r3").Str("exception", e.what());
        WriteIncident(ev);
        return true;
    }

    if (!resp || !resp->success)
    {
        /// FAST-LIO 返回 moving（机器人实际在动）或其它拒绝原因：R3 记失败，回阶梯下一步。
        const std::string why = resp ? resp->message : std::string("null_response");
        health_.OnR3AttemptFailed(why);
        RCLCPP_WARN(this->get_logger(),
                    "[loc_recovery] R3 refused: %s (elapsed %.0f ms) — ladder continues",
                    why.c_str(), (this->now().seconds() - t_start) * 1000.0);
        auto ev = MakeIncident("RECOVERY_FAIL", why, this->now().seconds());
        ev.Str("stage", "r3")
            .Num("elapsed_ms", (this->now().seconds() - t_start) * 1000.0, 0);
        WriteIncident(ev);
        return true;
    }

    // 复位成功：算时间戳闸门（任何 <= barrier 的在途旧 /Odometry 和 /cloud_registered 均丢弃），
    // 并立即清空旧点云滑动队列，确保后续 ICP/R2 只吃新原点坐标系扫描。
    double last_odom_s = t_start;
    {
        std::lock_guard<std::mutex> lk(lock_timestamp_);
        last_odom_s = rclcpp::Time(timestamp_odom_).seconds();
    }
    const double barrier_stamp = std::max(last_odom_s, t_start);
    reset_min_stamp_.store(barrier_stamp);
    ClearScanBuffer();

    /// 重锚：FastLIO 已归零到 (0,0,0,I)，复位后 odom_T_base = I * mat_imulink2baselink_^-1，
    /// 故 map_T_odom_new = last_good.map_T_base * odom_T_base_post^-1。
    /// 在 CommitRecoveryPose 锁内与 reset_min_stamp_ 同步切换，新首帧 odom 到达即无缝衔接。
    bool reanchored = false;
    if (loc_recovery_r3_reanchor_enable_)
    {
        const Eigen::Matrix4d odom_T_base_post = mat_imulink2baselink_.inverse();
        const uint64_t ver = pose_version_.load();
        const loc_health::LastGood good = health_.GetLastGood();
        if (!good.valid || !good.map_T_base.allFinite() || !odom_T_base_post.allFinite())
        {
            RCLCPP_WARN(this->get_logger(),
                        "[loc_recovery] R3 re-anchor skipped: last_good %s; clear-map only",
                        good.valid ? "non-finite" : "missing");
        }
        else
        {
            const Eigen::Matrix4d map_T_odom_new = good.map_T_base * odom_T_base_post.inverse();
            if (!map_T_odom_new.allFinite())
            {
                RCLCPP_WARN(this->get_logger(),
                            "[loc_recovery] R3 re-anchor skipped: non-finite map_T_odom; clear-map only");
            }
            else if (!CommitRecoveryPose(map_T_odom_new, odom_T_base_post, "R3", ver,
                                         /*is_r2=*/false, /*is_r3=*/true,
                                         /*is_clean_reset=*/false, 0.0, 0.0, barrier_stamp))
            {
                RCLCPP_WARN(this->get_logger(),
                            "[loc_recovery] R3 re-anchor skipped: pose_version changed (%llu -> %llu); "
                            "clear-map only",
                            (unsigned long long)ver, (unsigned long long)pose_version_.load());
                auto ev = MakeIncident("RECOVERY_FAIL", "r3_reanchor_version_changed",
                                       this->now().seconds());
                ev.Str("stage", "r3_reanchor")
                    .Int("expected_version", static_cast<long long>(ver))
                    .Int("actual_version", static_cast<long long>(pose_version_.load()));
                WriteIncident(ev);
            }
            else
            {
                reanchored = true;
                auto ev = MakeIncident("RECOVERY_COMMIT", "r3_reanchor", this->now().seconds());
                ev.Str("stage", "r3_reanchor")
                    .Num("last_good_age_s", this->now().seconds() - good.t, 2)
                    .Num("map_T_base_x", good.map_T_base(0, 3), 3)
                    .Num("map_T_base_y", good.map_T_base(1, 3), 3)
                    .Num("map_T_odom_x", map_T_odom_new(0, 3), 3)
                    .Num("map_T_odom_y", map_T_odom_new(1, 3), 3)
                    .Int("new_version", static_cast<long long>(pose_version_.load()));
                WriteIncident(ev);
            }
        }
    }

    /// 复位后约 2 帧（10 Hz 下 0.2 s，包络 0.2–0.4 s）无 /Odometry 与 /cloud_registered：
    /// 这段时间 suppress 窗挡住健康迁移。窗过后：
    ///  - 已重锚：确认宽限内 R2/R3 让位，主线 ICP（2 Hz、LOST 下 innovation 闸开）
    ///    连续接受即回 OK——重锚位姿由主线 ICP 自证，而不是再抽一次 R2；
    ///  - 未重锚（旧行为）：紧跟一次 R2 local（health 已授予额外 1 次）用新扫描确认。
    const double t_committed = this->now().seconds();
    health_.OnR3Committed(t_committed);
    const loc_health::Snapshot s = health_.Get(t_committed, loc_initialized_, pose_version_.load());
    if (reanchored)
        RCLCPP_WARN(this->get_logger(),
                    "[loc_recovery] R3 committed+re-anchored: %s in %.0f ms; map pose pulled back to "
                    "last_good; health suppressed %.1fs, main-ICP confirm grace %.1fs (R2/R3 yield)",
                    resp->message.c_str(), (t_committed - t_start) * 1000.0,
                    s.reset_suppress_remaining_s, s.r3_reanchor_confirm_remaining_s);
    else
        RCLCPP_WARN(this->get_logger(),
                    "[loc_recovery] R3 committed (clear-map only): %s in %.0f ms; expect 0.2-0.4 s "
                    "without /Odometry|/cloud_registered; health suppressed %.1fs; then R2 local x1",
                    resp->message.c_str(), (t_committed - t_start) * 1000.0,
                    s.reset_suppress_remaining_s);
    auto ev = MakeIncident("RECOVERY_COMMIT", "r3_fastlio_reset", t_committed);
    ev.Str("stage", "r3")
        .Num("elapsed_ms", (t_committed - t_start) * 1000.0, 0)
        .Str("message", resp->message)
        .Bool("reanchored", reanchored)
        .Num("reset_suppress_remaining_s", s.reset_suppress_remaining_s, 2)
        .Num("reanchor_confirm_remaining_s", s.r3_reanchor_confirm_remaining_s, 2);
    WriteIncident(ev);
    return true;
}

bool GloabalLocalization::TryCleanResetAfterR2(double now)
{
    const loc_health::R3Decision d = health_.EvaluateCleanReset(now);
    if (!d.ok)
        return false;

    if (!cli_fastlio_reset_pose_ ||
        !cli_fastlio_reset_pose_->wait_for_service(std::chrono::milliseconds(100)))
    {
        health_.OnCleanResetFailed(now);
        return false;
    }

    Eigen::Matrix4d anchor_map_T_base;
    uint64_t ver = 0;
    {
        std::lock_guard<std::mutex> lk(lock_mat_odom2map_);
        anchor_map_T_base = mat_baselink2map_;
        ver = pose_version_.load();
    }
    if (!anchor_map_T_base.allFinite())
    {
        health_.OnCleanResetFailed(now);
        return false;
    }

    auto req = std::make_shared<fast_lio::srv::ResetPose::Request>();
    req->set_pose = true;
    req->x = req->y = req->z = 0.0;
    req->roll = req->pitch = req->yaw = 0.0;
    req->clear_map = true;
    req->max_speed_mps = 0.0;

    RCLCPP_WARN(this->get_logger(),
                "[loc_recovery] P1 clean-reset start: R2 大幅纠偏后停稳，归零清 FAST-LIO 局部图");
    const double t_start = this->now().seconds();
    auto future = cli_fastlio_reset_pose_->async_send_request(req);
    if (future.wait_for(std::chrono::duration<double>(loc_recovery_r3_timeout_s_)) !=
        std::future_status::ready)
    {
        cli_fastlio_reset_pose_->remove_pending_request(future.request_id);
        health_.OnCleanResetFailed(this->now().seconds());
        RCLCPP_WARN(this->get_logger(), "[loc_recovery] P1 clean-reset timeout");
        return true;
    }

    std::shared_ptr<fast_lio::srv::ResetPose::Response> resp;
    try
    {
        resp = future.get();
    }
    catch (const std::exception &e)
    {
        health_.OnCleanResetFailed(this->now().seconds());
        RCLCPP_WARN(this->get_logger(), "[loc_recovery] P1 clean-reset exception: %s", e.what());
        return true;
    }
    if (!resp || !resp->success)
    {
        health_.OnCleanResetFailed(this->now().seconds());
        RCLCPP_WARN(this->get_logger(), "[loc_recovery] P1 clean-reset refused: %s",
                    resp ? resp->message.c_str() : "null");
        return true;
    }

    double last_odom_s = t_start;
    {
        std::lock_guard<std::mutex> lk(lock_timestamp_);
        last_odom_s = rclcpp::Time(timestamp_odom_).seconds();
    }
    const double barrier_stamp = std::max(last_odom_s, t_start);
    reset_min_stamp_.store(barrier_stamp);
    ClearScanBuffer();

    const Eigen::Matrix4d odom_T_base_post = mat_imulink2baselink_.inverse();
    const Eigen::Matrix4d map_T_odom_new = anchor_map_T_base * odom_T_base_post.inverse();
    const bool committed = CommitRecoveryPose(map_T_odom_new, odom_T_base_post, "P1_CLEAN_RESET",
                                              ver, /*is_r2=*/false, /*is_r3=*/false,
                                              /*is_clean_reset=*/true, 0.0, 0.0, barrier_stamp);
    const double t_done = this->now().seconds();
    if (!committed)
    {
        health_.OnCleanResetFailed(t_done);
        RCLCPP_WARN(this->get_logger(),
                    "[loc_recovery] P1 clean-reset re-anchor skipped: pose_version changed");
        return true;
    }

    RCLCPP_WARN(this->get_logger(),
                "[loc_recovery] P1 clean-reset committed in %.0f ms: odom -> (0,0,0), "
                "map_T_base anchored at [%.3f %.3f]",
                (t_done - t_start) * 1000.0, anchor_map_T_base(0, 3), anchor_map_T_base(1, 3));
    auto ev = MakeIncident("RECOVERY_COMMIT", "p1_clean_reset", t_done);
    ev.Str("stage", "p1_clean_reset")
        .Num("elapsed_ms", (t_done - t_start) * 1000.0, 0)
        .Num("map_T_base_x", anchor_map_T_base(0, 3), 3)
        .Num("map_T_base_y", anchor_map_T_base(1, 3), 3)
        .Int("new_version", static_cast<long long>(pose_version_.load()));
    WriteIncident(ev);
    return true;
}

void GloabalLocalization::CallbackDebugCorruptPose(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
{
    if (!loc_debug_enable_)
        return;
    if (msg->data.size() < 3)
    {
        RCLCPP_WARN(this->get_logger(),
                    "loc debug corrupt_pose expects [dx,dy,dyaw_deg], got %zu values",
                    msg->data.size());
        return;
    }

    /// map 侧刚性扰动：新 map_T_odom = Δ * 旧 map_T_odom。
    /// 平移 (dx,dy) 直接叠加，dyaw 绕 map 原点旋转（小角度下等效原地偏转）。
    const double dx = msg->data[0];
    const double dy = msg->data[1];
    const double dyaw_rad = msg->data[2] * PI / 180.0;

    Eigen::Matrix4d delta = Eigen::Matrix4d::Identity();
    delta.block<3, 3>(0, 0) = Eigen::AngleAxisd(dyaw_rad, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    delta(0, 3) = dx;
    delta(1, 3) = dy;

    std::lock_guard<std::mutex> lk(lock_mat_odom2map_);
    mat_odom2map_ = delta * mat_odom2map_;
    mat_odom2map_kalman_ = delta * mat_odom2map_kalman_;
    mat_baselink2map_ = mat_odom2map_ * mat_baselink2odom_;

    /// 故意不 bump pose_version_：模拟“未被察觉的错锁”。
    /// R1 的版本校验要求 version == last_good_version，注错后仍相等才能进入恢复；
    /// 若这里 +1，等于告诉恢复梯子“有人写了新位姿”，R1 会永远被 version_changed 挡住。
    RCLCPP_WARN(this->get_logger(),
                "[loc_debug] pose corrupted: dx=%.3f dy=%.3f dyaw=%.2fdeg "
                "map_T_base=[%.3f %.3f yaw=%.1fdeg] (version unchanged=%llu)",
                dx, dy, msg->data[2],
                mat_baselink2map_(0, 3), mat_baselink2map_(1, 3),
                std::atan2(mat_baselink2map_(1, 0), mat_baselink2map_(0, 0)) * 180.0 / PI,
                (unsigned long long)pose_version_.load());
}

loc_incident::Poses GloabalLocalization::IncidentPoses()
{
    loc_incident::Poses p;
    std::lock_guard<std::mutex> lk(lock_mat_odom2map_);
    /// 启动完成前不伪造位姿：三个矩阵一律 null（读者能区分「没有」和「单位阵」）
    if (!loc_initialized_)
        return p;
    p.map_T_odom = mat_odom2map_;
    p.map_T_base = mat_baselink2map_;
    p.odom_T_base = mat_baselink2odom_;
    p.map_T_odom_valid = true;
    p.map_T_base_valid = true;
    p.odom_T_base_valid = true;
    return p;
}

loc_incident::Event GloabalLocalization::MakeIncident(const std::string &event,
                                                     const std::string &reason, double t_ros)
{
    const double now = this->now().seconds();
    const loc_health::Snapshot s = health_.Get(now, loc_initialized_, pose_version_.load());
    return MakeIncident(event, s.state, reason, t_ros);
}

loc_incident::Event GloabalLocalization::MakeIncident(const std::string &event,
                                                     loc_health::State state,
                                                     const std::string &reason, double t_ros)
{
    const double now = this->now().seconds();
    const loc_health::Snapshot s = health_.Get(now, loc_initialized_, pose_version_.load());
    loc_incident::Event ev(event, loc_health::StateName(state), reason, t_ros);
    /// 每条事件都带上判定依据（与 /loc_status 同源），复盘时不必再翻日志对齐时刻
    ev.Int("pose_version", static_cast<long long>(pose_version_.load()))
        .Bool("loc_initialized", loc_initialized_)
        .Bool("armed", s.armed)
        .Num("fitness", s.fitness, 4)
        .Num("fitness_med", s.fitness_med, 4)
        .Num("accept_rate", s.accept_rate, 3)
        .Num("marginal_accept_frac", s.marginal_accept_frac, 3)
        .Int("accept_streak", s.accept_streak)
        .Int("reject_streak", s.reject_streak)
        .Int("window_samples", s.window_samples)
        .Num("last_accept_age_s", s.last_accept_age_s, 3)
        .Num("odom_jump_m", s.odom_jump_m, 3)
        .Num("odom_phys_peak_m", s.odom_phys_peak_m, 3)
        .Num("odom_speed_mps", s.odom_speed_mps, 3)
        .Bool("still", s.still)
        .Num("last_good_age_s", s.last_good_age_s, 2)
        .Str("recovery_stage", s.recovery_stage);
    return ev;
}

void GloabalLocalization::WriteIncident(loc_incident::Event ev)
{
    if (!incident_.enabled())
        return;
    ev.SetPoses(IncidentPoses());
    std::string err;
    if (!incident_.Write(ev, &err))
    {
        const double now = this->now().seconds();
        if (now - last_incident_write_warn_t_ > 5.0)
        {
            last_incident_write_warn_t_ = now;
            RCLCPP_WARN(this->get_logger(), "[loc_incident] write failed: %s", err.c_str());
        }
    }
}

double GloabalLocalization::ComputeMotionDis(const Eigen::Vector3d &a, const Eigen::Vector3d &b)
{
    return std::sqrt(std::pow(a.x() - b.x(), 2) + std::pow(a.y() - b.y(), 2) + std::pow(a.z() - b.z(), 2));
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<GloabalLocalization>();

    // 使用多线程执行器，可以指定线程数
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}