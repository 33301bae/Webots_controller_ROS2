-- Cartographer 2D SLAM 配置文件
-- 这是一个 Lua 脚本，用于定义 SLAM 的各项参数

include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  
  -- 坐标系定义
  map_frame = "map",              -- 全局地图坐标系
  tracking_frame = "base_link",     -- SLAM 算法跟踪的坐标系
  published_frame = "odom",          -- SLAM 算法发布 map -> odom 的变换
  odom_frame = "odom",              -- 里程计坐标系
  
  -- 传感器数据开关
  provide_odom_frame = false,     -- 不提供 odom 坐标系，由我们自己发布 odom -> base_link
  use_odometry = true,            -- 使用我们提供的里程计数据
  use_nav_sat = false,            -- 不使用 GPS 数据
  use_landmarks = false,          -- 不使用路标
  publish_frame_projected_to_2d = true, -- 将发布帧投影到 2D 平面
  
  -- 2D SLAM 设置
  num_laser_scans = 1,            -- 使用的激光雷达数量（先测试单个）
  num_multi_echo_laser_scans = 0, -- 使用的多回波激光雷达数量
  num_subdivisions_per_laser_scan = 1, -- 每个激光扫描的分段数
  num_point_clouds = 0,           -- 使用的点云数量
  
  -- 频率设置
  lookup_transform_timeout_sec = 1.0, -- 增加超时时间
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  
  -- 传感器采样率
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

-- 轨迹构建器设置
MAP_BUILDER.use_trajectory_builder_2d = true

-- 2D 轨迹构建器参数
TRAJECTORY_BUILDER_2D.min_range = 0.1         -- 激光雷达最小有效距离
TRAJECTORY_BUILDER_2D.max_range = 30.0         -- 激光雷达最大有效距离
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 5. -- 缺失数据时的射线长度
TRAJECTORY_BUILDER_2D.use_imu_data = false     -- 暂时不使用 IMU 数据，简化测试
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true -- 必须开启：增强实时匹配能力
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 1

-- 调整扫描匹配权重，合理平衡激光和里程计
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 30. -- 激光匹配权重
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 10.     -- 对里程计平移的依赖
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 1.        -- 对里程计旋转的依赖

-- 运动过滤器参数（控制何时更新地图）
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.05 -- 增加移动距离阈值
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(0.3) -- 增加角度阈值

-- 后端全局优化设置
POSE_GRAPH.optimize_every_n_nodes = 20  -- 减少优化频率，提高稳定性
POSE_GRAPH.constraint_builder.min_score = 0.55 -- 提高匹配分数阈值

return options
