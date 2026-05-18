#include "../include/hyun_lidar/hyun_lidar.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <cmath>
#include <random>
#include <algorithm>

/*


MCL 구현부


*/
ParticleFilterLocalizer::ParticleFilterLocalizer()
    : LifecycleNode("particle_filter_localizer"),
      update_count_(0),
      has_last_odom_(false),
      sensor_qos_(rclcpp::SensorDataQoS())
{
  declare_parameter("num_particles", 2500);
  declare_parameter("resample_interval", 10);

  RCLCPP_INFO(get_logger(), "MCL Localizer 생성");
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
ParticleFilterLocalizer::on_configure(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Configuring MCL Localizer");

  get_parameter("num_particles", num_particles_);
  get_parameter("resample_interval", resample_interval_);

  map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
      std::bind(&ParticleFilterLocalizer::mapCallback, this, std::placeholders::_1));

  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan",sensor_qos_,
      std::bind(&ParticleFilterLocalizer::scanCallback, this, std::placeholders::_1));

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", sensor_qos_,
      std::bind(&ParticleFilterLocalizer::odomCallback, this, std::placeholders::_1));

  initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialposeset", 10,
      std::bind(&ParticleFilterLocalizer::initialPoseCallback, this, std::placeholders::_1));

  pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/estimated_pose", 10);

  particle_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(
      "/particle_cloud", 10);

  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

  tf_timer_ = create_wall_timer(
      std::chrono::milliseconds(250),
      std::bind(&ParticleFilterLocalizer::publishTransform, this));

  RCLCPP_INFO(get_logger(), "MCL Localizer configured");
  RCLCPP_INFO(get_logger(), "  - num_particles: %d", num_particles_);
  RCLCPP_INFO(get_logger(), "  - resample_interval: %d", resample_interval_);

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
ParticleFilterLocalizer::on_activate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Activating MCL Localizer");

  pose_pub_->on_activate();
  particle_pub_->on_activate();

  update_count_ = 0;
  has_last_odom_ = false;
  has_last_tf_ = false;  // TF도 리셋
  has_odom_offset_ = false;  // Odom offset 리셋

  RCLCPP_INFO(get_logger(), "MCL Localizer ACTIVE");

  // 맵과 초기 위치는 subscription으로 받음 
  if (map_data_.empty())
  {
    RCLCPP_WARN(get_logger(), "Map not received yet - waiting for /map topic");
  }
  if (particles_.empty())
  {
    RCLCPP_WARN(get_logger(), "Particles not initialized - waiting for /initialposeset topic");
  }

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
ParticleFilterLocalizer::on_deactivate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Deactivating MCL Localizer");

  pose_pub_->on_deactivate();
  particle_pub_->on_deactivate();

  RCLCPP_INFO(get_logger(), "MCL Localizer INACTIVE");

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
ParticleFilterLocalizer::on_cleanup(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Cleaning up MCL Localizer");

  tf_timer_.reset();
  map_sub_.reset();
  scan_sub_.reset();
  odom_sub_.reset();
  initial_pose_sub_.reset();
  pose_pub_.reset();
  particle_pub_.reset();
  tf_broadcaster_.reset();

  particles_.clear();
  weights_.clear();
  map_data_.clear();

  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

bool ParticleFilterLocalizer::waitForMap()
{
  RCLCPP_INFO(get_logger(), "Waiting for map...");
  int retry = 0;
  while (map_data_.empty() && retry < 100)  // 10초로 증가
  {
    rclcpp::spin_some(this->get_node_base_interface());  // 메시지 수신 처리
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    retry++;
  }

  if (map_data_.empty())
  {
    RCLCPP_ERROR(get_logger(), "Map not received!");
    return false;
  }
  else
  {
    RCLCPP_INFO(get_logger(), "Map received successfully (width=%d, height=%d)",
                map_width_, map_height_);
    return true;
  }
}

// map
void ParticleFilterLocalizer::mapCallback(
    const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(map_mutex_);  // 서로 다른 스레드에서 동시에 실행될 수 있음 ,  같은 map 데이터를 동시에 접근하는 것을 방지

  map_data_ = msg->data;
  map_resolution_ = msg->info.resolution;
  map_origin_ = msg->info.origin.position;
  map_width_ = msg->info.width;
  map_height_ = msg->info.height;

  if (map_data_.empty())
  {
    RCLCPP_ERROR(get_logger(), "Received empty map!");
    return;
  }

}

void ParticleFilterLocalizer::initializeParticles()
{
  std::default_random_engine gen(std::random_device{}());
  
  // 현재 추정 위치가 있으면 그 주변에 재초기화
  bool use_current_estimate = (particles_.size() > 0 && consecutive_failures_ < 5);
  
  if (use_current_estimate)
  {
    double center_x = estimated_pose_.position.x;
    double center_y = estimated_pose_.position.y;
    double center_theta = quatToYaw(estimated_pose_.orientation);
    
    std::normal_distribution<double> dist_x(center_x, 1.0);  // 1m 표준편차
    std::normal_distribution<double> dist_y(center_y, 1.0);
    std::normal_distribution<double> dist_theta(center_theta, 0.5); // 약 30도
    
    particles_.clear();
    weights_.clear();
    
    for (int i = 0; i < num_particles_; i++)
    {
      double px = dist_x(gen);
      double py = dist_y(gen);
      double ptheta = dist_theta(gen);
      
      // 각도 정규화
      while (ptheta > M_PI) ptheta -= 2 * M_PI;
      while (ptheta < -M_PI) ptheta += 2 * M_PI;
      
      particles_.push_back({px, py, ptheta});
      weights_.push_back(1.0 / num_particles_);
    }
    
    RCLCPP_WARN(get_logger(), "Reinitialized particles around current estimate");
    return;
  }
  
  std::vector<int> free_cells;
  for (size_t i = 0; i < map_data_.size(); i++)
  {
    if (map_data_[i] == 0)
      free_cells.push_back(i);
  }

  if (free_cells.empty())
  {
    RCLCPP_ERROR(get_logger(), "No free cells to initialize particles!");
    return;
  }

  std::uniform_int_distribution<int> dist(0, free_cells.size() - 1);

  particles_.clear();
  weights_.clear();
  for (int i = 0; i < num_particles_; i++)
  {
    int idx = free_cells[dist(gen)];
    int x = idx % map_width_;
    int y = idx / map_width_;

    double wx = x * map_resolution_ + map_origin_.x;
    double wy = y * map_resolution_ + map_origin_.y;

    std::uniform_real_distribution<double> angle_dist(-M_PI, M_PI);
    double theta = angle_dist(gen);

    particles_.push_back({wx, wy, theta});
    weights_.push_back(1.0 / num_particles_);
  }
  
  RCLCPP_WARN(get_logger(), "Full map reinitialization");
}


// odomCallback -노이즈 모델 - Odometry-based motion model
void ParticleFilterLocalizer::odomCallback(
    const nav_msgs::msg::Odometry::SharedPtr msg)
{ 
  // 라이다 콜백 / 타이머 / odom 콜백 동시 접근 방지
  std::lock_guard<std::mutex> odom_lock(odom_mutex_);
  std::lock_guard<std::mutex> lock(particles_mutex_);

  static int odom_count = 0;
  if (++odom_count % 50 == 0)  
  {
    RCLCPP_INFO(get_logger(), "Odom received: x=%.2f, y=%.2f",
                 msg->pose.pose.position.x, msg->pose.pose.position.y);
  }

  // 첫 번째 odom을 offset으로 저장
  if (!has_odom_offset_)
  {
    odom_offset_ = *msg;
    has_odom_offset_ = true;
    RCLCPP_INFO(get_logger(), "Odom offset set: x=%.2f, y=%.2f",
                 msg->pose.pose.position.x, msg->pose.pose.position.y);
  }

  // 오도메트리 변화량 계산 ( odom 계산 : 엔코더, imu의 각속도, yaw등 )
  if (has_last_odom_)
  {
    double dx = msg->pose.pose.position.x - last_odom_.pose.pose.position.x;
    double dy = msg->pose.pose.position.y - last_odom_.pose.pose.position.y;

    double curr_theta = quatToYaw(msg->pose.pose.orientation);
    double last_theta = quatToYaw(last_odom_.pose.pose.orientation);
    double dtheta = curr_theta - last_theta;

    // 이동이 거의 없으면 업데이트 생략
    if (fabs(dx) < 0.001 && fabs(dy) < 0.001 && fabs(dtheta) < 0.001)
    {
      last_odom_ = *msg;
      
      geometry_msgs::msg::TransformStamped odom_tf;
      odom_tf.header.stamp = msg->header.stamp;
      odom_tf.header.frame_id = "odom";
      odom_tf.child_frame_id = "base_footprint";
      odom_tf.transform.translation.x = msg->pose.pose.position.x;
      odom_tf.transform.translation.y = msg->pose.pose.position.y;
      odom_tf.transform.translation.z = msg->pose.pose.position.z;
      odom_tf.transform.rotation = msg->pose.pose.orientation;
      tf_broadcaster_->sendTransform(odom_tf);
      
      return;
    }

    std::random_device rd;
    std::mt19937 gen(rd());
    
    // odom 추정 이동 거리 계산
    double trans = sqrt(dx*dx + dy*dy);
    double rot1 = atan2(dy, dx) - last_theta;
    double rot2 = dtheta - rot1;
    
    //회전오차, 이동 오차
    double alpha1 = 0.01;  // rotation from rotation
    double alpha2 = 0.01;  // rotation from translation
    double alpha3 = 0.01;  // translation from translation
    double alpha4 = 0.01;  // translation from rotation

    // 오도메트리로 파티클을 퍼뜨리는 예측 단계
    for (auto &p : particles_)
    {
      // 노이즈 추가
      double rot1_noise = rot1 - std::normal_distribution<double>(0.0, alpha1*fabs(rot1) + alpha2*trans)(gen);
      double trans_noise = trans - std::normal_distribution<double>(0.0, alpha3*trans + alpha4*(fabs(rot1)+fabs(rot2)))(gen);
      double rot2_noise = rot2 - std::normal_distribution<double>(0.0, alpha1*fabs(rot2) + alpha2*trans)(gen);
      
      // 파티클 업데이트
      p[0] += trans_noise * cos(p[2] + rot1_noise);
      p[1] += trans_noise * sin(p[2] + rot1_noise);
      p[2] += rot1_noise + rot2_noise;

      // 각도 정규화
      p[2] = atan2(sin(p[2]), cos(p[2]));
    }
  }

  last_odom_ = *msg;

  geometry_msgs::msg::TransformStamped odom_tf;
  odom_tf.header.stamp = msg->header.stamp;
  odom_tf.header.frame_id = "odom";
  odom_tf.child_frame_id = "base_footprint";
  odom_tf.transform.translation.x = msg->pose.pose.position.x;
  odom_tf.transform.translation.y = msg->pose.pose.position.y;
  odom_tf.transform.translation.z = msg->pose.pose.position.z;
  odom_tf.transform.rotation = msg->pose.pose.orientation;
  tf_broadcaster_->sendTransform(odom_tf);

  has_last_odom_ = true;
}


//  scanCallback 라이다로 파티클 평가
void ParticleFilterLocalizer::scanCallback(
    const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(particles_mutex_);

  static int scan_count = 0;
  scan_count++;

  if (map_data_.empty() || particles_.empty())
  {
    if (scan_count % 50 == 0)  
    {
      RCLCPP_WARN(get_logger(), "Scan received but not ready: map_empty=%d, particles_empty=%d",
                   map_data_.empty(), particles_.empty());
    }
    return;
  }

  if (scan_count % 50 == 0) 
  {
    RCLCPP_INFO(get_logger(), "Scan processed: ranges=%zu, particles=%zu",
                 msg->ranges.size(), particles_.size());
  }

  // 가중치 계산
  double max_weight = 0.0;
  for (size_t i = 0; i < particles_.size(); i++)
  {
    weights_[i] = calculateParticleWeight(particles_[i], *msg); // 해당 위치에 로봇이 있다고 가정하면 맵과 라이다가 얼마나 잘 맞는가 추정
    if (weights_[i] > max_weight)
      max_weight = weights_[i];
  }

  // 최대값 기준 정규화 
  if (max_weight > 1e-10)
  {
    for (auto &w : weights_)
      w /= max_weight;
  }

  double sum = std::accumulate(weights_.begin(), weights_.end(), 0.0);
  
  if (sum < 1e-10)
  {
    consecutive_failures_++;
    
    if (consecutive_failures_ >= 3)
    {
      RCLCPP_WARN(get_logger(), "Consecutive failures: %d, reinitializing", consecutive_failures_);
      initializeParticles();
    }
    return;
  }
  
  consecutive_failures_ = 0;
  
  // 정규화
  for (auto &w : weights_)
    w /= sum;

  estimatePose();

  update_count_++;
  if (update_count_ % resample_interval_ == 0)
  {
    resampleParticles();
  }

  publishPose();
  publishParticles();
}

void ParticleFilterLocalizer::publishTransform()
{
  std::lock_guard<std::mutex> odom_lock(odom_mutex_);
  if (!has_last_odom_)
    return;

  tf2::Transform map_to_base_tf;
  geometry_msgs::msg::Pose pose_msg = estimated_pose_;
  pose_msg.position.z = 0.0;
  pose_msg.orientation.x = 0.0;
  pose_msg.orientation.y = 0.0;

  tf2::fromMsg(pose_msg, map_to_base_tf);

  // Odometry의 절대 좌표 사용
  tf2::Transform odom_to_base_tf;
  tf2::fromMsg(last_odom_.pose.pose, odom_to_base_tf);

  tf2::Transform map_to_odom_tf = map_to_base_tf * odom_to_base_tf.inverse();

  // 첫 번째 TF
  if (!has_last_tf_)
  {
    last_map_to_odom_tf_ = map_to_odom_tf;
    has_last_tf_ = true;
  }
  else
  {
    // 급격한 변화 감지 
    double dx = map_to_odom_tf.getOrigin().x() - last_map_to_odom_tf_.getOrigin().x();
    double dy = map_to_odom_tf.getOrigin().y() - last_map_to_odom_tf_.getOrigin().y();
    double distance = sqrt(dx*dx + dy*dy);
    
    if (distance > 10.0)  // 10m 이상 변화면 무시
    {
      RCLCPP_WARN(get_logger(), "Huge jump detected: %.1f m, ignoring", distance);
      map_to_odom_tf = last_map_to_odom_tf_;
    }
    else
    {
      // TF Smoothing 
      double alpha = 0.1; 
      tf2::Vector3 origin = last_map_to_odom_tf_.getOrigin().lerp(map_to_odom_tf.getOrigin(), alpha);
      tf2::Quaternion rot = last_map_to_odom_tf_.getRotation().slerp(map_to_odom_tf.getRotation(), alpha);
      
      map_to_odom_tf.setOrigin(origin);
      map_to_odom_tf.setRotation(rot);
      
      last_map_to_odom_tf_ = map_to_odom_tf;
    }
  }

  geometry_msgs::msg::TransformStamped transform_stamped;
  transform_stamped.header.stamp = this->now();  // 현재 시간 사용 
  transform_stamped.header.frame_id = "map";
  transform_stamped.child_frame_id = "odom";
  transform_stamped.transform = tf2::toMsg(map_to_odom_tf);

  tf_broadcaster_->sendTransform(transform_stamped);

  static int tf_count = 0;
  if (++tf_count % 50 == 0)  
  {
    RCLCPP_INFO(get_logger(), "TF: est_pose=(%.2f,%.2f), odom=(%.2f,%.2f), map→odom=(%.2f,%.2f)",
                 estimated_pose_.position.x, estimated_pose_.position.y,
                 last_odom_.pose.pose.position.x, last_odom_.pose.pose.position.y,
                 transform_stamped.transform.translation.x,
                 transform_stamped.transform.translation.y);
  }
}

//  rayCast - Bresenham 알고리즘 사용, 정수 격자 / 픽셀 단위
/*
파티클이 있는 위치에서 가상의 라이다를 쏴서
맵 상에서 벽을 만나는 거리를 계산하는 레이 캐스팅 함수
*/
double ParticleFilterLocalizer::rayCast(
    double x, double y, double angle, double max_range)
{
  std::lock_guard<std::mutex> lock(map_mutex_);

  if (map_data_.empty())
    return max_range;

  double dx = cos(angle);
  double dy = sin(angle);
  
  // 그리드 단위로 이동하며 체크 
  int max_steps = (int)(max_range / map_resolution_) + 1;
  
  for (int step = 1; step < max_steps; step++)
  {
    double r = step * map_resolution_;
    double wx = x + r * dx;
    double wy = y + r * dy;

    int gx = (int)((wx - map_origin_.x) / map_resolution_);
    int gy = (int)((wy - map_origin_.y) / map_resolution_);

    if (gx < 0 || gy < 0 || gx >= (int)map_width_ || gy >= (int)map_height_)
      return r;

    int idx = gy * map_width_ + gx;

    if (idx < 0 || idx >= (int)map_data_.size())
      return r;

    if (map_data_[idx] > 50)
      return r;
  }

  return max_range;
}



void ParticleFilterLocalizer::estimatePose()
{
  // 상위 50% 파티클만 사용
  std::vector<std::pair<double, int>> weight_idx;
  for (size_t i = 0; i < weights_.size(); i++)
  {
    weight_idx.push_back({weights_[i], i});
  }
  std::sort(weight_idx.rbegin(), weight_idx.rend());
  
  double x = 0, y = 0, sin_sum = 0, cos_sum = 0, w_sum = 0;
  
  int top_n = num_particles_ / 2;  
  for (int i = 0; i < top_n; i++)
  {
    int idx = weight_idx[i].second;
    double w = weights_[idx];
    
    x += particles_[idx][0] * w;
    y += particles_[idx][1] * w;
    sin_sum += sin(particles_[idx][2]) * w;
    cos_sum += cos(particles_[idx][2]) * w;
    w_sum += w;
  }
  
  if (w_sum > 0)
  {
    x /= w_sum;
    y /= w_sum;
    sin_sum /= w_sum;
    cos_sum /= w_sum;
  }

  double theta = atan2(sin_sum, cos_sum);

  // 첫 추정이면 스무딩 없이
  if (estimated_pose_.position.x == 0 && estimated_pose_.position.y == 0)
  {
    estimated_pose_.position.x = x;
    estimated_pose_.position.y = y;
  }
  else
  {
    //0.1 = 부드러운 반응
    double alpha = 0.1;
    estimated_pose_.position.x = estimated_pose_.position.x * (1.0 - alpha) + x * alpha;
    estimated_pose_.position.y = estimated_pose_.position.y * (1.0 - alpha) + y * alpha;
  }
  
  estimated_pose_.orientation.z = sin(theta / 2);
  estimated_pose_.orientation.w = cos(theta / 2);

  static int pose_count = 0;
  if (++pose_count % 50 == 0) 
  {
    RCLCPP_INFO(get_logger(), "Estimated pose: x=%.2f, y=%.2f, theta=%.2f",
                 estimated_pose_.position.x, estimated_pose_.position.y, theta);
  }
}
// Low Variance Resampling
void ParticleFilterLocalizer::resampleParticles()
{
  double n_eff = 0.0;
  for (auto w : weights_)
  {
    n_eff += w * w;
  }
  n_eff = 1.0 / n_eff;
  
 
  if (n_eff > num_particles_ / 2.0)
  {
    return;
  }

  std::vector<std::vector<double>> new_particles;
  std::vector<double> cumsum(weights_.size());

  std::partial_sum(weights_.begin(), weights_.end(), cumsum.begin());

  std::random_device rd;
  std::mt19937 gen(rd());
  std::uniform_real_distribution<> dis(0.0, 1.0 / num_particles_);
  double r = dis(gen);

  int i = 0;

  for (int m = 0; m < num_particles_; m++)
  {
    double u = r + (double)m / num_particles_;
    while (u > cumsum[i] && i < static_cast<int>(cumsum.size()) - 1)
    {
      i++;
    }
    new_particles.push_back(particles_[i]);
  }

  particles_ = new_particles;
  std::fill(weights_.begin(), weights_.end(), 1.0 / num_particles_);
}


double ParticleFilterLocalizer::quatToYaw(
    const geometry_msgs::msg::Quaternion &q)
{
  return atan2(
      2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

void ParticleFilterLocalizer::publishPose()
{
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = now();
  msg.header.frame_id = "map";
  msg.pose = estimated_pose_;
  pose_pub_->publish(msg);
}

void ParticleFilterLocalizer::publishParticles()
{
  geometry_msgs::msg::PoseArray msg;
  msg.header.stamp = now();
  msg.header.frame_id = "map";

  for (auto &p : particles_)
  {
    geometry_msgs::msg::Pose pose;
    pose.position.x = p[0];
    pose.position.y = p[1];
    pose.orientation.z = sin(p[2] / 2);
    pose.orientation.w = cos(p[2] / 2);
    msg.poses.push_back(pose);
  }
  particle_pub_->publish(msg);
}

void ParticleFilterLocalizer::initialPoseCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  RCLCPP_INFO(get_logger(), "Initial pose received at (%.2f, %.2f)",
              msg->pose.pose.position.x, msg->pose.pose.position.y);

  std::lock_guard<std::mutex> lock(particles_mutex_);

  double yaw = quatToYaw(msg->pose.pose.orientation);


  double stdev_x = sqrt(msg->pose.covariance[0]);
  double stdev_y = sqrt(msg->pose.covariance[7]);
  double stdev_theta = sqrt(msg->pose.covariance[35]);

  // 기본값 설정 
  if (stdev_x == 0 || stdev_x < 0.01)
    stdev_x = 0.15; 
  if (stdev_y == 0 || stdev_y < 0.01)
    stdev_y = 0.15;
  if (stdev_theta == 0 || stdev_theta < 0.01)
    stdev_theta = 0.05; 

  RCLCPP_INFO(get_logger(),
              "Particle spread - x: %.3f, y: %.3f, theta: %.3f",
              stdev_x, stdev_y, stdev_theta);

  std::default_random_engine gen(std::random_device{}());
  std::normal_distribution<double> dist_x(msg->pose.pose.position.x, stdev_x);
  std::normal_distribution<double> dist_y(msg->pose.pose.position.y, stdev_y);
  std::normal_distribution<double> dist_theta(yaw, stdev_theta);

  particles_.clear();
  weights_.clear();

  for (int i = 0; i < num_particles_; i++)
  {
    double sample_x = dist_x(gen);
    double sample_y = dist_y(gen);
    double sample_theta = dist_theta(gen);

    // 각도 정규화
    while (sample_theta > M_PI)
      sample_theta -= 2 * M_PI;
    while (sample_theta < -M_PI)
      sample_theta += 2 * M_PI;

    particles_.push_back({sample_x, sample_y, sample_theta});
    weights_.push_back(1.0 / num_particles_);
  }

  // 초기 pose 설정
  estimated_pose_.position.x = msg->pose.pose.position.x;
  estimated_pose_.position.y = msg->pose.pose.position.y;
  estimated_pose_.position.z = 0.0;
  estimated_pose_.orientation = msg->pose.pose.orientation;


  publishPose();
  publishParticles();

  RCLCPP_INFO(get_logger(), "Particles initialized: %zu", particles_.size());
}

/*
이 파티클 위치에서 본 라이다가 실제 라이다와 얼마나 비슷한지를
확률적으로 계산
*/
double ParticleFilterLocalizer::calculateParticleWeight(
    const std::vector<double> &p,
    const sensor_msgs::msg::LaserScan &scan)
{
  double weight = 0.0;
  int valid_count = 0;
  
  // 라이다 다운샘플링 , step 너무 많으면 터짐, step이 낮을 수록 더 많은 빔 사용
  int step = std::max(1, (int)(scan.ranges.size() / 90)); /////////////  이 변수 커지면 cpu 사용률 감소, 정확도도 감소
  
  double sigma = 0.15;  ////////////////////////    라이다 측정값과 예측값 오차 허용 계수 15cm
  double sigma_sq_2 = 2.0 * sigma * sigma;
  
  for (size_t i = 0; i < scan.ranges.size(); i += step)
  {
    double r = scan.ranges[i];
    if (r < scan.range_min || r > scan.range_max || std::isnan(r) || std::isinf(r))
      continue;

    double angle = p[2] + scan.angle_min + i * scan.angle_increment;
    double expected = rayCast(p[0], p[1], angle, scan.range_max);

    double diff = r - expected;
    
    // Beam Model 가우시안(정규분포) 확률 계산
    double match_prob = exp(-(diff * diff) / sigma_sq_2); // diff = 실제 라이다 측정거리 - raycast 측정 거리
    weight += match_prob; // 차이가 커질수록 지수적으로 신뢰도 감소
    valid_count++;
  }
  
  // 평균 확률 반환
  if (valid_count > 0)
    return weight / valid_count;
  
  return 1e-10;  // 매우 작은 값
}