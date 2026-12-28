#pragma once
#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <array>
#include <cmath>

// Static environment in groups 4 (walls) and 5 (floor). All coordinates
// in CustomMsg are expressed in the moving lidar frame at acquisition.
class Navigation {
  using Scan = livox_ros_driver2::msg::CustomMsg;
  using Imu = sensor_msgs::msg::Imu;
  using Cloud = sensor_msgs::msg::PointCloud2;
  using Vec = std::array<mjtNum,3>;
  static constexpr int beams = 32;
  static constexpr int columns = 360;
  static constexpr double rad = mjPI/180.;
  const double dt_;
  const int64_t period_;
  int steps_, sector_ = 0;
  int64_t stamp_ = 0, skipped_ = 0;
  Vec mount_{}, imu_arm_{}, previous_{};
  mjtNum pitch_[9]{};
  std::vector<Vec> rays_;
  std::vector<mjtNum> directions_, ranges_;
  std::vector<int> ids_;
  Scan scan_;
  rclcpp::Publisher<Imu>::SharedPtr imu_;
  rclcpp::Publisher<Scan>::SharedPtr lidar_;
  rclcpp::Publisher<Cloud>::SharedPtr preview_;
  rclcpp::Clock::SharedPtr clock_;

 public:
  Navigation(rclcpp::Node& node, double dt)
      : dt_(dt), period_(std::llround(1e9*dt)), clock_(node.get_clock()) {
    const auto pos = node.declare_parameter<std::vector<double>>(
        "navigation.position_in_base_m", {0.1,0.,0.34});
    const double angle = node.declare_parameter("navigation.pitch_deg",19.)*rad;
    const int hz = node.declare_parameter("navigation.scan_hz",10);
    if (hz<1 || pos.size()!=3 || !std::isfinite(angle+pos[0]+pos[1]+pos[2]))
      throw std::runtime_error("Invalid lidar configuration");
    steps_=std::lround(1./(dt*hz));
    if (steps_<2 || steps_>columns || std::abs(steps_*dt*hz-1)>1e-6)
      throw std::runtime_error("Lidar period must span 2 to 360 whole physics steps");
    std::copy_n(pos.begin(),3,mount_.begin());
    const mjtNum q[]={std::cos(angle/2),0,std::sin(angle/2),0};
    mju_quat2Mat(pitch_,q);
    // Same Livox IMU-to-lidar extrinsic as QiNav's Super LIO.
    const Vec offset={.011,.02329,-.04412};
    mju_mulMatVec3(imu_arm_.data(),pitch_,offset.data());
    mju_addTo3(imu_arm_.data(),mount_.data());
    for (int i=0;i<columns;++i) {
      for (int j=0;j<beams;++j) {
        // Cover low furniture behind the forward-tilted sensor as well.
        const double el=(-34.+78.*j/(beams-1))*rad;
        rays_.push_back({std::cos(i*rad)*std::cos(el),std::sin(i*rad)*std::cos(el),std::sin(el)});
      }
    }
    const int cap=((columns+steps_-1)/steps_)*beams;
    ranges_.resize(cap);
    ids_.resize(cap);
    directions_.resize(cap*3);
    scan_.points.reserve(rays_.size());
    scan_.header.frame_id="livox_frame";
    lidar_=node.create_publisher<Scan>("/livox/lidar",rclcpp::QoS(10).reliable());
    imu_=node.create_publisher<Imu>("/livox/imu",rclcpp::QoS(100).best_effort());
    preview_=node.create_publisher<Cloud>("navigation/points",rclcpp::SensorDataQoS());
    RCLCPP_INFO(node.get_logger(),"QiNav lidar=%d Hz imu=%.0f Hz sectors=%d",hz,1./dt,steps_);
  }

  void skip(int64_t ns) { skipped_+=ns; }

  void sample(const mjModel* m, mjData* d, int root) {
    const auto* p=d->qpos+m->jnt_qposadr[root];
    const auto* v=d->qvel+m->jnt_dofadr[root];
    mjtNum body[9], sensor[9];
    mju_quat2Mat(body,p+3);
    mju_mulMatMat(sensor,body,pitch_,3,3,3);
    Vec arm, omega, velocity, origin;
    mju_mulMatVec3(arm.data(),body,imu_arm_.data());
    mju_mulMatVec3(omega.data(),body,v+3);
    mju_cross(velocity.data(),omega.data(),arm.data());
    mju_addTo3(velocity.data(),v);
    const bool first = stamp_==0;
    stamp_=first ? clock_->now().nanoseconds() : stamp_+period_;
    // Account for discarded scheduler backlog only between complete sweeps.
    if (sector_==0) {
      stamp_+=skipped_;
      skipped_=0;
      scan_.points.clear();
    }
    if (!first) {
      Vec force, local, gyro;
      for (int i=0;i<3;++i) force[i]=(velocity[i]-previous_[i])/dt_-m->opt.gravity[i];
      mju_mulMatTVec3(local.data(),sensor,force.data());
      mju_mulMatTVec3(gyro.data(),sensor,omega.data());
      Imu msg;
      msg.header.frame_id=scan_.header.frame_id;
      msg.header.stamp=rclcpp::Time(stamp_);
      msg.orientation_covariance[0]=-1;
      msg.angular_velocity.x=gyro[0]; msg.angular_velocity.y=gyro[1]; msg.angular_velocity.z=gyro[2];
      msg.linear_acceleration.x=local[0]; msg.linear_acceleration.y=local[1]; msg.linear_acceleration.z=local[2];
      imu_->publish(msg);
    }
    previous_=velocity;
    mju_mulMatVec3(origin.data(),body,mount_.data());
    mju_addTo3(origin.data(),p);
    const int start=sector_*columns/steps_*beams;
    const int count=(sector_+1)*columns/steps_*beams-start;
    for (int i=0;i<count;++i)
      mju_mulMatVec3(&directions_[3*i],sensor,rays_[start+i].data());
    const mjtByte mask[]={0,0,0,0,1,1};
    mj_multiRay(m,d,origin.data(),directions_.data(),mask,1,-1,ids_.data(),ranges_.data(),count,60.);
    for (int i=0;i<count;++i) {
      const double distance=ranges_[i];
      if (!(distance>.5 && distance<60.)) continue;
      if (scan_.points.empty()) {
        scan_.timebase=stamp_;
        scan_.header.stamp=rclcpp::Time(stamp_);
      }
      const auto& ray=rays_[start+i];
      auto& hit=scan_.points.emplace_back();
      hit.x=ray[0]*distance; hit.y=ray[1]*distance; hit.z=ray[2]*distance;
      hit.offset_time=stamp_-scan_.timebase;
      hit.reflectivity=100;
      hit.line=i%beams;
      hit.tag=0x10;
    }
    if (++sector_==steps_) {
      sector_=0;
      if (scan_.points.empty() || !scan_.points.back().offset_time) return;
      scan_.point_num=scan_.points.size();
      lidar_->publish(scan_);
      if (preview_->get_subscription_count()) preview();
    }
  }

 private:
  void preview() {
    Cloud cloud;
    cloud.header=scan_.header;
    cloud.height=1;
    cloud.is_dense=true;
    sensor_msgs::PointCloud2Modifier fields(cloud);
    fields.setPointCloud2FieldsByString(1,"xyz");
    fields.resize(scan_.points.size());
    sensor_msgs::PointCloud2Iterator<float> xyz(cloud,"x");
    for (const auto& p:scan_.points) {
      xyz[0]=p.x; xyz[1]=p.y; xyz[2]=p.z;
      ++xyz;
    }
    preview_->publish(cloud);
  }
};
