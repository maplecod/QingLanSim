// Gazebo Classic 11 的 CPU ray 一次采样，输出本机坐标系中的 ROS 1 扫描和有序点云。
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <gazebo/gazebo.hh>
#include <gazebo/sensors/RaySensor.hh>
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>
#include <std_msgs/Header.h>

namespace gazebo {
namespace {

// 只使用 RaySensor 已完成的同一帧读数。避免在逐点读取时混入下一次采样。
struct RayOutput {
  ros::NodeHandle node;
  ros::Publisher scan;
  ros::Publisher cloud;
  std::string frame;

  void Publish(const sensors::RaySensorPtr &ray) const {
    const bool need_scan = scan && scan.getNumSubscribers() > 0;
    const bool need_cloud = cloud.getNumSubscribers() > 0;
    if (!need_scan && !need_cloud) return;

    const int width = ray->RangeCount();
    const int height = ray->VerticalRangeCount();
    if (width < 2 || height < 1) return;
    std::vector<double> ranges;
    ray->Ranges(ranges);
    if (ranges.size() != static_cast<std::size_t>(width) * height) {
      ROS_WARN_THROTTLE(5.0, "Inconsistent Gazebo ray size for %s", frame.c_str());
      return;
    }

    const auto t = ray->LastMeasurementTime();
    std_msgs::Header header;
    header.frame_id = frame;
    header.stamp = ros::Time(t.sec, t.nsec);
    const double amin = ray->AngleMin().Radian();
    const double amax = ray->AngleMax().Radian();
    const double da = (amax - amin) / (width - 1);
    const double rmin = ray->RangeMin(), rmax = ray->RangeMax();
    if (need_scan && height == 1) {
      sensor_msgs::LaserScan msg;
      msg.header = header;
      msg.angle_min = amin;
      msg.angle_max = amax;
      msg.angle_increment = da;
      msg.range_min = rmin;
      msg.range_max = rmax;
      msg.scan_time = ray->UpdateRate() > 0.0 ? 1.0 / ray->UpdateRate() : 0.0;
      msg.time_increment = 0.0;
      msg.ranges.assign(ranges.begin(), ranges.end());
      scan.publish(msg);
    }
    if (!need_cloud) return;

    sensor_msgs::PointCloud2 msg;
    msg.header = header;
    msg.height = height;
    msg.width = width;
    msg.fields.resize(3);
    for (unsigned i = 0; i < 3; ++i) {
      auto &field = msg.fields[i];
      field.name = "xyz"[i];
      field.offset = i * sizeof(float);
      field.datatype = sensor_msgs::PointField::FLOAT32;
      field.count = 1;
    }
    const std::uint16_t endian = 1;
    msg.is_bigendian = *reinterpret_cast<const unsigned char *>(&endian) == 0;
    msg.is_dense = false;
    msg.point_step = 3 * sizeof(float);
    msg.row_step = msg.width * msg.point_step;
    msg.data.resize(static_cast<std::size_t>(msg.row_step) * msg.height);

    const double vmin = ray->VerticalAngleMin().Radian();
    const double dv = height > 1
        ? (ray->VerticalAngleMax().Radian() - vmin) / (height - 1) : 0.0;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (int j = 0; j < height; ++j) {
      const double v = vmin + j * dv;
      const double cv = std::cos(v), sv = std::sin(v);
      for (int i = 0; i < width; ++i) {
        const std::size_t index = static_cast<std::size_t>(j) * width + i;
        const double r = ranges[index];
        float xyz[3] = {nan, nan, nan};
        if (std::isfinite(r) && r >= rmin && r <= rmax) {
          const double a = amin + i * da;
          xyz[0] = r * cv * std::cos(a);
          xyz[1] = r * cv * std::sin(a);
          xyz[2] = r * sv;
        }
        std::memcpy(msg.data.data() + index * msg.point_step, xyz, sizeof(xyz));
      }
    }
    cloud.publish(msg);
  }
};

}  // namespace

class QinglanRay : public SensorPlugin {
 public:
  void Load(sensors::SensorPtr parent, sdf::ElementPtr sdf) override {
    const auto ray = std::dynamic_pointer_cast<sensors::RaySensor>(parent);
    if (!ros::isInitialized() || !ray || !sdf->HasElement("frameName") ||
        !sdf->HasElement("pointsTopic")) {
      gzerr << "QinglanRay requires gazebo_ros, a ray sensor, frameName and pointsTopic.\n";
      return;
    }
    auto out = std::make_shared<RayOutput>();
    out->frame = sdf->Get<std::string>("frameName");
    out->cloud = out->node.advertise<sensor_msgs::PointCloud2>(
        sdf->Get<std::string>("pointsTopic"), 1);
    if (sdf->HasElement("scanTopic")) {
      out->scan = out->node.advertise<sensor_msgs::LaserScan>(
          sdf->Get<std::string>("scanTopic"), 1);
    }
    // 传感器持有插件，回调只弱引用传感器，避免卸载世界时产生循环引用。
    std::weak_ptr<sensors::RaySensor> weak(ray);
    connection_ = ray->ConnectUpdated([weak, out]() {
      if (auto sensor = weak.lock()) out->Publish(sensor);
    });
    ray->SetActive(true);
  }

 private:
  event::ConnectionPtr connection_;
};

GZ_REGISTER_SENSOR_PLUGIN(QinglanRay)
}  // namespace gazebo
