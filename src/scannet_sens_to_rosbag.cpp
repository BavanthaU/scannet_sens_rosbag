#include <ros/time.h>
#include <rosbag/bag.h>

#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_msgs/TFMessage.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <sensorData.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {

uint64_t computeEarliestTimestamp(const ml::SensorData& sd) {
  uint64_t min_ts = std::numeric_limits<uint64_t>::max();
  bool found = false;

  for (const auto& frame : sd.m_frames) {
    const uint64_t color_ts = frame.getTimeStampColor();
    if (color_ts > 0) {
      min_ts = std::min(min_ts, color_ts);
      found = true;
    }
    const uint64_t depth_ts = frame.getTimeStampDepth();
    if (depth_ts > 0) {
      min_ts = std::min(min_ts, depth_ts);
      found = true;
    }
  }
  for (const auto& imu : sd.m_IMUFrames) {
    if (imu.timeStamp > 0) {
      min_ts = std::min(min_ts, imu.timeStamp);
      found = true;
    }
  }

  if (!found) {
    return 0;
  }
  return min_ts;
}

uint64_t estimateFramePeriodUs(const ml::SensorData& sd) {
  uint64_t prev_ts = 0;
  bool prev_valid = false;
  uint64_t best_period = std::numeric_limits<uint64_t>::max();

  for (const auto& frame : sd.m_frames) {
    uint64_t ts = frame.getTimeStampColor();
    if (ts == 0) {
      ts = frame.getTimeStampDepth();
    }
    if (ts == 0) {
      continue;
    }
    if (prev_valid && ts > prev_ts) {
      best_period = std::min(best_period, ts - prev_ts);
    }
    prev_ts = ts;
    prev_valid = true;
  }

  if (best_period == std::numeric_limits<uint64_t>::max() || best_period == 0) {
    return 33333ULL;
  }
  return best_period;
}

ros::Time toRosTime(uint64_t timestamp_us, uint64_t base_timestamp_us) {
  if (timestamp_us < base_timestamp_us) {
    timestamp_us = base_timestamp_us;
  }
  const uint64_t delta = timestamp_us - base_timestamp_us;
  const uint32_t secs = static_cast<uint32_t>(delta / 1000000ULL);
  uint32_t nsecs = static_cast<uint32_t>((delta % 1000000ULL) * 1000ULL);
  if (secs == 0u && nsecs == 0u) {
    nsecs = ros::TIME_MIN.nsec;
  }
  return ros::Time(secs, nsecs);
}

bool poseIsFinite(const ml::mat4f& pose) {
  for (int i = 0; i < 16; ++i) {
    if (!std::isfinite(static_cast<double>(pose.matrix[i]))) {
      return false;
    }
  }
  return true;
}

Eigen::Quaterniond rotationToQuaternion(const ml::mat4f& pose) {
  Eigen::Matrix3d rot;
  rot << static_cast<double>(pose._m00), static_cast<double>(pose._m01),
      static_cast<double>(pose._m02), static_cast<double>(pose._m10),
      static_cast<double>(pose._m11), static_cast<double>(pose._m12),
      static_cast<double>(pose._m20), static_cast<double>(pose._m21),
      static_cast<double>(pose._m22);
  Eigen::Quaterniond q(rot);
  q.normalize();
  return q;
}

geometry_msgs::PoseStamped makePoseMessage(const ml::SensorData::RGBDFrame& frame,
                                           const std::string& world_frame_id,
                                           const ros::Time& stamp) {
  geometry_msgs::PoseStamped pose_msg;
  pose_msg.header.stamp = stamp;
  pose_msg.header.frame_id = world_frame_id;
  pose_msg.pose.position.x = frame.getCameraToWorld()._m03;
  pose_msg.pose.position.y = frame.getCameraToWorld()._m13;
  pose_msg.pose.position.z = frame.getCameraToWorld()._m23;

  const Eigen::Quaterniond q = rotationToQuaternion(frame.getCameraToWorld());
  pose_msg.pose.orientation.x = q.x();
  pose_msg.pose.orientation.y = q.y();
  pose_msg.pose.orientation.z = q.z();
  pose_msg.pose.orientation.w = q.w();
  return pose_msg;
}

geometry_msgs::TransformStamped makeTransformMessage(
    const ml::SensorData::RGBDFrame& frame, const std::string& world_frame_id,
    const std::string& camera_frame_id, const ros::Time& stamp) {
  geometry_msgs::TransformStamped tf_msg;
  tf_msg.header.stamp = stamp;
  tf_msg.header.frame_id = world_frame_id;
  tf_msg.child_frame_id = camera_frame_id;
  tf_msg.transform.translation.x = frame.getCameraToWorld()._m03;
  tf_msg.transform.translation.y = frame.getCameraToWorld()._m13;
  tf_msg.transform.translation.z = frame.getCameraToWorld()._m23;

  const Eigen::Quaterniond q = rotationToQuaternion(frame.getCameraToWorld());
  tf_msg.transform.rotation.x = q.x();
  tf_msg.transform.rotation.y = q.y();
  tf_msg.transform.rotation.z = q.z();
  tf_msg.transform.rotation.w = q.w();
  return tf_msg;
}

sensor_msgs::CameraInfo makeCameraInfoMessage(const ml::SensorData& sd,
                                              const std::string& frame_id,
                                              const ros::Time& stamp) {
  sensor_msgs::CameraInfo info_msg;
  info_msg.header.stamp = stamp;
  info_msg.header.frame_id = frame_id;
  info_msg.width = sd.m_colorWidth;
  info_msg.height = sd.m_colorHeight;

  const ml::mat4f& intr = sd.m_calibrationColor.m_intrinsic;
  info_msg.K[0] = intr._m00;
  info_msg.K[1] = intr._m01;
  info_msg.K[2] = intr._m02;
  info_msg.K[3] = intr._m10;
  info_msg.K[4] = intr._m11;
  info_msg.K[5] = intr._m12;
  info_msg.K[6] = intr._m20;
  info_msg.K[7] = intr._m21;
  info_msg.K[8] = intr._m22;

  info_msg.R[0] = 1.0;
  info_msg.R[1] = 0.0;
  info_msg.R[2] = 0.0;
  info_msg.R[3] = 0.0;
  info_msg.R[4] = 1.0;
  info_msg.R[5] = 0.0;
  info_msg.R[6] = 0.0;
  info_msg.R[7] = 0.0;
  info_msg.R[8] = 1.0;

  info_msg.P[0] = intr._m00;
  info_msg.P[1] = intr._m01;
  info_msg.P[2] = intr._m02;
  info_msg.P[3] = 0.0;
  info_msg.P[4] = intr._m10;
  info_msg.P[5] = intr._m11;
  info_msg.P[6] = intr._m12;
  info_msg.P[7] = 0.0;
  info_msg.P[8] = intr._m20;
  info_msg.P[9] = intr._m21;
  info_msg.P[10] = intr._m22;
  info_msg.P[11] = 0.0;

  // ScanNet intrinsics are already rectified; distortion is not provided.
  info_msg.distortion_model = "plumb_bob";
  info_msg.D.resize(5, 0.0);

  return info_msg;
}

Eigen::Quaterniond rpyToQuaternion(const ml::vec3d& rpy) {
  const Eigen::AngleAxisd roll_angle(rpy.x, Eigen::Vector3d::UnitX());
  const Eigen::AngleAxisd pitch_angle(rpy.y, Eigen::Vector3d::UnitY());
  const Eigen::AngleAxisd yaw_angle(rpy.z, Eigen::Vector3d::UnitZ());
  Eigen::Quaterniond q = yaw_angle * pitch_angle * roll_angle;
  q.normalize();
  return q;
}

sensor_msgs::Imu makeImuMessage(const ml::SensorData::IMUFrame& imu_frame,
                                const std::string& frame_id,
                                const ros::Time& stamp) {
  sensor_msgs::Imu imu_msg;
  imu_msg.header.stamp = stamp;
  imu_msg.header.frame_id = frame_id;

  imu_msg.angular_velocity.x = imu_frame.rotationRate.x;
  imu_msg.angular_velocity.y = imu_frame.rotationRate.y;
  imu_msg.angular_velocity.z = imu_frame.rotationRate.z;
  imu_msg.angular_velocity_covariance[0] = -1.0;
  imu_msg.angular_velocity_covariance[4] = -1.0;
  imu_msg.angular_velocity_covariance[8] = -1.0;

  imu_msg.linear_acceleration.x = imu_frame.acceleration.x;
  imu_msg.linear_acceleration.y = imu_frame.acceleration.y;
  imu_msg.linear_acceleration.z = imu_frame.acceleration.z;
  imu_msg.linear_acceleration_covariance[0] = -1.0;
  imu_msg.linear_acceleration_covariance[4] = -1.0;
  imu_msg.linear_acceleration_covariance[8] = -1.0;

  if (std::isfinite(imu_frame.attitude.x) && std::isfinite(imu_frame.attitude.y) &&
      std::isfinite(imu_frame.attitude.z)) {
    const Eigen::Quaterniond q = rpyToQuaternion(imu_frame.attitude);
    imu_msg.orientation.x = q.x();
    imu_msg.orientation.y = q.y();
    imu_msg.orientation.z = q.z();
    imu_msg.orientation.w = q.w();
    imu_msg.orientation_covariance[0] = 0.0;
    imu_msg.orientation_covariance[4] = 0.0;
    imu_msg.orientation_covariance[8] = 0.0;
  } else {
    imu_msg.orientation_covariance[0] = -1.0;
    imu_msg.orientation_covariance[4] = -1.0;
    imu_msg.orientation_covariance[8] = -1.0;
  }

  return imu_msg;
}

void printUsage(const std::string& exec_name) {
  std::cout << "Usage: " << exec_name
            << " <input.sens> <output.bag> [--color_topic TOPIC]"
               " [--camera_info_topic TOPIC] [--imu_topic TOPIC]"
               " [--pose_topic TOPIC] [--camera_frame FRAME]"
               " [--world_frame FRAME] [--skip_pose] [--dump_dir DIR]\n";
}

}  // namespace

int main(int argc, char** argv) {
  ros::Time::init();

  if (argc < 3) {
    printUsage(argv[0]);
    return EXIT_FAILURE;
  }

  const std::string sens_path = argv[1];
  const std::string bag_path = argv[2];

  std::string color_topic = "/camera/color/image_raw";
  std::string camera_info_topic = "/camera/color/camera_info";
  std::string imu_topic = "/imu/data";
  std::string pose_topic = "/camera/pose";
  std::string camera_frame_id = "scannet_camera";
  std::string world_frame_id = "scannet_world";
  bool export_pose = true;
  std::string dump_dir;

  for (int i = 3; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--color_topic" && i + 1 < argc) {
      color_topic = argv[++i];
    } else if (arg == "--camera_info_topic" && i + 1 < argc) {
      camera_info_topic = argv[++i];
    } else if (arg == "--imu_topic" && i + 1 < argc) {
      imu_topic = argv[++i];
    } else if (arg == "--pose_topic" && i + 1 < argc) {
      pose_topic = argv[++i];
    } else if (arg == "--camera_frame" && i + 1 < argc) {
      camera_frame_id = argv[++i];
    } else if (arg == "--world_frame" && i + 1 < argc) {
      world_frame_id = argv[++i];
    } else if (arg == "--skip_pose") {
      export_pose = false;
    } else if (arg == "--dump_dir" && i + 1 < argc) {
      dump_dir = argv[++i];
    } else {
      std::cerr << "Unknown or incomplete argument: " << arg << "\n";
      printUsage(argv[0]);
      return EXIT_FAILURE;
    }
  }

  try {
    std::cout << "Loading ScanNet sensor data from: " << sens_path << std::endl;
    ml::SensorData sensor_data(sens_path);
    std::cout << "Loaded " << sensor_data.m_frames.size() << " RGB-D frames and "
              << sensor_data.m_IMUFrames.size() << " IMU samples" << std::endl;

    const uint64_t base_timestamp_us = computeEarliestTimestamp(sensor_data);
    std::cout << "Timestamp normalization base (microseconds): "
              << base_timestamp_us << std::endl;
    const uint64_t frame_period_us = estimateFramePeriodUs(sensor_data);
    std::cout << "Estimated frame period (microseconds): " << frame_period_us
              << std::endl;

    rosbag::Bag bag;
    bag.open(bag_path, rosbag::bagmode::Write);
    std::cout << "Writing ROS bag to: " << bag_path << std::endl;

    size_t color_written = 0;
    size_t pose_written = 0;
    size_t tf_written = 0;
    uint64_t last_frame_timestamp = base_timestamp_us;
    bool last_timestamp_initialized = false;

    for (size_t frame_idx = 0; frame_idx < sensor_data.m_frames.size();
         ++frame_idx) {
      const auto& frame = sensor_data.m_frames[frame_idx];
      uint64_t frame_timestamp_us = frame.getTimeStampColor();
      if (frame_timestamp_us == 0) {
        frame_timestamp_us = frame.getTimeStampDepth();
      }
      if (!last_timestamp_initialized) {
        if (frame_timestamp_us == 0) {
          frame_timestamp_us = base_timestamp_us;
        }
        last_timestamp_initialized = true;
      }
      if (frame_timestamp_us == 0) {
        frame_timestamp_us = last_frame_timestamp + frame_period_us;
      }
      if (frame_timestamp_us <= last_frame_timestamp) {
        frame_timestamp_us = last_frame_timestamp + frame_period_us;
      }
      last_frame_timestamp = frame_timestamp_us;

      const ros::Time stamp = toRosTime(frame_timestamp_us, base_timestamp_us);

      if (frame_idx < 5) {
        std::cout << "Frame " << frame_idx << " timestamps (color="
                  << frame.getTimeStampColor() << ", depth="
                  << frame.getTimeStampDepth()
                  << ") -> normalized " << stamp.toSec() << " s" << std::endl;
      }

      ml::vec3uc* color_ptr = nullptr;
      try {
        color_ptr = sensor_data.decompressColorAlloc(frame_idx);
      } catch (const std::exception& e) {
        std::cerr << "Failed to decompress color frame " << frame_idx << ": "
                  << e.what() << std::endl;
        continue;
      }

      const size_t color_pixels =
          static_cast<size_t>(sensor_data.m_colorWidth) *
          static_cast<size_t>(sensor_data.m_colorHeight);
      const size_t color_bytes = color_pixels * 3;

      sensor_msgs::Image color_msg;
      color_msg.header.stamp = stamp;
      color_msg.header.frame_id = camera_frame_id;
      color_msg.height = sensor_data.m_colorHeight;
      color_msg.width = sensor_data.m_colorWidth;
      color_msg.encoding = "rgb8";
      color_msg.is_bigendian = 0;
      color_msg.step = sensor_data.m_colorWidth * 3;
      color_msg.data.resize(color_bytes);
      std::memcpy(color_msg.data.data(),
                  reinterpret_cast<unsigned char*>(color_ptr), color_bytes);
      std::free(color_ptr);

      ros::Time safe_stamp = stamp;
      if (safe_stamp < ros::TIME_MIN) {
        safe_stamp = ros::TIME_MIN;
      }

      bag.write(color_topic, safe_stamp, color_msg);
      ++color_written;

      const sensor_msgs::CameraInfo camera_info_msg =
          makeCameraInfoMessage(sensor_data, camera_frame_id, safe_stamp);
      bag.write(camera_info_topic, safe_stamp, camera_info_msg);

      if (export_pose && poseIsFinite(frame.getCameraToWorld())) {
        const geometry_msgs::PoseStamped pose_msg =
            makePoseMessage(frame, world_frame_id, safe_stamp);
        bag.write(pose_topic, safe_stamp, pose_msg);
        ++pose_written;

        tf2_msgs::TFMessage tf_msg;
        tf_msg.transforms.push_back(
            makeTransformMessage(frame, world_frame_id, camera_frame_id,
                                 safe_stamp));
        bag.write("/tf", safe_stamp, tf_msg);
        ++tf_written;
      }
    }

    size_t imu_written = 0;
    for (const auto& imu_frame : sensor_data.m_IMUFrames) {
      ros::Time stamp =
          toRosTime(imu_frame.timeStamp, base_timestamp_us);
      if (stamp < ros::TIME_MIN) {
        stamp = ros::TIME_MIN;
      }
      const sensor_msgs::Imu imu_msg =
          makeImuMessage(imu_frame, camera_frame_id, stamp);
      bag.write(imu_topic, stamp, imu_msg);
      ++imu_written;
    }

    bag.close();

    std::cout << "Finished writing bag.\n  Color frames: " << color_written
              << "\n  Pose messages: " << pose_written
              << "\n  TF messages: " << tf_written
              << "\n  IMU messages: " << imu_written << std::endl;

    if (!dump_dir.empty()) {
      std::cout << "Dumping raw frames to: " << dump_dir << std::endl;
      sensor_data.saveToImages(dump_dir);
    }
  } catch (const std::exception& e) {
    std::cerr << "Failed to export ScanNet data: " << e.what() << std::endl;
    return EXIT_FAILURE;
  }

  return EXIT_SUCCESS;
}
