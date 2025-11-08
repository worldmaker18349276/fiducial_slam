#pragma once

#include <std_msgs/msg/header.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <tf2/transform_datatypes.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

class TransformWithCovariance {
  public: tf2::Transform transform;
  public: double covariance;

  public: TransformWithCovariance() = default;

  // Constructors that make a transform out of the different implementations
  public: TransformWithCovariance(const tf2::Transform& t, double cov = 0.0) : transform(t), covariance(cov) {}
  public: TransformWithCovariance(const geometry_msgs::msg::Transform& t, double cov = 0.0) : covariance(cov) { fromMsg(t, transform); }
  public: TransformWithCovariance(const tf2::Vector3& t, const tf2::Quaternion& q, double cov = 0.0) : transform(q, t), covariance(cov) {}
  public: tf2::Stamped<TransformWithCovariance> stamped(const std_msgs::msg::Header& header) {
    return tf2::Stamped<TransformWithCovariance>(*this, tf2_ros::fromMsg(header.stamp), header.frame_id);
  }
  public: tf2::Stamped<TransformWithCovariance> stamped(tf2::Stamped<TransformWithCovariance>& ref) {
    return tf2::Stamped<TransformWithCovariance>(*this, ref.stamp_, ref.frame_id_);
  }

  // Used to combine this transform with another one increasing total covariance
  public: TransformWithCovariance& operator*=(const TransformWithCovariance& rhs) {
    multiply(rhs);
    return *this;
  }
  public: friend TransformWithCovariance operator*(TransformWithCovariance lhs, const TransformWithCovariance& rhs) {
    lhs *= rhs;
    return lhs;
  }
  public: friend tf2::Stamped<TransformWithCovariance> operator*(tf2::Stamped<TransformWithCovariance> lhs, const tf2::Stamped<TransformWithCovariance>& rhs) {
    lhs *= rhs;
    return lhs;
  }

  // Used to combine this transform with another one keeping covariance the same
  public: TransformWithCovariance& operator*=(const tf2::Transform& rhs) {
    *this *= TransformWithCovariance(rhs);
    return *this;
  }
  public: friend TransformWithCovariance operator*(TransformWithCovariance lhs, const tf2::Transform& rhs) {
    lhs *= rhs;
    return lhs;
  }
  public: friend TransformWithCovariance operator*(const tf2::Transform& lhs, const TransformWithCovariance& rhs) {
    TransformWithCovariance lhs_{lhs};
    lhs_ *= rhs;
    return lhs_;
  }

  public: void multiply(const TransformWithCovariance& rhs);
  public: TransformWithCovariance inverse() const;
  // Update this transform with a new one, with covariances as weights
  // combine covariances using David method
  public: void update(const TransformWithCovariance& newT);
};

using TransformWithCovarianceStamped = tf2::Stamped<TransformWithCovariance>;

inline geometry_msgs::msg::PoseWithCovarianceStamped toPose(const tf2::Stamped<TransformWithCovariance>& in) {
  geometry_msgs::msg::PoseWithCovarianceStamped msg;
  msg.header.stamp = tf2_ros::toMsg(in.stamp_);
  msg.header.frame_id = in.frame_id_;

  toMsg(in.transform, msg.pose.pose);

  std::fill(msg.pose.covariance.begin(), msg.pose.covariance.end(), 0);

  for (int i=0; i<6; i++) {
    msg.pose.covariance[i*6+i] = in.covariance;  // Fill the diagonal
  }

  return msg;
}

inline geometry_msgs::msg::TransformStamped toMsg(const tf2::Stamped<TransformWithCovariance>& in) {
  geometry_msgs::msg::TransformStamped msg;
  msg.header.stamp = tf2_ros::toMsg(in.stamp_);
  msg.header.frame_id = in.frame_id_;
  msg.transform = toMsg(in.transform);

  return msg;
}
