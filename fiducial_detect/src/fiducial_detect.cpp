/*
 * Copyright (c) 2017-20, Ubiquity Robotics Inc., Austin Hendrix
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 * The views and conclusions contained in the software and documentation are
 * those of the authors and should not be interpreted as representing official
 * policies, either expressed or implied, of the FreeBSD Project.
 *
 */

#include <boost/algorithm/string.hpp>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/core/quaternion.hpp>
#include <cv_bridge/cv_bridge.h>

#include "fiducial_msgs/msg/fiducial_array.hpp"
#include "fiducial_msgs/msg/fiducial_transform_array.hpp"


class CameraModel final {
  public: enum class DistortionModel { Unknown, PlumbBob, Fisheye };
  public: DistortionModel distortion_model = DistortionModel::Unknown;
  public: cv::Mat intrinsic_matrix;
  public: cv::Mat distortion_coeffs;
  public: std::string frame_id;
  
  public: CameraModel() = default;
  
  public: void fromMessage(const sensor_msgs::msg::CameraInfo& msg) {
    if (msg.distortion_model == "plumb_bob") {
      distortion_model = DistortionModel::PlumbBob;
    } else if (msg.distortion_model == "fisheye") {
      distortion_model = DistortionModel::Fisheye;
    } else {
      distortion_model = DistortionModel::Unknown;
    }

    intrinsic_matrix = cv::Mat::zeros(3, 3, CV_64F);
    distortion_coeffs = cv::Mat::zeros(1, msg.d.size(), CV_64F);

    for (int i=0; i<3; i++) {
      for (int j=0; j<3; j++) {
        intrinsic_matrix.at<double>(i, j) = msg.k[i*3+j];
      }
    }

    for (int i=0; i<(int)msg.d.size(); i++) {
      distortion_coeffs.at<double>(0, i) = msg.d[i];
    }
    
    frame_id = msg.header.frame_id;
  }

  public: void drawAxis(cv::Mat image, const cv::Vec3d& rvec, const cv::Vec3d& tvec, double size) const {
    if (distortion_model == CameraModel::DistortionModel::PlumbBob) {
      cv::aruco::drawAxis(
        image,
        intrinsic_matrix,
        distortion_coeffs,
        rvec, tvec,
        (float)size
      );
    } else if (distortion_model == CameraModel::DistortionModel::Fisheye) {
      std::vector<cv::Point3f> vertices {
        cv::Point3f(0.0f, 0.0f, 0.0f),
        cv::Point3f(size, 0.0f, 0.0f),
        cv::Point3f(0.0f, size, 0.0f),
        cv::Point3f(0.0f, 0.0f, size),
      };
      std::vector<cv::Point2f> points;
      cv::fisheye::projectPoints(vertices, points, rvec, tvec, intrinsic_matrix, distortion_coeffs);
      cv::line(image, points[0], points[1], cv::Scalar(255, 0, 0), 3);
      cv::line(image, points[0], points[2], cv::Scalar(0, 255, 0), 3);
      cv::line(image, points[0], points[3], cv::Scalar(0, 0, 255), 3);
    }
  }

  public: bool solvePnP(const std::vector<cv::Point3f>& obj_points, const std::vector<cv::Point2f>& image_points, const cv::Vec3d& rvec, const cv::Vec3d& tvec) const {
    if (distortion_model == CameraModel::DistortionModel::PlumbBob) {
      return cv::solvePnP(obj_points, image_points, intrinsic_matrix, distortion_coeffs, rvec, tvec);
    } else if (distortion_model == CameraModel::DistortionModel::Fisheye) {
      std::vector<cv::Point2f> image_points_;
      cv::fisheye::undistortPoints(image_points, image_points_, intrinsic_matrix, distortion_coeffs);
      return cv::solvePnP(obj_points, image_points_, cv::Mat::eye(3, 3, CV_64F), cv::noArray(), rvec, tvec);
    }
    return false;
  }
  
  public: std::vector<cv::Point2f> projectPoints(const std::vector<cv::Point3f>& obj_points, const cv::Vec3d& rvec, const cv::Vec3d& tvec) const {
    if (distortion_model == CameraModel::DistortionModel::PlumbBob) {
      std::vector<cv::Point2f> projected_points;
      cv::projectPoints(obj_points, rvec, tvec, intrinsic_matrix, distortion_coeffs, projected_points);
      return projected_points;
    } else if (distortion_model == CameraModel::DistortionModel::Fisheye) {
      std::vector<cv::Point2f> projected_points;
      cv::fisheye::projectPoints(obj_points, projected_points, rvec, tvec, intrinsic_matrix, distortion_coeffs);
      return projected_points;
    }
    return {};
  }
};

class FiducialDetectNode final : public rclcpp::Node {
  public: FiducialDetectNode() : Node("fiducial_detect_node") {

    {
      int dicno;
      this->get_parameter_or<int>("dictionary", dicno, 7);
      dictionary = cv::aruco::getPredefinedDictionary(dicno);
    }

    detector_parameters = cv::aruco::DetectorParameters::create();

    {
      std::string fiducial_sizes_str;
      this->get_parameter_or<std::string>("fiducial_sizes", fiducial_sizes_str, "1-999: 0.14");
      fiducial_sizes = parseFiducialSizes(fiducial_sizes_str);
    }

    this->get_parameter_or<bool>("do_pose_estimation", do_pose_estimation, true);

    camera_info_sub = create_subscription<sensor_msgs::msg::CameraInfo>(
      "camera_info", 1, std::bind(&FiducialDetectNode::cameraInfoCallback, this, std::placeholders::_1));
    image_sub = create_subscription<sensor_msgs::msg::Image>(
      "image_raw", 1, std::bind(&FiducialDetectNode::imageCallback, this, std::placeholders::_1));
    vertices_pub = create_publisher<fiducial_msgs::msg::FiducialArray>("fiducial_vertices", 10);
    poses_pub = create_publisher<fiducial_msgs::msg::FiducialTransformArray>("fiducial_poses", 10);
    image_pub = create_publisher<sensor_msgs::msg::Image>("fiducial_image", 10);
  }

  private: CameraModel camera;
  private: rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub;
  private: void cameraInfoCallback(const sensor_msgs::msg::CameraInfo& msg) {
    camera.fromMessage(msg);
    camera_info_sub.reset();
  }

  private: bool do_pose_estimation;
  private: rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub;
  private: rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub;
  private: void imageCallback(const sensor_msgs::msg::Image& msg) {
    if (camera.distortion_model == CameraModel::DistortionModel::Unknown) return;

    const bool publish_images = image_pub->get_subscription_count() > 0;

    cv_bridge::CvImagePtr img = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);

    std::vector<std::vector<cv::Point2f>> corners;
    std::vector<int> ids;
    std::vector<double> sizes;

    determineMarkerAndPublish(img, publish_images, corners, ids, sizes, msg.header);

    if (do_pose_estimation) {
      estimatePoseAndPublish(img, publish_images, corners, ids, sizes, msg.header);
    }

    if (publish_images) {
      image_pub->publish(*img->toImageMsg());
    }
  }

  private: cv::Ptr<cv::aruco::Dictionary> dictionary;
  private: cv::Ptr<cv::aruco::DetectorParameters> detector_parameters;
  private: std::map<int, double> fiducial_sizes;
  private: rclcpp::Publisher<fiducial_msgs::msg::FiducialArray>::SharedPtr vertices_pub;
  private: void determineMarkerAndPublish(
    cv_bridge::CvImagePtr img,
    bool publish_images,
    std::vector<std::vector<cv::Point2f>>& corners,
    std::vector<int>& ids,
    std::vector<double>& sizes,
    const std_msgs::msg::Header& header
  ) {
    cv::aruco::detectMarkers(img->image, dictionary, corners, ids, detector_parameters);
    if (publish_images)
      cv::aruco::drawDetectedMarkers(img->image, corners, ids);
    sizes.resize(ids.size(), 0.0);

    size_t j = 0;
    for (size_t i=0; i<ids.size(); i++) {
      auto it = fiducial_sizes.find(ids[i]);
      if (it == fiducial_sizes.end()) {
        RCLCPP_DEBUG(this->get_logger(), "Ignoring fiducial#%d", ids[i]);
        continue;
      }
      corners[j] = corners[i];
      ids[j] = ids[i];
      sizes[j] = it->second;
      j++;
    }
    corners.resize(j);
    ids.resize(j);
    sizes.resize(j);

    // publish message    
    fiducial_msgs::msg::FiducialArray msg;
    msg.header.stamp = header.stamp;
    msg.header.frame_id = header.frame_id;
    for (size_t i=0; i<ids.size(); i++) {
      fiducial_msgs::msg::Fiducial fid;
      fid.fiducial_id = ids[i];

      fid.x0 = corners[i][0].x;
      fid.y0 = corners[i][0].y;
      fid.x1 = corners[i][1].x;
      fid.y1 = corners[i][1].y;
      fid.x2 = corners[i][2].x;
      fid.y2 = corners[i][2].y;
      fid.x3 = corners[i][3].x;
      fid.y3 = corners[i][3].y;
      msg.fiducials.push_back(fid);
    }

    vertices_pub->publish(msg);
  }

  private: std::map<int, double> parseFiducialSizes(const std::string& str) const {
    std::map<int, double> fiducial_sizes;
    
    std::vector<std::string> strs;
    boost::split(strs, str, boost::is_any_of(","));
    for (const std::string& element : strs) {
      if (element == "") continue;

      std::vector<std::string> parts;
      boost::split(parts, element, boost::is_any_of(":"));
      if (parts.size() != 2) {
        RCLCPP_ERROR(this->get_logger(), "Malformed fiducial_sizes: %s", element.c_str());
        return {};
      }

      double size = std::stod(parts[1]);
      std::vector<std::string> range;
      boost::split(range, parts[0], boost::is_any_of("-"));
      if (range.size() != 2 && range.size() != 1) {
        RCLCPP_ERROR(this->get_logger(), "Malformed fiducial_sizes: %s", element.c_str());
        return {};
      }
      if (range.size() == 1) range.push_back(range[0]);
      
      int start = std::stoi(range[0]);
      int end = std::stoi(range[1]);

      for (int j=start; j<=end; j++)
        fiducial_sizes[j] = size;
    }
    return fiducial_sizes;
  }

  private: rclcpp::Publisher<fiducial_msgs::msg::FiducialTransformArray>::SharedPtr poses_pub;
  private: void estimatePoseAndPublish(
    cv_bridge::CvImagePtr img,
    bool publish_images,
    const std::vector<std::vector<cv::Point2f>>& corners,
    const std::vector<int>& ids,
    const std::vector<double>& sizes,
    const std_msgs::msg::Header& header
  ) {
    std::vector<cv::Vec3d> rvecs;
    std::vector<cv::Vec3d> tvecs;
    std::vector<double> reprojection_error;
    estimatePoseMarkersIndividually(corners, sizes, rvecs, tvecs, reprojection_error);

    fiducial_msgs::msg::FiducialTransformArray msg;
    msg.header.stamp = header.stamp;
    msg.header.frame_id = header.frame_id;

    for (size_t i=0; i<ids.size(); i++) {
      if (publish_images) {
        camera.drawAxis(img->image, rvecs[i], tvecs[i], sizes[i]);
      }
      RCLCPP_DEBUG(this->get_logger(),
        "Detected id %d T %.2f %.2f %.2f R %.2f %.2f %.2f",
        ids[i],
        tvecs[i][0], tvecs[i][1], tvecs[i][2],
        rvecs[i][0], rvecs[i][1], rvecs[i][2]
      );

      fiducial_msgs::msg::FiducialTransform ft;
      {
        ft.fiducial_id = ids[i];
        auto q = cv::Quatd::createFromRvec(rvecs[i]);
        ft.transform.translation.x = tvecs[i][0];
        ft.transform.translation.y = tvecs[i][1];
        ft.transform.translation.z = tvecs[i][2];
        ft.transform.rotation.w = q[0];
        ft.transform.rotation.x = q[1];
        ft.transform.rotation.y = q[2];
        ft.transform.rotation.z = q[3];
        ft.reprojection_error = reprojection_error[i];
      }
      msg.transforms.push_back(ft);
    }

    poses_pub->publish(msg);
  }

  private: void estimatePoseMarkersIndividually(
    const std::vector<std::vector<cv::Point2f>>& corners,
    const std::vector<double>& sizes,
    std::vector<cv::Vec3d>& rvecs,
    std::vector<cv::Vec3d>& tvecs,
    std::vector<double>& reprojection_error
  ) const {
    const size_t n = corners.size();
    rvecs.reserve(n);
    tvecs.reserve(n);
    reprojection_error.reserve(n);

    for (size_t i=0; i<n; i++) {
      float r = sizes[i] / 2.0f;
      std::vector<cv::Point3f> obj_points = {
        cv::Vec3f(-r, r, 0),
        cv::Vec3f( r, r, 0),
        cv::Vec3f( r,-r, 0),
        cv::Vec3f(-r,-r, 0),
      };

      camera.solvePnP(obj_points, corners[i], rvecs[i], tvecs[i]);

      std::vector<cv::Point2f> projected_points = camera.projectPoints(obj_points, rvecs[i], tvecs[i]);

      double err_sq = 0.0;
      for (size_t j=0; j<4; j++) {
        auto dis = corners[i][j] - projected_points[j];
        err_sq += dis.dot(dis);
      }
      reprojection_error[i] = std::sqrt(err_sq / 4.0);
    }
  }
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FiducialDetectNode>());
  rclcpp::shutdown();
  return 0;
}
