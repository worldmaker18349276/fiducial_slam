/*
 * Copyright (c) 2017-20, Ubiquity Robotics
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

#include <chrono>
#include <iostream>
#include <fstream>
#include <filesystem>

#include <rclcpp/rclcpp.hpp>

#include <tf2/transform_datatypes.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "fiducial_slam/transform_with_covariance.hpp"
#include "fiducial_msgs/msg/fiducial_transform_array.hpp"
#include "fiducial_msgs/msg/fiducial_map_entry_array.hpp"

class Observation final {
  public: int fiducial_id;
  public: TransformWithCovarianceStamped T_fid_cam;
  public: TransformWithCovarianceStamped T_cam_fid;

  public: Observation() {}
  public: Observation(int fiducial_id, const TransformWithCovarianceStamped& T_cam_fid)
    : fiducial_id(fiducial_id), T_cam_fid(T_cam_fid) {
    T_fid_cam = T_cam_fid;
    T_fid_cam.setData(T_cam_fid.inverse());
  }
};

// A single fiducial that is in the map
class Fiducial final {
  public: int id;
  public: int num_obs = 0;
  public: bool visible = false;
  public: std::set<int> links;  // Stores the IDs of connected fiducials

  // map->cam
  public: TransformWithCovarianceStamped pose;

  public: Fiducial() {}

  public: Fiducial(int id, const TransformWithCovarianceStamped& pose) : id(id), pose(pose) {}

  // Update a fiducial position in map with a new estimate
  public: void update(const TransformWithCovarianceStamped& new_pose) {
    pose.update(new_pose);
    num_obs++;
  }
};

class FiducialSlamNode final : public rclcpp::Node {
  private: std::string map_frame_id;

  public: FiducialSlamNode() : Node("fiducial_slam_node") {
    const std::string default_map_file = std::string(getenv("HOME")) + "/.ros/slam/map.txt";
    this->declare_parameter("weighting_scale", 1e9);
    this->declare_parameter("map_frame_id", "map");
    this->declare_parameter("read_only_map", false);
    this->declare_parameter("systematic_error", 0.01);
    this->declare_parameter("fiducial_size", 0.14);
    this->declare_parameter("map_file", default_map_file);

    weighting_scale = this->get_parameter("weighting_scale").as_double();
    map_frame_id = this->get_parameter("map_frame_id").as_string();
    read_only_map = this->get_parameter("read_only_map").as_bool();
    systematic_error = this->get_parameter("systematic_error").as_double();
    fiducial_size = this->get_parameter("fiducial_size").as_double();
    auto map_file_str = this->get_parameter("map_file").as_string();
    if (map_file_str.empty()) map_file_str = default_map_file;
    map_filename = std::filesystem::absolute(map_file_str);
    
    loadMap();

    pose_sub = create_subscription<fiducial_msgs::msg::FiducialTransformArray>(
      "fiducial_poses", 10, std::bind(&FiducialSlamNode::posesCallback, this, std::placeholders::_1));
    pose_pub = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("pose", 1);
    map_pub = create_publisher<fiducial_msgs::msg::FiducialMapEntryArray>("fiducial_map", 1);
    map_vis_pub = create_publisher<visualization_msgs::msg::Marker>("fiducial_map_vis", 100);
    const auto update_period = std::chrono::seconds(1);
    timer = create_wall_timer(update_period, std::bind(&FiducialSlamNode::updateCallback, this));
  }

  public: ~FiducialSlamNode() {
    if (!read_only_map) {
      saveMap();
    }
  }

  private: static constexpr double focal_length = 460.0;
  private: double weighting_scale;
  private: rclcpp::Subscription<fiducial_msgs::msg::FiducialTransformArray>::SharedPtr pose_sub;
  private: void posesCallback(const fiducial_msgs::msg::FiducialTransformArray& msg) {
    std::vector<Observation> observations;

    for (size_t i = 0; i < msg.transforms.size(); i++) {
      const fiducial_msgs::msg::FiducialTransform& ft = msg.transforms[i];

      tf2::Vector3 tvec;
      fromMsg(ft.transform.translation, tvec);
      tf2::Quaternion q;
      fromMsg(ft.transform.rotation, q);

      // Convert reprojection_error (in pixels) to object_error (in meters)
      double object_error = msg.transforms[i].reprojection_error * std::abs(tvec.z()) / focal_length;
      double covariance = weighting_scale * std::pow(object_error, 2);

      observations.push_back(Observation(
        ft.fiducial_id,
        TransformWithCovariance(ft.transform, covariance).stamped(msg.header)
      ));
    }

    update(observations);
  }

  private: bool read_only_map;
  private: std::map<int, Fiducial> fiducials;
  private: rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub;
  private: void update(std::vector<Observation>& obs) {
    RCLCPP_INFO(this->get_logger(), "Updating map with %d observations. Map has %d fiducials", (int)obs.size(), (int)fiducials.size());

    if (!obs.empty() && fiducials.empty() && map_initializer == nullptr) {
      map_initializer = std::make_unique<MapInitializer>(*this, fiducials);
    }

    if (map_initializer != nullptr) {
      bool done = map_initializer->update(obs);
      if (done) map_initializer.reset();
    } else {
      TransformWithCovarianceStamped T_map_cam = updatePose(obs);
      // publish camera pose
      pose_pub->publish(toPose(T_map_cam));

      if (T_map_cam.covariance >= 0 && !read_only_map) {
        updateMap(obs, T_map_cam);
      }
    }

    publishMap();
  }

  private: rclcpp::TimerBase::SharedPtr timer;
  private: void updateCallback() {
    for (const auto& [_, fiducial] : fiducials) {
      publishMarker(fiducial, false);
    }
  }

  private: class MapInitializer final {
    private: rclcpp::Node& node;
    private: std::map<int, Fiducial>& fiducials;
    public: MapInitializer(rclcpp::Node& node, std::map<int, Fiducial>& fiducials) : node(node), fiducials(fiducials) {}
    
    private: int frame_num = 0;
    private: int origin_fiducial_id = -1;
    public: bool update(const std::vector<Observation>& obs) {
      RCLCPP_INFO(node.get_logger(), "Auto init map %d", frame_num);
      frame_num++;

      if (origin_fiducial_id == -1) {
        int idx = findClosestObs(obs);

        if (idx == -1) {
          RCLCPP_WARN(node.get_logger(), "Could not find a fiducial to initialize map from");
          return false;
        }
        const Observation& o = obs[idx];
        origin_fiducial_id = o.fiducial_id;

        RCLCPP_INFO(node.get_logger(), "Initializing map from fiducial %d", o.fiducial_id);

        fiducials[o.fiducial_id] = Fiducial(o.fiducial_id, o.T_cam_fid);
      } else {
        for (const Observation& o : obs) {
          if (o.fiducial_id == origin_fiducial_id) {
            TransformWithCovarianceStamped T_cam_fid_o = o.T_cam_fid;

            tf2::Vector3 trans = T_cam_fid_o.transform.getOrigin();
            RCLCPP_INFO(node.get_logger(), "Estimate of %d from base %lf %lf %lf err %lf",
              o.fiducial_id, trans.x(), trans.y(), trans.z(), o.T_cam_fid.covariance);

            fiducials[origin_fiducial_id].update(T_cam_fid_o);
            break;
          }
        }
      }

      if (frame_num > 10 && origin_fiducial_id != -1) {
        fiducials[origin_fiducial_id].pose.covariance = 0.0;
        return true;
      } else {
        return false;
      }
    }

    private: static int findClosestObs(const std::vector<Observation>& obs) {
      double dis = INFINITY;
      int idx = -1;
      for (size_t i=0; i<obs.size(); i++) {
        double d = obs[i].T_cam_fid.transform.getOrigin().length2();
        if (d < dis) {
          dis = d;
          idx = i;
        }
      }
      return idx;
    }
  };
  private: std::unique_ptr<MapInitializer> map_initializer = nullptr;

  // update pose estimate of robot.  We combine the camera->base_link
  // tf to each estimate so we can evaluate how good they are.  A good
  // estimate would have z == roll == pitch == 0.
  private: double systematic_error;
  private: TransformWithCovarianceStamped updatePose(std::vector<Observation>& obs) {
    TransformWithCovarianceStamped T_map_cam;
    // invalid
    T_map_cam.covariance = -1;
    T_map_cam.frame_id_ = map_frame_id;

    for (Observation& o : obs) {
      auto it = fiducials.find(o.fiducial_id);
      if (it == fiducials.end()) continue;
      const Fiducial& fid = it->second;

      TransformWithCovarianceStamped T_map_cam_o = fid.pose * o.T_fid_cam;

      auto position = T_map_cam_o.transform.getOrigin();
      if (std::isnan(position.x()) || std::isnan(position.y()) || std::isnan(position.z())) {
        RCLCPP_WARN(this->get_logger(), "Skipping NAN estimate");
        continue;
      }

      // Create covariance according to how well the robot is upright on the ground
      // TODO: Create covariance for each DOF
      {
        double roll, pitch, yaw;
        T_map_cam_o.transform.getBasis().getRPY(roll, pitch, yaw);
        auto cam_f = o.T_cam_fid.transform.getOrigin();
        double s1 = std::pow(position.z() / cam_f.z(), 2) *
                    (std::pow(cam_f.x(), 2) + std::pow(cam_f.y(), 2));
        double s2 = position.length2() * std::pow(std::sin(roll), 2);
        double s3 = position.length2() * std::pow(std::sin(pitch), 2);
        T_map_cam_o.covariance = s1 + s2 + s3 + systematic_error;
        RCLCPP_INFO(this->get_logger(), "Pose %d %lf %lf %lf %lf %lf %lf %lf",
          o.fiducial_id, position.x(), position.y(), position.z(),
          roll, pitch, yaw, T_map_cam_o.covariance);
      }
      o.T_cam_fid.covariance = T_map_cam_o.covariance;

      // compute pose based on this estimate
      if (T_map_cam.covariance < 0) {
        T_map_cam = T_map_cam_o;
        T_map_cam.frame_id_ = map_frame_id;
        T_map_cam.stamp_ = o.T_fid_cam.stamp_;
      } else {
        T_map_cam.update(T_map_cam_o);
      }
    }

    if (T_map_cam.covariance < 0) return T_map_cam;

    {
      tf2::Vector3 trans = T_map_cam.transform.getOrigin();
      double r, p, y;
      T_map_cam.transform.getBasis().getRPY(r, p, y);
      RCLCPP_INFO(this->get_logger(), "Pose ALL %lf %lf %lf %lf %lf %lf %f",
        trans.x(), trans.y(), trans.z(), r, p, y, T_map_cam.covariance);
    }

    return T_map_cam;
  }

  // update estimates of observed fiducials from previously estimated camera pose
  private: void updateMap(const std::vector<Observation>& obs, const TransformWithCovarianceStamped& T_map_cam) {
    for (auto& [id, fid] : fiducials) {
      fid.visible = false;
    }

    for (const Observation& o : obs) {
      // This should take into account the covariances from both
      TransformWithCovarianceStamped T_map_fid = T_map_cam * o.T_cam_fid;

      {
        tf2::Vector3 trans = T_map_fid.transform.getOrigin();
        RCLCPP_INFO(this->get_logger(), "Estimate of %d %lf %lf %lf cov %lf %lf",
          o.fiducial_id, trans.x(), trans.y(), trans.z(), o.T_cam_fid.covariance, T_map_fid.covariance);

        if (std::isnan(trans.x()) || std::isnan(trans.y()) || std::isnan(trans.z())) {
          RCLCPP_WARN(this->get_logger(), "Skipping NAN estimate");
          continue;
        }
      }

      if (fiducials.find(o.fiducial_id) == fiducials.end()) {
        RCLCPP_INFO(this->get_logger(), "New fiducial %d", o.fiducial_id);
        fiducials[o.fiducial_id] = Fiducial(o.fiducial_id, T_map_fid);
      }
      Fiducial& fiducial = fiducials[o.fiducial_id];
      fiducial.visible = true;
      fiducial.update(T_map_fid);

      for (const Observation& o_ : obs) {
        if (fiducial.id != o_.fiducial_id) {
          fiducial.links.insert(o_.fiducial_id);
        }
      }

      publishMarker(fiducial, true);
    }
  }

  private: rclcpp::Publisher<fiducial_msgs::msg::FiducialMapEntryArray>::SharedPtr map_pub;
  private: void publishMap() {
    fiducial_msgs::msg::FiducialMapEntryArray msg;

    for (const auto &[_, fiducial] : fiducials) {
      fiducial_msgs::msg::FiducialMapEntry entry;
      entry.fiducial_id = fiducial.id;

      tf2::Vector3 t = fiducial.pose.transform.getOrigin();
      entry.x = t.x();
      entry.y = t.y();
      entry.z = t.z();

      double rx, ry, rz;
      fiducial.pose.transform.getBasis().getRPY(rx, ry, rz);
      entry.rx = rx;
      entry.ry = ry;
      entry.rz = rz;

      msg.fiducials.push_back(entry);
    }

    map_pub->publish(msg);
  }

  // Publish visualization messages for a single fiducial
  private: std::map<int, rclcpp::Time> last_published;
  private: rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr map_vis_pub;
  private: double fiducial_size;
  private: void publishMarker(const Fiducial& fid, bool right_now) {
    if (map_vis_pub->get_subscription_count() == 0) return;

    {
      const rclcpp::Duration publish_period = rclcpp::Duration::from_seconds(1.0);
      rclcpp::Time now = this->now();
      auto it = last_published.find(fid.id);
      if (it == last_published.end()) {
        last_published.insert({fid.id, rclcpp::Time(0)});
      }
      auto& fiducial_last_published = last_published[fid.id];
      if (!right_now && now - fiducial_last_published < publish_period) {
        return;
      }
      fiducial_last_published = now;
    }

    // Flattened cube as marker
    {
      visualization_msgs::msg::Marker marker;
      marker.type = visualization_msgs::msg::Marker::CUBE;
      marker.action = visualization_msgs::msg::Marker::ADD;
      toMsg(fid.pose.transform, marker.pose);

      marker.scale.x = fiducial_size / 2.0;
      marker.scale.y = fiducial_size / 2.0;
      marker.scale.z = fiducial_size / 20.0;
      if (fid.visible) {
        marker.color.r = 1.0f;
        marker.color.g = 0.0f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0f;
      } else {
        marker.color.r = 0.0f;
        marker.color.g = 1.0f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0f;
      }
      marker.id = fid.id;
      marker.ns = "fiducial";
      marker.header.frame_id = map_frame_id;
      map_vis_pub->publish(marker);
    }

    // cylinder scaled by stddev
    {
      visualization_msgs::msg::Marker error;
      error.type = visualization_msgs::msg::Marker::CYLINDER;
      error.action = visualization_msgs::msg::Marker::ADD;
      error.header.frame_id = map_frame_id;
      error.color.r = 0.0f;
      error.color.g = 0.0f;
      error.color.b = 1.0f;
      error.color.a = 0.5f;
      error.id = fid.id + 10000;
      error.ns = "sigma";
      double dev = std::sqrt(fid.pose.covariance);
      error.scale.x = error.scale.y = std::max(dev, 0.01); // it cannot have zero radius
      error.scale.z = fiducial_size / 20.0 * 1.5; // slightly larger then marker
      toMsg(fid.pose.transform, error.pose);
      map_vis_pub->publish(error);
    }

    // Text
    {
      visualization_msgs::msg::Marker text;
      text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text.action = visualization_msgs::msg::Marker::ADD;
      text.header.frame_id = map_frame_id;
      text.color.r = text.color.g = text.color.b = text.color.a = 1.0f;
      text.id = fid.id;
      text.scale.x = text.scale.y = text.scale.z = 0.1;
      toMsg(fid.pose.transform.getOrigin(), text.pose.position);
      text.pose.position.z += fiducial_size;
      text.id = fid.id + 30000;
      text.ns = "text";
      text.text = std::to_string(fid.id);
      map_vis_pub->publish(text);
    }

    // Links
    {
      visualization_msgs::msg::Marker links;
      links.type = visualization_msgs::msg::Marker::LINE_LIST;
      links.action = visualization_msgs::msg::Marker::ADD;
      links.header.frame_id = map_frame_id;
      links.color.r = 0.0f;
      links.color.g = 0.0f;
      links.color.b = 1.0f;
      links.color.a = 1.0f;
      links.id = fid.id + 40000;
      links.ns = "links";
      links.scale.x = links.scale.y = links.scale.z = fiducial_size / 400.0;
      links.pose.position.x = 0;
      links.pose.position.y = 0;
      links.pose.position.z = 0;

      geometry_msgs::msg::Point gp0;
      toMsg(fid.pose.transform.getOrigin(), gp0);

      for (const auto linked_id : fid.links) {
        // only draw links in one direction
        if (fid.id < linked_id) {
          auto it = fiducials.find(linked_id);
          if (it != fiducials.end()) {
            geometry_msgs::msg::Point gp1;
            toMsg(it->second.pose.transform.getOrigin(), gp1);
            links.points.push_back(gp0);
            links.points.push_back(gp1);
          }
        }
      }

      if (!links.points.empty()) map_vis_pub->publish(links);
    }
  }

  // save map to file
  private: std::filesystem::path map_filename;
  public: bool saveMap() { return saveMap(map_filename); }
  public: bool saveMap(const std::filesystem::path& filename) {
    RCLCPP_INFO(this->get_logger(), "Saving map with %d fiducials to file %s",
      (int)fiducials.size(), filename.string().c_str());

    std::ofstream file;
    file.open(filename, std::ios::out);
    if (file.bad()) {
      RCLCPP_WARN(this->get_logger(), "Could not open %s for write", filename.c_str());
      return false;
    }

    for (auto& [_, fiducial] : fiducials) {
      tf2::Vector3 trans = fiducial.pose.transform.getOrigin();
      double rx, ry, rz;
      fiducial.pose.transform.getBasis().getRPY(rx, ry, rz);

      file << fiducial.id << " "
        << trans.x() << " "
        << trans.y() << " "
        << trans.z() << " "
        << rx << " "
        << ry << " "
        << rz << " "
        << fiducial.pose.covariance << " "
        << fiducial.num_obs;

      for (const auto linked_fid : fiducial.links) {
        file << " " << linked_fid;
      }
      file << "\n";
    }

    return true;
  }

  // Load map from file
  public: bool loadMap() { return loadMap(map_filename); }
  public: bool loadMap(const std::filesystem::path& filename) {
    RCLCPP_INFO(this->get_logger(), "Load map %s", filename.string().c_str());

    std::ifstream file;
    file.open(filename, std::ios::in);
    if (file.bad()) {
      RCLCPP_WARN(this->get_logger(), "Could not open %s for read", filename.c_str());
      return false;
    }

    std::string line;
    while (std::getline(file, line)) {
      std::stringstream ss(line);
    
      int id;
      double tx, ty, tz, rx, ry, rz, cov;
      int num_obs = 0;
      ss >> id >> tx >> ty >> tz >> rx >> ry >> rz >> cov >> num_obs;
      
      if (ss.bad()) {
        RCLCPP_WARN(this->get_logger(), "Invalid line: %s", line.c_str());
      }

      tf2::Vector3 tvec(tx, ty, tz);
      tf2::Quaternion q;
      q.setRPY(rx, ry, rz);
      std_msgs::msg::Header header;
      header.stamp = this->now();
      header.frame_id = map_frame_id;
      Fiducial fiducial(id, TransformWithCovariance(tvec, q, cov).stamped(header));
      fiducial.num_obs = num_obs;

      int link;
      while (ss >> link) {
        fiducial.links.insert(link);
      }
    }

    return true;
  }
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FiducialSlamNode>());
  rclcpp::shutdown();
  return 0;
}
