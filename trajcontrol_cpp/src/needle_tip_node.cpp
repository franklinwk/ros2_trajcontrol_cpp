// needle_tip_node: the needle tip in the robot's frame, from the shape-sensing needle.
//
// The needle shape (FBGS-ROS2-pipeline) is a PoseArray from the hub to the tip, in the needle's own
// frame ("needle"). The robot description places that frame on the robot (needle_link -> needle),
// so the tip in base_link is TF(base_link <- needle) * last pose of the shape.
// This replaces smart_needle_interface.py of the original trajcontrol, which fixed the needle frame
// where the robot was at the start of the experiment.
//
// Subscribes: shape_topic (geometry_msgs/PoseArray)
// Publishes:  tip_topic   (geometry_msgs/PoseStamped) - tip in base_frame [m], z axis along the needle

#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace trajcontrol_cpp
{

class NeedleTipNode : public rclcpp::Node
{
public:
  NeedleTipNode()
  : Node("needle_tip")
  {
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    // FBGS-ROS2-pipeline publishes the shape in millimeters, ROS uses meters
    shape_scale_ = declare_parameter<double>("shape_scale", 0.001);
    const auto shape_topic = declare_parameter<std::string>("shape_topic", "/needle/state/current_shape");
    const auto tip_topic = declare_parameter<std::string>("tip_topic", "/needle/state/tip");

    // The robot's joint transforms arrive about once a second (/tf), its fixed ones at once
    // (/tf_static), so just after start the needle frame is not yet connected to base_frame:
    // warn only when the transform has been missing for longer than this
    tf_grace_s_ = declare_parameter<double>("tf_grace_s", 3.0);

    last_transform_ = now();
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tip_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(tip_topic, rclcpp::QoS(1));
    shape_subscription_ = create_subscription<geometry_msgs::msg::PoseArray>(
      shape_topic, rclcpp::QoS(1),
      std::bind(&NeedleTipNode::onShape, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "Needle tip from %s in %s on %s", shape_topic.c_str(), base_frame_.c_str(), tip_topic.c_str());
  }

private:
  void onShape(const geometry_msgs::msg::PoseArray::ConstSharedPtr shape)
  {
    if (shape->poses.empty()) {
      return;
    }
    Eigen::Isometry3d frame_to_base;
    try {
      // The latest transform: the shape and the joint states come from different sources
      frame_to_base = tf2::transformToEigen(
        tf_buffer_->lookupTransform(base_frame_, shape->header.frame_id, tf2::TimePointZero));
    } catch (const tf2::TransformException & error) {
      if ((now() - last_transform_).seconds() < tf_grace_s_) {
        return;
      }
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "No transform from %s to %s: %s. Is the robot running with needle_type:=smartneedle?",
        shape->header.frame_id.c_str(), base_frame_.c_str(), error.what());
      return;
    }
    last_transform_ = now();

    const auto & last = shape->poses.back();
    Eigen::Isometry3d tip_in_frame = Eigen::Isometry3d::Identity();
    tip_in_frame.translation() = shape_scale_ * Eigen::Vector3d(last.position.x, last.position.y, last.position.z);
    tip_in_frame.linear() = Eigen::Quaterniond(
      last.orientation.w, last.orientation.x, last.orientation.y, last.orientation.z).normalized().toRotationMatrix();

    geometry_msgs::msg::PoseStamped tip;
    tip.header.stamp = shape->header.stamp;
    tip.header.frame_id = base_frame_;
    tip.pose = tf2::toMsg(frame_to_base * tip_in_frame);
    tip_publisher_->publish(tip);
  }

  std::string base_frame_;
  double shape_scale_;
  double tf_grace_s_;
  rclcpp::Time last_transform_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr tip_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr shape_subscription_;
};

}  // namespace trajcontrol_cpp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<trajcontrol_cpp::NeedleTipNode>());
  rclcpp::shutdown();
  return 0;
}
