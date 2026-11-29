#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

#include <bspline_opt/uniform_bspline.h>
#include <ego_planner/Bspline.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>

bool trajectoryPath(const ego_planner::Bspline& message, const std::string& frame, nav_msgs::Path& path)
{
  path.header.frame_id = frame;
  path.header.stamp = message.start_time;
  path.poses.clear();
  const int count = static_cast<int>(message.pos_pts.size());
  if (message.order < 1 || message.order >= count ||
      message.knots.size() != message.pos_pts.size() + message.order + 1)
    return false;

  Eigen::MatrixXd control_points(3, count);
  for (int index = 0; index < count; ++index)
  {
    const auto& point = message.pos_pts[index];
    control_points.col(index) << point.x, point.y, point.z;
  }
  Eigen::VectorXd knots(message.knots.size());
  for (size_t index = 0; index < message.knots.size(); ++index)
    knots(index) = message.knots[index];
  if (!control_points.allFinite() || !knots.allFinite() ||
      !std::is_sorted(message.knots.begin(), message.knots.end()))
    return false;

  // Use the same evaluator and exact knots as EGO's trajectory server.
  ego_planner::UniformBspline spline(control_points, message.order, 1.0);
  spline.setKnot(knots);
  const double duration = spline.getTimeSum();
  if (!std::isfinite(duration) || duration <= 0)
    return false;
  if (duration > std::numeric_limits<int32_t>::max() ||
      duration > std::numeric_limits<uint32_t>::max() - message.start_time.toSec())
    return false;

  const int intervals = static_cast<int>(std::min(5000.0, std::ceil(duration / 0.05)));
  nav_msgs::Path sampled;
  sampled.header = path.header;
  sampled.poses.reserve(intervals + 1);
  for (int index = 0; index <= intervals; ++index)
  {
    const double elapsed = duration * index / intervals;
    const Eigen::Vector3d point = spline.evaluateDeBoorT(elapsed);
    if (!point.allFinite())
      return false;
    geometry_msgs::PoseStamped pose;
    pose.header = sampled.header;
    pose.header.stamp += ros::Duration(elapsed);
    pose.pose.position.x = point.x();
    pose.pose.position.y = point.y();
    pose.pose.position.z = point.z();
    pose.pose.orientation.w = 1.0;
    sampled.poses.push_back(pose);
  }
  path = std::move(sampled);
  return true;
}

class TrajectoryView
{
public:
  explicit TrajectoryView(ros::NodeHandle& node)
  {
    node.param<std::string>("frame_id", frame_, "world");
    path_publisher_ = node.advertise<nav_msgs::Path>("path", 1, true);
    trajectory_subscriber_ = node.subscribe("bspline", 1, &TrajectoryView::onTrajectory, this);
  }

private:
  void onTrajectory(const ego_planner::Bspline::ConstPtr& message)
  {
    nav_msgs::Path path;
    if (!trajectoryPath(*message, frame_, path) && !message->pos_pts.empty())
      ROS_WARN_THROTTLE(2, "Invalid planner trajectory, clearing displayed path");
    path_publisher_.publish(path);
  }

  std::string frame_;
  ros::Publisher path_publisher_;
  ros::Subscriber trajectory_subscriber_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "trajectory_view");
  ros::NodeHandle node("~");
  TrajectoryView viewer(node);
  ros::spin();
  return 0;
}
