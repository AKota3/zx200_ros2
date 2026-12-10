
#include "nav2_core/goal_checker.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "pluginlib/class_list_macros.hpp"

#include <cmath>

namespace goal_checker
{

class YGoalChecker : public nav2_core::GoalChecker
{
public:
  YGoalChecker()
  : tolerance_(0.3),
    lateral_tolerance_(0.3),
    initialized_(false),
    has_prev_goal_(false),
    has_reached_goal_(false),
    reached_x_(0.0),
    reached_y_(0.0),
    start_x_(0.0),
    start_y_(0.0),
    goal_x_(0.0),
    goal_y_(0.0),
    dx_(0.0),
    dy_(0.0),
    length_(0.0)
  {}

  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & name,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> /*costmap_ros*/) override
  {
    node_ = parent.lock();
    name_ = name;

    node_->declare_parameter(name_ + ".tolerance", 0.3);
    node_->get_parameter(name_ + ".tolerance", tolerance_);

    // 横方向の許容値（未設定なら tolerance と同じ値）
    node_->declare_parameter(name_ + ".lateral_tolerance", tolerance_);
    node_->get_parameter(name_ + ".lateral_tolerance", lateral_tolerance_);

    RCLCPP_INFO(
      node_->get_logger(),
      "YGoalChecker: tolerance(longitudinal)=%.3f, lateral_tolerance=%.3f",
      tolerance_, lateral_tolerance_);
  }

  void reset() override
  {
    // 前回ゴールと到達済みゴールは次の始点判定に使うので保持したまま
    initialized_ = false;

    RCLCPP_INFO(
      node_->get_logger(),
      "YGoalChecker reset");
  }

  bool isGoalReached(
    const geometry_msgs::msg::Pose & query_pose,
    const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist &) override
  {
    double current_x = query_pose.position.x;
    double current_y = query_pose.position.y;

    double new_goal_x = goal_pose.position.x;
    double new_goal_y = goal_pose.position.y;

    // ゴールが変更されたか確認（前回ゴールとの比較）
    bool goal_changed =
      has_prev_goal_ &&
      (std::hypot(
        new_goal_x - goal_x_,
        new_goal_y - goal_y_) > 0.01);

    // 初回（前回ゴールなし）またはゴール変更時に再初期化
    if (!has_prev_goal_ || goal_changed)
    {
      if (has_reached_goal_) {
        // 始点 = 最後に到達したゴール
        // （キャンセル・中断・プリエンプトされた未到達ゴールは始点にしない）
        start_x_ = reached_x_;
        start_y_ = reached_y_;
      } else {
        // 到達済みゴールが一つもない場合のみ現在位置を始点にする
        start_x_ = current_x;
        start_y_ = current_y;
      }

      goal_x_ = new_goal_x;
      goal_y_ = new_goal_y;

      dx_ = goal_x_ - start_x_;
      dy_ = goal_y_ - start_y_;

      length_ = std::hypot(dx_, dy_);

      has_prev_goal_ = true;

      RCLCPP_INFO(
        node_->get_logger(),
        "YGoalChecker initialized: "
        "start=(%.3f, %.3f), goal=(%.3f, %.3f), "
        "distance=%.3f",
        start_x_, start_y_,
        goal_x_, goal_y_, length_);
    }
    // 同じゴールが再送された場合（reset後など）は始点・ゴールを維持
    initialized_ = true;

    if (length_ < 1e-6)
    {
      has_reached_goal_ = true;
      reached_x_ = goal_x_;
      reached_y_ = goal_y_;
      return true;
    }

    // 現在位置の変位
    double current_dx = current_x - start_x_;
    double current_dy = current_y - start_y_;

    // ゴール方向への進行距離
    double progress =
      (current_dx * dx_ + current_dy * dy_) / length_;

    // 横方向のズレ
    double cross_track =
      (dx_ * current_dy - dy_ * current_dx) / length_;

    // ゴールまでの残り距離
    double remaining = length_ - progress;

    // ゴール手前 tolerance 以内、または通過後
    bool longitudinal_ok =
      remaining <= tolerance_;

    // 横方向のズレ
    bool lateral_ok =
      std::abs(cross_track) <= lateral_tolerance_;

    bool reached = longitudinal_ok && lateral_ok;

    if (reached) {
      // 到達したゴールだけを次の始点候補として記録
      has_reached_goal_ = true;
      reached_x_ = goal_x_;
      reached_y_ = goal_y_;
    }

    RCLCPP_INFO_THROTTLE(
      node_->get_logger(),
      *node_->get_clock(),
      1000,
      "GoalChecker: current=(%.3f, %.3f), "
      "progress=%.3f, remaining=%.3f, "
      "cross_track=%.3f, reached=%s",
      current_x, current_y,
      progress, remaining,
      cross_track,
      reached ? "true" : "false");

    return reached;
  }

  bool getTolerances(
    geometry_msgs::msg::Pose & pose_tol,
    geometry_msgs::msg::Twist & vel_tol) override
  {
    pose_tol.position.x = tolerance_;
    pose_tol.position.y = lateral_tolerance_;
    pose_tol.position.z = 0.0;

    vel_tol.linear.x = 0.0;
    vel_tol.angular.z = 0.0;

    return true;
  }

private:
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::string name_;

  double tolerance_;          // 前後方向の許容値
  double lateral_tolerance_;  // 横方向の許容値

  bool initialized_;
  bool has_prev_goal_;  // 前回ゴールを保持しているか（ゴール変更検出用）

  bool has_reached_goal_;  // 到達済みゴールがあるか
  double reached_x_;  // 最後に到達したゴール
  double reached_y_;

  double start_x_;
  double start_y_;

  double goal_x_;
  double goal_y_;

  double dx_;
  double dy_;

  double length_;
};

}  // namespace goal_checker

PLUGINLIB_EXPORT_CLASS(
  goal_checker::YGoalChecker,
  nav2_core::GoalChecker)
