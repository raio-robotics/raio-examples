"""Adapt Nav2 recovery algorithms to native pose, time, and velocity carriers."""
from pathlib import Path
import re
import sys

source, output = map(Path, sys.argv[1:])
behaviors = source / "nav2_behaviors"


def extract(path, start, end):
    text = path.read_text()
    return text[:text.index("#include")], text[text.index(start):text.index(end, text.index(start))]


def adapt(methods):
    methods = re.sub(
        r"if \(!nav2_util::getCurrentPose\(\s*(current_pose|initial_pose_),.*?\n[ ]*}\n",
        lambda match: f"{match[1]} = pose_;\n", methods, flags=re.DOTALL,
    )
    methods = re.sub(r"^.*(?:action_server_->publish_feedback\(feedback_\)|feedback_->).*\n",
                     "", methods, flags=re.MULTILINE)
    methods = re.sub(r"\bgeometry_msgs::msg::(PoseStamped|TwistStamped|Twist)\b",
                     r"raio_mppi::\1", methods)
    methods = methods.replace("geometry_msgs::msg::Pose2D", "raio_mppi::PlanarPose")
    methods = methods.replace("rclcpp::Duration time_remaining", "const double time_remaining")
    methods = methods.replace("rclcpp::Duration(command->time)", "command->time")
    methods = methods.replace("node_.lock()->now()", "now_")
    methods = methods.replace("this->clock_->now()", "now_")
    methods = methods.replace("cmd_vel->header.stamp = clock_->now();", "")
    methods = methods.replace("cmd_vel->header.stamp = now_;", "")
    methods = methods.replace("time_remaining.seconds()", "time_remaining")
    methods = methods.replace("command_time_allowance_.seconds()", "command_time_allowance_")
    methods = methods.replace("time_left.nanoseconds()", "time_left")
    methods = methods.replace("vel_pub_->publish(std::move(cmd_vel));", "output_ = cmd_vel->twist;")
    methods = methods.replace("this->output_ =", "output_ =")
    methods = re.sub(r"^.*cmd_vel->header.frame_id.*\n", "", methods, flags=re.MULTILINE)
    # Ensure the unqualified calls resolve to C++ double overloads.
    methods = re.sub(r"(?<![:\w])abs\(", "std::abs(", methods)
    return methods


license_, spin = extract(behaviors / "plugins/spin.cpp", "ResultStatus Spin::onRun(",
                         "}  // namespace nav2_behaviors")
(output / "spin.inc").write_text(license_ + adapt(spin))
license_, wait = extract(behaviors / "plugins/wait.cpp", "ResultStatus Wait::onRun(",
                         "}  // namespace nav2_behaviors")
(output / "wait.inc").write_text(license_ + adapt(wait))

license_, backup = extract(behaviors / "plugins/back_up.cpp", "ResultStatus BackUp::onRun(",
                           "}  // namespace nav2_behaviors")
backup = backup.replace("BackUpAction::Goal", "BackUpGoal")
drive_file = behaviors / "include/nav2_behaviors/plugins/drive_on_heading.hpp"
_, update = extract(drive_file, "  ResultStatus onCycleUpdate()", "  /**")
_, collision = extract(drive_file, "  bool isCollisionFree(", "  /**")
update = update.replace("ResultStatus onCycleUpdate() override", "ResultStatus BackUp::onCycleUpdate()")
collision = collision.replace("bool isCollisionFree(", "bool BackUp::isCollisionFree(")
drive = (update + collision).replace("ActionT::Result::", "BackUpActionResult::")
(output / "backup.inc").write_text(license_ + adapt(backup + drive))
