// trajcontrol_node: needle insertion with lateral corrections from the shape-sensing needle.
//
// The C++ version of planning.py, estimator.py and controller_mpc.py of the original trajcontrol,
// for the SmartTemplate robot of ros2_smart_template_cpp. The insertion runs one command at a time
// (in the original, keyboard presses; here, services that 3D Slicer or the command line call):
//   1. The target and skin entry arrive as points (any TF frame, e.g. world from Slicer).
//   2. ~/line_up:  move to the target's horizontal and vertical position, at the current insertion.
//   3. ~/advance:  insert until the needle tip is at the skin entry.
//   4. ~/step:     one insertion step, with a lateral correction from the needle tip (see
//                  InsertionController). Once the target depth is reached, the next ~/step records
//                  the final tip.
//   ~/reset:       start over (new plan, initial Jacobian).
// Every change is published on ~/status, with a preview of the next step's correction that is
// recomputed as the needle tip updates.
//
// Subscribes:
//   target_topic, skin_entry_topic  (geometry_msgs/PointStamped)  - any frame in TF [m]
//   tip_topic                       (geometry_msgs/PoseStamped)   - from needle_tip_node, base_frame [m]
//   joint_states_topic              (sensor_msgs/JointState)      - robot position [m]
// Publishes:
//   ~/status                        (trajcontrol_cpp_interfaces/TrajectoryStatus)
// Services:
//   ~/line_up, ~/advance, ~/step, ~/reset  (std_srvs/Trigger)
// Action client:
//   move_action                     (smart_template_interfaces/MoveAndObserve) - robot frame [mm]

#include <cstdio>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <smart_template_interfaces/action/move_and_observe.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/exceptions.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <trajcontrol_cpp_interfaces/msg/trajectory_status.hpp>

#include "trajcontrol_cpp/insertion_controller.hpp"
#include "trajcontrol_cpp/jacobian_estimator.hpp"
#include "trajcontrol_cpp/tip_model.hpp"

namespace trajcontrol_cpp
{

using MoveAndObserve = smart_template_interfaces::action::MoveAndObserve;
using GoalHandle = rclcpp_action::ClientGoalHandle<MoveAndObserve>;
using Trigger = std_srvs::srv::Trigger;
using TrajectoryStatus = trajcontrol_cpp_interfaces::msg::TrajectoryStatus;

enum class State {NoPlan, Planned, LiningUp, LinedUp, Advancing, Ready, Stepping, Stepped, FinalStep, Finished};

const char * stateName(State state)
{
  switch (state) {
    case State::NoPlan: return "no_plan";
    case State::Planned: return "planned";
    case State::LiningUp: return "lining_up";
    case State::LinedUp: return "lined_up";
    case State::Advancing: return "advancing";
    case State::Ready: return "ready";
    case State::Stepping: return "stepping";
    case State::Stepped: return "stepped";
    case State::FinalStep: return "final_step";
    case State::Finished: return "finished";
  }
  return "unknown";
}

geometry_msgs::msg::Point toPointMsg(const Vector3 & mm)
{
  geometry_msgs::msg::Point point;
  point.x = mm.x() / 1000.0;
  point.y = mm.y() / 1000.0;
  point.z = mm.z() / 1000.0;
  return point;
}

geometry_msgs::msg::Vector3 toVectorMsg(const Vector3 & mm)
{
  geometry_msgs::msg::Vector3 vector;
  vector.x = mm.x() / 1000.0;
  vector.y = mm.y() / 1000.0;
  vector.z = mm.z() / 1000.0;
  return vector;
}

class TrajcontrolNode : public rclcpp::Node
{
public:
  TrajcontrolNode()
  : Node("trajcontrol")
  {
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    joint_names_ = declare_parameter<std::vector<std::string>>(
      "joint_names", {"horizontal_joint", "insertion_joint", "vertical_joint"});  // robot x, y, z
    tip_timeout_ = declare_parameter<double>("tip_timeout_s", 1.0);
    preview_period_ = declare_parameter<double>("next_step_preview_period_s", 0.2);

    InsertionOptions options;
    options.horizon = declare_parameter<int>("horizon", options.horizon);
    options.insertion_step = declare_parameter<double>("insertion_step", options.insertion_step);
    options.safe_limit = declare_parameter<double>("safe_limit", options.safe_limit);
    options.move_tolerance = declare_parameter<double>("move_tolerance", options.move_tolerance);
    options.alpha = declare_parameter<double>("alpha", options.alpha);
    const auto weights = declare_parameter<std::vector<double>>("weights", {1.0, 1.0, 3.5, 3.5});
    if (weights.size() != 4) {
      throw std::invalid_argument("weights needs 4 values: x, z, horizontal angle, vertical angle");
    }
    options.controller.weights = Vector4(weights[0], weights[1], weights[2], weights[3]);
    options.controller.smoothness_weight = declare_parameter<double>("smoothness_weight", 0.0);
    std::string jacobian_file = declare_parameter<std::string>("jacobian_file", "");
    if (jacobian_file.empty()) {
      jacobian_file = ament_index_cpp::get_package_share_directory("trajcontrol_cpp") + "/config/jacobian_initial.csv";
    }
    const Jacobian initial_jacobian = loadJacobianCsv(jacobian_file);
    controller_ = std::make_unique<InsertionController>(initial_jacobian, options);
    RCLCPP_INFO(get_logger(), "Initial Jacobian from %s", jacobian_file.c_str());

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    target_subscription_ = create_subscription<geometry_msgs::msg::PointStamped>(
      declare_parameter<std::string>("target_topic", "/planning/target"), 10,
      [this](geometry_msgs::msg::PointStamped::ConstSharedPtr point) {onPlanPoint(*point, true);});
    skin_entry_subscription_ = create_subscription<geometry_msgs::msg::PointStamped>(
      declare_parameter<std::string>("skin_entry_topic", "/planning/skin_entry"), 10,
      [this](geometry_msgs::msg::PointStamped::ConstSharedPtr point) {onPlanPoint(*point, false);});
    tip_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      declare_parameter<std::string>("tip_topic", "/needle/state/tip"), rclcpp::QoS(1),
      std::bind(&TrajcontrolNode::onTip, this, std::placeholders::_1));
    joint_state_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      declare_parameter<std::string>("joint_states_topic", "/joint_states"), 10,
      std::bind(&TrajcontrolNode::onJointStates, this, std::placeholders::_1));

    move_client_ = rclcpp_action::create_client<MoveAndObserve>(
      this, declare_parameter<std::string>("move_action", "/stage/move_and_observe"));

    // Latest status for subscribers that start later (e.g. Slicer)
    status_publisher_ = create_publisher<TrajectoryStatus>("~/status", rclcpp::QoS(1).transient_local());

    line_up_service_ = create_service<Trigger>("~/line_up",
      [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr response) {onLineUp(*response);});
    advance_service_ = create_service<Trigger>("~/advance",
      [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr response) {onAdvance(*response);});
    step_service_ = create_service<Trigger>("~/step",
      [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr response) {onStep(*response);});
    reset_service_ = create_service<Trigger>("~/reset",
      [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr response) {onReset(*response);});

    setMessage("Waiting for the target and skin entry");
    publishStatus();
  }

private:
  // ------------------------------------------- Inputs -------------------------------------------

  void onPlanPoint(const geometry_msgs::msg::PointStamped & point, bool is_target)
  {
    const char * name = is_target ? "target" : "skin entry";
    if (state_ != State::NoPlan && state_ != State::Planned) {
      setMessage(std::string("Ignored a new ") + name + ": the insertion has started. Reset to plan again.", true);
      publishStatus();
      return;
    }
    Vector3 position;
    try {
      const Eigen::Isometry3d to_base = tf2::transformToEigen(
        tf_buffer_->lookupTransform(base_frame_, point.header.frame_id, tf2::TimePointZero));
      position = 1000.0 * (to_base * Eigen::Vector3d(point.point.x, point.point.y, point.point.z));  // m to mm
    } catch (const tf2::TransformException & error) {
      setMessage(std::string("Cannot use the ") + name + ": no transform from " + point.header.frame_id +
        " to " + base_frame_ + " (" + error.what() + "). Is the registration published?", true);
      publishStatus();
      return;
    }
    (is_target ? target_input_ : skin_entry_input_) = position;
    RCLCPP_INFO(get_logger(), "%s = (%.2f, %.2f, %.2f) mm in %s", name, position.x(), position.y(), position.z(),
      base_frame_.c_str());

    if (target_input_ && skin_entry_input_) {
      controller_->setPlan(*target_input_, *skin_entry_input_);
      state_ = State::Planned;
      const Vector3 & entry = controller_->skinEntry();
      setMessage("Planned " + std::to_string(controller_->totalSteps()) + " steps. Line up with the target next.");
      RCLCPP_INFO(get_logger(), "Skin entry = (%.2f, %.2f, %.2f) mm, %d steps of %.1f mm",
        entry.x(), entry.y(), entry.z(), controller_->totalSteps(), controller_->options().insertion_step);
    } else {
      setMessage(std::string("Received the ") + name + ", waiting for the " + (is_target ? "skin entry" : "target"));
    }
    publishStatus();
  }

  void onTip(const geometry_msgs::msg::PoseStamped::ConstSharedPtr pose)
  {
    const auto & p = pose->pose.position;
    const auto & q = pose->pose.orientation;
    tip_ = tipState(1000.0 * Vector3(p.x, p.y, p.z), Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized());
    tip_received_ = now();

    // Preview of the next step: published when it changes, at most once per preview period
    if ((tip_received_ - last_preview_).seconds() >= preview_period_) {
      last_preview_ = tip_received_;
      if (!sameStep(computeNextStep(), published_next_step_)) {
        publishStatus();
      }
    }
  }

  // The next step as Step would compute it now, on a copy of the controller, or nothing when
  // Step is not possible
  std::optional<StepCommand> computeNextStep() const
  {
    if ((state_ != State::Ready && state_ != State::Stepped) || move_goal_pending_ || !tip_ || !robot_) {
      return std::nullopt;
    }
    InsertionController preview(*controller_);
    return preview.nextStep(*robot_, *tip_);
  }

  static bool sameStep(const std::optional<StepCommand> & a, const std::optional<StepCommand> & b)
  {
    if (!a || !b) {
      return !a && !b;
    }
    return a->step == b->step && (a->command - b->command).cwiseAbs().maxCoeff() < 0.01 &&  // [mm]
           a->saturated_horizontal == b->saturated_horizontal && a->saturated_vertical == b->saturated_vertical;
  }

  void onJointStates(const sensor_msgs::msg::JointState::ConstSharedPtr message)
  {
    Vector3 robot = robot_.value_or(Vector3::Zero());
    int found = 0;
    for (size_t i = 0; i < message->name.size() && i < message->position.size(); ++i) {
      for (int axis = 0; axis < 3; ++axis) {
        if (message->name[i] == joint_names_[axis]) {
          robot(axis) = 1000.0 * message->position[i];  // m to mm
          ++found;
        }
      }
    }
    if (found > 0) {
      robot_ = robot;
    }
  }

  // ------------------------------------------ Commands ------------------------------------------

  void onLineUp(Trigger::Response & response)
  {
    if (!checkReady(response, {State::Planned, State::LinedUp}, "Line up", "a plan (target and skin entry)")) {
      return;
    }
    const Vector3 command = controller_->lineUpCommand(*robot_);
    respond(response, true, "Lining up with the target");
    move(command, State::LiningUp, [this]() {
        initial_point_ = robot_;
        state_ = State::LinedUp;
        setMessage("Lined up with the target. Advance to the skin entry next.");
      });
  }

  void onAdvance(Trigger::Response & response)
  {
    if (!checkReady(response, {State::LinedUp}, "Advance", "lining up with the target first")) {
      return;
    }
    respond(response, true, "Advancing to the skin entry");
    move(controller_->advanceCommand(), State::Advancing, [this]() {
        state_ = State::Ready;
        setMessage("At the skin entry. Ready for insertion steps.");
      });
  }

  void onStep(Trigger::Response & response)
  {
    if (!checkReady(response, {State::Ready, State::Stepped, State::FinalStep}, "Step", "being at the skin entry")) {
      return;
    }
    if (!tip_ || (now() - tip_received_).seconds() > tip_timeout_) {
      respond(response, false, "Step needs the needle tip: no tip received in the last " +
        std::to_string(tip_timeout_) + " s. Is needle_tip_node running with the shape-sensing needle?");
      return;
    }

    if (state_ == State::FinalStep) {
      // As the original: after the last step, record the final tip
      final_tip_ = tip_;
      state_ = State::Finished;
      const Vector5 error = *tip_ - controller_->goal();
      RCLCPP_INFO(get_logger(),
        "\n****** FINAL ******\nTarget: (%f, %f, %f)\nTip: (%f, %f, %f)\nError: (%f, %f, %f / %f, %f rad)"
        "\nRobot: (%f, %f, %f)\n*********************",
        controller_->target().x(), controller_->target().y(), controller_->target().z(),
        (*tip_)(0), (*tip_)(1), (*tip_)(2), error(0), error(1), error(2), error(3), error(4),
        robot_->x(), robot_->y(), robot_->z());
      setMessage("Insertion finished. Final tip error: " + formatMm(error.head<3>()));
      respond(response, true, message_);
      publishStatus();
      return;
    }

    // A step that fails is undone, so that it can be tried again
    previous_controller_ = std::make_unique<InsertionController>(*controller_);
    const StepCommand step = controller_->nextStep(*robot_, *tip_);
    last_step_ = step;
    logStep(step);
    respond(response, true, "Step " + std::to_string(step.step));
    move(step.command, State::Stepping, [this, step]() {
        RCLCPP_INFO(get_logger(), "Step %d reached", step.step);
        if (controller_->isFinalStep(step.tip)) {
          state_ = State::FinalStep;
          setMessage("Step " + std::to_string(step.step) + " done: target depth reached. "
            "Step again to record the final tip once the needle shape is updated.");
        } else {
          state_ = State::Stepped;
          setMessage("Step " + std::to_string(step.step) + " done");
        }
      }, [this]() {
        controller_ = std::move(previous_controller_);
        last_step_.reset();
      });
  }

  void onReset(Trigger::Response & response)
  {
    if (move_goal_pending_) {
      respond(response, false, "Reset is not possible during a move: wait for it to finish.");
      return;
    }
    controller_->reset();
    target_input_.reset();
    skin_entry_input_.reset();
    initial_point_.reset();
    last_step_.reset();
    final_tip_.reset();
    state_ = State::NoPlan;
    setMessage("Reset. Waiting for the target and skin entry.");
    respond(response, true, message_);
    publishStatus();
  }

  // Checks what every command needs: an allowed state, no move in progress, the robot position
  bool checkReady(Trigger::Response & response, std::initializer_list<State> allowed, const std::string & command,
    const std::string & needs)
  {
    if (move_goal_pending_) {
      respond(response, false, command + " is not possible during a move.");
      return false;
    }
    bool is_allowed = false;
    for (State state : allowed) {
      is_allowed = is_allowed || state_ == state;
    }
    if (!is_allowed) {
      respond(response, false, command + " needs " + needs + " (state: " + stateName(state_) + ").");
      return false;
    }
    if (!robot_) {
      respond(response, false, command + " needs the robot position: no joint states received.");
      return false;
    }
    if (!move_client_->action_server_is_ready()) {
      respond(response, false, command + ": the robot's move action is not available. Is smart_template_node running?");
      return false;
    }
    return true;
  }

  void respond(Trigger::Response & response, bool success, const std::string & message)
  {
    response.success = success;
    response.message = message;
    if (!success) {
      RCLCPP_WARN(get_logger(), "%s", message.c_str());
      setMessage(message, true);
      publishStatus();
    }
  }

  // ------------------------------------------ Robot moves ------------------------------------------

  // Sends a move goal [mm]. While it runs, the state is moving_state; then on_success or on_failure
  // runs. A failed move returns to the state before it.
  void move(const Vector3 & position, State moving_state, std::function<void()> on_success,
    std::function<void()> on_failure = nullptr)
  {
    const State state_before = state_;
    state_ = moving_state;
    move_goal_pending_ = true;
    command_ = position;
    setMessage(std::string(stateName(moving_state)) + ": moving to " + formatMm(position));
    publishStatus();

    auto fail = [this, state_before, on_failure](const std::string & reason) {
        move_goal_pending_ = false;
        state_ = state_before;
        if (on_failure) {
          on_failure();
        }
        setMessage("Move failed: " + reason, true);
        RCLCPP_ERROR(get_logger(), "Move failed: %s", reason.c_str());
        publishStatus();
      };

    MoveAndObserve::Goal goal;
    goal.x = position.x();
    goal.y = position.y();
    goal.z = position.z();
    goal.eps = controller_->options().move_tolerance;
    rclcpp_action::Client<MoveAndObserve>::SendGoalOptions options;
    options.goal_response_callback = [fail](const GoalHandle::SharedPtr & handle) {
        if (!handle) {
          fail("the robot rejected the move (is ABORT active?)");
        }
      };
    options.result_callback = [this, fail, on_success](const GoalHandle::WrappedResult & result) {
        if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
          const int error_code = result.result ? result.result->error_code : -1;
          fail(std::string(error_code == 1 ? "timeout" : error_code == 2 ? "aborted" : "not completed") +
            " (error code " + std::to_string(error_code) + ")");
          return;
        }
        move_goal_pending_ = false;
        on_success();
        publishStatus();
      };
    RCLCPP_INFO(get_logger(), "Move request: %.4f, %.4f, %.4f mm", position.x(), position.y(), position.z());
    move_client_->async_send_goal(goal, options);
  }

  // ------------------------------------------- Status -------------------------------------------

  void setMessage(const std::string & message, bool is_error = false)
  {
    message_ = message;
    message_is_error_ = is_error;
  }

  static std::string formatMm(const Vector3 & mm)
  {
    char text[96];
    std::snprintf(text, sizeof(text), "(%.2f, %.2f, %.2f) mm", mm.x(), mm.y(), mm.z());
    return text;
  }

  void logStep(const StepCommand & step)
  {
    const Vector5 & e = step.tip_error;
    RCLCPP_INFO(get_logger(),
      "\n****** STEP #%d ******\nInsertion depth: %f\nTarget: (%f, %f, %f)\nTip: (%f, %f, %f)"
      "\nError: (%f, %f, %f / %f, %f rad)\nRobot: (%f, %f, %f)\nCmd: (%f, %f, %f)%s%s\n*********************",
      step.step, step.robot.y() - controller_->skinEntry().y(),
      controller_->target().x(), controller_->target().y(), controller_->target().z(),
      step.tip(0), step.tip(1), step.tip(2), e(0), e(1), e(2), e(3), e(4),
      step.robot.x(), step.robot.y(), step.robot.z(), step.command.x(), step.command.y(), step.command.z(),
      step.corrected ? "" : " (no correction)",
      step.saturated_horizontal || step.saturated_vertical ? " (correction saturated)" : "");
  }

  void publishStatus()
  {
    TrajectoryStatus status;
    status.header.stamp = now();
    status.header.frame_id = base_frame_;
    status.state = stateName(state_);
    status.message = message_;
    status.message_is_error = message_is_error_;
    status.robot_busy = move_goal_pending_;

    if (controller_->hasPlan()) {
      status.target = toPointMsg(controller_->target());
      status.skin_entry = toPointMsg(controller_->skinEntry());
      status.total_steps = controller_->totalSteps();
    }
    if (initial_point_) {
      status.initial_point = toPointMsg(*initial_point_);
    }
    status.step = controller_->step();
    status.insertion_step = controller_->options().insertion_step / 1000.0;
    if (robot_) {
      status.robot_position = toPointMsg(*robot_);
      if (controller_->hasPlan()) {
        status.depth = (robot_->y() - controller_->skinEntry().y()) / 1000.0;
      }
    }
    const std::optional<Vector5> & tip = final_tip_ ? final_tip_ : (last_step_ ? std::optional<Vector5>(last_step_->tip) : tip_);
    if (tip) {
      status.tip = toPointMsg(tip->head<3>());
      status.tip_angle_horizontal = (*tip)(3);
      status.tip_angle_vertical = (*tip)(4);
      if (controller_->hasPlan()) {
        const Vector5 error = *tip - controller_->goal();
        status.tip_error = toVectorMsg(error.head<3>());
        status.tip_angle_error_horizontal = error(3);
        status.tip_angle_error_vertical = error(4);
      }
    }
    if (command_) {
      status.command = toPointMsg(*command_);
    }
    if (last_step_) {
      const StepCommand & step = *last_step_;
      status.correction = toVectorMsg(Vector3(step.command.x() - step.robot.x(), 0.0, step.command.z() - step.robot.z()));
      status.saturated_horizontal = step.saturated_horizontal;
      status.saturated_vertical = step.saturated_vertical;
      if (step.prediction) {
        const StepPrediction & prediction = *step.prediction;
        const auto & options = controller_->options();
        for (size_t k = 0; k < prediction.robot.size(); ++k) {
          const double depth = std::min(controller_->target().y(),
            controller_->skinEntry().y() + options.insertion_step * (step.step + static_cast<int>(k)));
          status.predicted_robot_positions.push_back(
            toPointMsg(Vector3(prediction.robot[k].x(), depth, prediction.robot[k].y())));
          status.predicted_tips.push_back(toPointMsg(prediction.tip[k].head<3>()));
        }
        status.expected_final_tip_error = toVectorMsg(prediction.tip.back().head<3>() - controller_->target());
      }
      for (int row = 0; row < 5; ++row) {
        for (int column = 0; column < 3; ++column) {
          status.jacobian[3 * row + column] = step.jacobian(row, column);
        }
      }
    }
    published_next_step_ = computeNextStep();
    if (published_next_step_) {
      const StepCommand & next = *published_next_step_;
      status.next_valid = true;
      status.next_step = next.step;
      status.next_command = toPointMsg(next.command);
      status.next_correction = toVectorMsg(Vector3(next.command.x() - next.robot.x(), 0.0, next.command.z() - next.robot.z()));
      status.next_saturated_horizontal = next.saturated_horizontal;
      status.next_saturated_vertical = next.saturated_vertical;
    }
    status_publisher_->publish(status);
  }

  // Parameters
  std::string base_frame_;
  std::vector<std::string> joint_names_;
  double tip_timeout_;
  double preview_period_;

  // Insertion
  std::unique_ptr<InsertionController> controller_;
  std::unique_ptr<InsertionController> previous_controller_;
  State state_ = State::NoPlan;
  std::optional<Vector3> target_input_, skin_entry_input_, initial_point_, command_;
  std::optional<StepCommand> last_step_;
  std::optional<Vector5> final_tip_;
  bool move_goal_pending_ = false;
  std::string message_;
  bool message_is_error_ = false;

  // Measurements
  std::optional<Vector3> robot_;  // [mm]
  std::optional<Vector5> tip_;    // [mm, rad]
  rclcpp::Time tip_received_;
  rclcpp::Time last_preview_{0, 0, RCL_ROS_TIME};
  std::optional<StepCommand> published_next_step_;

  // ROS
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr target_subscription_, skin_entry_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr tip_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
  rclcpp_action::Client<MoveAndObserve>::SharedPtr move_client_;
  rclcpp::Publisher<TrajectoryStatus>::SharedPtr status_publisher_;
  rclcpp::Service<Trigger>::SharedPtr line_up_service_, advance_service_, step_service_, reset_service_;
};

}  // namespace trajcontrol_cpp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<trajcontrol_cpp::TrajcontrolNode>());
  rclcpp::shutdown();
  return 0;
}
