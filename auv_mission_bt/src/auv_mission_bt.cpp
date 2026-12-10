// AUV Banyubramanta - Safe Patrol & Return-to-Home (Turtlesim + BehaviorTree.CPP v4)
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_ros2/bt_action_node.hpp>
#include <behaviortree_ros2/bt_service_node.hpp>
#include <behaviortree_ros2/bt_topic_sub_node.hpp>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <turtlesim/action/rotate_absolute.hpp>
#include <turtlesim/msg/pose.hpp>
#include <turtlesim/srv/set_pen.hpp>

using namespace std::chrono_literals;
using geometry_msgs::msg::Twist;

constexpr double kArenaSize = 11.0889;  // ukuran arena turtlesim

// ---------------------------------------------------------------------------
// Konteks bersama: pose terakhir + publisher cmd_vel
// ---------------------------------------------------------------------------
struct TurtleContext
{
  rclcpp::Node::SharedPtr node;
  turtlesim::msg::Pose pose;
  bool have_pose = false;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub;
  rclcpp::Publisher<Twist>::SharedPtr cmd_pub;

  explicit TurtleContext(rclcpp::Node::SharedPtr n) : node(std::move(n))
  {
    pose_sub = node->create_subscription<turtlesim::msg::Pose>(
      "/turtle1/pose", 10, [this](turtlesim::msg::Pose::SharedPtr msg) {
        pose = *msg;
        have_pose = true;
      });
    cmd_pub = node->create_publisher<Twist>("/turtle1/cmd_vel", 10);
  }

  void drive(double lin, double ang)
  {
    Twist t;
    t.linear.x = lin;
    t.angular.z = ang;
    cmd_pub->publish(t);
  }
};
using ContextPtr = std::shared_ptr<TurtleContext>;

static double normalizeAngle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

// ===========================================================================
// PRIORITAS 1: /emergency_stop  (RosTopicSubNode<Bool>)
// ===========================================================================
class IsEmergencyStop : public BT::RosTopicSubNode<std_msgs::msg::Bool>
{
public:
  IsEmergencyStop(const std::string & name, const BT::NodeConfig & conf,
                  const BT::RosNodeParams & params)
  : BT::RosTopicSubNode<std_msgs::msg::Bool>(name, conf, params) {}

  static BT::PortsList providedPorts() { return providedBasicPorts({}); }

  BT::NodeStatus onTick(const std::shared_ptr<std_msgs::msg::Bool> & last_msg) override
  {
    if (last_msg) {
      active_ = last_msg->data;  // simpan nilai terakhir
    }
    return active_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  bool active_ = false;  // default aman
};

// ===========================================================================
// PRIORITAS 2: /battery_level  (RosTopicSubNode<Float32>)
// ===========================================================================
class IsBatteryLow : public BT::RosTopicSubNode<std_msgs::msg::Float32>
{
public:
  IsBatteryLow(const std::string & name, const BT::NodeConfig & conf,
               const BT::RosNodeParams & params)
  : BT::RosTopicSubNode<std_msgs::msg::Float32>(name, conf, params) {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {BT::InputPort<double>("threshold", 20.0, "Baterai <= threshold dianggap kritis")});
  }

  BT::NodeStatus onTick(const std::shared_ptr<std_msgs::msg::Float32> & last_msg) override
  {
    if (last_msg) {
      level_ = last_msg->data;
    }
    double th = 20.0;
    getInput("threshold", th);
    return (level_ <= th) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  float level_ = 100.0f;  // default awal
};

// ===========================================================================
// RotateTurtle : action client turtlesim/action/RotateAbsolute
// Halt (preempt) otomatis membatalkan goal di server.
// ===========================================================================
class RotateTurtle : public BT::RosActionNode<turtlesim::action::RotateAbsolute>
{
public:
  RotateTurtle(const std::string & name, const BT::NodeConfig & conf,
               const BT::RosNodeParams & params)
  : BT::RosActionNode<turtlesim::action::RotateAbsolute>(name, conf, params) {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({BT::InputPort<double>("theta", "Target heading (rad)")});
  }

  bool setGoal(Goal & goal) override
  {
    auto th = getInput<double>("theta");
    if (!th) {
      return false;
    }
    goal.theta = static_cast<float>(th.value());
    return true;
  }

  BT::NodeStatus onResultReceived(const WrappedResult & wr) override
  {
    return (wr.code == rclcpp_action::ResultCode::SUCCEEDED) ? BT::NodeStatus::SUCCESS
                                                             : BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus onFailure(BT::ActionNodeErrorCode /*error*/) override
  {
    return BT::NodeStatus::FAILURE;
  }

  void onHalt() override {}  // cancel goal ditangani otomatis oleh RosActionNode
};

// ===========================================================================
// SetPen : service client turtle1/set_pen
// ===========================================================================
class SetPen : public BT::RosServiceNode<turtlesim::srv::SetPen>
{
public:
  SetPen(const std::string & name, const BT::NodeConfig & conf,
         const BT::RosNodeParams & params)
  : BT::RosServiceNode<turtlesim::srv::SetPen>(name, conf, params) {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({
      BT::InputPort<int>("r", 0, "red"),
      BT::InputPort<int>("g", 255, "green"),
      BT::InputPort<int>("b", 0, "blue"),
      BT::InputPort<int>("width", 3, "pen width")});
  }

  bool setRequest(Request::SharedPtr & request) override
  {
    request->r = static_cast<uint8_t>(getInput<int>("r").value_or(0));
    request->g = static_cast<uint8_t>(getInput<int>("g").value_or(255));
    request->b = static_cast<uint8_t>(getInput<int>("b").value_or(0));
    request->width = static_cast<uint8_t>(getInput<int>("width").value_or(3));
    request->off = 0;
    return true;
  }

  BT::NodeStatus onResponseReceived(const Response::SharedPtr &) override
  {
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus onFailure(BT::ServiceNodeErrorCode /*error*/) override
  {
    return BT::NodeStatus::FAILURE;
  }
};

// ===========================================================================
// HoldStill : kirim kecepatan nol terus-menerus (RUNNING)
// ===========================================================================
class HoldStill : public BT::StatefulActionNode
{
public:
  HoldStill(const std::string & name, const BT::NodeConfig & conf, ContextPtr ctx)
  : BT::StatefulActionNode(name, conf), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus onStart() override { ctx_->drive(0.0, 0.0); return BT::NodeStatus::RUNNING; }
  BT::NodeStatus onRunning() override { ctx_->drive(0.0, 0.0); return BT::NodeStatus::RUNNING; }
  void onHalted() override { ctx_->drive(0.0, 0.0); }

private:
  ContextPtr ctx_;
};

// ===========================================================================
// MoveForward : maju dengan kecepatan konstan (RUNNING sampai di-halt)
// ===========================================================================
class MoveForward : public BT::StatefulActionNode
{
public:
  MoveForward(const std::string & name, const BT::NodeConfig & conf, ContextPtr ctx)
  : BT::StatefulActionNode(name, conf), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("linear", 1.5, "m/s"),
            BT::InputPort<double>("angular", 0.0, "rad/s")};
  }

  BT::NodeStatus onStart() override { return step(); }
  BT::NodeStatus onRunning() override { return step(); }
  void onHalted() override { ctx_->drive(0.0, 0.0); }

private:
  BT::NodeStatus step()
  {
    ctx_->drive(getInput<double>("linear").value_or(1.5),
                getInput<double>("angular").value_or(0.0));
    return BT::NodeStatus::RUNNING;
  }
  ContextPtr ctx_;
};

// ===========================================================================
// IsOutsideGeofence : SUCCESS jika pose berada di luar [margin, size-margin]
// ===========================================================================
class IsOutsideGeofence : public BT::SyncActionNode
{
public:
  IsOutsideGeofence(const std::string & name, const BT::NodeConfig & conf, ContextPtr ctx)
  : BT::SyncActionNode(name, conf), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("margin", 2.0, "Jarak aman dari dinding")};
  }

  BT::NodeStatus tick() override
  {
    if (!ctx_->have_pose) {
      return BT::NodeStatus::FAILURE;
    }
    const double m = getInput<double>("margin").value_or(2.0);
    const double x = ctx_->pose.x, y = ctx_->pose.y;
    const bool outside = x < m || x > kArenaSize - m || y < m || y > kArenaSize - m;
    return outside ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  ContextPtr ctx_;
};

// ===========================================================================
// ComputeHeadingTo : hitung theta dari pose ke titik target -> Blackboard
// ===========================================================================
class ComputeHeadingTo : public BT::SyncActionNode
{
public:
  ComputeHeadingTo(const std::string & name, const BT::NodeConfig & conf, ContextPtr ctx)
  : BT::SyncActionNode(name, conf), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("target_x"), BT::InputPort<double>("target_y"),
            BT::OutputPort<double>("theta")};
  }

  BT::NodeStatus tick() override
  {
    if (!ctx_->have_pose) {
      return BT::NodeStatus::FAILURE;
    }
    auto tx = getInput<double>("target_x");
    auto ty = getInput<double>("target_y");
    if (!tx || !ty) {
      return BT::NodeStatus::FAILURE;
    }
    const double theta =
      std::atan2(ty.value() - ctx_->pose.y, tx.value() - ctx_->pose.x);
    setOutput("theta", theta);
    return BT::NodeStatus::SUCCESS;
  }

private:
  ContextPtr ctx_;
};

// ===========================================================================
// MoveToHome : maju ke home sampai jarak < tolerance, lalu berhenti (SUCCESS)
// ===========================================================================
class MoveToHome : public BT::StatefulActionNode
{
public:
  MoveToHome(const std::string & name, const BT::NodeConfig & conf, ContextPtr ctx)
  : BT::StatefulActionNode(name, conf), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("home_x", 5.5, ""), BT::InputPort<double>("home_y", 5.5, ""),
            BT::InputPort<double>("tolerance", 0.5, "")};
  }

  BT::NodeStatus onStart() override { return step(); }
  BT::NodeStatus onRunning() override { return step(); }
  void onHalted() override { ctx_->drive(0.0, 0.0); }

private:
  BT::NodeStatus step()
  {
    const double hx = getInput<double>("home_x").value_or(5.5);
    const double hy = getInput<double>("home_y").value_or(5.5);
    const double tol = getInput<double>("tolerance").value_or(0.5);
    const double dx = hx - ctx_->pose.x, dy = hy - ctx_->pose.y;
    const double dist = std::hypot(dx, dy);
    if (dist < tol) {
      ctx_->drive(0.0, 0.0);
      return BT::NodeStatus::SUCCESS;
    }
    const double err = normalizeAngle(std::atan2(dy, dx) - ctx_->pose.theta);
    ctx_->drive(std::min(1.5, 0.8 + dist * 0.3), 3.0 * err);  // koreksi heading ringan
    return BT::NodeStatus::RUNNING;
  }
  ContextPtr ctx_;
};

// ===========================================================================
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("auv_mission_bt");
  auto ctx = std::make_shared<TurtleContext>(node);

  node->declare_parameter<std::string>(
    "bt_xml", ament_index_cpp::get_package_share_directory("auv_mission_bt") +
                "/trees/auv_mission.xml");

  BT::BehaviorTreeFactory factory;

  auto make_params = [&](const std::string & default_name) {
    BT::RosNodeParams p;
    p.nh = node;
    p.default_port_value = default_name;
    return p;
  };

  // Node berbasis behaviortree_ros2
  factory.registerNodeType<IsEmergencyStop>("IsEmergencyStop", make_params("/emergency_stop"));
  factory.registerNodeType<IsBatteryLow>("IsBatteryLow", make_params("/battery_level"));
  factory.registerNodeType<RotateTurtle>("RotateTurtle", make_params("/turtle1/rotate_absolute"));
  factory.registerNodeType<SetPen>("SetPen", make_params("/turtle1/set_pen"));

  // Node lokal dengan konteks bersama
  factory.registerNodeType<HoldStill>("HoldStill", ctx);
  factory.registerNodeType<MoveForward>("MoveForward", ctx);
  factory.registerNodeType<IsOutsideGeofence>("IsOutsideGeofence", ctx);
  factory.registerNodeType<ComputeHeadingTo>("ComputeHeadingTo", ctx);
  factory.registerNodeType<MoveToHome>("MoveToHome", ctx);

  auto tree = factory.createTreeFromFile(node->get_parameter("bt_xml").as_string());

  rclcpp::Rate rate(20.0);
  while (rclcpp::ok()) {
    rclcpp::spin_some(node);  // update pose
    tree.tickOnce();
    rate.sleep();
  }

  ctx->drive(0.0, 0.0);
  rclcpp::shutdown();
  return 0;
}
