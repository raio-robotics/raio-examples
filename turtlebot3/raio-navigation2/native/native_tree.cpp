#include <cstdint>
#include <memory>
#include <limits>

#include "behaviortree_cpp/bt_factory.h"

void register_pipeline_sequence(BT::BehaviorTreeFactory &);
void register_recovery_node(BT::BehaviorTreeFactory &);
void register_round_robin_node(BT::BehaviorTreeFactory &);
void register_rate_controller(BT::BehaviorTreeFactory &);

namespace
{
enum class Operation {Plan, Follow, ClearGlobal, ClearLocal, Spin, Wait, BackUp};
enum class Phase {Start, Poll, Halt};
using Dispatch = int (*)(int, int, double, double, std::uint16_t *);

class Action : public BT::StatefulActionNode
{
public:
  Action(const std::string & name, const BT::NodeConfig & config, Operation operation,
    Dispatch dispatch, std::uint64_t & revision)
  : StatefulActionNode(name, config), operation_(operation), dispatch_(dispatch),
    revision_(revision) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::uint64_t>("goal"), BT::BidirectionalPort<std::uint64_t>("path"),
      BT::InputPort<std::string>("planner_id"), BT::InputPort<std::string>("controller_id"),
      BT::InputPort<std::string>("service_name"), BT::OutputPort<std::uint16_t>("error_code_id"),
      BT::InputPort<double>("spin_dist", 1.57, "Target yaw displacement"),
      BT::InputPort<double>("wait_duration", 5.0, "Duration in seconds"),
      BT::InputPort<double>("backup_dist", 0.3, "Backup distance"),
      BT::InputPort<double>("backup_speed", 0.15, "Backup speed")};
  }

private:
  BT::NodeStatus onStart() override {return update(Phase::Start);}
  BT::NodeStatus onRunning() override {return update(Phase::Poll);}
  void onHalted() override {update(Phase::Halt);}

  BT::NodeStatus update(Phase phase)
  {
    double length = 0, speed = 0;
    auto operation = operation_;
    if (operation == Operation::ClearGlobal) {
      const auto service = getInput<std::string>("service_name");
      if (service && service->find("local_costmap/") == 0) {
        operation = Operation::ClearLocal;
      }
    } else if (operation == Operation::Spin) {
      length = getInput<double>("spin_dist").value();
    } else if (operation == Operation::Wait) {
      length = getInput<double>("wait_duration").value();
    } else if (operation == Operation::BackUp) {
      length = getInput<double>("backup_dist").value();
      speed = getInput<double>("backup_speed").value();
    }
    std::uint16_t error = 0;
    const auto status = dispatch_(static_cast<int>(operation), static_cast<int>(phase),
      length, speed, &error);
    if (config().output_ports.count("error_code_id")) {
      setOutput("error_code_id", error);
    }
    if (status > 0) {
      if (operation == Operation::Plan) {
        setOutput("path", ++revision_);
      }
      return BT::NodeStatus::SUCCESS;
    }
    return status < 0 ? BT::NodeStatus::FAILURE : BT::NodeStatus::RUNNING;
  }

  Operation operation_;
  Dispatch dispatch_;
  std::uint64_t & revision_;
};

struct NavigationTree
{
  std::uint64_t revision{};
  Dispatch dispatch;
  BT::BehaviorTreeFactory factory;
  BT::Blackboard::Ptr blackboard = BT::Blackboard::create();
  BT::Tree tree;

  NavigationTree(const char * path, Dispatch callback) : dispatch(callback)
  {
    register_pipeline_sequence(factory);
    register_recovery_node(factory);
    register_round_robin_node(factory);
    register_rate_controller(factory);
    registerAction("ComputePathToPose", Operation::Plan);
    registerAction("FollowPath", Operation::Follow);
    registerAction("ClearEntireCostmap", Operation::ClearGlobal);
    registerAction("Spin", Operation::Spin);
    registerAction("Wait", Operation::Wait);
    registerAction("BackUp", Operation::BackUp);
    registerSelector("ControllerSelector", "controller");
    registerSelector("PlannerSelector", "planner");

    BT::PortsList error_ports{BT::InputPort<std::uint16_t>("error_code")};
    factory.registerSimpleCondition("WouldAControllerRecoveryHelp", [](BT::TreeNode & node) {
      const auto code = node.getInput<std::uint16_t>("error_code").value_or(0);
      return (code == 100 || code == 104 || code == 105 || code == 106) ?
        BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }, error_ports);
    factory.registerSimpleCondition("WouldAPlannerRecoveryHelp", [](BT::TreeNode & node) {
      const auto code = node.getInput<std::uint16_t>("error_code").value_or(0);
      return (code == 200 || code == 207 || code == 208 || code == 300 ||
              code == 307 || code == 308) ?
        BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }, error_ports);
    factory.registerSimpleCondition("GoalUpdated", [last = std::uint64_t{}](BT::TreeNode & node) mutable {
      const auto current = std::as_const(node).config().blackboard->get<std::uint64_t>("goal");
      const bool changed = BT::isStatusActive(node.status()) && current != last;
      last = current;
      return changed ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    });
    tree = factory.createTreeFromFile(path, blackboard);
  }

  void registerAction(const char * name, Operation operation)
  {
    factory.registerBuilder(BT::CreateManifest<Action>(name),
      [this, operation](const std::string & label, const BT::NodeConfig & config) {
        return std::make_unique<Action>(label, config, operation, dispatch, revision);
      });
  }

  void registerSelector(const char * name, std::string type)
  {
    BT::PortsList ports{BT::InputPort<std::string>("default_" + type),
      BT::OutputPort<std::string>("selected_" + type), BT::InputPort<std::string>("topic_name")};
    factory.registerSimpleAction(name, [type](BT::TreeNode & node) {
      node.setOutput("selected_" + type, node.getInput<std::string>("default_" + type).value());
      return BT::NodeStatus::SUCCESS;
    }, ports);
  }
};
thread_local std::string error;
}

extern "C" void * raio_tree_create(const char * path, Dispatch dispatch)
{
  try {
    return new NavigationTree(path, dispatch);
  } catch (const std::exception & exception) {
    error = exception.what();
    return nullptr;
  }
}

extern "C" void raio_tree_destroy(void * pointer)
{
  delete static_cast<NavigationTree *>(pointer);
}

extern "C" int raio_tree_tick(void * pointer, std::uint64_t goal)
{
  try {
    auto & navigator = *static_cast<NavigationTree *>(pointer);
    navigator.blackboard->set("goal", goal);
    const auto status = navigator.tree.tickExactlyOnce();
    if (status == BT::NodeStatus::SUCCESS) {return 1;}
    if (status == BT::NodeStatus::FAILURE) {return -1;}
    return 0;
  } catch (const std::exception & exception) {
    error = exception.what();
    return -2;
  }
}

extern "C" const char * raio_tree_error() {return error.c_str();}
