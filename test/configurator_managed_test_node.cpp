#include <iii_drone_configuration/configurator.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <csignal>
#include <cstdlib>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using iii_drone::configuration::Configurator;

namespace {

volatile std::sig_atomic_t g_shutdown_requested = 0;

void SignalHandler(int)
{
    g_shutdown_requested = 1;
}

template <typename NodeT>
int RunNode(const std::string & node_name, bool freshness_probe)
{
    auto node = std::make_shared<NodeT>(node_name);
    auto configurator = std::make_shared<Configurator<NodeT>>(node.get(), node_name);

    configurator->DeclareParameters(
        {
            "/control/gains/p",
            "/control/gains/i",
            "/control/mode",
            "/control/immutable_name",
        },
        {
            rclcpp::ParameterType::PARAMETER_DOUBLE,
            rclcpp::ParameterType::PARAMETER_DOUBLE,
            rclcpp::ParameterType::PARAMETER_STRING,
            rclcpp::ParameterType::PARAMETER_STRING,
        }
    );
    configurator->validate();

    // Freshness probe target (test_parameter_read_tracking.py): /control/gains/p
    // is read at every use (10 Hz), /control/gains/i only once at start.
    rclcpp::TimerBase::SharedPtr fresh_reader;
    double gain_i_read_once = 0.0;
    if (freshness_probe) {
        gain_i_read_once = configurator->GetParameter("/control/gains/i").as_double();
        fresh_reader = node->create_wall_timer(
            std::chrono::milliseconds(100),
            [configurator]() { (void)configurator->GetParameter("/control/gains/p").as_double(); }
        );
    }
    (void)gain_i_read_once;

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());

    while (rclcpp::ok() && g_shutdown_requested == 0) {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    executor.remove_node(node->get_node_base_interface());
    return 0;
}

}  // namespace

int main(int argc, char ** argv)
{
    setenv("III_DRONE_SCHEMA_FILE", TEST_SCHEMA_FILE, 1);
    std::signal(SIGINT, SignalHandler);
    std::signal(SIGTERM, SignalHandler);

    rclcpp::init(argc, argv);

    std::string node_name = "cpp_managed_test_node";
    std::string node_type = "node";
    if (argc > 1) {
        node_type = argv[1];
    }
    if (argc > 2) {
        node_name = argv[2];
    }

    const bool freshness_probe = argc > 3 && std::string(argv[3]) == "freshness";

    const int result = node_type == "lifecycle"
        ? RunNode<rclcpp_lifecycle::LifecycleNode>(node_name, freshness_probe)
        : RunNode<rclcpp::Node>(node_name, freshness_probe);

    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }

    return result;
}
