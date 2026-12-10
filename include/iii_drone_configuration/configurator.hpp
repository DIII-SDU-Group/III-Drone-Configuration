#pragma once

#include <iii_drone_configuration/configuration.hpp>
#include <iii_drone_configuration/schema_validator.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_event.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <std_msgs/msg/string.hpp>

#include <atomic>
#include <cstdint>
#include <memory>
#include <shared_mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace iii_drone {
namespace configuration {

template <typename nodeT>
class Configurator {
public:
    Configurator(
        nodeT *node,
        const std::string & node_name,
        std::function<void(const rclcpp::Parameter &)> after_parameter_change_callback = nullptr
    );

    ~Configurator();

    rclcpp::Parameter GetParameter(const std::string & parameter_full_name) const;

    std::vector<rclcpp::Parameter> GetParameters(const std::vector<std::string> & parameter_full_names) const;

    Configuration::SharedPtr GetConfiguration(const std::string & name) const;

    void DeclareParameter(
        const std::string & parameter_full_name,
        rclcpp::ParameterType parameter_type
    );

    void DeclareParameters(
        const std::vector<std::string> & parameter_full_names,
        const std::vector<rclcpp::ParameterType> & parameter_types
    );

    Configuration::SharedPtr CreateConfiguration(
        const std::string & name,
        const std::vector<configuration_entry_t> & entries
    );

    void SyncParameters(const std::vector<std::string> & parameter_full_names = {});

    static std::string GetParameterTypeString(rclcpp::ParameterType parameter_type);

    static rclcpp::ParameterType GetParameterTypeFromString(const std::string & parameter_type);

    void PrintParameters() const;

    void PrintConfigurations() const;

    void validate() const;

    /**
     * @brief Parameter-freshness report of this node as JSON.
     *
     * For every parameter this Configurator declared: whether the schema marks
     * it constant, how often and how long ago it was read (through
     * GetParameter(s) or a Configuration view), and whether it was read again
     * after its last change. Summary lists: stale_after_change (runtime-editable,
     * changed and not read since), read_once (runtime-editable, read exactly once
     * since configure) and never_read. The node serves it on
     * ~/parameter_read_report (std_srvs/srv/Trigger, JSON in message).
     */
    std::string ReadReportJson() const;

    using SharedPtr = std::shared_ptr<Configurator>;

private:
    nodeT *node_;

    std::vector<Configuration::SharedPtr> configurations_;

    std::vector<std::string> managed_parameter_names_;

    mutable std::shared_mutex parameters_mutex_;

    rclcpp::Subscription<rcl_interfaces::msg::ParameterEvent>::SharedPtr parameter_events_subscriber_;

    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_parameters_callback_handle_;

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr managed_node_announcement_publisher_;

    std::function<void(const rclcpp::Parameter &)> after_parameter_change_callback_;

    SchemaValidator schema_validator_;

    std::string schema_file_path_;

    bool managed_node_announced_ = false;

    // Read tracking (docs/configuration-system.md, "Parameter freshness"). The
    // map's structure changes only under the unique parameters_mutex_; a read
    // updates a record's atomics under the shared lock.
    struct ReadRecord {
        bool constant = false;
        std::atomic<std::int64_t> last_read_ns{0};
        std::atomic<std::uint64_t> read_count{0};
        std::atomic<std::int64_t> last_change_ns{0};
        std::atomic<std::uint64_t> change_count{0};
        std::atomic<std::uint64_t> reads_at_change{0};
    };

    std::unordered_map<std::string, std::unique_ptr<ReadRecord>> read_records_;

    std::int64_t created_ns_ = 0;

    rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr post_set_parameters_callback_handle_;

    rclcpp::ServiceBase::SharedPtr read_report_service_;

    void recordReadLocked(const std::string & parameter_full_name) const;

    void postSetParametersCallback(const std::vector<rclcpp::Parameter> & parameters);

    void declareParameters(
        const std::vector<std::string> & parameter_full_names,
        const std::vector<rclcpp::ParameterType> & parameter_types
    );

    bool undeclareParameters();

    void parameterEventCallback(rcl_interfaces::msg::ParameterEvent parameter_event);

    rcl_interfaces::msg::SetParametersResult onSetParametersCallback(
        const std::vector<rclcpp::Parameter> & parameters
    );

    std::unordered_map<std::string, rclcpp::ParameterValue> getCurrentManagedParameterValues() const;

    std::unordered_map<std::string, rclcpp::ParameterValue> getCurrentValuesWithSchemaDefaults() const;

    std::string resolveSchemaFilePath();

    void announceManagedNode() const;
};

}  // namespace configuration
}  // namespace iii_drone
