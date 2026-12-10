#include "iii_drone_configuration/configurator.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <map>
#include <sstream>
#include <stdexcept>

using namespace iii_drone::configuration;

namespace {

std::string ExpandHome(const std::string & path)
{
    if (!path.empty() && path[0] == '~') {
        const char * home = std::getenv("HOME");
        if (home != nullptr) {
            return std::string(home) + path.substr(1);
        }
    }
    return path;
}

std::int64_t SteadyNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()
    ).count();
}

std::string JsonString(const std::string & value)
{
    std::ostringstream out;
    out << '"';
    for (const char c : value) {
        switch (c) {
            case '"': out << "\\\""; break;
            case '\\': out << "\\\\"; break;
            case '\n': out << "\\n"; break;
            default:
                if (static_cast<unsigned char>(c) < 0x20) {
                    out << "\\u" << std::hex << std::setw(4) << std::setfill('0')
                        << static_cast<int>(c) << std::dec;
                } else {
                    out << c;
                }
        }
    }
    out << '"';
    return out.str();
}

std::string JsonAge(std::int64_t now_ns, std::int64_t then_ns)
{
    if (then_ns == 0) {
        return "null";
    }
    std::ostringstream out;
    out << std::fixed << std::setprecision(3) << static_cast<double>(now_ns - then_ns) * 1.0e-9;
    return out.str();
}

std::string JsonList(const std::vector<std::string> & names)
{
    std::string out = "[";
    for (std::size_t i = 0; i < names.size(); ++i) {
        out += (i == 0 ? "" : ",") + JsonString(names[i]);
    }
    return out + "]";
}

}  // namespace

template <typename nodeT>
Configurator<nodeT>::Configurator(
    nodeT *node,
    const std::string & node_name,
    std::function<void(const rclcpp::Parameter &)> after_parameter_change_callback
) : node_(node), after_parameter_change_callback_(after_parameter_change_callback)
{
    (void)node_name;
    created_ns_ = SteadyNowNs();

    schema_file_path_ = resolveSchemaFilePath();
    try {
        schema_validator_ = SchemaValidator::FromFile(schema_file_path_);
    } catch (const std::exception & ex) {
        throw std::runtime_error(
            "Configurator failed to load parameter schema '" + schema_file_path_ + "': " + ex.what()
        );
    }

    parameter_events_subscriber_ = node_->template create_subscription<rcl_interfaces::msg::ParameterEvent>(
        "/parameter_events",
        10,
        std::bind(&Configurator<nodeT>::parameterEventCallback, this, std::placeholders::_1)
    );

    managed_node_announcement_publisher_ = node_->template create_publisher<std_msgs::msg::String>(
        "/configuration/configuration_server/managed_node_available",
        10
    );

    on_set_parameters_callback_handle_ = node_->add_on_set_parameters_callback(
        std::bind(&Configurator<nodeT>::onSetParametersCallback, this, std::placeholders::_1)
    );

    post_set_parameters_callback_handle_ = node_->add_post_set_parameters_callback(
        std::bind(&Configurator<nodeT>::postSetParametersCallback, this, std::placeholders::_1)
    );

    try {
        read_report_service_ = node_->template create_service<std_srvs::srv::Trigger>(
            "~/parameter_read_report",
            [this](
                const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                std::shared_ptr<std_srvs::srv::Trigger::Response> response
            ) {
                response->success = true;
                response->message = ReadReportJson();
            }
        );
    } catch (const std::exception & ex) {
        // A second Configurator on the same node keeps the first one's report.
        RCLCPP_WARN(
            node_->get_logger(),
            "Configurator: parameter read report service unavailable: %s", ex.what()
        );
    }

    if (!managed_parameter_names_.empty() && !managed_node_announced_) {
        announceManagedNode();
    }
}

template <typename nodeT>
Configurator<nodeT>::~Configurator()
{
    if (parameter_events_subscriber_) {
        parameter_events_subscriber_->clear_on_new_message_callback();
        parameter_events_subscriber_.reset();
    }

    if (on_set_parameters_callback_handle_) {
        node_->remove_on_set_parameters_callback(on_set_parameters_callback_handle_.get());
        on_set_parameters_callback_handle_.reset();
    }

    if (post_set_parameters_callback_handle_) {
        node_->remove_post_set_parameters_callback(post_set_parameters_callback_handle_.get());
        post_set_parameters_callback_handle_.reset();
    }

    read_report_service_.reset();

    managed_parameter_names_.clear();
    configurations_.clear();
}

template <typename nodeT>
rclcpp::Parameter Configurator<nodeT>::GetParameter(const std::string & parameter_full_name) const
{
    return GetParameters({parameter_full_name}).front();
}

template <typename nodeT>
std::vector<rclcpp::Parameter> Configurator<nodeT>::GetParameters(const std::vector<std::string> & parameter_full_names) const
{
    std::shared_lock<std::shared_mutex> lock(parameters_mutex_);

    std::vector<rclcpp::Parameter> parameters;
    parameters.reserve(parameter_full_names.size());

    for (const auto & full_name : parameter_full_names) {
        rclcpp::Parameter parameter;
        if (!node_->get_parameter(full_name, parameter)) {
            throw std::runtime_error("Configurator::GetParameters(): Missing declared parameter " + full_name);
        }
        recordReadLocked(full_name);
        parameters.push_back(parameter);
    }

    return parameters;
}

template <typename nodeT>
Configuration::SharedPtr Configurator<nodeT>::GetConfiguration(const std::string & name) const
{
    for (const auto & configuration : configurations_) {
        if (configuration->name() == name) {
            return configuration;
        }
    }

    throw std::runtime_error("Configurator::GetConfiguration(): Configuration " + name + " does not exist.");
}

template <typename nodeT>
void Configurator<nodeT>::DeclareParameter(
    const std::string & parameter_full_name,
    rclcpp::ParameterType parameter_type
)
{
    DeclareParameters({parameter_full_name}, {parameter_type});
}

template <typename nodeT>
void Configurator<nodeT>::DeclareParameters(
    const std::vector<std::string> & parameter_full_names,
    const std::vector<rclcpp::ParameterType> & parameter_types
)
{
    declareParameters(parameter_full_names, parameter_types);

    std::unique_lock<std::shared_mutex> lock(parameters_mutex_);
    for (const auto & full_name : parameter_full_names) {
        if (std::find(managed_parameter_names_.begin(), managed_parameter_names_.end(), full_name) == managed_parameter_names_.end()) {
            managed_parameter_names_.push_back(full_name);
        }
        if (read_records_.find(full_name) == read_records_.end()) {
            auto record = std::make_unique<ReadRecord>();
            record->constant = schema_validator_.GetParameter(full_name).constant;
            read_records_.emplace(full_name, std::move(record));
        }
    }
}

template <typename nodeT>
Configuration::SharedPtr Configurator<nodeT>::CreateConfiguration(
    const std::string & name,
    const std::vector<configuration_entry_t> & entries
)
{
    auto configuration = std::make_shared<Configuration>(
        name,
        entries,
        [this](const std::string & full_name) {
            rclcpp::Parameter parameter;
            if (!node_->get_parameter(full_name, parameter)) {
                throw std::runtime_error("Configuration getter could not read parameter " + full_name);
            }
            std::shared_lock<std::shared_mutex> lock(parameters_mutex_);
            recordReadLocked(full_name);
            return parameter;
        }
    );

    std::unique_lock<std::shared_mutex> lock(parameters_mutex_);
    configurations_.push_back(configuration);
    return configuration;
}

template <typename nodeT>
void Configurator<nodeT>::SyncParameters(const std::vector<std::string> & parameter_full_names)
{
    if (parameter_full_names.empty()) {
        validate();
        return;
    }

    auto candidate_values = getCurrentValuesWithSchemaDefaults();
    for (const auto & full_name : parameter_full_names) {
        schema_validator_.ValidateParameterValue(full_name, candidate_values.at(full_name), candidate_values, true);
    }
}

template <typename nodeT>
std::string Configurator<nodeT>::GetParameterTypeString(rclcpp::ParameterType parameter_type)
{
    return SchemaValidator::ParameterTypeToString(parameter_type);
}

template <typename nodeT>
rclcpp::ParameterType Configurator<nodeT>::GetParameterTypeFromString(const std::string & parameter_type)
{
    return SchemaValidator::ParameterTypeFromString(parameter_type);
}

template <typename nodeT>
void Configurator<nodeT>::PrintParameters() const
{
    for (const auto & parameter_name : managed_parameter_names_) {
        rclcpp::Parameter parameter;
        if (node_->get_parameter(parameter_name, parameter)) {
            RCLCPP_INFO(node_->get_logger(), "%s: %s", parameter_name.c_str(), parameter.value_to_string().c_str());
        }
    }
}

template <typename nodeT>
void Configurator<nodeT>::PrintConfigurations() const
{
    for (const auto & configuration : configurations_) {
        RCLCPP_INFO(node_->get_logger(), "%s", configuration->name().c_str());
    }
}

template <typename nodeT>
void Configurator<nodeT>::validate() const
{
    if (managed_parameter_names_.empty()) {
        return;
    }
    schema_validator_.ValidateParameterMap(getCurrentValuesWithSchemaDefaults(), true);

    if (!on_set_parameters_callback_handle_) {
        auto * self = const_cast<Configurator<nodeT> *>(this);
        self->on_set_parameters_callback_handle_ = node_->add_on_set_parameters_callback(
            std::bind(&Configurator<nodeT>::onSetParametersCallback, self, std::placeholders::_1)
        );
    }

    if (!managed_node_announced_) {
        const_cast<Configurator<nodeT> *>(this)->announceManagedNode();
    }
}

template <typename nodeT>
void Configurator<nodeT>::recordReadLocked(const std::string & parameter_full_name) const
{
    const auto it = read_records_.find(parameter_full_name);
    if (it == read_records_.end()) {
        return;
    }
    it->second->last_read_ns.store(SteadyNowNs(), std::memory_order_relaxed);
    it->second->read_count.fetch_add(1, std::memory_order_relaxed);
}

template <typename nodeT>
void Configurator<nodeT>::postSetParametersCallback(const std::vector<rclcpp::Parameter> & parameters)
{
    std::shared_lock<std::shared_mutex> lock(parameters_mutex_);
    const auto now_ns = SteadyNowNs();
    for (const auto & parameter : parameters) {
        const auto it = read_records_.find(parameter.get_name());
        if (it == read_records_.end()) {
            continue;
        }
        it->second->reads_at_change.store(
            it->second->read_count.load(std::memory_order_relaxed), std::memory_order_relaxed);
        it->second->last_change_ns.store(now_ns, std::memory_order_relaxed);
        it->second->change_count.fetch_add(1, std::memory_order_relaxed);
        // A managed parameter change taking effect on this node (the server
        // logs the transaction; /parameter_events is the machine record).
        RCLCPP_INFO(
            node_->get_logger(), "Configurator: %s = %s",
            parameter.get_name().c_str(), parameter.value_to_string().c_str());
    }
}

template <typename nodeT>
std::string Configurator<nodeT>::ReadReportJson() const
{
    std::shared_lock<std::shared_mutex> lock(parameters_mutex_);
    const auto now_ns = SteadyNowNs();
    std::map<std::string, const ReadRecord *> sorted;
    for (const auto & [name, record] : read_records_) {
        sorted.emplace(name, record.get());
    }

    std::vector<std::string> stale_after_change;
    std::vector<std::string> read_once;
    std::vector<std::string> never_read;
    std::ostringstream parameters;
    bool first = true;
    for (const auto & [name, record] : sorted) {
        const auto reads = record->read_count.load(std::memory_order_relaxed);
        const auto changes = record->change_count.load(std::memory_order_relaxed);
        const bool read_since_change =
            changes == 0 || reads > record->reads_at_change.load(std::memory_order_relaxed);
        if (!record->constant) {
            if (!read_since_change) {
                stale_after_change.push_back(name);
            }
            if (reads == 1) {
                read_once.push_back(name);
            }
        }
        if (reads == 0) {
            never_read.push_back(name);
        }
        parameters << (first ? "" : ",") << "{\"name\":" << JsonString(name)
            << ",\"constant\":" << (record->constant ? "true" : "false")
            << ",\"reads\":" << reads
            << ",\"last_read_age_s\":" << JsonAge(now_ns, record->last_read_ns.load(std::memory_order_relaxed))
            << ",\"changes\":" << changes
            << ",\"last_change_age_s\":" << JsonAge(now_ns, record->last_change_ns.load(std::memory_order_relaxed))
            << ",\"read_since_change\":" << (read_since_change ? "true" : "false") << "}";
        first = false;
    }

    std::ostringstream out;
    out << "{\"node\":" << JsonString(node_->get_fully_qualified_name())
        << ",\"implementation\":\"cpp\""
        << ",\"since_configure_s\":" << JsonAge(now_ns, created_ns_)
        << ",\"parameters\":[" << parameters.str() << "]"
        << ",\"stale_after_change\":" << JsonList(stale_after_change)
        << ",\"read_once\":" << JsonList(read_once)
        << ",\"never_read\":" << JsonList(never_read) << "}";
    return out.str();
}

template <typename nodeT>
void Configurator<nodeT>::declareParameters(
    const std::vector<std::string> & parameter_full_names,
    const std::vector<rclcpp::ParameterType> & parameter_types
)
{
    if (parameter_full_names.size() != parameter_types.size()) {
        throw std::runtime_error("Configurator::declareParameters(): Names/types size mismatch");
    }

    for (std::size_t i = 0; i < parameter_full_names.size(); ++i) {
        const auto & full_name = parameter_full_names[i];
        const auto & schema_entry = schema_validator_.GetParameter(full_name);

        if (schema_entry.parameter_type != parameter_types[i]) {
            throw std::runtime_error("Configurator::declareParameters(): Type mismatch for " + full_name);
        }

        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.name = full_name;
        descriptor.description = "Managed by iii_drone_configuration schema";
        descriptor.read_only = false;
        descriptor.dynamic_typing = false;

        if (!node_->has_parameter(full_name)) {
            node_->declare_parameter(full_name, schema_entry.default_value, descriptor, false);
        }
    }
}

template <typename nodeT>
bool Configurator<nodeT>::undeclareParameters()
{
    std::unique_lock<std::shared_mutex> lock(parameters_mutex_);
    managed_parameter_names_.clear();
    return true;
}

template <typename nodeT>
void Configurator<nodeT>::parameterEventCallback(rcl_interfaces::msg::ParameterEvent parameter_event)
{
    if (parameter_event.node != node_->get_fully_qualified_name()) {
        return;
    }

    if (after_parameter_change_callback_ == nullptr) {
        return;
    }

    for (const auto & parameter : parameter_event.changed_parameters) {
        if (std::find(managed_parameter_names_.begin(), managed_parameter_names_.end(), parameter.name) != managed_parameter_names_.end()) {
            after_parameter_change_callback_(rclcpp::Parameter::from_parameter_msg(parameter));
        }
    }
}

template <typename nodeT>
rcl_interfaces::msg::SetParametersResult Configurator<nodeT>::onSetParametersCallback(
    const std::vector<rclcpp::Parameter> & parameters
)
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    auto candidate_values = getCurrentValuesWithSchemaDefaults();

    for (const auto & parameter : parameters) {
        if (std::find(managed_parameter_names_.begin(), managed_parameter_names_.end(), parameter.get_name()) == managed_parameter_names_.end()) {
            continue;
        }

        candidate_values[parameter.get_name()] = parameter.get_parameter_value();

        try {
            schema_validator_.ValidateParameterValue(
                parameter.get_name(),
                parameter.get_parameter_value(),
                candidate_values,
                false
            );
        } catch (const std::exception & ex) {
            result.successful = false;
            result.reason = ex.what();
            RCLCPP_WARN(
                node_->get_logger(),
                "Configurator: rejected %s = %s: %s",
                parameter.get_name().c_str(),
                parameter.value_to_string().c_str(),
                ex.what()
            );
            return result;
        }
    }

    try {
        schema_validator_.ValidateParameterMap(candidate_values, true);
    } catch (const std::exception & ex) {
        result.successful = false;
        result.reason = ex.what();
        std::string names;
        for (const auto & parameter : parameters) {
            names += (names.empty() ? "" : ", ") + parameter.get_name() + " = " + parameter.value_to_string();
        }
        RCLCPP_WARN(
            node_->get_logger(), "Configurator: rejected %s: %s", names.c_str(), ex.what());
        return result;
    }

    return result;
}

template <typename nodeT>
std::unordered_map<std::string, rclcpp::ParameterValue> Configurator<nodeT>::getCurrentManagedParameterValues() const
{
    std::unordered_map<std::string, rclcpp::ParameterValue> values;
    for (const auto & parameter_name : managed_parameter_names_) {
        rclcpp::Parameter parameter;
        if (!node_->get_parameter(parameter_name, parameter)) {
            throw std::runtime_error("Configurator::getCurrentManagedParameterValues(): Missing parameter " + parameter_name);
        }
        values.emplace(parameter_name, parameter.get_parameter_value());
    }
    return values;
}

template <typename nodeT>
std::unordered_map<std::string, rclcpp::ParameterValue> Configurator<nodeT>::getCurrentValuesWithSchemaDefaults() const
{
    std::unordered_map<std::string, rclcpp::ParameterValue> values;
    for (const auto & [parameter_name, schema_entry] : schema_validator_.parameters()) {
        values.emplace(parameter_name, schema_entry.default_value);
    }

    for (const auto & [parameter_name, value] : getCurrentManagedParameterValues()) {
        values[parameter_name] = value;
    }

    return values;
}

template <typename nodeT>
std::string Configurator<nodeT>::resolveSchemaFilePath()
{
    if (const char * explicit_file = std::getenv("III_DRONE_SCHEMA_FILE"); explicit_file != nullptr && explicit_file[0] != '\0') {
        return ExpandHome(explicit_file);
    }

    const auto package_share = ament_index_cpp::get_package_share_directory(
        "iii_drone_configuration"
    );
    const auto installed_schema = std::filesystem::path(package_share) /
        "configuration_contract" / "schema" / "parameter_manifest.yaml";
    if (!std::filesystem::is_regular_file(installed_schema)) {
        throw std::runtime_error(
            "Installed immutable configuration schema is unavailable: " +
            installed_schema.string()
        );
    }
    return installed_schema.string();
}

template <typename nodeT>
void Configurator<nodeT>::announceManagedNode() const
{
    if (!managed_node_announcement_publisher_) {
        return;
    }

    std_msgs::msg::String message;
    message.data = node_->get_fully_qualified_name();
    managed_node_announcement_publisher_->publish(message);
    const_cast<Configurator<nodeT> *>(this)->managed_node_announced_ = true;
}

template class iii_drone::configuration::Configurator<rclcpp::Node>;
template class iii_drone::configuration::Configurator<rclcpp_lifecycle::LifecycleNode>;
