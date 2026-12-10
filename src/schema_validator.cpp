#include <iii_drone_configuration/schema_validator.hpp>

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <cmath>
#include <sstream>
#include <stack>
#include <stdexcept>

namespace iii_drone {
namespace configuration {

namespace {

bool IsLeafParameterNode(const YAML::Node & node)
{
    return node.IsMap() && node["type"] && node["value"];
}

bool IsParameterPathChar(char ch)
{
    return std::isalnum(static_cast<unsigned char>(ch)) || ch == '_' || ch == '/';
}

bool IsExpressionString(const YAML::Node & node)
{
    if (!node.IsScalar()) {
        return false;
    }

    const std::string value = node.as<std::string>();
    char * end = nullptr;
    std::strtod(value.c_str(), &end);
    if (end != value.c_str()) {
        while (*end != '\0' && std::isspace(static_cast<unsigned char>(*end))) {
            ++end;
        }
        if (*end == '\0') {
            return false;
        }
    }

    return value.find('/') != std::string::npos ||
           value.find('+') != std::string::npos ||
           value.find('-') != std::string::npos ||
           value.find('*') != std::string::npos;
}

// A bound or value for a refusal message: integral values without decimals.
std::string FormatNumber(double value)
{
    if (std::isfinite(value) && std::floor(value) == value && std::fabs(value) < 1e15) {
        return std::to_string(static_cast<long long>(value));
    }
    std::ostringstream stream;
    stream.precision(10);
    stream << value;
    return stream.str();
}

// " (<expression>)" for a bound that is an expression of other parameters.
std::string BoundExpressionNote(const YAML::Node & bound)
{
    return IsExpressionString(bound) ? " (" + bound.as<std::string>() + ")" : "";
}

double ApplyOperator(double lhs, double rhs, char op)
{
    switch (op) {
        case '+':
            return lhs + rhs;
        case '-':
            return lhs - rhs;
        case '*':
            return lhs * rhs;
        case '/':
            if (rhs == 0.0) {
                throw std::runtime_error("Division by zero in schema expression");
            }
            return lhs / rhs;
        default:
            throw std::runtime_error("Unsupported operator in schema expression");
    }
}

}  // namespace

SchemaValidator SchemaValidator::FromFile(const std::string & file_path)
{
    SchemaValidator validator;
    const YAML::Node root = YAML::LoadFile(file_path);
    LoadNode(root, "", validator.parameters_);
    return validator;
}

SchemaValidator SchemaValidator::FromYamlString(const std::string & raw_yaml_string)
{
    SchemaValidator validator;
    const YAML::Node root = YAML::Load(raw_yaml_string);
    LoadNode(root, "", validator.parameters_);
    return validator;
}

bool SchemaValidator::HasParameter(const std::string & name) const
{
    return parameters_.find(name) != parameters_.end();
}

const schema_parameter_entry_t & SchemaValidator::GetParameter(const std::string & name) const
{
    const auto it = parameters_.find(name);
    if (it == parameters_.end()) {
        throw std::runtime_error("Schema parameter not found: " + name);
    }
    return it->second;
}

const std::unordered_map<std::string, schema_parameter_entry_t> & SchemaValidator::parameters() const
{
    return parameters_;
}

std::vector<std::string> SchemaValidator::parameter_names() const
{
    std::vector<std::string> names;
    names.reserve(parameters_.size());
    for (const auto & entry : parameters_) {
        names.push_back(entry.first);
    }
    std::sort(names.begin(), names.end());
    return names;
}

void SchemaValidator::ValidateParameterValue(
    const std::string & name,
    const rclcpp::ParameterValue & value,
    const std::unordered_map<std::string, rclcpp::ParameterValue> & candidate_values,
    bool allow_constant_override
) const
{
    const auto & entry = GetParameter(name);

    if (value.get_type() != entry.parameter_type) {
        throw std::runtime_error(
            "Parameter " + name + " has type " + ParameterTypeToString(value.get_type()) +
            " but schema expects " + entry.type
        );
    }

    if (entry.constant && !allow_constant_override) {
        throw std::runtime_error("Parameter " + name + " is constant and cannot be changed");
    }

    if (entry.min_value.has_value()) {
        const double current_value = ParameterValueToDouble(value);
        const YAML::Node & min_node = entry.min_value.value();
        double min_value = 0.0;
        if (IsExpressionString(min_node)) {
            try {
                min_value = EvaluateExpression(min_node.as<std::string>(), candidate_values);
            } catch (const std::exception & ex) {
                throw std::runtime_error(
                    "Parameter " + name + " has invalid minimum schema expression '" +
                    min_node.as<std::string>() + "': " + ex.what()
                );
            }
        } else {
            min_value = ParameterValueToDouble(ParameterValueFromYaml(min_node, entry.type));
        }

        if (current_value < min_value) {
            throw std::runtime_error(
                "Parameter " + name + " = " + FormatNumber(current_value) + " is below schema minimum " +
                FormatNumber(min_value) + BoundExpressionNote(min_node));
        }
    }

    if (entry.max_value.has_value()) {
        const double current_value = ParameterValueToDouble(value);
        const YAML::Node & max_node = entry.max_value.value();
        double max_value = 0.0;
        if (IsExpressionString(max_node)) {
            try {
                max_value = EvaluateExpression(max_node.as<std::string>(), candidate_values);
            } catch (const std::exception & ex) {
                throw std::runtime_error(
                    "Parameter " + name + " has invalid maximum schema expression '" +
                    max_node.as<std::string>() + "': " + ex.what()
                );
            }
        } else {
            max_value = ParameterValueToDouble(ParameterValueFromYaml(max_node, entry.type));
        }

        if (current_value > max_value) {
            throw std::runtime_error(
                "Parameter " + name + " = " + FormatNumber(current_value) + " is above schema maximum " +
                FormatNumber(max_value) + BoundExpressionNote(max_node));
        }
    }

    if (!entry.options.empty()) {
        const std::string string_value = value.get<std::string>();
        if (std::find(entry.options.begin(), entry.options.end(), string_value) == entry.options.end()) {
            throw std::runtime_error("Parameter " + name + " is not one of the schema options");
        }
    }
}

void SchemaValidator::ValidateParameterMap(
    const std::unordered_map<std::string, rclcpp::ParameterValue> & candidate_values,
    bool allow_constant_override,
    const std::vector<std::string> & first_names
) const
{
    std::vector<std::string> order;
    order.reserve(candidate_values.size());
    for (const auto & name : first_names) {
        if (candidate_values.count(name) != 0 &&
            std::find(order.begin(), order.end(), name) == order.end())
        {
            order.push_back(name);
        }
    }
    std::vector<std::string> rest;
    for (const auto & entry : candidate_values) {
        if (std::find(order.begin(), order.end(), entry.first) == order.end()) {
            rest.push_back(entry.first);
        }
    }
    std::sort(rest.begin(), rest.end());
    order.insert(order.end(), rest.begin(), rest.end());
    for (const auto & name : order) {
        if (!HasParameter(name)) {
            throw std::runtime_error("Managed parameter missing from schema: " + name);
        }
        ValidateParameterValue(name, candidate_values.at(name), candidate_values, allow_constant_override);
    }
}

rclcpp::ParameterType SchemaValidator::ParameterTypeFromString(const std::string & parameter_type_string)
{
    if (parameter_type_string == "bool") {
        return rclcpp::ParameterType::PARAMETER_BOOL;
    }
    if (parameter_type_string == "int") {
        return rclcpp::ParameterType::PARAMETER_INTEGER;
    }
    if (parameter_type_string == "float") {
        return rclcpp::ParameterType::PARAMETER_DOUBLE;
    }
    if (parameter_type_string == "string") {
        return rclcpp::ParameterType::PARAMETER_STRING;
    }
    if (parameter_type_string == "bool_array") {
        return rclcpp::ParameterType::PARAMETER_BOOL_ARRAY;
    }
    if (parameter_type_string == "int_array") {
        return rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY;
    }
    if (parameter_type_string == "float_array") {
        return rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY;
    }
    if (parameter_type_string == "string_array") {
        return rclcpp::ParameterType::PARAMETER_STRING_ARRAY;
    }
    throw std::runtime_error("Unsupported schema parameter type: " + parameter_type_string);
}

std::string SchemaValidator::ParameterTypeToString(rclcpp::ParameterType parameter_type)
{
    switch (parameter_type) {
        case rclcpp::ParameterType::PARAMETER_BOOL:
            return "bool";
        case rclcpp::ParameterType::PARAMETER_INTEGER:
            return "int";
        case rclcpp::ParameterType::PARAMETER_DOUBLE:
            return "float";
        case rclcpp::ParameterType::PARAMETER_STRING:
            return "string";
        case rclcpp::ParameterType::PARAMETER_BOOL_ARRAY:
            return "bool_array";
        case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY:
            return "int_array";
        case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY:
            return "float_array";
        case rclcpp::ParameterType::PARAMETER_STRING_ARRAY:
            return "string_array";
        default:
            return "unknown";
    }
}

void SchemaValidator::LoadNode(
    const YAML::Node & node,
    const std::string & current_namespace,
    std::unordered_map<std::string, schema_parameter_entry_t> & parameters_out
)
{
    if (!node.IsMap()) {
        throw std::runtime_error("Schema root must be a map");
    }

    for (const auto & item : node) {
        const std::string key = item.first.as<std::string>();
        ValidateKey(key);

        const YAML::Node child = item.second;
        const std::string next_namespace = current_namespace + "/" + key;

        if (IsLeafParameterNode(child)) {
            if (parameters_out.find(next_namespace) != parameters_out.end()) {
                throw std::runtime_error("Duplicate schema parameter: " + next_namespace);
            }
            parameters_out.emplace(next_namespace, LoadParameter(next_namespace, child));
            continue;
        }

        LoadNode(child, next_namespace, parameters_out);
    }
}

schema_parameter_entry_t SchemaValidator::LoadParameter(
    const std::string & full_name,
    const YAML::Node & parameter_node
)
{
    if (!parameter_node["type"] || !parameter_node["value"]) {
        throw std::runtime_error("Schema parameter " + full_name + " is missing type or value");
    }

    schema_parameter_entry_t entry;
    entry.name = full_name;
    entry.type = parameter_node["type"].as<std::string>();
    entry.parameter_type = ParameterTypeFromString(entry.type);
    entry.default_value = ParameterValueFromYaml(parameter_node["value"], entry.type);

    if (parameter_node["constant"]) {
        entry.constant = parameter_node["constant"].as<bool>();
    }

    if (parameter_node["min"]) {
        if (entry.type != "int" && entry.type != "float") {
            throw std::runtime_error("Schema parameter " + full_name + " uses min on a non-numeric type");
        }
        entry.min_value = parameter_node["min"];
    }

    if (parameter_node["max"]) {
        if (entry.type != "int" && entry.type != "float") {
            throw std::runtime_error("Schema parameter " + full_name + " uses max on a non-numeric type");
        }
        entry.max_value = parameter_node["max"];
    }

    if (parameter_node["options"]) {
        if (entry.type != "string") {
            throw std::runtime_error("Schema parameter " + full_name + " uses options on a non-string type");
        }
        for (const auto & option : parameter_node["options"]) {
            entry.options.push_back(option.as<std::string>());
        }
    }

    return entry;
}

void SchemaValidator::ValidateKey(const std::string & key)
{
    if (key.empty()) {
        throw std::runtime_error("Schema key must not be empty");
    }
    for (const char ch : key) {
        if (!std::isalnum(static_cast<unsigned char>(ch)) && ch != '_') {
            throw std::runtime_error("Schema key must contain only alnum or underscore: " + key);
        }
    }
}

rclcpp::ParameterValue SchemaValidator::ParameterValueFromYaml(
    const YAML::Node & node,
    const std::string & parameter_type
)
{
    if (parameter_type == "bool") {
        return rclcpp::ParameterValue(node.as<bool>());
    }
    if (parameter_type == "int") {
        return rclcpp::ParameterValue(static_cast<int64_t>(node.as<int64_t>()));
    }
    if (parameter_type == "float") {
        return rclcpp::ParameterValue(node.as<double>());
    }
    if (parameter_type == "string") {
        return rclcpp::ParameterValue(node.as<std::string>());
    }
    if (parameter_type == "bool_array") {
        return rclcpp::ParameterValue(node.as<std::vector<bool>>());
    }
    if (parameter_type == "int_array") {
        return rclcpp::ParameterValue(node.as<std::vector<int64_t>>());
    }
    if (parameter_type == "float_array") {
        return rclcpp::ParameterValue(node.as<std::vector<double>>());
    }
    if (parameter_type == "string_array") {
        return rclcpp::ParameterValue(node.as<std::vector<std::string>>());
    }
    throw std::runtime_error("Unsupported schema parameter type: " + parameter_type);
}

double SchemaValidator::EvaluateExpression(
    const std::string & expression,
    const std::unordered_map<std::string, rclcpp::ParameterValue> & candidate_values
)
{
    // Recursive descent over: numbers, parameter references (a '/' followed
    // by a path character starts one, as before), + - * /, unary minus,
    // parentheses, and min(...) / max(...) with one or more arguments.
    struct Parser {
        const std::string & text;
        const std::unordered_map<std::string, rclcpp::ParameterValue> & values;
        std::size_t pos = 0;

        void Skip()
        {
            while (pos < text.size() && std::isspace(static_cast<unsigned char>(text[pos]))) {
                ++pos;
            }
        }

        bool AtReference() const
        {
            return pos + 1 < text.size() && text[pos] == '/' && IsParameterPathChar(text[pos + 1]);
        }

        double Expression()
        {
            double value = Term();
            for (;;) {
                Skip();
                if (pos < text.size() && (text[pos] == '+' || text[pos] == '-')) {
                    const char op = text[pos++];
                    value = ApplyOperator(value, Term(), op);
                } else {
                    return value;
                }
            }
        }

        double Term()
        {
            double value = Factor();
            for (;;) {
                Skip();
                if (pos < text.size() && text[pos] == '*') {
                    ++pos;
                    value = ApplyOperator(value, Factor(), '*');
                } else if (pos < text.size() && text[pos] == '/' && !AtReference()) {
                    ++pos;
                    value = ApplyOperator(value, Factor(), '/');
                } else {
                    return value;
                }
            }
        }

        double Factor()
        {
            Skip();
            if (pos >= text.size()) {
                throw std::runtime_error("Invalid schema expression: " + text);
            }
            const char ch = text[pos];
            if (ch == '(') {
                ++pos;
                const double value = Expression();
                Expect(')');
                return value;
            }
            if (ch == '-') {
                ++pos;
                return -Factor();
            }
            if (ch == '+') {
                ++pos;
                return Factor();
            }
            if (std::isdigit(static_cast<unsigned char>(ch)) || ch == '.') {
                std::size_t end = pos + 1;
                while (end < text.size() &&
                       (std::isdigit(static_cast<unsigned char>(text[end])) || text[end] == '.')) {
                    ++end;
                }
                const double value = std::stod(text.substr(pos, end - pos));
                pos = end;
                return value;
            }
            if (AtReference()) {
                std::size_t end = pos + 1;
                while (end < text.size() && IsParameterPathChar(text[end])) {
                    ++end;
                }
                const std::string parameter_name = text.substr(pos, end - pos);
                const auto it = values.find(parameter_name);
                if (it == values.end()) {
                    throw std::runtime_error("Parameter reference not found in expression: " + parameter_name);
                }
                pos = end;
                return ParameterValueToDouble(it->second);
            }
            if (std::isalpha(static_cast<unsigned char>(ch))) {
                std::size_t end = pos;
                while (end < text.size() && std::isalpha(static_cast<unsigned char>(text[end]))) {
                    ++end;
                }
                const std::string function = text.substr(pos, end - pos);
                if (function != "min" && function != "max") {
                    throw std::runtime_error("Unsupported function in schema expression: " + function);
                }
                pos = end;
                Expect('(');
                double value = Expression();
                for (;;) {
                    Skip();
                    if (pos < text.size() && text[pos] == ',') {
                        ++pos;
                        const double argument = Expression();
                        value = function == "min" ? std::min(value, argument) : std::max(value, argument);
                    } else {
                        break;
                    }
                }
                Expect(')');
                return value;
            }
            throw std::runtime_error("Unsupported token in schema expression: " + text.substr(pos, 1));
        }

        void Expect(char expected)
        {
            Skip();
            if (pos >= text.size() || text[pos] != expected) {
                throw std::runtime_error(std::string("Expected '") + expected + "' in schema expression: " + text);
            }
            ++pos;
        }
    };

    Parser parser{expression, candidate_values};
    const double value = parser.Expression();
    parser.Skip();
    if (parser.pos != expression.size()) {
        throw std::runtime_error("Invalid schema expression: " + expression);
    }
    return value;
}

double SchemaValidator::ParameterValueToDouble(const rclcpp::ParameterValue & value)
{
    switch (value.get_type()) {
        case rclcpp::ParameterType::PARAMETER_INTEGER:
            return static_cast<double>(value.get<int64_t>());
        case rclcpp::ParameterType::PARAMETER_DOUBLE:
            return value.get<double>();
        default:
            throw std::runtime_error("Schema numeric comparison requested for non-numeric parameter");
    }
}

}  // namespace configuration
}  // namespace iii_drone
