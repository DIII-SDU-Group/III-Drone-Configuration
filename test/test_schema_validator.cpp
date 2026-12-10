#include <gtest/gtest.h>

#include <iii_drone_configuration/schema_validator.hpp>

#include <fstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <yaml-cpp/yaml.h>

using iii_drone::configuration::SchemaValidator;

namespace {

std::unordered_map<std::string, rclcpp::ParameterValue> ValidParameterMap()
{
    return {
        {"/control/gains/p", rclcpp::ParameterValue(2.0)},
        {"/control/gains/i", rclcpp::ParameterValue(1.0)},
        {"/control/mode", rclcpp::ParameterValue(std::string("manual"))},
        {"/control/enabled", rclcpp::ParameterValue(true)},
        {"/control/immutable_name", rclcpp::ParameterValue(std::string("alpha"))},
        {"/perception/pl_mapper/weights", rclcpp::ParameterValue(std::vector<double>{1.0, 2.0})},
        {"/perception/pl_mapper/ids", rclcpp::ParameterValue(std::vector<int64_t>{1, 2, 3})},
    };
}

}  // namespace

TEST(SchemaValidatorTest, LoadsSchemaFromFileAndExposesEntries)
{
    const auto validator = SchemaValidator::FromFile(TEST_SCHEMA_FILE);

    EXPECT_TRUE(validator.HasParameter("/control/gains/p"));
    EXPECT_TRUE(validator.HasParameter("/perception/pl_mapper/weights"));
    EXPECT_EQ(validator.GetParameter("/control/gains/p").type, "float");
    EXPECT_EQ(validator.GetParameter("/control/immutable_name").default_value.get<std::string>(), "alpha");
}

TEST(SchemaValidatorTest, ValidatesWholeParameterMap)
{
    const auto validator = SchemaValidator::FromFile(TEST_SCHEMA_FILE);
    EXPECT_NO_THROW(validator.ValidateParameterMap(ValidParameterMap(), true));
}

TEST(SchemaValidatorTest, RejectsConstantOverrideWhenNotAllowed)
{
    const auto validator = SchemaValidator::FromFile(TEST_SCHEMA_FILE);
    auto values = ValidParameterMap();
    values["/control/immutable_name"] = rclcpp::ParameterValue(std::string("beta"));

    EXPECT_THROW(
        validator.ValidateParameterValue("/control/immutable_name", values.at("/control/immutable_name"), values, false),
        std::runtime_error
    );
}

TEST(SchemaValidatorTest, RejectsExpressionConstraintViolations)
{
    const auto validator = SchemaValidator::FromFile(TEST_SCHEMA_FILE);
    auto values = ValidParameterMap();
    values["/control/gains/p"] = rclcpp::ParameterValue(1.0);
    values["/control/gains/i"] = rclcpp::ParameterValue(2.0);

    EXPECT_THROW(validator.ValidateParameterMap(values, true), std::runtime_error);
}

TEST(SchemaValidatorTest, SupportsLoadingFromYamlString)
{
    std::ifstream file(TEST_SCHEMA_FILE);
    ASSERT_TRUE(file.good());
    const std::string raw_yaml((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());

    const auto validator = SchemaValidator::FromYamlString(raw_yaml);
    EXPECT_TRUE(validator.HasParameter("/control/mode"));
    EXPECT_EQ(validator.GetParameter("/control/mode").default_value.get<std::string>(), "auto");
}

TEST(SchemaValidatorTest, LoadsProductionSchemaFile)
{
    const auto validator = SchemaValidator::FromFile(PRODUCTION_SCHEMA_FILE);
    const auto parameter_names = validator.parameter_names();

    EXPECT_FALSE(parameter_names.empty());
    EXPECT_TRUE(validator.HasParameter("/control/maneuver_controller/landed_altitude_threshold"));
    EXPECT_TRUE(validator.HasParameter("/payload/charger_gripper/command_interface"));
}

TEST(SchemaValidatorTest, ProductionSchemaDefaultsValidate)
{
    const auto validator = SchemaValidator::FromFile(PRODUCTION_SCHEMA_FILE);
    std::unordered_map<std::string, rclcpp::ParameterValue> values;
    for (const auto & [name, entry] : validator.parameters()) {
        values.emplace(name, entry.default_value);
    }

    EXPECT_NO_THROW(validator.ValidateParameterMap(values, true));
}

TEST(SchemaValidatorTest, ProductionRosParamFilesOnlyReferenceManagedSchemaKeys)
{
    const auto validator = SchemaValidator::FromFile(PRODUCTION_SCHEMA_FILE);

    for (const auto * ros_params_path : {PRODUCTION_ROS_PARAMS_REAL_FILE, PRODUCTION_ROS_PARAMS_SIM_FILE}) {
        const auto ros_params_root = YAML::LoadFile(ros_params_path);
        const auto ros_parameters = ros_params_root["/**"]["ros__parameters"];
        ASSERT_TRUE(ros_parameters.IsMap());

        for (const auto & item : ros_parameters) {
            const auto name = item.first.as<std::string>();
            EXPECT_TRUE(validator.HasParameter(name)) << "Unexpected production ros param key: " << name;
        }
    }
}

// min()/max() bounds (the charger/gripper board thresholds: LOW <= HIGH on top
// of each one's own range), parentheses and unary minus.
TEST(SchemaValidatorTest, BoundExpressionsSupportMinMaxAndParentheses)
{
    const std::string schema = R"(
board:
  high:
    type: int
    value: 2120
    min: max(1948, /board/low)
    max: 4095
  low:
    type: int
    value: 2000
    min: 0
    max: min(2148, /board/high)
  offset:
    type: float
    value: 0.0
    min: -(1 + 2) * 2
    max: (/board/high - /board/low) / 10
)";
    const auto validator = SchemaValidator::FromYamlString(schema);
    auto values = std::unordered_map<std::string, rclcpp::ParameterValue>{
        {"/board/high", rclcpp::ParameterValue(int64_t{2120})},
        {"/board/low", rclcpp::ParameterValue(int64_t{2000})},
        {"/board/offset", rclcpp::ParameterValue(0.0)},
    };
    EXPECT_NO_THROW(validator.ValidateParameterMap(values, true));
    values["/board/low"] = rclcpp::ParameterValue(int64_t{2130});  // above HIGH
    EXPECT_THROW(validator.ValidateParameterMap(values, true), std::runtime_error);
    values["/board/high"] = rclcpp::ParameterValue(int64_t{4000});
    values["/board/low"] = rclcpp::ParameterValue(int64_t{2149});  // above its own 2148
    EXPECT_THROW(validator.ValidateParameterMap(values, true), std::runtime_error);
    values["/board/low"] = rclcpp::ParameterValue(int64_t{100});
    values["/board/high"] = rclcpp::ParameterValue(int64_t{1947});  // below its own 1948
    EXPECT_THROW(validator.ValidateParameterMap(values, true), std::runtime_error);
    values["/board/high"] = rclcpp::ParameterValue(int64_t{2148});
    values["/board/low"] = rclcpp::ParameterValue(int64_t{2148});  // equal is allowed
    values["/board/offset"] = rclcpp::ParameterValue(-6.0);
    EXPECT_NO_THROW(validator.ValidateParameterMap(values, true));
    values["/board/offset"] = rclcpp::ParameterValue(-6.5);
    EXPECT_THROW(validator.ValidateParameterMap(values, true), std::runtime_error);
}

TEST(SchemaValidatorTest, RefusalsNameTheEditedParameterWithItsValueAndBound)
{
    const std::string schema = R"(
board:
  high:
    type: int
    value: 2120
    min: max(1948, /board/low)
    max: 4095
  low:
    type: int
    value: 2000
    min: 0
    max: min(2148, /board/high)
  gain:
    type: float
    value: 1.0
    min: 0.5
    max: 2.0
)";
    const auto validator = SchemaValidator::FromYamlString(schema);
    const auto refusal = [&](
        const std::unordered_map<std::string, rclcpp::ParameterValue> & values,
        const std::vector<std::string> & first) -> std::string {
            try {
                validator.ValidateParameterMap(values, true, first);
            } catch (const std::runtime_error & error) {
                return error.what();
            }
            return "";
        };
    // LOW edited above HIGH: both bounds fail; the edited LOW is named.
    auto values = std::unordered_map<std::string, rclcpp::ParameterValue>{
        {"/board/high", rclcpp::ParameterValue(int64_t{2120})},
        {"/board/low", rclcpp::ParameterValue(int64_t{2130})},
        {"/board/gain", rclcpp::ParameterValue(1.0)},
    };
    EXPECT_EQ(
        refusal(values, {"/board/low"}),
        "Parameter /board/low = 2130 is above schema maximum 2120 (min(2148, /board/high))");
    EXPECT_EQ(
        refusal(values, {"/board/high"}),
        "Parameter /board/high = 2120 is below schema minimum 2130 (max(1948, /board/low))");
    // HIGH edited below LOW.
    values["/board/low"] = rclcpp::ParameterValue(int64_t{2000});
    values["/board/high"] = rclcpp::ParameterValue(int64_t{1990});
    EXPECT_EQ(
        refusal(values, {"/board/high"}),
        "Parameter /board/high = 1990 is below schema minimum 2000 (max(1948, /board/low))");
    // Without edited names: name order, deterministic.
    EXPECT_EQ(
        refusal(values, {}),
        "Parameter /board/high = 1990 is below schema minimum 2000 (max(1948, /board/low))");
    // A constant bound: the value and the bound, no expression.
    values["/board/high"] = rclcpp::ParameterValue(int64_t{2120});
    values["/board/gain"] = rclcpp::ParameterValue(2.25);
    EXPECT_EQ(refusal(values, {"/board/gain"}), "Parameter /board/gain = 2.25 is above schema maximum 2");
}
