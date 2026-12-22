/*
# Copyright (c) 2026 Murilo Marques Marinho
#
#    This file is part of sas_common.
#
#    sas_common is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 3 of the License, or
#    (at your option) any later version.
#
#    sas_common is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with sas_common.  If not, see <https://www.gnu.org/licenses/>.
*/

/**
 * @file test_parameters.cpp
 * @brief Tests of the functions that read the ROS parameters of every SAS node.
 */

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>
#include <sas_common/sas_common.hpp>

namespace
{

using Strings = std::vector<std::string>;

/// A node started with these parameters, as with a configuration file.
std::shared_ptr<rclcpp::Node> node_with(const std::vector<rclcpp::Parameter>& parameters)
{
    return std::make_shared<rclcpp::Node>("test_parameters", rclcpp::NodeOptions().parameter_overrides(parameters));
}

class ParametersTest : public testing::Test
{
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(ParametersTest, ReadsSingleValues)
{
    auto node = node_with({{"a_string", "robot_1"}, {"a_double", 0.002}, {"an_integer", 8080}, {"a_bool", true}});

    std::string a_string;
    double a_double = 0.0;
    int an_integer = 0;
    bool a_bool = false;
    // Nodes read some parameters more than once
    for (int i = 0; i < 2; i++)
    {
        sas::get_ros_parameter(node, "a_string", a_string);
        sas::get_ros_parameter(node, "a_double", a_double);
        sas::get_ros_parameter(node, "an_integer", an_integer);
        sas::get_ros_parameter(node, "a_bool", a_bool);
        EXPECT_EQ(a_string, "robot_1");
        EXPECT_DOUBLE_EQ(a_double, 0.002);
        EXPECT_EQ(an_integer, 8080);
        EXPECT_TRUE(a_bool);
    }
}

TEST_F(ParametersTest, RefusesMissingAndWrongValues)
{
    auto node = node_with({{"a_string", "0.002"}});

    double value = 3.0;
    EXPECT_THROW(sas::get_ros_parameter(node, "a_string", value), std::runtime_error);
    EXPECT_THROW(sas::get_ros_parameter(node, "missing", value), std::runtime_error);
    EXPECT_THROW(sas::get_ros_parameter(node, "missing", value), std::runtime_error) << "The second time";
    EXPECT_DOUBLE_EQ(value, 3.0);
}

TEST_F(ParametersTest, OptionalParametersHaveADefault)
{
    auto node = node_with({{"present", 0.002}, {"a_string", "robot_1"}});

    double value = 0.0;
    sas::get_ros_optional_parameter(node, "present", value, 0.5);
    EXPECT_DOUBLE_EQ(value, 0.002);
    sas::get_ros_optional_parameter(node, "missing", value, 0.5);
    EXPECT_DOUBLE_EQ(value, 0.5);
    // A value of the wrong type is a mistake, not a missing value
    EXPECT_THROW(sas::get_ros_optional_parameter(node, "a_string", value, 0.5), std::runtime_error);
}

template <typename T>
struct Example;
template <>
struct Example<std::string>
{
    static Strings values() { return {"a", "b", "c"}; }
};
template <>
struct Example<int64_t>
{
    static std::vector<int64_t> values() { return {1, -2, 3}; }
};
template <>
struct Example<double>
{
    static std::vector<double> values() { return {1.5, -2.0, 3.25}; }
};
template <>
struct Example<bool>
{
    static std::vector<bool> values() { return {true, false, true}; }
};

template <typename T>
class ListParametersTest : public ParametersTest
{
};
using ElementTypes = testing::Types<std::string, int64_t, double, bool>;
TYPED_TEST_SUITE(ListParametersTest, ElementTypes, );  // The comma avoids a warning about the variadic macro

TYPED_TEST(ListParametersTest, ReadsLists)
{
    const auto expected = Example<TypeParam>::values();
    auto node = node_with({{"list", expected}});
    for (int i = 0; i < 2; i++)
    {
        std::vector<TypeParam> list;
        sas::get_ros_parameter(node, "list", list);
        EXPECT_EQ(list, expected);
    }
}

TYPED_TEST(ListParametersTest, ReadsEmptyLists)
{
    // ROS 2 cannot tell the type of an empty list in a configuration file, so SAS has a name for it
    auto node = node_with({{"list", Strings{"EMPTY_LIST"}}});
    for (int i = 0; i < 2; i++)
    {
        std::vector<TypeParam> list = Example<TypeParam>::values();
        sas::get_ros_parameter(node, "list", list);
        EXPECT_TRUE(list.empty());
    }
}

TYPED_TEST(ListParametersTest, RefusesMissingLists)
{
    auto node = node_with({});
    std::vector<TypeParam> list = Example<TypeParam>::values();
    EXPECT_THROW(sas::get_ros_parameter(node, "missing", list), std::runtime_error);
    EXPECT_THROW(sas::get_ros_parameter(node, "missing", list), std::runtime_error) << "The second time";
    EXPECT_EQ(list, Example<TypeParam>::values());
}

TEST_F(ParametersTest, RefusesListsOfTheWrongType)
{
    auto node = node_with({{"strings", Strings{"a", "b"}},
                           {"integers", std::vector<int64_t>{1, 2}},
                           {"almost_empty", Strings{"EMPTY_LIST", "a"}}});
    std::vector<double> list;
    EXPECT_THROW(sas::get_ros_parameter(node, "strings", list), std::runtime_error);
    EXPECT_THROW(sas::get_ros_parameter(node, "integers", list), std::runtime_error);
    EXPECT_THROW(sas::get_ros_parameter(node, "almost_empty", list), std::runtime_error);

    Strings strings;
    sas::get_ros_parameter(node, "almost_empty", strings);
    EXPECT_EQ(strings, (Strings{"EMPTY_LIST", "a"}));
}

}  // namespace
