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
#
# ################################################################
#
#   Author: Murilo M. Marinho, email: murilomarinho@ieee.org
#
# ################################################################
# Contributors:
#
#   -
#
*/

#include <sas_common/sas_simulator_client.hpp>
#include <rclcpp/executor.hpp>

namespace sas
{

namespace
{

/**
 * @brief Call the service and wait for its answer.
 * @return true if the server reports success, and false otherwise, also when there is no server.
 */
bool call(const std::shared_ptr<rclcpp::Node>& node,
          const std::shared_ptr<rclcpp::Client<std_srvs::srv::Trigger>>& service_client)
{
    // A request that no server receives is never answered.
    if (!service_client->service_is_ready())
        return false;
    auto result = service_client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    return rclcpp::spin_until_future_complete(node, result) == rclcpp::FutureReturnCode::SUCCESS &&
           result.get()->success;
}

}  // namespace

// By value, so that programs built with earlier versions still find it.
// NOLINTNEXTLINE(performance-unnecessary-value-param)
SimulatorClient::SimulatorClient(const std::shared_ptr<rclcpp::Node>& node, const std::string topic_prefix)
    : sas::Object("sas::SimulatorClient"),
      node_(node),
      topic_prefix_(topic_prefix == "GET_FROM_NODE" ? node->get_name() : topic_prefix)
{
    RCLCPP_INFO_STREAM(node_->get_logger(), "::Initializing SimulatorClient with prefix " + topic_prefix_);

    service_client_start_simulation_ =
        node_->create_client<std_srvs::srv::Trigger>(topic_prefix_ + "/start_simulation");
    service_client_stop_simulation_ = node_->create_client<std_srvs::srv::Trigger>(topic_prefix_ + "/stop_simulation");
}

bool SimulatorClient::start_simulation()
{
    return call(node_, service_client_start_simulation_);
}

bool SimulatorClient::stop_simulation()
{
    return call(node_, service_client_stop_simulation_);
}

bool SimulatorClient::is_enabled() const
{
    return (service_client_start_simulation_->service_is_ready() &&
            service_client_stop_simulation_->service_is_ready());
}

std::string SimulatorClient::get_topic_prefix() const
{
    return topic_prefix_;
}

}  // namespace sas
