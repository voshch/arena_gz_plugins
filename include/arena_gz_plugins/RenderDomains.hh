#pragma once

#include <cstdlib>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace arena_gz_plugins
{

/// One node per ROS domain in ARENA_RENDER_DOMAINS (comma separated), else one node in the process's own domain.
inline std::vector<rclcpp::Node::SharedPtr> RenderDomainNodes(const std::string & _name)
{
  std::vector<rclcpp::Node::SharedPtr> nodes;
  const char * domains = std::getenv("ARENA_RENDER_DOMAINS");
  if (domains == nullptr || *domains == '\0') {
    if (!rclcpp::ok())
      rclcpp::init(0, nullptr);
    nodes.push_back(std::make_shared<rclcpp::Node>(_name));
    return nodes;
  }
  std::stringstream list(domains);
  std::string domain;
  while (std::getline(list, domain, ',')) {
    if (domain.empty())
      continue;
    rclcpp::InitOptions options;
    options.set_domain_id(std::stoul(domain));
    options.shutdown_on_signal = false;
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr, options);
    rclcpp::NodeOptions nodeOptions;
    nodeOptions.context(context);
    nodes.push_back(std::make_shared<rclcpp::Node>(_name, nodeOptions));
  }
  return nodes;
}

/// An executor bound to the context of _node.
inline std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> RenderDomainExecutor(const rclcpp::Node::SharedPtr & _node)
{
  rclcpp::ExecutorOptions options;
  options.context = _node->get_node_base_interface()->get_context();
  auto executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(options);
  executor->add_node(_node);
  return executor;
}

}  // namespace arena_gz_plugins
