#pragma once

#include <string>

namespace manda_3d_perception
{

inline std::string fullyQualifiedNodeName(
  const std::string & node_namespace, const std::string & node_name)
{
  std::string ns = node_namespace.empty() ? "/" : node_namespace;
  if (ns.front() != '/') {
    ns.insert(ns.begin(), '/');
  }
  while (ns.size() > 1 && ns.back() == '/') {
    ns.pop_back();
  }
  return ns == "/" ? ns + node_name : ns + "/" + node_name;
}

inline bool isCostmapEndpoint(const std::string & node_fqn)
{
  return node_fqn == "/local_costmap/local_costmap" ||
         node_fqn == "/global_costmap/global_costmap";
}

inline bool isNavCloudFilterEndpoint(const std::string & node_fqn)
{
  return node_fqn == "/nav_cloud_self_filter";
}

}  // namespace manda_3d_perception
