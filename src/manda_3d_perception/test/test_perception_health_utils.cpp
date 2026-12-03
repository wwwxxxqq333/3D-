#include <gtest/gtest.h>

#include "manda_3d_perception/perception_health_utils.hpp"

TEST(PerceptionHealthUtils, BuildsFullyQualifiedNodeNames)
{
  EXPECT_EQ(
    manda_3d_perception::fullyQualifiedNodeName("/", "perception_health"),
    "/perception_health");
  EXPECT_EQ(
    manda_3d_perception::fullyQualifiedNodeName("local_costmap/", "local_costmap"),
    "/local_costmap/local_costmap");
}

TEST(PerceptionHealthUtils, AcceptsOnlyCostmapEndpoints)
{
  EXPECT_TRUE(manda_3d_perception::isCostmapEndpoint("/local_costmap/local_costmap"));
  EXPECT_TRUE(manda_3d_perception::isCostmapEndpoint("/global_costmap/global_costmap"));
  EXPECT_FALSE(manda_3d_perception::isCostmapEndpoint("/perception_health"));
  EXPECT_FALSE(manda_3d_perception::isCostmapEndpoint("/nav_cloud_self_filter"));
}

TEST(PerceptionHealthUtils, ExcludesHealthNodeFromUpstreamFilterCheck)
{
  EXPECT_TRUE(manda_3d_perception::isNavCloudFilterEndpoint("/nav_cloud_self_filter"));
  EXPECT_FALSE(manda_3d_perception::isNavCloudFilterEndpoint("/perception_health"));
}
