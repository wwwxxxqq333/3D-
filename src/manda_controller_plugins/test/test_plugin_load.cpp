// 冒烟测试：确认 controller_server 能通过 pluginlib 真正加载这个插件
// ------------------------------------------------------------
// 为什么需要它
//   只"编译通过"不代表能加载：pluginlib 需要
//     ① 类被 PLUGINLIB_EXPORT_CLASS 导出
//     ② share/<pkg>/plugins.xml 里声明，且被 pluginlib_export_plugin_description_file 安装
//     ③ AMENT_PREFIX_PATH 能找到该 xml
//   任何一环缺失，controller_server 会在 configure 阶段抛
//     "Failed to load progress checker plugin"
//   而那时车已经在跑，很难定位。这里提前用真实的 pluginlib 加载一次。
#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "pluginlib/class_loader.hpp"
#include "nav2_core/progress_checker.hpp"

TEST(PoseProgressCheckerPlugin, 能被pluginlib声明并实例化)
{
  pluginlib::ClassLoader<nav2_core::ProgressChecker> loader(
    "nav2_core", "nav2_core::ProgressChecker");

  // 1) 必须出现在声明列表里
  const auto declared = loader.getDeclaredClasses();
  bool found = false;
  for (const auto & c : declared) {
    if (c == "manda_controller_plugins/PoseProgressChecker") {
      found = true;
    }
  }
  EXPECT_TRUE(found) << "插件未出现在 pluginlib 声明列表中；"
                       "检查 plugins.xml 与 install 目录";
  if (!found) {
    for (const auto & c : declared) {
      std::printf("  已声明: %s\n", c.c_str());
    }
  }

  // 2) 必须能真正实例化（导出宏/构造/依赖都齐全）
  pluginlib::UniquePtr<nav2_core::ProgressChecker> inst;
  ASSERT_NO_THROW(
    inst = loader.createUniqueInstance(
      "manda_controller_plugins/PoseProgressChecker"));
  EXPECT_NE(inst.get(), nullptr);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
