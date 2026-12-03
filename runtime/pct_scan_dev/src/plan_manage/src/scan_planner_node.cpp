#include <memory>
#include <exception>

#include <rclcpp/rclcpp.hpp>
#include <plan_manage/scan_replan_fsm.h>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("scan_planner_node");

  try
  {
    scan_planner::SCANReplanFSM planner;
    planner.init(node.get());
    // ★ 多线程执行器：execFSMCallback 里的 A*/B 样条优化可能连续阻塞数秒，
    //   单线程执行器会把**心跳定时器**和生命周期服务一起堵住，下游因此把
    //   "正在重规划"误判成"规划器已死"并撤销执行许可（实测会导致车辆停车）。
    //   回调组已经分开（exec/safety/heartbeat 各自 create_wall_timer 默认组），
    //   所以这里只要给足线程数即可。
    rclcpp::executors::MultiThreadedExecutor executor(
        rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);
    executor.spin();
  }
  catch (const std::exception &error)
  {
    RCLCPP_FATAL(node->get_logger(), "Failed to initialize SCAN-Planner: %s", error.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
