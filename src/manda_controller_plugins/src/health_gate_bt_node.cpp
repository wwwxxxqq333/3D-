// Copyright 2026 manda project. MIT.
//
// health_gate_bt_node — 行为树条件节点 MandaHealthGate
//
// ============================================================
// 作用（对接任务书第四节「情况 A / 情况 B」）
// ============================================================
// 导航失败后进入自动恢复（清图 / 原地旋转 / 重规划）**之前**必须先回答：
//   「定位、传感器、底盘现在健康吗？」
//   不健康 ⇒ 不允许旋转、不允许自动重规划，直接让恢复子节点失败，
//            由外层 RecoveryNode 结束本任务（motion_guard 同时锁存停车）。
//   健康   ⇒ 才允许执行 Spin 与重规划。
//
// 数据来源是 C++ 的 perception_health_node（/perception_health）：
//   · 报告的是**真实 header.stamp 推出来的龄期**，不是心跳；
//   · Python 侧不必反序列化 1.4 MB 点云。
//
// ============================================================
// 参数（都是 BT XML 属性，不需要重新编译）
// ============================================================
//   topic            健康话题，默认 /perception_health
//   health_stale_ms  健康汇总本身多久没更新就算"无法确认"，默认 3000
//   require          必须健康的状态名，用 ';' 分隔。
//                    留空 = 只要求「健康汇总新鲜」，不逐个检查条目。
//   fail_open        拿不到健康信息时是否放行。
//                    ★ 默认 false（失败关闭）：无法确认健康就不许自动运动。
//                      这是安全默认值，不要为了"少报错"改成 true。
//
// ============================================================
// 为什么默认 fail_open=false
// ============================================================
// 恢复流程里唯一会产生**新的车体运动**的动作是 Spin。
// 如果健康信息缺失（health 节点未起、或话题断了），我们就无法证明
// "定位与传感器此刻可用"，此时旋转等于盲转。
// 任务书要求：传感器真实断流不属于普通导航失败，不得进入自动运动恢复。
// ⇒ 宁可让本任务失败结束（导航栈保持 active，可再接新目标），
//   也不要在一个无法验证的状态下让车转动。

#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/condition_node.h"

namespace manda_bt
{

class MandaHealthGate : public BT::ConditionNode
{
public:
  MandaHealthGate(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ConditionNode(name, config)
  {
    // Nav2 把 rclcpp::Node 放在黑板的 "node" 上
    if (!config.blackboard->get("node", node_)) {
      RCLCPP_ERROR(rclcpp::get_logger("manda_health_gate"),
        "黑板上没有 'node'，健康门无法订阅话题");
      return;
    }

    std::string topic = "/perception_health";
    getInput("topic", topic);

    int stale_ms = 3000;
    getInput("health_stale_ms", stale_ms);
    stale_ns_ = static_cast<int64_t>(stale_ms) * 1000000LL;

    getInput("fail_open", fail_open_);

    std::string require;
    getInput("require", require);
    // ';' 分隔，忽略空项
    size_t pos = 0;
    while (pos <= require.size() && !require.empty()) {
      const size_t sep = require.find(';', pos);
      std::string item = require.substr(
        pos, (sep == std::string::npos) ? std::string::npos : sep - pos);
      // 去首尾空格
      const auto b = item.find_first_not_of(" \t");
      const auto e = item.find_last_not_of(" \t");
      if (b != std::string::npos) {
        required_.push_back(item.substr(b, e - b + 1));
      }
      if (sep == std::string::npos) {
        break;
      }
      pos = sep + 1;
    }

    sub_ = node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      topic, rclcpp::QoS(10).reliable(),
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m) {
        onHealth(m);
      });

    RCLCPP_INFO(node_->get_logger(),
      "[MandaHealthGate:%s] topic=%s stale=%dms fail_open=%d 必检项=%zu",
      name.c_str(), topic.c_str(), stale_ms, fail_open_ ? 1 : 0,
      required_.size());
    for (const auto & r : required_) {
      RCLCPP_INFO(node_->get_logger(), "  必检: %s", r.c_str());
    }
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("topic", std::string("/perception_health"),
        "健康汇总话题"),
      BT::InputPort<int>("health_stale_ms", 3000,
        "健康汇总多久没更新就算无法确认（毫秒）"),
      BT::InputPort<bool>("fail_open", false,
        "拿不到健康信息时是否放行（默认 false = 失败关闭，安全）"),
      BT::InputPort<std::string>("require", std::string(),
        "必须健康的状态名，';' 分隔；留空则只要求汇总新鲜"),
    };
  }

  BT::NodeStatus tick() override
  {
    // ---- ① 健康汇总本身是否新鲜 ----
    int64_t last_ns = 0;
    {
      std::lock_guard<std::mutex> lk(mu_);
      last_ns = last_arrive_ns_;
    }
    const int64_t now_ns = node_ ?
      node_->get_clock()->now().nanoseconds() : 0;

    if (last_ns == 0) {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
        "[MandaHealthGate] 尚未收到任何健康汇总：无法确认传感器/定位状态，"
        "禁止自动旋转与自动重规划%s",
        fail_open_ ? "（fail_open=true，本次放行）" : "（失败关闭）");
      return fail_open_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
    if (now_ns - last_ns > stale_ns_) {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
        "[MandaHealthGate] 健康汇总已停更 %.0f ms（阈值 %lld ms）："
        "无法确认传感器/定位状态，禁止自动旋转%s",
        (now_ns - last_ns) / 1e6,
        static_cast<long long>(stale_ns_ / 1000000LL),
        fail_open_ ? "（fail_open=true，本次放行）" : "");
      return fail_open_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }

    // ---- ② 必检项是否都是 OK / WARN ----
    std::vector<std::pair<std::string, std::string>> bad;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (required_.empty()) {
        // 没指定必检项：只要有任何一条 ERROR 就不放行
        for (const auto & kv : level_) {
          if (kv.second >= 2) {
            bad.emplace_back(kv.first, msg_[kv.first]);
          }
        }
      } else {
        for (const auto & name : required_) {
          const auto it = level_.find(name);
          if (it == level_.end()) {
            // STALE(3) 也算不健康：说明该链路没有真实数据
            bad.emplace_back(name, "健康汇总里没有这一项");
          } else if (it->second >= 2) {
            bad.emplace_back(name, msg_[name]);
          }
        }
      }
    }

    if (!bad.empty()) {
      std::string joined;
      for (const auto & b : bad) {
        if (!joined.empty()) {
          joined += "；";
        }
        joined += b.first + " → " + b.second;
      }
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 3000,
        "[MandaHealthGate] 不健康，禁止自动旋转与自动重规划：%s", joined.c_str());
      return BT::NodeStatus::FAILURE;
    }

    return BT::NodeStatus::SUCCESS;
  }

private:
  void onHealth(const diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m)
  {
    std::lock_guard<std::mutex> lk(mu_);
    for (const auto & st : m->status) {
      int lv = static_cast<int>(st.level);
      level_[st.name] = lv;
      msg_[st.name] = st.message;
    }
    last_arrive_ns_ = node_->get_clock()->now().nanoseconds();
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr sub_;

  std::mutex mu_;
  std::unordered_map<std::string, int> level_;
  std::unordered_map<std::string, std::string> msg_;
  int64_t last_arrive_ns_{0};

  std::vector<std::string> required_;
  int64_t stale_ns_{3000000000LL};
  bool fail_open_{false};
};

}  // namespace manda_bt

// 注册入口统一放在 bt_plugins_register.cpp：一个 .so 里只能有一个
// BT_REGISTER_NODES 展开的 BT_RegisterNodesFromPlugin 符号。
namespace manda_bt
{
void registerMandaHealthGate(BT::BehaviorTreeFactory & factory)
{
  factory.registerNodeType<MandaHealthGate>("MandaHealthGate");
}
}  // namespace manda_bt
