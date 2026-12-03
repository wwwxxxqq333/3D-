// 离线测试：受限近距离分支的候选集合
// ------------------------------------------------------------
// 现场要求：新增的只有两个限定分支，不允许顺带引入
//   · 阿克曼直达（依赖规划器 ⇒ 规划失败会阻断近距段）
//   · 多段横移 / 中途朝向 / 旋转区域搜索
//
// 因此这里断言的是【候选集合的形状】，而不是评分高低：
//   near_branch_only=true 时
//     |Δyaw| <= yaw_skip_deg ⇒ 恰好一个 B（单段平移，朝向 = 出发朝向）
//     |Δyaw| >  yaw_skip_deg ⇒ 恰好一个 C（**先转到 task_yaw，停稳后再平移**）
//     位置已到、只差朝向   ⇒ 恰好一个 R
//
// 任务层规则（用户明确）：≤1 m 且朝向差 >3° 时先转到目标朝向，
// 停稳后保持新朝向横移/斜移。所以 C 的动作顺序**必须是** [ROTATE, TRANSLATE]，
// 不允许“先移后转”。
#include "manda_multimode_navigation/leg_candidates.hpp"

#include <cmath>
#include <cstdio>
#include <set>
#include <string>
#include <vector>

using namespace manda_multimode;

static int g_failures = 0;

static void check(bool cond, const std::string & what)
{
  std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what.c_str());
  if (!cond) {
    ++g_failures;
  }
}

static PlannerConfig nearCfg()
{
  PlannerConfig cfg;
  cfg.pos_tol = 0.03;
  cfg.yaw_tol_deg = 3.0;
  cfg.yaw_skip_deg = 3.0;
  cfg.allow_crab = true;
  cfg.near_branch_only = true;
  cfg.crab.allow_reverse = false;
  cfg.crab.protocol_dir_deg = 90.0;
  cfg.crab.verified_dir_deg = 90.0;   // 只影响方向锥判定，不涉及底盘
  cfg.crab.allow_unverified = false;
  return cfg;
}

int main()
{
  std::printf("== 1. 近距离 + 朝向基本相同：只有 B（保持出发朝向平移）==\n");
  {
    const PlannerConfig cfg = nearCfg();
    Pose2D s{2.0, 3.0, 0.60};            // 出发朝向 34.4°
    Pose2D g{2.60, 3.15, 0.0};           // 距离 0.608 m
    const double task_yaw = 0.62;        // 与出发朝向差 1.1°

    auto c = generateCandidates(s, g, task_yaw, cfg);
    check(c.size() == 1, "恰好生成 1 个候选");
    check(c.size() == 1 && c[0].name == "B", "候选名必须是 B");

    if (!c.empty()) {
      check(c[0].actions.size() == 1, "只有 1 个动作（纯平移，无需末端旋转）");
      check(c[0].actions.size() == 1 &&
        c[0].actions[0].kind == ActionKind::TRANSLATE, "动作是 TRANSLATE");
      check(std::abs(angleDiff(c[0].actions[0].yaw, s.yaw)) < 1e-9,
        "平移期间保持【出发】朝向");
      check(c[0].uses_crab, "标记为使用蟹形（执行前要核对底盘能力）");
      check(c[0].keeps_yaw_while_moving, "keeps_yaw_while_moving = true");
    }
  }

  std::printf("== 2. 近距离 + 朝向不同：只有 C，且必须是『先转后移』==\n");
  {
    const PlannerConfig cfg = nearCfg();
    Pose2D s{2.0, 3.0, 0.0};
    Pose2D g{2.70, 3.05, 0.0};
    const double task_yaw = 1.5708;      // +90°

    auto c = generateCandidates(s, g, task_yaw, cfg);
    check(c.size() == 1, "恰好生成 1 个候选");
    check(c.size() == 1 && c[0].name == "C", "候选名必须是 C");

    if (!c.empty()) {
      check(c[0].actions.size() == 2, "两个动作：旋转 + 平移");
      // 任务层规则：距离<=1m 且 |Δyaw|>3° ⇒ 先转到目标朝向，停稳后再平移。
      // 因此第一个动作必须是 ROTATE，不允许“先移后转”。
      check(c[0].actions.size() == 2 &&
        c[0].actions[0].kind == ActionKind::ROTATE,
        "第一个动作必须是 ROTATE（先原地转到目标朝向）");
      check(c[0].actions.size() == 2 &&
        c[0].actions[1].kind == ActionKind::TRANSLATE,
        "第二个动作必须是 TRANSLATE（停稳后保持新朝向平移）");
      check(std::abs(angleDiff(c[0].actions[0].yaw, task_yaw)) < 1e-9,
        "旋转目标是本次 task_yaw（不是写死的 180°）");
      check(std::abs(angleDiff(c[0].actions[1].yaw, task_yaw)) < 1e-9,
        "平移期间保持【任务】朝向");
      check(c[0].keeps_task_yaw_while_moving,
        "keeps_task_yaw_while_moving = true");
      check(!c[0].keeps_yaw_while_moving,
        "不得保持出发朝向（否则就是另一种形态）");
      check(c[0].uses_crab, "标记为使用蟹形");
    }
  }

  std::printf("== 3. 不允许出现阿克曼 / 多段横移 / 中途朝向 ==\n");
  {
    const PlannerConfig cfg = nearCfg();
    Pose2D s{0.0, 0.0, 0.0};

    // 多个不同几何形态都必须只得到 B 或 C
    struct Case {double gx, gy, tyaw;};
    const std::vector<Case> cases = {
      {0.80, 0.00, 0.0},        // 正前方
      {0.00, 0.80, 0.0},        // 纯侧向（需要 90° 轮角）
      {0.55, 0.55, 0.0},        // 45° 斜移
      {-0.50, 0.20, 0.0},       // 目标在车后方（Vx<0 需被淘汰）
      {0.60, 0.30, 3.14159},    // 需要掉头
      {0.90, 0.00, 0.50},       // 远一点 + 小角度
    };

    for (const auto & k : cases) {
      Pose2D g{k.gx, k.gy, k.tyaw};
      auto c = generateCandidates(s, g, k.tyaw, cfg);
      check(c.size() == 1,
        "目标(" + std::to_string(k.gx) + "," + std::to_string(k.gy) +
        ") 只生成 1 个候选");
      if (c.empty()) {
        continue;
      }
      const bool is_b_or_c = (c[0].name == "B" || c[0].name == "C");
      check(is_b_or_c, "候选只能是 B 或 C，实际=" + c[0].name);
      for (const auto & a : c[0].actions) {
        check(a.kind != ActionKind::ACKERMANN,
          "不得出现 ACKERMANN 动作（否则规划器失败会阻断近距段）");
      }
      for (const auto & a : c[0].actions) {
        check(a.kind != ActionKind::ROTATE || a.x == 0.0,
          "ROTATE 动作不得带位置（只能是原地转）");
      }
    }
  }

  std::printf("== 4. 位置已到、只差朝向：只生成 R ==\n");
  {
    const PlannerConfig cfg = nearCfg();
    Pose2D s{1.0, 1.0, 0.2};
    Pose2D g{1.01, 1.00, 0.0};
    const double task_yaw = 1.2;

    auto c = generateCandidates(s, g, task_yaw, cfg);
    check(c.size() == 1, "恰好 1 个候选");
    check(c.size() == 1 && c[0].name == "R", "候选名是 R");
    check(c.size() == 1 && c[0].actions.size() == 1 &&
      c[0].actions[0].kind == ActionKind::ROTATE, "单个 ROTATE 动作");
  }

  std::printf("== 5. 已在容差内：NONE，不做任何动作 ==\n");
  {
    const PlannerConfig cfg = nearCfg();
    Pose2D s{1.0, 1.0, 0.5};
    Pose2D g{1.01, 1.01, 0.0};

    auto c = generateCandidates(s, g, 0.5, cfg);
    check(c.size() == 1 && c[0].name == "NONE", "只生成 NONE");
    check(c.empty() || c[0].actions.empty(), "NONE 不含动作");
  }

  std::printf("== 6. 未开启 near_branch_only 时保持原有全部候选 ==\n");
  {
    PlannerConfig cfg = nearCfg();
    cfg.near_branch_only = false;

    Pose2D s{2.0, 3.0, 0.0};
    Pose2D g{2.70, 3.05, 0.0};
    auto c = generateCandidates(s, g, 1.5708, cfg);

    std::set<std::string> names;
    for (const auto & x : c) {
      names.insert(x.name);
    }
    check(names.count("A") == 1, "包含阿克曼直达 A（旧行为保留）");
    check(names.count("C") == 1, "包含 C");
    check(c.size() > 2, "候选数量恢复为完整集合（实际 " +
      std::to_string(c.size()) + "）");
  }

  std::printf("== 7. 受限分支不改变方向锥判定（B/C 仍可被能力淘汰）==\n");
  {
    PlannerConfig cfg = nearCfg();
    cfg.crab.verified_dir_deg = 0.0;     // 未标定 ⇒ 有效轮角 0

    Pose2D s{0.0, 0.0, 0.0};
    Pose2D g{0.0, 0.50, 0.0};            // 纯侧向，需要 90° 轮角

    auto c = generateCandidates(s, g, 0.0, cfg);
    check(c.size() == 1 && c[0].name == "B",
      "候选仍会生成（生成阶段不判能力）");
    // 真正的淘汰在 validateAction / 闸门里，这里只确认生成本身不越权
    check(c.size() == 1 && c[0].uses_crab, "标记为蟹形，交给闸门判定");
  }

  if (g_failures == 0) {
    std::printf("\n全部通过\n");
    return 0;
  }
  std::printf("\n失败 %d 项\n", g_failures);
  return 1;
}
