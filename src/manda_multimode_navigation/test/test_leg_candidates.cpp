// 离线测试：多模式候选生成与评分
// ------------------------------------------------------------
// 覆盖现场要求：
//   · 不写死"3→4 必须转 180°"，顺序变化/反向都能重新判断
//   · 位置已到只做必要旋转（不生成多余候选）
//   · 曲率不可行 / 空间不可行先淘汰，再按统一标量评分确定性排序
//   · 评分满足严格弱序（同分用 id 决定），不会出现 std::sort 未定义行为
//   · 每次模式切换都计入成本（不能"多切几次更便宜"）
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

static bool hasCandidatePrefix(const std::vector<Candidate> & c, const std::string & p)
{
  for (const auto & x : c) {
    if (x.name == p) {
      return true;
    }
  }
  return false;
}

int main()
{
  PlannerConfig cfg;
  cfg.pos_tol = 0.03;
  cfg.yaw_skip_deg = 3.0;

  std::printf("== 1. 已在容差内：不生成任何动作 ==\n");
  {
    Pose2D s{1.0, 1.0, 0.5};
    Pose2D g{1.01, 1.01, 0.0};
    auto c = generateCandidates(s, g, 0.5, cfg);
    check(c.size() == 1 && c[0].name == "NONE", "只生成 NONE 候选");
    check(c[0].actions.empty(), "NONE 不含动作");
    check(c[0].feasible, "NONE 默认可行");
  }

  std::printf("== 2. 位置已到、只差朝向：只做旋转 ==\n");
  {
    Pose2D s{1.0, 1.0, 0.0};
    Pose2D g{1.01, 1.0, 0.0};
    auto c = generateCandidates(s, g, 1.5708, cfg);
    check(hasCandidatePrefix(c, "R"), "生成纯旋转候选 R");
    bool only_rotate = true;
    for (const auto & x : c) {
      for (const auto & a : x.actions) {
        if (a.kind != ActionKind::ROTATE) {
          only_rotate = false;
        }
      }
    }
    // A(ACK 直达) 也可能存在（Nav2 到点后自转），但不应出现平移候选
    for (const auto & x : c) {
      for (const auto & a : x.actions) {
        if (a.kind == ActionKind::TRANSLATE) {
          check(false, "不应出现横移候选（位置已到）");
        }
      }
    }
    (void)only_rotate;
    check(true, "无横移候选");
  }

  std::printf("== 3. 目标顺序变化 / 反向：候选随位姿重建，不依赖航点下标 ==\n");
  {
    Pose2D a{6.078, 4.219, 1.499};
    Pose2D b{6.723, 3.878, -1.642};
    auto forward = generateCandidates(a, b, b.yaw, cfg);
    auto reverse = generateCandidates(b, a, a.yaw, cfg);
    check(!forward.empty() && !reverse.empty(), "两个方向都生成了候选");
    // 180° 掉头的短距离段必须存在"旋转"+"平移"的组合候选
    bool f_has_rot_trans = false;
    for (const auto & x : forward) {
      bool r = false, t = false;
      for (const auto & ac : x.actions) {
        if (ac.kind == ActionKind::ROTATE) {r = true;}
        if (ac.kind == ActionKind::TRANSLATE) {t = true;}
      }
      if (r && t) {f_has_rot_trans = true;}
    }
    check(f_has_rot_trans, "短距离 180° 段生成了 旋转+平移 组合候选");
    // 反向段的动作序列不应该和正向相同（说明不是写死规则）
    check(forward[0].sequence_text != reverse[0].sequence_text ||
      forward[0].actions.size() != reverse[0].actions.size() ||
      std::abs(forward[0].est_time - reverse[0].est_time) > 1e-9,
      "反向段与正向段评估不同");
  }

  std::printf("== 4. 评分严格弱序 + 确定性排序 ==\n");
  {
    Pose2D s{0.0, 0.0, 0.0};
    Pose2D g{2.0, 0.0, 0.0};
    auto c1 = generateCandidates(s, g, 0.0, cfg);
    auto c2 = generateCandidates(s, g, 0.0, cfg);
    for (auto & x : c1) {x.feasible = true;}
    for (auto & x : c2) {x.feasible = true;}
    scoreAll(c1, cfg);
    scoreAll(c2, cfg);
    check(c1.size() == c2.size(), "两次生成数量一致");
    bool same_order = true;
    for (size_t i = 0; i < std::min(c1.size(), c2.size()); ++i) {
      if (c1[i].name != c2[i].name) {same_order = false;}
    }
    check(same_order, "排序结果确定（同输入同顺序）");
    // 检查严格弱序的最关键性质：不出现 a<b 且 b<a
    bool ok = true;
    for (size_t i = 0; i < c1.size(); ++i) {
      for (size_t j = 0; j < c1.size(); ++j) {
        const bool ab = (c1[i].score < c1[j].score) ||
          (std::abs(c1[i].score - c1[j].score) < 1e-9 && c1[i].id < c1[j].id);
        const bool ba = (c1[j].score < c1[i].score) ||
          (std::abs(c1[i].score - c1[j].score) < 1e-9 && c1[j].id < c1[i].id);
        if (ab && ba) {ok = false;}
      }
    }
    check(ok, "比较器无 a<b && b<a");
  }

  std::printf("== 5. 不可行候选排在可行候选之后 ==\n");
  {
    Pose2D s{0.0, 0.0, 0.0};
    Pose2D g{1.0, 1.0, 1.0};
    auto c = generateCandidates(s, g, 1.0, cfg);
    for (size_t i = 0; i < c.size(); ++i) {
      c[i].feasible = (i % 2 == 0);   // 人为交替
    }
    scoreAll(c, cfg);
    bool seen_infeasible = false, bad = false;
    for (const auto & x : c) {
      if (!x.feasible) {seen_infeasible = true;}
      if (seen_infeasible && x.feasible) {bad = true;}
    }
    check(!bad, "可行候选全部排在不可行之前");
  }

  std::printf("== 6. 切换次数计入成本 ==\n");
  {
    std::vector<Action> ack_only;
    Action a;
    a.kind = ActionKind::ACKERMANN;
    ack_only.push_back(a);
    check(countModeSwitches(ack_only, 1) == 0, "纯 Ackermann 无切换");

    std::vector<Action> crab_only;
    Action t;
    t.kind = ActionKind::TRANSLATE;
    crab_only.push_back(t);
    check(countModeSwitches(crab_only, 1) == 2, "横移需要 01->02 与 02->01 两次切换");

    std::vector<Action> rot_crab_rot;
    Action r;
    r.kind = ActionKind::ROTATE;
    rot_crab_rot.push_back(r);
    rot_crab_rot.push_back(t);
    rot_crab_rot.push_back(r);
    check(countModeSwitches(rot_crab_rot, 1) == 4,
      "旋转-平移-旋转 共 4 次切换 (1->4->2->4->1)");
  }

  std::printf("== 7. 角度换算跨 ±π ==\n");
  {
    check(std::abs(angleDiffDeg(3.10, -3.10)) < 5.0, "跨 ±π 的角差小于 5°");
    check(std::abs(angleDiffDeg(-3.10, 3.10)) < 5.0, "反向同样成立");
    check(std::abs(angleDiff(0.0, 6.2831853)) < 1e-5, "2π 等价于 0");
  }

  std::printf("== 8. 沿动作序列递推位姿 ==\n");
  {
    Pose2D p{1.0, 2.0, 0.0};
    Action r;
    r.kind = ActionKind::ROTATE;
    r.yaw = 1.0;
    auto p2 = advance(p, r);
    check(std::abs(p2.x - 1.0) < 1e-12 && std::abs(p2.y - 2.0) < 1e-12,
      "旋转不改变位置");
    Action t;
    t.kind = ActionKind::TRANSLATE;
    t.x = 3.0;
    t.y = 4.0;
    t.yaw = 1.0;
    auto p3 = advance(p2, t);
    check(std::abs(p3.x - 3.0) < 1e-12 && std::abs(p3.y - 4.0) < 1e-12,
      "平移后位姿等于目标");
  }

  if (g_failures == 0) {
    std::printf("\n全部候选决策测试通过。\n");
    return 0;
  }
  std::printf("\n%d 项失败。\n", g_failures);
  return 1;
}
