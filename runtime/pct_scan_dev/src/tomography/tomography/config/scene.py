from typing import Optional


class ScenePCD():
    file_name: Optional[str] = None


class SceneMap():
    resolution = 0.10
    # ground_h 必须是**实测/标定**的地面高度，不是点云最低点。
    # 它由场景配置显式给出，故意不提供"取 min(z)"的回退。
    ground_h = 0.0
    slice_dh = 0.5
    # 有效地面高度带（相对 ground_h）：只有落在 [ground_h-drop, ground_h+rise]
    # 内的表面才可能被当成可通行地面。rise 不得超过已验证的越障能力；
    # 未实测前只允许测量噪声（5 cm），否则 10 cm 箱顶会被当成地面。
    # 超出上界的"最低可见点"（Airy 仰装时看到的天花板/墙上沿）不算地面。
    ground_rise_max = 0.05
    ground_drop_max = 0.50


class SceneTrav():
    kernel_size = 7
    interval_min = 0.50
    interval_free = 0.65
    slope_max = 0.36
    step_max = 0.20
    standable_ratio = 0.20
    cost_barrier = 50.0

    safe_margin = 0.4
    inflation = 0.2


class Scene():
    pcd: ScenePCD = ScenePCD()
    map: SceneMap = SceneMap()
    trav: SceneTrav = SceneTrav()
