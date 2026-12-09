# 腕部相机支架 v8

适用于当前 Wuji Hand 2.2 安装关系。

- 左右 STEP 单位为毫米，左右支架镜像。
- 去掉原支架 20 mm 后退台阶，伸出长度相对原件累计缩短 17.11 mm。
- 相机安装端夹角 0°，板厚 5 mm，固定圆盘及安装孔保留。
- `wrist_camera_brackets_v8.usdc` 包含左右支架外观、碰撞网格及相机模型安装变换，网格单位为米，由 `workspace_wuji_hand_2_2.usda` 自动加载。
- `wrist_camera_v8_overrides.json` 记录双腕光学坐标系相对 Link7 的矩阵和当前 640×480 内参，对应 `workspace_pi05_cameras.usda`。
- `design.json` 的仿射矩阵采用 USD 行向量约定，平移单位为毫米，描述相机从原支架到 v8 支架的变化。

当前初始张手姿态已检查无网格相交；这不代表全部关节范围无碰撞。
