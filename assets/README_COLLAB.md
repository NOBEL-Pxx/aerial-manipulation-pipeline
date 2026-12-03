# 资产交付边界

普通 Git 仓库仅携带小型安装覆盖层与文档，不携带大体积或外部来源的完整机器人、校园、纹理与训练权重。

本轮入口必需：

- `assets/mounted_arl_so101_down_yaw_m90_candidate.usda`：已验收 90° 安装的覆盖层；其 reference 仍是原机绝对路径。
- 原 `mounted_arl_so101_down.usd` 及其引用依赖：整机 12 刚体、6 关节、1.872 kg；必须从原项目资产包获取，不能只复制覆盖层。
- `so101_new_calib_flat.usda`：主臂关节资产。
- `SO-ARM100/Simulation/SO101/assets/Handle_SO101.stl`：主臂手柄。
- `campus/lzu_yuzhong_v3.usd`：校园模型及其引用；原交付来源与署名见校园交付文档。

复制到合作者机器后，请核对 USD 层与 reference 是否能完整展开、纹理/显示色、碰撞代理、关节名称和限位，以及安装方向。不要把引用丢失的空场景或空几何当作成功加载。

本仓库没有宣称这些外部资产可任意再分发。团队后续可按来源许可，另行配置受控资产包或 Git LFS；不通过普通 Git 静默上传数 GB 资产。
