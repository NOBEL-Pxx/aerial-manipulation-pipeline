# P12.5 成熟强基线选择

门控：只有存在合理完整多体动态空间时才复现独立强基线。

- 触发状态：`NOT_TRIGGERED_NO_FULL_DYNAMIC_WITNESS`。
- P12.4 只有 8 N 点质量竖直通道见证；无完整 Task G-v2 见证。
- P12.2/P12.3 显示现有 C 在 8/10 N、D 在 10 N 下仍突破 15°，不能作为完整任务证据。
- 因此不实现 contact-aware NMPC + INDI、whole-body QP；不把共享 admittance 核心的 `D_hybrid` 冒充先进基线。
- `D_contact_aware_MPC=NOT_REPRODUCED`；`D_hybrid` 仅为混合位置—力基线。
