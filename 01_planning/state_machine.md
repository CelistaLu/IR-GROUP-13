# 任务状态机草案

以下状态名是实现建议，需与小组接口一致后定稿。

INIT → EXPLORE → VIEWPOINT_SWEEP → EXPLORE
EXPLORE / VIEWPOINT_SWEEP → CONFIRM → RESUME → EXPLORE
任何活动状态 → HALT_RECOVER → 恢复活动状态或 TERMINATED
所需目标全部登记 → COMPLETED
时间预算、frontier 有界复查耗尽、持续停滞或不可恢复故障 → TERMINATED

## 必须保持的行为
- 持续检测；新候选触发有界静止或转动确认。
- CONFIRM 期间不执行目标重估。
- 确认前保存被暂停目标；成功或超时后检查其有效性再恢复。
- 到达视点后，两种策略执行相同的有界相机扫描。
- 登记要求重复有效检测和有效的 map 坐标变换；按 ID 去重。
- 恢复、确认和 frontier 复查都必须有次数或时间边界。
- 保存终止原因；运行时完成与基于 ground truth 的评估成功分别记录。

待确定：事件优先级、取消导航的确认流程、确认期间传感器故障的恢复状态。
