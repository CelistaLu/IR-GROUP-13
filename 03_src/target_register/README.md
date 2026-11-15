# 目标登记模块使用说明

这是纯 Python 模块，无第三方依赖，不需要 ROS。核心文件 target_register.py，模拟演示 demo.py，自动测试 test_target_register.py。

## 运行
在 C:\Users\1\Desktop\IR project 打开 PowerShell：

```powershell
python C_Exploration_Mission/03_src/target_register/demo.py
python -m unittest discover -s C_Exploration_Mission/03_src/target_register -p test_target_register.py -v
```

演示结果写入 05_validation/results/simulated_target_records.json；重复运行演示会更新该模拟文件。

## 代码怎样工作
1. TargetRegister([3, 7, 12], min_valid_detections=3) 建立所需 ID 集合及空登记表。3 次是演示阈值，不是小组已冻结参数。
2. Confirmation 是一次确认尝试的证据摘要，包含 ID、有效检测次数、变换有效性、坐标系、x/y 和确认时间。
3. register() 依次检查：是否为所需 ID、是否已登记、检测次数是否足够、变换是否有效、是否为 map 坐标、坐标和时间是否有效。
4. 检查失败返回 accepted=False 和具体 reason，不修改登记表。
5. 检查成功创建不可变 TargetRecord，以 ID 为字典键保存。再次登记相同 ID 会拒绝，首次位置和时间保留。
6. missing_ids 是“所需 ID 减去已登记 ID”；complete 仅在没有缺失 ID 时为 True。
7. save_json() 保存参数、记录、缺失 ID 和运行时完成状态，供后续任务控制及日志使用。

## 模拟流程
ID 7 一次检测 → 拒绝；三次检测但变换失败 → 拒绝；条件满足 → 登记；再次看到 ID 7 → 去重；ID 99 → 非任务目标；登记 ID 3 和 ID 12 → 完成。

## 与后续模块的边界
- 本模块不识别图像，不计算地图变换，也不驱动机器人停止。
- 确认控制模块负责统计同一次确认尝试中不同且有效的观测，处理时间窗口、重试和冷却；本模块检查其摘要。反复提交“一次检测”不会自动累计成三次。
- transform_valid 由上游依据时间匹配和 TF 有效性提供，本模块不能自行证明其真实性。
- 当前 map 坐标系名称、整数 ID、二维位置和时间单位秒属于本地接口草案，需在集成前与队友对齐。确认时间应使用整个任务统一的时钟。
- complete 表示运行时登记完成，不代表基于 ground truth 的位置精度评估成功。
- 首次登记后不融合或更新位置；后续如需位置优化，应单独设计更新规则。
- JSON 是结果快照，目前不支持从快照恢复任务。
