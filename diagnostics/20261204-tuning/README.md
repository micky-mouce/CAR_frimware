# 2026-12-04 四轮架空标定记录

当前固件参数和使用说明见 ../../official_c30d/README.md。report.json 是最终固化及实机验证汇总；selected.json 是参数表；deadzones.json 保存正反转启动与维持门槛；curves.json/feedforward.json 保存拟合数据；pi-candidates.json 与 low-speed-candidates.json 保存对比结果；persisted-validation.json 保存烧录后的默认参数验证。

samples.jsonl 和 commands.jsonl 是各阶段串口记录及发送命令。run.log、refine.log、low-speed.log、persisted.log 分别对应门槛/曲线及初次 PI、动态细化、低速比较、最终固件验证。程序使用独占串口、有限时长、心跳停车；测试结束等待轮速接近零。

bench_client.py 是公共读写辅助类；calibrate.py、refine.py、low_speed.py 会修改运行时参数并转动轮子；verify_persisted.py 不改参，仅验证编译固化的参数。source/ 保存固化后的控制模块副本。
