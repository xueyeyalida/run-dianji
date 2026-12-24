# 2026-12-24 单电机测试数据

这些是 2026-12-24 的原始遥测记录，主要用于位置/MIT 调参、多圈和急停测试留档。CSV 表头为：

```text
t_us,pos,vel,torque,t_mos,t_rotor,fb_err,online,enabled,p_des,v_des,kp,kd,t_ff
```

## 记录说明

| 文件 | 内容 |
|---|---|
| `telemetry_20261224_103023_kp15kd1.csv` | 高增益 Kp=15/Kd=1 测试记录，出现异常，不建议复用该组参数 |
| `telemetry_20261224_163717.csv` | 空闲/基准反馈记录 |
| `telemetry_20261224_164019_kp5kd05.csv` | Kp=5/Kd=0.5 位置测试 |
| `telemetry_20261224_164320_kp5kd05_p02.csv` | Kp=5/Kd=0.5，位置目标 0.2 rad |
| `telemetry_20261224_164633_kp8kd05_p02.csv` | Kp=8/Kd=0.5，位置目标 0.2 rad，出现振荡 |
| `telemetry_20261224_171445_turns2.csv` | `turns 2` 多圈测试成功记录，2.00 圈、64.59 s，测试期间 Kp=0/Kd=2.0 |
| `telemetry_20261224_221003_estop_test.csv` | 第一次脚本测试在预检查阶段中止，只有表头 |
| `telemetry_20261224_221012_estop_test.csv` | `turns 3 0.3` 测试记录，记录了 estop 之前的数据 |
| `telemetry_20261224_221012_full.csv` | 同一轮测试的完整数据，包含 estop 之后的数据；约 2 圈时急停中止 |
| `telemetry_20261224_221707.csv` | 监视器自动 `log on` 后的记录，当时电机反馈 online=0，数据为零，不是运动测试 |
| `estop_test_20261224_221012.log` | estop 测试串口原始日志，包含 `job`/`status` 输出 |
| `estop_test_20261224_221003.log` | 第一次预检查中止的原始日志 |

## 关键结果

- 上午 `turns 2`：目标 Kp=0/Kd=2.0、速度 0.3 rad/s，完成 2.00 圈，64.59 s。
- 晚上 `turns 3 0.3`：约 2.00 圈、64.49 s 时执行 `estop`，运动任务被中止，急停锁存 ON，电机失能。
- 下午 Kp=8/Kd=0.5 的位置测试出现振荡；该组参数没有用于多圈测试。
- `telemetry_20261224_221707.csv` 的 `online=0` 表示当时电机反馈未上线，需要检查 24V/CAN。

## 复现

CSV 可以按监视器的历史回放方式打开；原始串口日志使用 UTF-8 文本查看。测试参数、固件和命令请结合根目录 `README.md` 与 `test_data/20261224/` 下的日志阅读。
