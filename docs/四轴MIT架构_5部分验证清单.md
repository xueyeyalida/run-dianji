# 四轴 MIT 架构：5 部分验证清单

## 当前合并结果

```text
arm 分支原有：
  四轴组MIT位置API
  组位置session/故障
  arm hold/move
  arm参数/home NVS
  arm pose
  arm_io占位

prearm 295ca39 合并进来：
  TIMEOUT中央使能检查
  disable确认/重试
  save三态
  setid回滚
  timeout/motorcheck/pmax/reprobe忙状态

合并后新增：
  arm calibrate 增加 PMAX 对软限位检查
  arm status 显示 zero/pmax/timeout
```

## 0. 烧录和基线

```text
烧录本分支固件
重启
status
all status
```

要求：

```text
当前轴数=4（测试四轴时）
急停OFF
无运动任务
```

如果当前仍是2轴：

```text
arm init4
重启
```

`arm init4` 默认轴2/3 ID是占位值：

```text
轴2 0x03/0x05
轴3 0x04/0x06
```

必须按实际电机ID修改。

## 1. 四轴统一配置检查

逐轴确认：

```text
axis 0
motorcheck
timeout
pmax
```

重复轴0..3。

要求：

```text
4轴在线
4轴ranges_ok
4轴CTRL_MODE=1
4轴PMAX >= 软限位所需
4轴TIMEOUT在100..5000ms
```

### 设置TIMEOUT

当前轴失能时：

```text
axis <n>
timeout 400 save
```

4轴分别执行，然后断电重启并再次：

```text
timeout
```

确认 Flash 保存成功；如果显示“未收到AA01”，必须断电后再读确认。

### 设置PMAX

当前轴失能时：

```text
axis <n>
pmax 25 save
```

4轴分别执行，然后断电重启确认。

## 2. 四轴逐轴零位自检

每个轴分别执行：

```text
axis <n>
enable
pm 0
mitpos <当前p_m> 0.5 1 1000
job
```

等测试结束/电流断开后再下一条。

判据：

```text
零位自检通过
没有自加速
失能确认=yes
```

注意：`mitpos` 结束后自动失能；四轴都做完后：

```text
all disable
arm calibrate
```

`arm calibrate` 现在会检查：

```text
4轴在线/量程/失能
4轴写侧零位自检通过
4轴TIMEOUT在范围内
4轴PMAX足够覆盖软限位
当前p_m在软限位内
```

## 3. 四轴组MIT位置保持

先记录当前四轴p_m：

```text
arm status
```

确认：

```text
motion=ON
zero=yes
timeout有效
pmax合理
```

使能四轴：

```text
all enable
all status
```

执行当前姿态保持：

```text
arm hold <p0> <p1> <p2> <p3>
```

要求：

```text
目标离当前p_m <=0.10rad
组状态RUNNING
四轴不跳变
无跟随误差超限
```

结束：

```text
all disable
```

## 4. 四轴小步进

四轴使能、motion准入、零位自检都完成后：

```text
arm move <p0+0.02> <p1+0.02> <p2+0.02> <p3+0.02> 3000
job
```

判据：

```text
四轴方向正确
无组故障
结束到位
速度/位置误差在容差内
```

反向一次，再回到原位置。

注意：

```text
arm move 的4个值是电机空间p_m目标
不是机械臂闭链关节角
```

## 5. 组位置故障/急停/长跑

### 5.1 单轴失能导致组故障

```text
all enable
arm hold <p0> <p1> <p2> <p3>
disable
all status
```

要求：

```text
组状态FAULT
其它轴停止/失能
```

### 5.2 急停

```text
all enable
arm hold <p0> <p1> <p2> <p3>
estop
all status
```

要求：

```text
所有轴目标清零
所有轴失能
组状态ESTOP
```

清除前必须先确认：

```text
fb_err=0
全部在线
```

然后：

```text
estop clear
```

### 5.3 长时间测试

在空载、低kp、小范围条件下：

```text
arm hold
log on
```

观察至少数分钟到十余分钟：

```text
温度
反馈间隔
fb_err
跟随误差
组状态
是否偶发FAIL
```

记录：

```text
p_m
pos
p_des
vel
torque
t_mos
t_rotor
```

### 5.4 断电/重启

```text
断电
上电
reprobe
arm status
```

确认：

```text
TIMEOUT/ID/PMAX还在
motion准入仍为OFF
zero自检仍为未通过（重启不持久化）
home/arm配置是否在NVS
```

## 当前仍未解决

```text
M1/M2闭链IK
四轴真实电机ID/方向/零位
真实软限位/home/重力t_ff
arm_io真实GPIO
抱闸/硬急停/限位回零
```

因此本清单只针对MIT架构和台架验证，不适用于真实机械臂带载运行。
