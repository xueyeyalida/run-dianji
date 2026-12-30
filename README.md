# T-0008 达妙 MIT 最小电机驱动（ESP32-C5）

当前阶段目标：**让一台达妙电机转起来**。
已用 **ESP-IDF v6.1.1 + esp32c5** 编译通过；单电机已完成台架转动/多圈测试，装车后的负载调参尚未开始。
**多轴数据结构与调度框架已加入，默认 1 个轴；可用 NVS 配置扩展到最多 8 轴，多电机实体联调未做。**
多总线、L12 等仍未包含。

## 机械臂之前版本：参考 C++ 开源的补充（2026-12-28）

本分支从机械臂之前版本 `a236ef5` 分出，只补通用的电机安全配置，不引入
`arm.c / arm_io.c / 四轴机械臂层`。

参考：

- i2rt：驱动器的 CAN 失联 `TIMEOUT`（默认 400ms，0 表示保护关闭）。
- motorbridge：寄存器写入后回读、保存。
- i2rt / USB2CAN：电机型号/量程/模式的一致性检查思路。
- dm-arm-control：后续机械臂版本再处理单步/斜坡和关节层；本分支不做臂运动学。

新增：

```text
timeout [ms] [save]     查看/修改当前轴驱动器失联保护 TIMEOUT
motorcheck [axis]       读取 Gr/PMAX/VMAX/TMAX/CTRL_MODE/TIMEOUT
```

安全限制：

```text
所有使能路径（enable/all enable/自动测试）统一要求 TIMEOUT 在 100..5000ms
TIMEOUT=0（失联保护关闭）时所有使能入口拒绝
timeout 只允许 0 或 100..5000ms，写入后回读确认，save 后仍需断电验证
timeout/motorcheck/pmax/reprobe 在异步运动任务运行时拒绝

三项硬件检查改进（本分支已加入）：

```text
7 disable/estop：发送失能帧后由控制周期按20ms补发，直到反馈fb_err==0；
  失能未确认时拒绝 enable；estop clear仍要求全部轴在线且fb_err==0
8 save：dm_link_reg_save_result() 区分 FAILED / SENT_UNVERIFIED / ACKED；
  timeout save会明确打印是否收到AA01；未收到仍需断电重启验证
9 setid：ESC/MST写入或保存失败时尝试回滚旧ID，并重建缓存；
  NVS保存失败时也尝试把电机端ID恢复旧值；回滚失败时明确要求断电/单轴修复
```

```

没有照搬：1000Hz、Linux/C++/USB2CAN、5DOF串联臂、MuJoCo重力补偿、夹爪力控。

本分支保持：

```text
ESP32-C5
200Hz
单路CAN
多轴MIT速度/安全位置
```

注意：`mitpos` 是受控单轴实验入口；`cmd_pos` 是速度伺服位置保持，
不是通用关节位置控制器。

## 谁写的 + 整合记录

- **Claude**：ESP-IDF 工程结构、达妙协议编解码（`dm_motor.*`）、单电机链路与状态机（`dm_link.*`）、串口命令（`console_cmds.*`）。
- **GPT**：新版 `esp_twai` 收发层（`twai_bus.*`）：RX 中断回调 + FreeRTOS 队列、TX 槽位生命周期管理、总线恢复；以及一份单文件简化版（见 `docs/ai_sources/gpt_compact_project.md`，未作为主工程）。
- **整合时做的事**：
  1. 两个模型初版都用 legacy `driver/twai.h`；ESP-IDF 6.1.1 在 ESP32-C5 上**不编入 legacy TWAI 库**（C5 支持 TWAI FD），链接会缺 `twai_*_v2` 符号。因此把 Claude 的 `twai_bus` 层替换为 GPT 用新 `esp_twai`/`esp_twai_onchip` API 写的版本。
  2. 删掉 GPT 层里重复定义的 `twai_message_t`（`esp_twai.h` 已通过 `hal/twai_types.h` 提供该类型，否则编译冲突）。
  3. `main/CMakeLists.txt` 改为依赖 `esp_driver_twai`，不再依赖 legacy 的 `driver` 组件。
  4. 编译通过：`dm_mit_min.bin` 为 271,776 字节，1MB app 分区剩余 74%；合并镜像 337,312 字节。
- 原始模型输出保存在 `docs/ai_sources/`（`claude_initial_project.md`、`gpt_compact_project.md`、`gpt_twai_new_api_layer.md` 等），便于对照。

## 复核与修复（2026-12-22）

GPT 和 Claude 分别复核了初版，以下是主工程已采用的修复（Claude 修复版，已重新编译）：

- 寄存器读响应校验目标 CANID、`0x33`、RID、来源 MST_ID；读失败或 PMAX/VMAX/TMAX 非有限/非正数时**拒绝使能**，不再静默用默认值；CTRL_MODE=1 写后读回确认。
- `setid` 写 ESC_ID 后用新 ID 继续写 MST_ID/保存并同步缓存；要求电机当前失能且在线；解决只写成功一半的问题。
- 默认失能；`enable` 前清零目标并校验量程/模式；发送使能帧后等待反馈 `fb_err==1` 确认（最多 500ms，未确认保持失能）；失能时控制任务强制发零增益帧；500ms 反馈超时在控制任务里独立检查，超时/故障清目标并需重新手动使能。
- TWAI bus-off 恢复限流/检查返回值、TX 槽位归还、发送失败限频日志、经典 CAN 8 字节长度限制。
- CLI 对 `spin/pos` 输入做 `strtof` 完整性/NaN/Inf 校验；`pos` 按 PMAX 限幅并提示无独立限速；资源创建/初始化失败有检查。
- 复核与修复原文：`docs/ai_sources/review_gpt_2026-12-22.md`、`review_claude_2026-12-22.md`、`fix_claude_2026-12-22.md`、`fix_gpt_2026-12-22.md`。

Claude 在本轮修复后又做了一次复核（2026-12-22）：发现寄存器**写/存**操作（`0x55`/`0xAA`）期间，电机可能返回的确认帧没有被 `s_reg_waiting` 窗口拦下，可能被当成普通 MIT 反馈解析（甚至误触发故障/停机）。已在 `dm_link.c` 里给写/存也加了 50ms 的等待窗口，把这类回包吸收掉；函数返回语义仍保持“CAN 发送成功”，不对未实测的写确认协议做强假设。复核原文见 `docs/ai_sources/recheck_claude_2026-12-22.md`。

GPT 另给了自己的一版 dm_link/console 修复（对照用，已单独编译通过），没有并入本主工程；详见对照包。

## 文件

```
CMakeLists.txt
sdkconfig                已包含 target=esp32c5、4MB Flash 等配置
sdkconfig.defaults       可重新生成配置
main/
  main.c                 板级引脚/默认 ID/200Hz 主入口
  dm_motor.c/.h          达妙 MIT 帧与反馈的纯编解码
  dm_link.c/.h           多轴链路（当前1轴）：量程探测、200Hz 遍历发送、反馈/ID 分发
  trajectory.c/.h        单轴示教/回放（RAM + traj 分区，相对轨迹）
  config_store.c/.h      每轴 ID、kp/kd 和 axis_count 的 NVS 持久化
  partitions.csv         自定义分区表：factory 后增加 256KB traj
  twai_bus.c/.h          GPT 的新 API TWAI 收发层（CAN1）
  console_cmds.c/.h      USB Serial/JTAG 命令
prebuilt/
  dm_mit_min_merged.bin  可直接从 0x0 烧录的合并镜像
  dm_mit_min.bin / bootloader.bin / partition-table.bin
docs/ai_sources/         两个模型的原始输出
README.md
```

## 硬件假设（按 ProDoc_Board1）

- 主控：ESP32-C5-WROOM-1（模组具体 Flash/PSRAM 版本未知；本工程按 **4MB Flash、无 PSRAM** 配置）。
- **只用 CAN1**：TWAI **TX = GPIO9，RX = GPIO10**，**1Mbps**，CAN 2.0 标准帧。
- 收发器：板上 **U7 = SN65HVD230DR**（3.3V，非隔离），CAN 接口 **CN4**（GH1.25 2pin）。
- 板上已焊接 **R26 120Ω** 终端。**电机端还需要一个 120Ω 终端**（总线两端各一个；如果电机/驱动器自带终端，以实际测量为准，不要重复并太多）。
- 控制台：USB-C（GPIO13/14，原生 USB Serial/JTAG），不是 UART0。
- 供电：控制板可用 USB-C；电机由 24V 电源单独供电。CAN 收发器非隔离，**控制板 GND 与电机/驱动器 GND 必须共地**。
- **CAN2 未使用**：当前板子上 CAN2_RX=GPIO8，CAN2_TX 画在 GPIO28/BOOT0 网络上；后续要用双总线前需要先处理该启动脚问题。

## 编译

使用桌面快捷方式 **IDF_v6.1.1_Powershell** 打开 IDF 环境，然后：

```powershell
cd C:\Users\z'z'z\Documents\deepseek-harness\default-workspace\t0008_mit_min
idf.py build
```

工程自带 `sdkconfig`（target 已是 esp32c5）。如果删掉了 `sdkconfig` 或换了环境，先执行：

```powershell
idf.py set-target esp32c5
idf.py build
```

## 烧录

### 方式 A：直接烧预编译镜像（最快）

在 IDF 环境里：

```powershell
python -m esptool --chip esp32c5 -b 460800 --before default-reset --after hard-reset write-flash --flash-mode dio --flash-size 4MB --flash-freq 80m 0x0 prebuilt\dm_mit_min_merged.bin
```

注意：这一版新增了自定义分区 `traj`（位于 `partitions.csv`），必须烧完整的 merged 镜像或 `idf.py flash`，**只烧 0x10000 的 app 不会更新分区表**，`teach save/load/erase` 会提示找不到 `traj` 分区。

方式 A 烧完后，可以用任意串口终端（115200 8N1）看输出；如果走 IDF 环境，也可以先 `idf.py build`，再用 `idf.py -p COMx monitor`。串口提示符为 `dm>`。如果找不到串口或进不了下载模式：
按住 **BOOT0（SW9）**，点按 **EN（SW5）**，释放 BOOT0，再试。  
板子上 SW5 = EN，SW9 = BOOT0，SW1 = BOOT-JTAG。

### 方式 B：编译后烧录

```powershell
idf.py build
idf.py -p COMx flash monitor
```

## 电机 ID 与模式

- 固件默认：**ESC_ID = 0x01，MST_ID = 0x00**（见 `main/main.c`）。
- 用串口 `setid <esc> <mst>` 改 ID 成功后，会同时写入电机并保存到 NVS（保留该轴已有 kp/kd）；下次上电会优先使用 NVS 中按轴保存的 ID，不需要重新编译 `main.c`。若电机保存成功但 NVS 保存失败，命令会打印警告，下次上电该轴会回到旧 NVS 配置或默认 ID。
- 没有保存过配置时继续使用 `main.c` 的默认值。当前优先读 `cfg0`..`cfg7`，旧版的 `axis0`..`axis7` ID key 会自动迁移；轴数量由 `axis_count` 保存，默认 1 轴，最多 8 轴。
- NVS 初始化：分区无空闲页时会擦除重建；若遇到 `ESP_ERR_NVS_NEW_VERSION_FOUND`（NVS 版本不兼容），固件**不会自动整片擦除**，而是按默认 1 轴启动并在日志报错，避免丢失轴 ID/kp/kd；确认要清空时手动执行 `idf.py erase-flash` 后重新烧录。
- 运行期新增/修改轴配置：

```text
axis add <esc_id> <mst_id>   # 追加一个轴（写入 NVS），保存后重启生效
axis count                  # 查看 NVS 保存的轴数量和当前运行轴数量
axis count <n>              # 修改 NVS 轴数量，保存后重启生效
axis cfg [n]                # 查看指定轴保存的 ID/kp/kd
axis kp [n] <v>
axis kd [n] <v>              # 修改指定轴（缺省当前轴）默认 kp/kd，play 不带参数时使用
```

- `axis add`/`axis count` 只写 NVS，运行期轴数量要重启后才变化；修改配置前要求所有轴失能。存在“NVS 已保存但尚未重启生效”的状态时，`axis` / `axis count` 会同时显示 NVS 轴数量和当前运行轴数量，再次 `axis add` 会按 NVS 轴数量继续追加。
- 增加第二轴时 ESC_ID/MST_ID 必须和已有轴都不同（MST_ID=0 不能重复）；改完后重启，再用 `axis 1` 选择。电机本身的 ID 仍用 `setid` 或达妙工具写入。
- 如果上电时因 NVS 中 ESC/MST 交叉冲突导致 `dm_link_init_axes` 失败，控制台仍会启动（运行轴数量=0），可先用 `axis count 1` 降到 1 轴，再用 `axis add <esc> <mst>` 重新写入冲突轴配置后重启（或修正 NVS）；冲突检查保持严格，不会自动放宽。
- 上电流程：初始化 CAN1 → 读 PMAX/VMAX/TMAX（读失败或读数非法会标记 `ranges_ok=false`，之后拒绝 `enable`）→ 发失能 → 写 `CTRL_MODE=1`（MIT）→ **保持失能**，等待你手动 `enable`。
- `S3519/S2325` 是电机 + DM3520 驱动器；`J4340P/J6248P` 为集成驱动。J 系列手册明确列出 `FF..FC/FF..FD/FF..FE/FF..FB` 特殊帧；S 系列网页手册没有展开这一节，按同协议族实现，**首次上电需确认 S 系列是否接受这些使能/存零/清错帧**。

## 多轴框架（默认 1 轴，可配置到 8 轴）

- `main.c` 里保留 8 个轴槽，默认只启用轴 0；轴数量和每轴配置保存在 NVS。
- `dm_link` 支持最多 `DM_LINK_MAX_AXES=8` 个轴；每个轴有独立 ESC_ID/MST_ID、状态、目标、反馈和发送失败计数。
- `ctrl_task` 每个周期遍历所有轴发送 MIT 帧；`rx_task` 按 MST_ID 把反馈分发到对应轴；一个轴离线不会阻断其它轴的周期发送。
- 命令行原来的命令都作用于**当前轴**：
  ```text
  axis          查看轴数量和每轴在线/使能状态
  axis 0        选择轴0；之后 enable/mit/pos/sine/turns 等命令都作用于它
  status        打印当前轴状态
  ```
- 新增轴（保存后重启）：`axis add <esc_id> <mst_id>`；修改数量：`axis count <n>`；每轴 kp/kd：`axis kp [n] <v>` / `axis kd [n] <v>`（省略 n 为当前轴）。配置命令修改 NVS 前要求所有轴失能。
- 当前 `axis` 选择只影响命令接口；控制任务始终遍历全部轴。遥测（TEL2 行）现在按每个已配置轴各输出一行。
- 端到端多轴记录和同步回放还没写；当前示教/回放仍只针对当前轴和一条轨迹。**多电机同时运行的时序、总线负载和整机安全尚未实机验证。**

## 首次台架测试

1. 电机24V电源接好、CAN1 的 H/L 接到电机驱动器 CAN H/L、两端各 120Ω、控制板与电机电源共地。
2. USB-C 接控制板，烧录后打开 monitor。
3. 输入命令：

```text
dm> help
dm> status
dm> safespin
```

或者手动：

```text
dm> enable
dm> spin 0.3
dm> stop
dm> disable
```

- `safespin`：异步安全低速转动测试。命令立即返回，实际在独立运动任务里执行；只有在 `online=yes` 且 `ranges_ok=yes` 时才执行；如果调用时电机已处于使能状态，会先自动失能再重新使能；随后以 **0.2 rad/s、kd=2.0** 恒速运行 **3 秒**，然后自动清零目标并失能。期间电机离线、反馈超时/故障码、控制帧连续发送失败都会立即中止。（kd 从 0.5 提高到 2.0，是为了让低速测试能克服静摩擦；理论力矩仍远低于 S2325 额定扭矩。）
- `AUTO_SPIN_TEST`：定义在 `main/main.c`，默认 `0`（上电仍保持失能）。改成 `1` 重新编译后，上电初始化完成且满足 `online && ranges_ok` 时，会自动执行一次与 `safespin` 相同的 0.2 rad/s / 3 秒安全测试，然后回到待机。
- `spin <rad/s>` 使用 MIT 恒速：`kp=0, kd=0.5, v_des=<值>`；**限幅 0.5 rad/s**。
- `stop` 把速度目标归零并用 `kd=0.5` 阻尼保持，不发送失能帧。
- `disable` 发送失能帧并清零目标；再次 `enable` 前目标保持为 0。
- `status` 显示 ESC_ID/MST_ID、在线状态、反馈 ERR、位置/速度/力矩/温度，以及读到的 PMAX/VMAX/TMAX；新增 `TWAI RX队列丢帧累计`，正常应为 0，持续增长说明总线/队列压力异常。
- 还有 `pos <rad>`（kp=5.0）、`zero`（当前角度存零，危险）、`clearerr`、`setid <esc> <mst>`（写 ID 并保存；前提是当前 ID 已能和固件对上）。
- `setid` 成功后会把当前轴 ID 保存到 NVS；重启后自动恢复，不需要重新编译 `main.c`。

## 在线调参与正弦测试

先 `enable`，确认 `status` 里 `已使能(反馈确认)=yes`，再下发目标：

```text
dm> mit 0.2 0 5 0.5 0
dm> gain 8 0.8 0
dm> sine 0.1 0.5 3 5 0.5 0
dm> estop
```

- `mit <p> <v> <kp> <kd> <t_ff>`：直接下发一组 MIT 目标，用于在线调增益和前馈。`p` 受 PMAX 限制，`v` 截断到 0.5 rad/s，`kp` 范围 0..500，`kd` 范围 0..5，`|t_ff|` 不超过 TMAX。
- `gain <kp> <kd> [t_ff]`：保留当前 `p_des/v_des`，只改增益/前馈。
- `sine <amp_rad> <freq_hz> <duration_s> [kp] [kd] [t_ff]`：异步安全位置正弦测试。以当前位置为中心，自动使能；限制幅值 ≤0.5 rad、频率 0.05~2Hz、峰值速度 ≤0.5 rad/s、时长 0.5~10s，且不超出 PMAX；结束时自动清零并失能，离线/故障/连续发送失败会提前中止。
- `turns <n> [speed]`：异步安全多圈速度测试，`kp=0`、`kd=2.0`，默认速度 0.3 rad/s，允许 0.1~5 圈、0.05~0.5 rad/s；自动累计反馈位置（处理 PMAX 回绕），达到目标或超时/离线/故障后清零并失能。
- `job`：查看运动任务是否在运行及最近一次结果。
- `estop`：全轴急停锁存；立即把全部轴清零并使能标志清零，同时发送失能帧。之后所有 `enable` 都会被拒绝，必须输入 `estop clear` 才能解除。
- `estop clear`：仅当所有轴都已失能且没有运动任务运行时清除急停锁存。
- `sine` / `turns` / `safespin` 已改为异步执行：命令立即返回，实际测试在独立 FreeRTOS 任务中运行；运行期间仍可输入 `estop`、`status`、`job`。测试结束时结果会打印，也可用 `job` 查看。

## 多轴同时转动台架测试

`turnsall <n> [speed] [speed...]` 是异步测试，至少需要两轴。只有一个 speed
时所有轴同速同向；给出多个 speed 时数量必须等于轴数，每个轴用各自的带符号
速度，例如 `turnsall 1 0.4 -0.4` 表示轴0正转、轴1反转。圈数为 0.1~5，速度为
0.05 rad/s 到当前 spin 限幅，缺省为 0.3 rad/s。超时为预计时间的三倍加
5 秒，上限 180 秒。使用 MIT `kp=0`、`kd=2.0`，所有轴达到圈数后统一
清零、失能。每个轴达到目标圈数后会立即撤销自己的速度，慢轴继续运行；各轴实际起停时差仍需要实机测量。

## 多电机 MIT 总控

`all` 提供总控入口：

```text
all status                 查看组状态、mask 和所有轴使能/在线/故障摘要
all enable                 全部轴统一使能；任一轴失败会尝试全部失能
all disable                全部轴失能（turnsall 运行中会先请求取消）
all stop                   全部轴速度目标归零，kp=0、kd=0.5，保持使能
mitall <v> [kd] [tff]      给全部轴提交同速 MIT 速度目标；需先 all enable
mitgroup <v0> ... <vN-1> [kd] [tff]  逐轴提交 MIT 速度目标；需先 all enable
```

总控组目标 API 为 `dm_link_set_group_target()`，使用 `dm_link_group_target_t`
的 `mask` 和逐轴 `p/v/kp/kd/t_ff`；后续多轴轨迹/组合运动应通过这个入口提交，
而不是逐轴单独改目标。驱动器的 MIT 位置环（kp>0）仍保持封禁，所以组目标的
`kp` 必须为 0。

### 安全位置保持

`pos <rad> [kp_outer] [kd]` 已改为**速度伺服位置保持**，不是 MIT kp>0 位置环：

- 需要当前轴已使能；
- 固件在 200Hz 控制循环中计算
  `v_des = kp_outer × wrapped(target - pos)`；
- `v_des` 受 spin 限幅；
- MIT 帧固定 `p_des=0, kp=0`，只使用速度目标和 `kd`；
- 0.002rad 位置死区；
- `stop` / `disable` / `estop` / 任何静态 MIT 目标会清除位置保持；
- `pos` 的 `kp_outer` 范围 0.1~20，`kd` 范围 0.001~5。

这样位置目标是安全的，但驱动器 MIT 位置环仍不开放；`sine` 和 `mit(kp>0)` 继续拒绝。

### p_m 诊断

`pm [axis]` 只读寄存器 `0x50` 的驱动器内部位置 `p_m`，并打印：

```text
p_m
反馈 pos
p_m - pos
p_m mod 2pi
pos mod 2pi
online / enabled / fb_err
```

诊断步骤（只在失能、空载、固定状态下做）：

```text
1. pm            记录当前位置 p_m 和 pos
2. 用 turns 低速转一整圈，结束后 disable
3. pm            再看 p_m 是否累计了约 2π，而 pos 是否回绕
4. 让轴跨过 ±PMAX，再 pm 对比
```

若 `p_m` 累计多圈、而反馈 `pos` 只显示回绕值，就说明驱动器内部位置坐标与
固件看到的反馈分支不同；在这种情况下不要开放 MIT 位置环 `kp>0`。

`pmax [value] [save]` 可以在**失能**状态下写 PMAX 并读回，用于坐标诊断/配置：

```text
pmax 25                 只改 RAM，不写 Flash
pmax 25 save            改完并发送驱动器“存储参数”(0xAA)，重启保持
pmax                    查看当前缓存值
```

实机诊断确认：PMAX=12.5 时 p_m 与反馈可相差 25rad；临时改到 25/50 后两者回到同一
坐标。写入/回滚要求：失能、fb_err=0、反馈新鲜、旧值与缓存一致；写后读回有效才更新
缓存，旧反馈作废，并在 300ms 内收到新量程下的新反馈后才重新允许使能；失败会尝试
恢复旧值。`save` 会发送手册的保存参数帧并等待 `0xAA 0x01` 应答用于日志；实测部分 DM3520
固件保存成功但不返回该应答，因此不能把“没收到 AA01”直接当成保存失败。成功帧发送
后仍建议用断电重启验证持久化。

如果电机比主控晚上电（例如先给主控上电、再开 24V），开机探测可能读不到量程。
初始化现在会对未读回量程的轴等待后重试 4 次（每次 500ms）；仍失败时先确认电机
在线，再执行：

```text
reprobe
```

它会重新读取当前轴的 PMAX/VMAX/TMAX/CTRL_MODE，等待新反馈并恢复 `ranges_ok`。
实测 `pmax 25 save` 后电机断电重启，PMAX=25 可以保持；但若主控先启动而电机后上电，
需要 `reprobe` 或重启主控重新探测。

### 受控 MIT 位置实验

`mitpos <target_pm> [kp] [kd] [duration_ms]` 是单独的单轴 MIT 位置实验，不是
通用位置模式。现在是异步作业，控制台会立即返回，可用 `job` 查看结果，可随时 `estop`：

```text
要求已 enable、fb_err=1、反馈新鲜
要求 PMAX 映射下 |p_m - pos| < 0.05rad
要求 |target_pm - p_m| <= 0.2rad，且不接近 ±PMAX 边界
要求当前没有活动组目标
kp 0.1~5，kd 0.05~5，时长 200~5000ms
期间 |vel| > spin、相对初始位置位移 > 0.25rad、反馈超时/失能/故障/tx失败立即中止
p_m 每 50ms 读取一次，减少寄存器事务
结束/中止都清零并发送失能，等待 fb_err=0 确认
```

写侧保护门：首次启动或 PMAX 变化后，第一轮只允许 `target≈当前 p_m`、`kp<=0.5`、
`duration<=1000ms`；这一轮零位移自检成功后才允许 ±0.2rad 的步进实验。超速/反馈/
失能/位移/截止时间的最终撤销在 200Hz `ctrl_task` 中执行，motion worker 负责 p_m
读取、结果和失能确认。

`pos` 仍是更安全的默认位置保持；`mitpos` 只用于验证 MIT kp>0 的坐标一致性。

### 四轴机械臂默认层（arm）

新增 `arm` 模块，当前为**4轴、纯MIT、默认占位参数**版本：

```text
默认软限位 ±2.0rad（占位）
默认 kp=5.0，kd=1.0，t_ff=0.0
默认 max_vel=0.2rad/s，max_acc=0.4rad/s²
默认 home=0，但 home_valid=false
默认运动准入关闭
```

命令：

```text
arm init4                    当前2轴时补默认第3/4轴占位ID
arm set <j> <field> <value>  修改 min/max/kp/kd/tff/vmax/amax
arm save                     arm参数/home写入NVS
arm status|cfg
arm calibrate                四轴失能、各轴零位自检后打开运动准入
arm hold p0 p1 p2 p3         当前姿态附近持续保持（绝对p_m）
arm move p0 p1 p2 p3 [ms]    异步 quintic 轨迹，结束时保持
arm pose save|show|move <id> [ms] 保存/查看/执行四轴姿态预设(NVS)
arm sethome                  记录当前四轴p_m为home并保存NVS
arm home [ms]                回home轨迹
```

另有 `arm_io.c` 硬件 I/O 占位层：急停、抱闸、限位引脚默认全部为
`-1`（未配置、功能禁用）。在填入真实 GPIO 并验证电平前，它不提供硬件安全保护。

要求：

```text
必须配置4个轴（axis count/add 或 arm init4，重启生效）
arm 参数/home 从 NVS 加载；运动准入每次上电都默认关闭
arm 命令默认拒绝，直到 arm calibrate 打开运动准入
每个轴先完成 mitpos target=current 的写侧零位自检
arm calibrate 还要求每轴驱动器 TIMEOUT 为 100..5000ms；
先 axis <n>; timeout 400 save 设置（0 表示失联保护关闭）
arm status 显示 M0/M1=主臂闭链双输入，M2=腕部，M3=夹爪
当前4轴目标是电机空间目标，双电机闭链IK尚未实现
arm hold 只允许目标离当前p_m <=0.10rad；远距离用 arm move
arm move 轨迹结束后检查到位（误差<=0.02rad、|vel|<=0.05持续200ms）
t_ff=0 没有重力补偿，默认软限位/参数未标定
arm init4 的轴2/3 ID 只是占位值，必须按实物修改
```

**当前两台电机台架只有2轴配置，arm 命令会拒绝。四轴实际电机未接、未标定、未做硬件抱闸/限位/急停验证前，不要上机开运动。**

多轴组目标可以保存为 NVS 预设：

```text
preset save <id>       保存当前活动组目标的 mask/逐轴 p、v、kp、kd、t_ff
preset load <id>       加载并提交预设（需所有轴已 all enable）
preset show <id>       查看预设内容
preset clear <id>      清除预设
```

监视器 GUI 底部提供“全部使能 / 全部失能 / 全部停止 / 急停”快捷按钮，发送的
仍是同一个串口命令，不绕过固件校验。


1. 空载固定两台电机。用 `axis` 确认运行轴数和 ID，分别用 `status` 确认两轴在线、量程已确认、失能且 `fb_err=0`。用 `job` 确认空闲、急停为 OFF。
2. 输入 `log on`、`turnsall 1 0.4`，用 `job` 查看进度。用 CAN 抓包核对两轴首个非零速度目标在同一控制轮次，并用 `TEL2` 核对速度、增益和实际起停时间。
3. 完成后确认两轴目标全零、两轴均失能，`axis` 仍显示原来的当前轴。
4. 在受控台架上分别试验启动前缺轴、使能阶段未获确认、运行中单轴反馈丢失及 `estop`。用 `job` 核对原因和故障轴，确认健康轴也撤掉目标并失能。断线轴的实际停机取决于驱动器侧保护，需要单独验证。

## 200Hz 反馈记录与曲线

固件支持把反馈按 200Hz 输出到 USB 串口，默认关闭：

```text
dm> log on
dm> log off
```

输出行前缀是 `TEL2,`（表头是 `TELHDR2,`），每个轴一行，字段顺序：

```text
axis,t_us,pos,vel,torque,t_mos,t_rotor,fb_err,online,enabled,p_des,v_des,kp,kd,t_ff
```

旧单轴固件的 `TEL,` 行仍被监视器兼容，会自动补 `axis=0`。

电脑端绘图工具是 `telemetry_plot.py`，依赖 `pyserial` 和 `matplotlib`：

```powershell
pip install -r requirements.txt
python telemetry_plot.py                # 自动识别ESP32串口
python telemetry_plot.py --port COM13   # 也可手动指定
```

桌面快捷方式默认启动无终端的 **GUI 模式**（`telemetry_gui_launch.bat` → `telemetry_plot.py --gui`）：启动时优先自动识别唯一一个 ESP32 USB Serial/JTAG 串口；检测到多个或找不到时，会弹出串口选择窗口（可点“刷新”后再选；无主控时点“预览模式（无主控）”）。可以直接在曲线窗口底部命令框输入固件命令并回车，例如 `log on`、`status`、`turns 2`、`enable`，不需要另开终端。关闭窗口才会退出；命令日志显示在命令框上方。终端模式仍可用：

无主控预览：

```powershell
python telemetry_plot.py --demo --gui
```

预览模式会生成4轴模拟遥测、模拟 `arm status`、模拟任务完成；窗口标题显示“预览模式（模拟数据）”。它不会打开串口、不会驱动真实电机；机械臂窗口也会显示 `[预览/模拟]` 预检 PASS，点动/示教等命令只做模拟。预览会生成模拟 CSV，但不代表真实测试数据。

```powershell
python telemetry_plot.py                # 自动识别
python telemetry_plot.py --port COMx    # 手动指定
```

GUI 模式连接串口成功后会自动发送 `log on`，直接开始 200Hz 记录和实时曲线；仍然可以输入 `log off` 或关闭窗口停止。终端模式默认不开启遥测，需要手动输入 `log on`。只有真正收到 `TEL2`（或兼容旧 `TEL`）数据后才会创建 CSV 文件，测试记录会保留在工程目录；顶部会显示所有已收到数据的轴摘要，左上角 **“显示轴（点击切换）”** 按钮在轴0/轴1/...之间循环，左侧单选按钮切换 位置/速度/力矩/温度/错误码/增益/**四轴重力/受力**/表盘，只放大显示当前选中轴的那一路曲线。关闭窗口会 `log off` 并保存带 `axis` 列的 CSV；之后可离线回放：

`四轴重力/受力` 通道一次性显示轴0~轴3的：

```text
实际受力 torque（反馈力矩，N·m）
重力补偿指令 t_ff（固件下发的MIT前馈，N·m）
```

顶部同时增加四轴受力/补偿摘要。`t_ff` 是当前下发的重力补偿指令，不等于自动计算出的所需重力；没有重力模型或尚未标定时它通常是0。监视器仍支持最多8轴，四轴总览固定显示前4个轴。

```powershell
python telemetry_plot.py --csv telemetry_20261224_171445_turns2.csv
python telemetry_plot.py --history        # 弹窗选择历史 CSV
```

曲线窗口左侧有 **“历史数据”** 按钮，可不关实时监测直接选择 CSV，另开一个线图窗口查看；历史窗口是独立进程，关闭实时窗口不会影响它。桌面另有“达妙历史曲线”快捷方式（Ctrl+Alt+H），直接选择历史 CSV 打开线图。历史数据最多抽稀显示 20000 个点，避免 33MB 大记录卡死，原始 CSV 不变。

历史回放窗口的标题现在会直接带 CSV 文件名；顶部 `kp/kd` 是**最后一帧/当前时刻的目标增益**，测试结束后目标被清零也是正常的。要看整段测试用了什么增益，切到左侧的 **“增益”** 通道，会同时画 `kp` 和 `kd` 曲线。另外，`enable` 为安全起见会清零目标增益，所以实时测试时应先 `enable`，再发 `mit`/`gain`；反过来先设增益再 `enable`，增益会被清零。

### 位置表盘

左侧“选择曲线”里的 **“表盘”** 把位置显示成类钟表圆盘：12 点钟方向为 0°，顺时针为正；红色指针是当前输出轴位置，标题显示相对电机零点的偏离角度和圈数。正负方向按电机反馈的正方向定义；如果现场正转方向与屏幕相反，需要把表盘方向反过来，可再改。历史回放窗口选中“表盘”后，会从 CSV 起点按时间轴播放指针动画，并在标题显示回放时间；切到别的通道再切回“表盘”会重新播放。

实时曲线窗口增加了异常保护：单帧刷新异常不会退出；如果绘图窗口被意外销毁，会保留串口/遥测线程并自动重开，只有手动关闭窗口才真正退出。GUI 模式没有终端窗口；`--gui` 的命令输入和日志都在曲线窗口内。

### 单圈测试脚本

`one_turn_test.py` 用于选择电机后自动跑一圈并保存CSV：

```text
选择串口
选择轴号0..7
输入速度0.05..0.50 rad/s
选择正方向/反方向
```

启动后脚本发送：

```text
axis N
log on
turns 1 +/-speed
```

结束后自动保存：

```text
one_turn_logs/one_turn_axisN_pos|neg_speed_timestamp.csv
one_turn_logs/..._meta.txt
```

CSV 与监视器格式一致，可用监视器的历史回放打开。启动方式：

```powershell
python one_turn_test.py
```

或者双击：

```text
one_turn_test_launch.bat
```

监视器GUI底部现在也有 **“单圈测试”** 按钮。点击后弹出轴号/速度/方向窗口（680×450、可调整大小、字号加大），直接使用当前已经打开的串口执行 `turns 1 +/-speed`，不用关闭监视器，也不会争抢串口。测试数据除了主CSV外还会自动保存到 `one_turn_logs/`。当前固件必须支持带符号的 `turns`；反向需要烧录本版固件。

注意：独立脚本会占用串口，运行时先关闭当前监视器。监视器内置按钮则不需要关闭监视器。

曲线窗口字号/尺寸已整体放大：默认窗口约1500×930，图形字体、顶部状态、左侧按钮、底部日志和快捷按钮都调大；机械臂窗口/各设置弹窗字号也同步放大。

### 等效惯量/运动惯量监视

监视器底部新增 **“惯量设置”** 按钮，可输入每轴等效惯量 `J`（单位 kg·m²），保存在工程目录的 `inertia_config.json`。左侧新增 **“运动惯量”** 通道：

```text
α = d(vel)/dt，200Hz差分后0.05s一阶低通
J·α = 运动惯量力矩
同时画出 feedback torque 进行对比
```

顶部当前值叠加显示：

```text
J (kg·m²)
α (rad/s²)
J·α (N·m)
feedback torque (N·m)
```

注意：这里的 `J` 是用户配置的“等效惯量常数”，不是从遥测里自动辨识的 R1 整臂 J(q)。如果 J 未填写则 J·α=0。当前监视器只显示这些派生量，原始 CSV 格式不变，派生量不会写入原始 CSV。

### 机械臂台架调试窗口

监视器底部 **“机械臂”** 按钮打开独立窗口（约1100×1000，可调整大小）。窗口包含：

```text
状态/小步点动：
  4轴预检（motion、online、ranges、enabled、zero、fb_err、PMAX、TIMEOUT、ID）
  步长0.02/0.05 rad 的单轴±按钮
  保持当前位置、回Home、全部使能/失能

重力采样/基座同步/故障：
  静态重力保持力矩采样 → gravity_samples.json
  M0/M1位置差、速度差、torque与总和
  fb_err解码和故障事件列表，实时曲线同时打竖向事件线

姿态示教/J估计：
  用固件 arm pose 槽0~7保存当前姿态、移动到姿态、顺序回放
  当前轴表观J估计（空载/水平参考）并应用
```

固件 `arm status` 增加了 `ranges`、`fb_err`、`esc/mst` 输出，预检必须烧录本版固件。  
重力采样只保存样本，尚未写入 `t_ff`；姿态回放是离散点序列，不是连续轨迹；J估计是表观近似，不是R1整臂J(q)。

### APP工具窗口

底部 **“工具”** 按钮打开工具窗口：

```text
图表：冻结/继续、十字光标、自动Y轴、导出当前时间范围CSV、保存截图
历史数据：CSV列表/搜索/拖拽CSV加入列表/打开/两个CSV同图对比/删除/重命名/标签备注
命令：最近命令列表、发送、快捷命令、命令下拉补全、最近日志过滤
设置：默认串口、默认输出目录、默认轴（下次启动生效）
报告：从当前实时CSV生成HTML报告
```

主窗口命令行提交会增加到命令历史并在曲线上打紫色事件竖线。  
主窗口“全部使能”和机械臂窗口“全部使能/回Home/回放”增加了确认弹窗。

3D骨架示意：按M0/M1/M2/M3角度画通用三段骨架，明确标注不是R1闭链正解。

当前未接入：字号/主题动态切换。

### 发送目标（串口 / API 中转站 / 本机 DSH）

GUI 左侧“发送到”单选项决定底部输入框把内容发到哪里：

- **串口**：和以前一样，把命令行发给当前 ESP32 固件，用于 `log on`、`status`、`turns 2`、`enable` 等调试命令。
- **API 中转站**：点击“API 设置”填写 API Key、API 地址和模型；保存后可用同一输入框向 AI 提问，回复会在一个名为 **“AI 回复”** 的独立窗口显示，主窗口日志同时显示回复开头和保存路径。支持任意 OpenAI 兼容接口（DeepSeek 官方、OpenRouter、其他中转站或本地模型服务）：API 地址可填完整 `.../chat/completions`，也可只填 `.../v1` 或根地址自动补全；模型名由中转站提供，不再限定 `deepseek-chat`。API Key 保存在本机用户配置目录（`%APPDATA%\DSH-MotorMonitor\ai_config.json`），不写入工程，可随时重新打开“API 设置”修改；最近一次回复另外保存到 `%APPDATA%\DSH-MotorMonitor\last_ai_response.txt`。这个模式只做 AI 对话/代码建议，**不能直接改工程或烧录**。
- **本机 DSH**：把输入内容发进本机当前打开的 DeepSeek Harness 会话，由 DSH 代理读工程、写代码、编译和烧录；**回复只出现在 DeepSeek Harness 对话窗口里，不会自动回传到监测窗口**。发送时会切换到 DSH 窗口并自动粘贴回车；DSH 正在生成回复/当前对话还在运行时，输入框可能不可用，请等当前轮结束再发。发送失败时内容仍在剪贴板，可以手动粘贴。DSH 是桌面窗口自动化，不是 DSH 的公共 API，窗口布局改变后可能需要调整点击位置。

阶跃测试做法：打开绘图程序后，在终端依次输入 `log on`、`status`、`enable`、`mit 0.5 0 5 0.5 0`；`p_des/v_des` 跳变时刻之后的 `pos/vel` 曲线就是阶跃响应。

正弦测试做法：保持绘图程序运行，在终端输入 `log on`，再输入例如 `sine 0.1 0.5 3 5 0.5 0`。程序会自动使能、执行位置正弦、结束清零并失能；`p_des/pos` 和 `v_des/vel` 会同时出现在图上。

注意：`enable` 现在会等待电机反馈 `fb_err=1` 确认，所以从输入命令到电机使能会有最多约 0.5 秒延迟；没有确认就会保持失能。

## 单轴示教/回放（RAM + Flash 持久化）

命令：

```text
teach start
teach stop
teach status
teach clear
teach save
teach load
teach erase
play [kp] [kd]
```

流程：

1. 电机先 `disable`，保证 `status` 显示 `online=yes`、`量程/模式已确认=yes`、`急停锁存: OFF`。
2. 输入 `teach start`，后台以 50Hz 记录当前轴的反馈位置；期间电机保持失能，手动转动电机/机构。
3. 输入 `teach stop`，显示记录点数和时长。**然后手动把轴转回示教起点附近**（误差约 0.2 rad 内）。
4. 输入 `play` 或 `play 5 0.5`。默认使用当前轴 NVS 保存的 Kp/Kd（未配置时 5.0/0.5）；**Kp 是速度伺服的外环位置增益，Kd 是电机 MIT 速度环阻尼**。程序自动使能，按 200Hz 线性插值；不向 MIT 位置环发送绝对位置目标，而是发送 `v_des = 轨迹前馈 + Kp * (展开目标位置 - 展开反馈位置)`（MIT 帧内 `p_des=0, kp=0`，只使用 `v_des` 和 `Kd`）。这样可避开 ±PMAX 位置目标分支，支持同方向多圈。
5. 回放中可输入 `estop` 立即停止；结束后自动清零目标并失能。示教中按 `estop` 也会中止记录（该轨迹不能回放，需重新示教或 `teach clear`）。用 `job` 查看是否完成/中止。
6. 需要掉电保留时，先把所有电机 `disable`，再输入 `teach save`；下次上电会自动从 `traj` 分区加载。也可手动 `teach load`。`teach clear` 只清 RAM，`teach erase` 擦除 Flash 副本。

当前限制：

- 轨迹最多 6000 点、约 120 秒；RAM 中保留当前轨迹，Flash `traj` 分区保存一份轨迹（256KB）。
- Flash 保存/加载/擦除期间必须所有电机失能（命令和固件都会拒绝电机使能时操作），以降低 Flash 擦写关闭 cache 对 200Hz 控制/RX 的抖动影响；上电自动加载发生在默认失能阶段。当前实现只做“要求全轴失能 + 按需擦除扇区”，不暂停 ctrl_task，避免引入高风险的控制状态切换。
- 轨迹记录的是相对示教起点的展开位置；回放要求当前轴与示教起点相差不超过 0.2 rad。回放期间反馈位置的 PMAX 回绕由固件用相邻帧差分展开，外环只在展开坐标上比较目标。
- 回放已改为**速度伺服模式**：不再使用 MIT 位置目标跨 PMAX，因此可以回放同方向多圈轨迹。`p_des` 固定为 0，`kp=0`，速度前馈来自示教轨迹，外环只修正位置误差并受 spin 限幅。v4 测试表明 MIT 位置模式即使目标在 ±PMAX 内也可能因内部位置分支/坐标不一致而失控，因此当前不提供位置模式 `play`。
- 该速度伺服回放尚未实机验证；下一步实机测试应先验证短轨迹、同方向 2 圈和 5 圈，并记录目标/反馈位置、速度、`job` 和串口输出。
- `teach stop` 会显示位置范围；如果轨迹几乎没有运动，会提示“几乎未动”，此时 play 不会产生明显动作，需要重新示教。
- `teach stop` 会自动裁掉轨迹首尾的静止段（阈值 0.002 rad），避免把“先停一会儿再手动转”的长空闲录进去；回放会从实际运动段开始。
- 示教时如果手动速度超过当前 spin 限幅，回放时会整体慢放，保持速度前馈不超过限幅；慢放后总时长超过 1 小时会拒绝回放。
- 轨迹缓冲区满（6000 点）会自动停止记录，但已记录的数据仍可回放；示教中触发急停/电机使能/离线/反馈故障会中止记录并禁止回放。
- 第一版只做**当前单轴、单条轨迹**；多轴独立轨迹、示教 UI、轨迹命名/多条管理、kp/kd 以外的轴参数和机构负载参数还没做。

## 测试数据与发布包

- 2026-12-24 单电机测试数据：`test_data/20261224/`，说明见 `test_data/20261224/README.md`
- 通用发布包：`release/T-0008_Release_20261224.zip`（监控软件、固件镜像、说明文档；不含本机测试数据/API Key）

## 安全与已知限制

- 上电默认失能，必须 `enable` 后才可能转；`enable` 需要反馈 `fb_err=1` 确认；`spin` 限幅 0.5 rad/s。
- **首次测试请空载、固定好电机/联轴器**，尤其 J4340P/J6248P 额定扭矩大；不要直接装在未完成的机构上试。
- 本版本已有多轴数据结构/周期发送/反馈分发框架，但只配置和验证 1 轴；每轴 ID 可通过 NVS 保存，单轴示教/回放已实现（RAM + Flash 第一版），多电机实体联调、多轴示教、轨迹命名/多轨迹、CAN2、无线和物理急停均未实现。
- 驱动器内部 `TIMEOUT` 默认不自动改写；当前使能入口要求 100..5000ms，TIMEOUT=0 时拒绝使能。需要先 `timeout 400 save` 并断电验证；主控 200Hz 控制帧和 500ms 反馈看门狗仍然保留。
- 板子状态：原理图/BOM 上 U9 写的是 ESP32-C5-WROOM-1，不是 -1U；Flash/PSRAM 大小未知，按 4MB 保守配置。后续接 1U 模组/外置天线需核对射频路径。
- 单电机已做过实机验证（2 圈转动、异步 `turns` 中止和 `estop` 锁存测试）；多轴实体联调仍未进行。第一次上电请先看 `status` 是否在线、反馈 ERR 是否正常，再 `enable` + 小速度 `spin`。

