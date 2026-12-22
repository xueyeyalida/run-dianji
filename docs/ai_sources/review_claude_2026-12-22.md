# T-0008 复核结论

## 阻断/重要

**1. `setid` 命令实际不会把 MST_ID 写成功（`console_cmds.c: cmd_setid` + `dm_link.c: dm_link_reg_write_u32`）**
`dm_link_reg_write_u32`/`dm_link_reg_save` 每次都用缓存的 `s_motor.esc_id` 作为寄存器帧里的寻址字段（`target_canid`）。`cmd_setid` 依次调用：
```c
dm_link_reg_write_u32(DM_RID_ESC_ID, esc);   // 电机 ESC_ID 变为 esc
dm_link_reg_write_u32(DM_RID_MST_ID, mst);   // 仍用旧 esc_id 寻址 → 电机已不认这个地址，极可能被忽略
dm_link_reg_save();                          // 同样用旧 esc_id 寻址，大概率也不生效
```
第一条写入成功后电机设备的 ESC_ID 已改变，但代码从未把 `s_motor.esc_id` 同步更新为新值，后两条命令按设计模型（寄存器帧走 0x7FF + data 内嵌 target id）会被电机忽略，而函数仍返回 `ESP_OK`（只代表 CAN 发送成功，非电机确认），造成"看起来 setid 成功、实际只改了一半"的静默失败。修复：写完 ESC_ID 后立即在锁内把 `s_motor.esc_id = esc`，再发后续两帧；或改用传入的 `esc` 局部变量寻址。

**2. 寄存器读响应的识别只靠时序标志，未校验帧内容（`dm_link.c: rx_task`）**
`rx_task` 用 `s_reg_waiting` 判断"下一帧来自 mst_id 的数据"是寄存器响应还是正常 MIT 反馈，完全不检查 `data[2]==0x33` 这类命令字。目前代码路径中寄存器读只发生在 `dm_link_init` 里、`ctrl_task` 尚未启动之前，恰好没有并发反馈帧，所以暂不触发；但这是脆弱设计——以后一旦加入运行期寄存器读命令（README 里也提到暂未实现 `scan`），在电机持续反馈的情况下极易把一帧 MIT 反馈误当作寄存器值，把 `t_mos/t_rotor` 字节当成浮点值解析。建议读响应增加内容校验（如 `data[2]==0x33 && data[3]==rid`）。

## 轻微

3. `ctrl_task` 调用 `twai_bus_send` 时忽略返回值，总线异常/bus-off 期间不会打日志，只能靠 500ms 反馈超时间接发现问题，建议加限频日志。
4. 离线判定实际延迟接近 1s 而非日志所称"超过 500ms"，因为过期检查只在 `twai_bus_receive` 的 1000ms 超时分支里执行，若收不到任何帧要等满 1 秒才会判定。
5. `check_bus_state()` 触发 `twai_node_recover()` 后忽略返回值、立即报错，连续 bus-off 场景下每次 `twai_bus_send` 都重复触发 recover，没有节流/日志。
6. `cmd_setid` 只打印文字提醒"确认已失能"，未在代码里强制校验 `m.enabled`/`fb_err`，依赖人工自律。

## 其余核对结果（基本一致，未见问题）

- MIT 帧打包/解包位域（16/12/12/12/12 bit 布局）、特殊帧 `FF..FC/FD/FE/FB`、0x7FF 寄存器读写帧格式，与常见达妙官方示例实现一致。
- `twai_bus.c` 的 ISR 回调（`rx_done_cb`/`tx_done_cb`）均为 ISR-safe 调用（`*_from_isr`），未见阻塞/违规用法；TX 槽生命周期（9 槽对应 8 队列深度+1 发送中）设计合理；过滤器配置（标准帧、拒绝 FD）与 SN65HVD230 收发器匹配。
- 硬件映射（GPIO9/10、1Mbps、120Ω、CAN2 暂不用、USB Serial/JTAG）与 `板子分析.md` 一致。
- CMake/REQUIRES、编译结果声称（246,704 字节、76% 剩余）本身无法独立复核，但结构合理；已如实标注"未接实机验证"，未发现过度声称。
- S 系列特殊帧/默认 ID 风险、PMAX 读取失败兜底值，均已在文档和日志中明确标注为待实测风险，处理方式合理。

**建议优先修复第 1 条（setid 寻址 bug），其次补上第 2 条的响应内容校验，再实机验证。**
