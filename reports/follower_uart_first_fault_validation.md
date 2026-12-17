# UART首次故障诊断修改

## 触发背景

USART1 PB7 RX / PA9 TX查询应答版已经成功双向往返，但后续10～20秒只读查询状态3/reason4，反馈过期。CAN首次故障magic未提交且两路faults=0。当前证据不能确定UART的具体故障类型，也不能排除尚未覆盖的其他传输异常。不得据此直接放宽保护。

## 诊断布局与工具

新增volatile uart_diagnostics固定v1 ABI：41个uint32_t=164B，顶层version/size，首次故障magic最后提交。记录source、reason、time、SR与是否有效、故障前RX/TX占用、最后TX进展时刻，以及收发累计计数/各错误计数。PE/FE/NE/ORE同时置位时分别计数，first reason按优先级选择，原SR保留所有证据。

IRQ不读未初始化的app：先保存触发时串口字段，主service再补协议CRC/overflow和parser_service_ms，最后提交magic。因此parser字段明确是主service观察值，不是IRQ精确时刻的原子快照。TX计数是交给UART外设的字节，不是对端确认；计数uint32回绕。

工具tools/follower_debug_snapshot.py按ELF符号读取并解码UART/CAN；默认dry-run，仅--read-stlink访问硬件。不halt/reset/write/flash，亦不读取USART SR/DR组合，避免调试读取影响错误清除。新ELF地址仅适用于实际运行这个ELF的C板，不能用于旧固件。

## 不变项与边界

接线、1152008N1、查询应答（无主动广播）、七轴offset、CAN修复、队列大小、处理预算、100ms阈值和故障锁停策略均不变；不自动清锁、不使能、不发运动目标。

工具离线解码测试覆盖已提交/未提交首次故障、未知版本/尺寸、缺失字、计数偏移，PASS。协议对拍与85主机pytest基线PASS。父代理最终独立复测make test全部PASS（核心、历史USB、CAN、UART首次故障、历史beacon与静态接线）；ARM编译PASS（text12484/data12/bss7636），uart_diagnostics符号164B；C/Python协议对拍及工具解码测试再次PASS。构建仅存在newlib nosys未实现系统调用链接警告，构建返回0。

本轮不烧录、不真机IO；需要用户后续确认烧录后在失能下复现并读取首次故障，不能宣称已经修复现场锁停根因。
