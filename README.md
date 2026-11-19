# STM32 双节点电池监测：从裸机到 FreeRTOS

一个可以通过串口主动注入故障、观察报警、查看 CAN 状态、读取掉电日志的 STM32F103 学习项目。

**主线版本：ECU-A 使用 FreeRTOS，ECU-B 保留裸机仪表循环。** ECU-A 负责采样、故障判断、状态管理、通信和记录；ECU-B 负责检查接收数据并显示。项目作者已完成当前版本整机上板回归验收。

硬件原理图、PCB 与开源工程见：[基于 FreeRTOS 与 CAN 总线的双 ECU 电池监测与故障管理系统——立创开源硬件平台](https://oshwhub.com/nwayj/project_bahdeixb)。

硬件面向单节锂电池，采集电池电压、NTC温度以及INA226电流/功率。SOC以上电电压建立初值，运行阶段采用库仑积分并保存到外部Flash；SOH通过“满充条件持续60秒→累计完整放电容量→低压持续5秒结束”的板级学习流程得到。TPS22919可以切断板载低电流负载，但它不是充放电背靠背MOS，因此不能把本项目描述成完整功率BMS。

## 先从这里开始

| 想了解什么 | 阅读入口 |
|---|---|
| 准备器件、接线、编译、烧录 | [复现教程](docs/复现教程.md) |
| 仓库每层目录和源码文件负责什么 | [项目文件结构](docs/项目文件结构.md) |
| 每个模块为何存在，谁读谁写 | [架构与数据流](docs/架构与数据流.md) |
| 什么情况下报警，何时能够恢复 | [故障管理与注入实验](docs/故障管理与CLI.md) |
| 四种 CAN 报文、计数器、CRC、超时 | [CAN 通信](docs/CAN通信协议.md) |
| INA226、库仑计SOC和自动SOH怎样工作 | [电流、SOC与SOH](docs/电流SOC与SOH.md) |
| 为什么显示值稳定但保护仍使用原始值 | [显示滤波与死区](docs/显示滤波与死区.md) |
| 官方 FreeRTOS 文件到底改了什么 | [内核与配置差异](docs/FreeRTOS配置说明.md) |
| 怎样回归验证，如何介绍设计选择 | [验证与面试](docs/验证与面试表达.md) |
| 裸机与 RTOS 的区别、历史来源 | [版本演进](docs/版本演进.md) |

## 整体结构

```mermaid
flowchart LR
    Input[电压分压与NTC] --> ADC[ADC与DMA]
    Shunt[0.1欧分流电阻] --> INA[INA226与I2C2]
    ADC --> Sensor[Sensor任务：换算和发布快照]
    INA --> Current[Current任务：电流快照]
    Sensor --> BMS[BMS任务：故障管理和状态机]
    Sensor --> CAN[CAN任务]
    Current --> SOC[SOC与SOH服务]
    Current --> CAN
    SOC --> CAN
    BMS -->|通知最新故障变化| CAN
    BMS -->|复制故障事件到队列| Log[日志任务]
    Log --> Flash[SPI Flash]
    CAN --> Bus[CAN总线]
    Bus --> Dash[ECU-B：协议检查和OLED]
    CLI[诊断任务：串口CLI] -->|注入条件| BMS
    CLI -->|查询与清除，受互斥锁保护| Flash
    Sensor --> Health[健康监控任务]
    Current --> Health
    BMS --> Health
    CAN --> Health
    Health --> Watchdog[硬件看门狗]
```

## 一个可重复的实验

串口设为 **115200、8N1**，接 ECU-A，逐条发送，末尾带真实换行：

```text
status
current
soc
fault inject ov
fault
log
fault inject none
```

过压注入持续约500ms后，故障确认、负载关闭、蜂鸣器报警、CAN上报、Flash留下一条带传感器快照的记录。`status`中的真实电压保持原测量值：注入只作用于判断条件。`current`可查看INA226/I2C诊断，`soc`可查看库仑积分、持久化和SOH学习状态。

撤销注入后，真实电压必须低于 4.10 V 并稳定 1 秒，才允许按恢复键清除。清除后产生另一条恢复记录。完整步骤和反例见[故障实验](docs/故障管理与CLI.md)。

## 版本

- `main`：当前验收版，推荐从这里编译与学习。
- `baseline/baremetal`：保存早期裸机快照，用于对照调度方式；使用该分支自己的两个 ECU 工程与说明。

两版不是仅替换调度器：主线同时完善了故障管理、协议校验、CLI、日志和健康监控。不能混用两版 ECU 固件。

## 开源范围与当前限制

自编业务代码和文档采用 [MIT](LICENSE)。FreeRTOS 保留上游 MIT；ST/CMSIS 依赖按[安装教程](docs/复现教程.md)从用户持有的官方包恢复，未包含在公开源码中，详见[第三方说明](THIRD_PARTY_NOTICES.md)。

当前串口TX仍同步发送，多任务输出可能交错；日志队列满会记录丢弃次数；SOH学习只覆盖当前单节2000mAh电池与板级阈值，且当前充电模块会立即抬高端口电压，纯电压满充确认存在提前触发风险；ADC参考电压也必须按实物电源校准。OCV-SOC表尚未针对实物电芯标定。这些是后续改进方向，不能将本项目描述为量产车规BMS。
