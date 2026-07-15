# 统一 PC 帧结构与串口协议解析设计

## 目标

将现有 8 字节、多帧头 PC 协议替换为协议说明书规定的统一 9 字节接收协议，并将 STM32 反馈常量统一为 4 字节格式。新增统一帧结构体作为权威解析结果，同时保留现有全局变量和动作标志，避免本次修改扩散到控制任务、遥控任务和底盘逻辑。

## 修改范围

生产代码仅修改：

- `Core/Inc/PC_rx.h`
- `Core/Src/PC_rx.c`

新增独立主机测试，但不加入 Keil 工程。此次不修改：

- `Core/Src/pc_control_task.c`
- `Core/Src/remote_task.c`
- `Core/Src/bsp_vofa.c` 的 DMA 接收回调
- 底盘、机械爪及相机升降动作实现
- ACK 的实际发送时机

## 接收帧格式

香橙派发送帧固定为 9 字节：

`[0xAA, task, data2, data3, data4, data5, data6, data7, 0xBB]`

所有帧必须满足：

- 长度等于 9；
- `Byte0 == 0xAA`；
- `Byte8 == 0xBB`；
- `Byte1` 为 `0x01~0x06`。

### 任务 0x01：二维码顺序

- `Byte2~Byte4` 为第一组放料顺序；
- `Byte5~Byte7` 为第二组重夹顺序；
- 六个编号均必须为 `1~3`；
- `Byte7` 在该任务中是二维码第六个编号，不是保留字节。

### 任务 0x02~0x06：通用控制

- `Byte2~Byte3` 按大端有符号二进制补码解析为 `int16_t dx`；
- `Byte4~Byte5` 按大端有符号二进制补码解析为 `int16_t dy`；
- `Byte6` 为颜色或目标编号，必须为 `1~3`；
- `Byte7` 为保留字节，必须为 `0x00`。

## 类型与权威解析结果

在 `PC_rx.h` 中定义任务枚举：

```c
typedef enum {
    PC_TASK_QR         = 0x01,
    PC_TASK_GRAB       = 0x02,
    PC_TASK_RELEASE    = 0x03,
    PC_TASK_MOVE_FINE  = 0x04,
    PC_TASK_MOVE_LARGE = 0x05,
    PC_TASK_CAM_DOWN   = 0x06
} PC_Task_t;
```

定义统一帧结构：

```c
typedef struct {
    PC_Task_t task;
    int16_t dx;
    int16_t dy;
    uint8_t color;
    uint8_t qr_put_order[3];
    uint8_t qr_pick_order[3];
} PC_Frame_t;
```

`pc_latest_frame` 是最新一帧合法数据的权威结构化结果。二维码帧的 `dx`、`dy`、`color` 保持为零；控制帧的两个二维码数组保持为零。

## 解析与发布流程

`PC_Parse_Frame()` 使用如下顺序：

1. 检查空指针、长度、包头、包尾和任务号；
2. 创建并清零局部 `PC_Frame_t parsed`；
3. 根据任务解析二维码字段或通用控制字段；
4. 完成任务专用的编号、颜色和保留位校验；
5. 只有全部校验通过后，才将 `parsed` 赋给 `pc_latest_frame`；
6. 从 `pc_latest_frame` 同步现有兼容全局变量；
7. 最后发布对应的就绪标志，避免下游看到半更新状态。

任何校验失败均直接返回，不改变 `pc_latest_frame`、二维码数组、通用帧字段、位移字段、轮圈数或动作标志。

## 兼容全局接口映射

为避免修改当前调用方，合法帧继续同步旧接口：

- `0x01`：更新 `qr_put_order`、`qr_pick_order`，最后设置 `qr_received = 1`；
- `0x02`：更新通用控制字段，最后设置 `pc_cmd_grip = 1`；
- `0x03`：更新通用控制字段，最后设置 `pc_cmd_grip = 2`；
- `0x04`、`0x05`：更新 `pc_cmd_dx/dy`，计算四轮圈数，最后设置 `pc_cmd_move_flag = 1`；
- `0x06`：更新结构体和通用帧字段，不触发新的升降机构标志。

所有合法任务均记录原始任务号到 `pc_frame_cmd`，并最后设置 `pc_frame_done = 1`。`pc_frame_head` 固定记录 `0xAA`。二维码帧没有颜色字段，因此同步兼容字段时将 `pc_frame_color` 设为零。

`0x04` 与 `0x05` 暂时共用现有移动通道，但任务号仍保存在 `pc_latest_frame.task` 和 `pc_frame_cmd` 中，供后续控制逻辑区分。

## STM32 反馈常量

替换旧反馈数组，定义以下 5 个固定 4 字节常量：

- `PC_ACK_FINE_DONE     = {0xAB, 0x01, 0x01, 0xBA}`；
- `PC_ACK_PHASE2_START  = {0xAB, 0x02, 0x01, 0xBA}`；
- `PC_ACK_PHASE3_START  = {0xAB, 0x03, 0x01, 0xBA}`；
- `PC_ACK_PHASE4_START  = {0xAB, 0x04, 0x01, 0xBA}`；
- `PC_ACK_PHASE5_START  = {0xAB, 0x05, 0x01, 0xBA}`。

当前代码中旧 ACK 没有调用点，因此可以直接用语义明确的新名称替换。本次不添加自动发送调用。

## 错误处理与兼容边界

- 不接受旧 8 字节协议；
- 不接受旧版场景专用帧头帧尾；
- 不自动纠错、补齐或猜测缺失字段；
- 不在非法帧上清空旧的合法状态；
- 不修改 DMA 缓冲交接方式；
- 不解决连续来帧覆盖或排队问题，该问题应由独立的接收链任务处理。

## 测试与验证

使用独立主机侧 C 测试编译真实 `PC_rx.c`，HAL UART 函数仅作最小桩替换。测试文件不加入 Keil 工程。

TDD 顺序：

1. 先编写新协议行为测试；
2. 在旧生产代码上运行并观察协议相关失败；
3. 编写最小生产修改；
4. 重新运行并确认全部通过；
5. 运行 Keil 工程构建；
6. 删除生成的测试可执行文件，保留测试源文件。

测试覆盖：

- 协议中的二维码示例 `AA 01 02 03 01 01 03 02 BB`；
- `0x02~0x06` 全部控制任务；
- 大端正数、负数、零、`-32768` 和 `32767`；
- `pc_latest_frame` 的结构字段；
- 现有兼容全局变量和动作标志；
- 5 个反馈常量；
- 错误长度、空指针、错误包头包尾、非法任务号；
- 非法二维码编号、非法颜色和非零保留字节；
- 非法帧不会污染任何已有合法解析状态。
