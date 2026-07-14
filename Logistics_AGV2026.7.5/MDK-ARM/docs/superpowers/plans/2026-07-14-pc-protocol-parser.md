# PC Unified Protocol Parser Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the legacy 8-byte multi-header PC parser with the strict unified 9-byte `0xAA ... 0xBB` parser while leaving control-task source files unchanged.

**Architecture:** Keep `PC_Parse_Frame()` as the single public entry point. It validates the complete frame before dispatching to a QR payload parser or a control payload parser; only validated frames may update globals. A host-side C executable compiles the real `PC_rx.c` against a minimal HAL stub and asserts both successful decoding and rejection without state mutation.

**Tech Stack:** STM32 HAL-compatible C11, MinGW GCC host tests, existing `PC_rx.c`/`PC_rx.h` globals.

---

## File structure

- Create `Logistics_AGV2026.7.5/MDK-ARM/tests/pc_protocol_parser/main.h`: minimal host replacement for the STM32 `main.h` types and UART declarations used by `PC_rx.c`.
- Create `Logistics_AGV2026.7.5/MDK-ARM/tests/pc_protocol_parser/test_pc_rx.c`: executable regression tests for valid and invalid unified frames.
- Modify `Logistics_AGV2026.7.5/Core/Inc/PC_rx.h`: replace legacy frame/command constants with unified frame and task constants; keep public globals and APIs stable.
- Modify `Logistics_AGV2026.7.5/Core/Src/PC_rx.c`: implement validate-first 9-byte parsing and update parser comments.

### Task 1: Add the host test harness and prove the legacy parser fails

**Files:**
- Create: `Logistics_AGV2026.7.5/MDK-ARM/tests/pc_protocol_parser/main.h`
- Create: `Logistics_AGV2026.7.5/MDK-ARM/tests/pc_protocol_parser/test_pc_rx.c`
- Test: `Logistics_AGV2026.7.5/MDK-ARM/tests/pc_protocol_parser/test_pc_rx.c`

- [ ] **Step 1: Add the minimal HAL header stub**

```c
#ifndef TEST_MAIN_H
#define TEST_MAIN_H

#include <stdint.h>

typedef struct { uint32_t unused; } UART_HandleTypeDef;
typedef int HAL_StatusTypeDef;

#define HAL_OK 0

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(
    UART_HandleTypeDef *huart, uint8_t *data, uint16_t size);
HAL_StatusTypeDef HAL_UART_Transmit(
    UART_HandleTypeDef *huart, uint8_t *data, uint16_t size, uint32_t timeout);

#endif
```

- [ ] **Step 2: Add a failing executable test for the new QR layout and strict rejection**

Create a test file that defines `huart3` and the two HAL stubs, includes the real `PC_rx.h`, and uses an `ASSERT_EQ` macro that prints the source line and exits nonzero. Add these concrete cases:

```c
static void test_qr_frame_uses_bytes_2_through_7(void)
{
    const uint8_t frame[9] = {0xAA, 0x01, 2, 3, 1, 1, 3, 2, 0xBB};
    reset_state();
    PC_Parse_Frame(frame, sizeof(frame));
    ASSERT_EQ(1, qr_received);
    ASSERT_EQ(2, qr_put_order[0]);
    ASSERT_EQ(3, qr_put_order[1]);
    ASSERT_EQ(1, qr_put_order[2]);
    ASSERT_EQ(1, qr_pick_order[0]);
    ASSERT_EQ(3, qr_pick_order[1]);
    ASSERT_EQ(2, qr_pick_order[2]);
    ASSERT_EQ(0xAA, pc_frame_head);
    ASSERT_EQ(0x01, pc_frame_cmd);
    ASSERT_EQ(1, pc_frame_done);
}

static void test_nonzero_reserved_byte_is_rejected(void)
{
    const uint8_t frame[9] = {0xAA, 0x04, 0, 1, 0, 2, 1, 0x7E, 0xBB};
    seed_state();
    parser_snapshot_t before = snapshot_state();
    PC_Parse_Frame(frame, sizeof(frame));
    ASSERT_TRUE(snapshot_equal(before, snapshot_state()));
}
```

`parser_snapshot_t` must contain the QR arrays, `qr_received`, all four `pc_frame_*` values, `pc_cmd_dx`, `pc_cmd_dy`, `pc_cmd_move_flag`, four target-circle values, and `pc_cmd_grip`. `reset_state()`, `seed_state()`, `snapshot_state()`, and `snapshot_equal()` must initialize or compare every listed field so rejection tests detect partial writes.

- [ ] **Step 3: Compile and run to verify RED**

Run from `Logistics_AGV2026.7.5/MDK-ARM`:

```powershell
gcc -std=c11 -Wall -Wextra -Werror -I tests/pc_protocol_parser -I ../Core/Inc ../Core/Src/PC_rx.c tests/pc_protocol_parser/test_pc_rx.c -o tests/pc_protocol_parser/test_pc_rx.exe
./tests/pc_protocol_parser/test_pc_rx.exe
```

Expected: compilation succeeds, then the QR assertion fails because the legacy parser rejects every 9-byte frame.

- [ ] **Step 4: Commit the failing regression harness**

```powershell
git add Logistics_AGV2026.7.5/MDK-ARM/tests/pc_protocol_parser/main.h Logistics_AGV2026.7.5/MDK-ARM/tests/pc_protocol_parser/test_pc_rx.c
git commit -m "test: cover unified PC protocol frames"
```

### Task 2: Implement the unified envelope and QR parser

**Files:**
- Modify: `Logistics_AGV2026.7.5/Core/Inc/PC_rx.h`
- Modify: `Logistics_AGV2026.7.5/Core/Src/PC_rx.c`
- Test: `Logistics_AGV2026.7.5/MDK-ARM/tests/pc_protocol_parser/test_pc_rx.c`

- [ ] **Step 1: Add rejection tests for every envelope and QR validation rule**

Add table-driven copies of a valid QR frame, changing exactly one property per row:

```c
static const uint8_t bad_head[9] = {0x00, 0x01, 1, 2, 3, 3, 2, 1, 0xBB};
static const uint8_t bad_tail[9] = {0xAA, 0x01, 1, 2, 3, 3, 2, 1, 0x00};
static const uint8_t bad_task[9] = {0xAA, 0x07, 1, 2, 3, 3, 2, 1, 0xBB};
static const uint8_t bad_qr_zero[9] = {0xAA, 0x01, 1, 2, 3, 3, 2, 0, 0xBB};
static const uint8_t bad_qr_four[9] = {0xAA, 0x01, 1, 2, 4, 3, 2, 1, 0xBB};
```

For each input, seed and snapshot state, call `PC_Parse_Frame`, and assert the snapshot remains identical. Also call a valid 9-byte frame with lengths 8 and 10 and assert no state changes.

- [ ] **Step 2: Run the test and verify the new cases fail for the expected legacy behavior**

Run the Task 1 compile and executable commands. Expected: FAIL because the valid QR frame is still rejected and legacy constants/layout remain active.

- [ ] **Step 3: Replace legacy protocol constants**

In `PC_rx.h`, define exactly:

```c
#define PC_FRAME_LENGTH       9U
#define PC_FRAME_HEAD         0xAAU
#define PC_FRAME_TAIL         0xBBU

#define PC_TASK_QR            0x01U
#define PC_TASK_GRAB          0x02U
#define PC_TASK_RELEASE       0x03U
#define PC_TASK_MOVE_FINE     0x04U
#define PC_TASK_MOVE_LARGE    0x05U
#define PC_TASK_CAM_DOWN      0x06U

#define PC_COLOR_MIN          1U
#define PC_COLOR_MAX          3U
```

Remove the obsolete scene-specific head/tail definitions and old command-number definitions so source code cannot accidentally accept the previous protocol.

- [ ] **Step 4: Implement validate-first QR dispatch**

Add a `pc_color_valid(uint8_t)` helper. Rewrite `PC_Parse_Frame()` so it returns unless `buf` is non-null, length is 9, head/tail are correct, and task is `0x01~0x06`. For task `0x01`, validate all six values in `Byte2~Byte7` before calling `pc_parse_qr()`. Rewrite `pc_parse_qr()` to copy `Byte2~Byte4` and `Byte5~Byte7`, then atomically publish the frame fields and `qr_received` after all data copies:

```c
static uint8_t pc_color_valid(uint8_t value)
{
    return (value >= PC_COLOR_MIN) && (value <= PC_COLOR_MAX);
}

static void pc_parse_qr(const uint8_t *buf)
{
    qr_put_order[0] = buf[2];
    qr_put_order[1] = buf[3];
    qr_put_order[2] = buf[4];
    qr_pick_order[0] = buf[5];
    qr_pick_order[1] = buf[6];
    qr_pick_order[2] = buf[7];
    pc_frame_head = buf[0];
    pc_frame_cmd = buf[1];
    pc_frame_color = buf[6];
    pc_frame_done = 1U;
    qr_received = 1U;
}
```

- [ ] **Step 5: Run the tests and verify GREEN for envelope and QR behavior**

Run the Task 1 compile and executable commands. Expected: all QR/envelope cases pass; control tests added in the next task are not present yet.

- [ ] **Step 6: Commit QR and envelope parsing**

```powershell
git add Logistics_AGV2026.7.5/Core/Inc/PC_rx.h Logistics_AGV2026.7.5/Core/Src/PC_rx.c Logistics_AGV2026.7.5/MDK-ARM/tests/pc_protocol_parser/test_pc_rx.c
git commit -m "feat: parse unified PC QR frames"
```

### Task 3: Parse and validate control tasks 0x02 through 0x06

**Files:**
- Modify: `Logistics_AGV2026.7.5/Core/Src/PC_rx.c`
- Test: `Logistics_AGV2026.7.5/MDK-ARM/tests/pc_protocol_parser/test_pc_rx.c`

- [ ] **Step 1: Add failing tests for big-endian control data and task publication**

Add one case for each task `0x02~0x06`. Use the frame below for signed decoding and assert `dx == -2`, `dy == 300`, `color == 2`, the original task is published, and `pc_frame_done == 1`:

```c
const uint8_t frame[9] = {0xAA, task, 0xFF, 0xFE, 0x01, 0x2C, 2, 0x00, 0xBB};
```

Assert parser-owned compatibility flags without changing other source files:

- task `0x02`: `pc_cmd_grip == 1` and no move flag;
- task `0x03`: `pc_cmd_grip == 2` and no move flag;
- tasks `0x04` and `0x05`: `pc_cmd_move_flag == 1` and wheel-circle outputs match `PC_Calc_WheelCircles(-2, 300, ...)`;
- task `0x06`: neither grip nor move flag is raised.

- [ ] **Step 2: Add failing validation and boundary tests**

Add rejection cases for `Byte6` equal to 0 or 4 and for `Byte7` nonzero. Add accepted signed boundary frames for `dx=-32768`, `dy=32767`, and a zero frame. Every rejected frame must preserve the complete seeded snapshot.

- [ ] **Step 3: Run the tests and verify RED**

Run the Task 1 compile and executable commands. Expected: control cases fail because `PC_Parse_Frame()` does not yet dispatch tasks `0x02~0x06` through the new control parser.

- [ ] **Step 4: Implement strict control parsing**

Before calling `pc_parse_ctrl()`, require `pc_color_valid(buf[6])` and `buf[7] == 0x00U`. In `pc_parse_ctrl()`, decode both signed values first, then publish common fields and preserve the existing downstream globals with the new task mapping:

```c
pc_cmd_dx = be16_to_i16(&buf[2]);
pc_cmd_dy = be16_to_i16(&buf[4]);
pc_frame_head = buf[0];
pc_frame_cmd = buf[1];
pc_frame_color = buf[6];
pc_frame_done = 1U;

switch (buf[1]) {
case PC_TASK_GRAB:
    pc_cmd_grip = 1U;
    break;
case PC_TASK_RELEASE:
    pc_cmd_grip = 2U;
    break;
case PC_TASK_MOVE_FINE:
case PC_TASK_MOVE_LARGE:
    PC_Calc_WheelCircles(pc_cmd_dx, pc_cmd_dy,
                         &pc_target_circle_A, &pc_target_circle_B,
                         &pc_target_circle_C, &pc_target_circle_D);
    pc_cmd_move_flag = 1U;
    break;
case PC_TASK_CAM_DOWN:
default:
    break;
}
```

Keep all validation in `PC_Parse_Frame()` before this function so invalid inputs cannot partially update state.

- [ ] **Step 5: Run the complete host regression suite and verify GREEN**

Run the Task 1 compile and executable commands. Expected: executable exits 0 and prints the total number of passing parser tests.

- [ ] **Step 6: Commit control-frame parsing**

```powershell
git add Logistics_AGV2026.7.5/Core/Src/PC_rx.c Logistics_AGV2026.7.5/MDK-ARM/tests/pc_protocol_parser/test_pc_rx.c
git commit -m "feat: parse unified PC control frames"
```

### Task 4: Final verification and scope audit

**Files:**
- Verify: `Logistics_AGV2026.7.5/Core/Inc/PC_rx.h`
- Verify: `Logistics_AGV2026.7.5/Core/Src/PC_rx.c`
- Verify: `Logistics_AGV2026.7.5/MDK-ARM/tests/pc_protocol_parser/test_pc_rx.c`

- [ ] **Step 1: Run the full host test command fresh**

Run the Task 1 compile and executable commands. Expected: exit code 0, no compiler warnings, and every parser assertion passes.

- [ ] **Step 2: Build the Keil target**

Run the repository's existing Keil build command if available from the installed toolchain. Expected: build exit code 0 with no new errors. If Keil is unavailable from the CLI, report that limitation explicitly and rely only on the host compile claim.

- [ ] **Step 3: Audit changed files**

```powershell
git diff --name-only HEAD~2..HEAD
git diff --check HEAD~2..HEAD
```

Expected: production changes are limited to `Core/Inc/PC_rx.h` and `Core/Src/PC_rx.c`; remaining changes are the parser tests. `pc_control_task.c`, `remote_task.c`, and chassis files must not appear.

- [ ] **Step 4: Remove the generated test executable**

Delete only `Logistics_AGV2026.7.5/MDK-ARM/tests/pc_protocol_parser/test_pc_rx.exe`; retain the C test sources. Confirm the resolved path is inside the parser test directory before deletion.
