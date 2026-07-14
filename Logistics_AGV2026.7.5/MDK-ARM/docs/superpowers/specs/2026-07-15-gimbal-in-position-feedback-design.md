# Gimbal In-Position Feedback Design

## Goal

Parse USART6 feedback from the yaw and pitch motors and expose independent and combined in-position state to the gimbal task.

## Protocol

Each successful in-position response is a four-byte frame:

```text
[motor ID] [0xFD] [0x9F] [0x6B]
```

Yaw uses motor ID `0x01`; pitch uses motor ID `0x02`. A single USART6 idle event may contain one frame, both frames, or unrelated/incomplete bytes.

## Design

- Add `yaw_in_pos`, `pitch_in_pos`, and `gimbal_all_in_pos` state in `Motor.c`, exposed through `Motor.h`.
- Add `Gimbal_Feedback_Poll()` alongside the existing chassis feedback poller.
- When `uart6_rx_done` is set, copy the received bytes, clear the receive-ready flag, and scan every possible four-byte window for a valid in-position frame.
- Set the matching per-axis flag for IDs `0x01` and `0x02`. Set `gimbal_all_in_pos` only when both per-axis flags are set.
- Ignore truncated frames, unsupported motor IDs, incorrect function/status bytes, and frames without the `0x6B` terminator.
- Before sending a new pair of yaw/pitch position commands, clear all three flags so feedback from the previous move cannot satisfy the new move.
- Call `Gimbal_Feedback_Poll()` on every gimbal task iteration so feedback can be consumed even when no new command is being sent.

## Concurrency and Bounds

Clamp the copied length to `UART6_RX_BUF_SIZE`, and never inspect beyond the copied byte count. Protect the length/flag snapshot and receive-buffer copy with the same FreeRTOS critical-section pattern used by the existing UART2 feedback path. Parsing remains outside the UART interrupt callback.

## Verification

- A yaw frame sets only `yaw_in_pos`.
- A pitch frame sets only `pitch_in_pos`.
- Receiving both valid frames, either separately or concatenated, sets `gimbal_all_in_pos`.
- Invalid, truncated, or unrelated frames do not set any state.
- A newly issued gimbal position command resets all prior in-position state.
- The Keil target builds without compiler or linker errors.
