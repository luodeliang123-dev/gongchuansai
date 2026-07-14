# USART6 Receive-to-Idle DMA Design

## Goal

Add USART6 reception using the same Receive-to-Idle DMA pattern already used by USART2, without sharing receive state between the two UARTs.

## Design

- Define a 64-byte `uart6_rx_buf` plus `uart6_rx_len` and `uart6_rx_done` state in `bsp_vofa.c`, and expose them from `bsp_vofa.h`.
- Declare the generated `huart6` handle in `bsp_vofa.c`.
- After CubeMX initializes USART6, start `HAL_UARTEx_ReceiveToIdle_DMA()` from the user-code initialization section in `main.c`.
- Add a `USART6` branch to `HAL_UARTEx_RxEventCallback()`. It records the received length, marks the frame ready, and immediately restarts Receive-to-Idle DMA.
- Leave parsing/consumption of `uart6_rx_buf` outside the interrupt callback so the callback remains short.

## Data Flow

USART6 RX bytes are written by DMA into `uart6_rx_buf`. An idle event invokes the HAL callback, which stores `Size`, sets `uart6_rx_done`, and rearms DMA. Task-level code can later copy and parse the completed frame.

## Error and Concurrency Considerations

UART2 and USART6 use separate buffers and flags, preventing cross-port overwrites. Any task consuming USART6 data must copy the buffer and clear `uart6_rx_done` in a critical section, following the existing UART2 polling pattern. DMA configuration, GPIO, USART6 interrupt, and DMA stream setup remain CubeMX-generated code.

## Verification

- Confirm the generated USART6 RX DMA handle and USART6 IRQ are present.
- Build the Keil project and verify there are no undeclared symbols or linker errors.
- On hardware, transmit a frame to PC7/USART6_RX and confirm `uart6_rx_done == 1`, `uart6_rx_len` matches the frame, and reception continues for a second frame.
