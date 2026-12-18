# AMBA APB3 UART Controller IP Core (Verilog RTL)

[![APB3 UART Simulation CI](https://github.com/Ishaanmittal09/apb-uart-ip/actions/workflows/ci.yml/badge.svg)](https://github.com/Ishaanmittal09/apb-uart-ip/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

A **synthesizable AMBA APB3 UART peripheral IP core** with parameterized TX/RX FIFOs, 16× oversampling baud-rate generation, 2-FF input synchronization, configurable framing (8N1 / 8E1 / 8O1 / 8N2), internal loopback BIST mode, sticky error flags, and maskable interrupts.

---

## Architecture Overview

```mermaid
flowchart LR
    APB["AMBA APB3 Slave<br/>(RegFile + IRQ Logic)"] --> TXFIFO["TX Sync FIFO<br/>(16 x 8-bit, FWFT)"]
    TXFIFO --> TX["UART TX FSM<br/>(16x Oversampled)"]
    TX -->|"uart_tx"| PINS["Physical Pins<br/>(+ Internal Loopback)"]
    PINS -->|"uart_rx"| RX["UART RX FSM<br/>(2-FF Sync + Midpoint Sample)"]
    RX --> RXFIFO["RX Sync FIFO<br/>(16 x 8-bit, FWFT)"]
    RXFIFO --> APB
    BAUD["Baud Generator<br/>(16x Clock-Enable Tick)"] --> TX
    BAUD --> RX
    APB -->|"irq"| INT["Interrupt Controller"]
```

### Key Design Highlights
- **AMBA APB3 Compliant Slave Interface:** Zero-wait-state (`pready = 1`) 32-bit register interface with `pslverr` assertion on invalid register address accesses.
- **Zero Gated Clocks:** Uses a programmable 16× oversampling **clock-enable pulse (`tick_16x`)** (`baud = f_pclk / (16 * (BAUD_DIV + 1))`) for clean STA and FPGA/ASIC synthesis.
- **Parameterized Synchronous FIFOs (`sync_fifo.v`):** First-Word Fall-Through (FWFT) 16-entry TX and RX FIFOs using extra-MSB wrap pointers for unambiguous `full`/`empty` and `count` tracking, plus self-clearing software flush bits.
- **Robust Receiver (`uart_rx.v`):** 2-FF input synchronizer on asynchronous `uart_rx`, midpoint start-bit verification (rejects false-start glitches), and hardware detection of parity, framing, and RX FIFO overrun errors.
- **Built-In Loopback & Interrupts:** Internal TX→RX loopback mode (`CTRL[6]`) for bring-up/BIST, live FIFO status interrupts, and sticky **Write-1-to-Clear (W1C)** error flags masked by `IRQ_EN`.

---

## Repository Structure

```text
apb-uart-ip/
├── rtl/
│   ├── sync_fifo.v       # Parameterized FWFT synchronous FIFO
│   ├── uart_baud_gen.v   # Programmable 16x oversampling tick generator
│   ├── uart_tx.v         # UART Transmitter FSM (8N1/8E1/8O1/8N2)
│   ├── uart_rx.v         # UART Receiver FSM (2-FF sync + midpoint sampling)
│   └── apb_uart.v        # Top-level AMBA APB3 UART controller
├── tb/
│   └── tb_apb_uart.v     # Self-checking testbench with APB3 BFM (31 tests)
├── Makefile              # One-command simulation, lint, and waveform targets
└── README.md
```

---

## Register Map

All registers are 32-bit word-aligned (byte offsets from base address).

| Offset | Register   | Access | Reset  | Field Description |
|--------|------------|--------|--------|-------------------|
| `0x00` | `CTRL`     | RW     | `0x00` | `[0]` UART_EN, `[1]` TX_EN, `[2]` RX_EN, `[3]` PARITY_EN, `[4]` PARITY_ODD, `[5]` STOP_2BIT, `[6]` LOOPBACK_EN, `[7]` TX_FIFO_CLR (self-clearing), `[8]` RX_FIFO_CLR (self-clearing) |
| `0x04` | `BAUD_DIV` | RW     | `0x00` | `[15:0]` 16× oversampling divider: `baud = f_pclk / (16 * (BAUD_DIV + 1))` |
| `0x08` | `STATUS`   | RO     | `0x05` | `[0]` TX_EMPTY, `[1]` TX_FULL, `[2]` RX_EMPTY, `[3]` RX_FULL, `[4]` TX_BUSY, `[5]` RX_BUSY, `[12:8]` TX_COUNT, `[20:16]` RX_COUNT |
| `0x0C` | `TX_DATA`  | WO     | `0x00` | `[7:0]` Push byte into TX FIFO (ignored when full) |
| `0x10` | `RX_DATA`  | RO     | `0x00` | `[7:0]` Pop byte from RX FIFO (returns `0` when empty) |
| `0x14` | `IRQ_EN`   | RW     | `0x00` | `[0]` TX_EMPTY_IE, `[1]` RX_NOT_EMPTY_IE, `[2]` FRAME_ERR_IE, `[3]` PARITY_ERR_IE, `[4]` OVERRUN_IE |
| `0x18` | `IRQ_STAT` | R/W1C  | `0x01` | `[0]` TX_EMPTY (live), `[1]` RX_NOT_EMPTY (live), `[2]` FRAME_ERR (W1C), `[3]` PARITY_ERR (W1C), `[4]` OVERRUN_ERR (W1C) |

---

## Verification

Verified using Icarus Verilog (`iverilog -g2012 -Wall` + `vvp`) with a self-checking testbench (`tb/tb_apb_uart.v`) implementing an AMBA APB3 Bus Functional Model (BFM) and an external serial bit-banger:

- **Test 1:** Reset defaults, register RW readback, and `PSLVERR` on invalid addresses.
- **Test 2:** Internal loopback (8N1) single-byte transfer and full 16-byte TX/RX FIFO burst integrity.
- **Test 3:** External physical pin loopback across **8E1** (even parity), **8O1** (odd parity), and **8N2** (2 stop bits).
- **Test 4:** Error injection — false-start glitch rejection, parity error, framing error, RX FIFO overrun, and W1C interrupt clearing.
- **Test 5:** Software FIFO soft-flush (`CTRL[8:7]`) and live `TX_EMPTY` / `RX_NOT_EMPTY` interrupt masking.
- **Test 6:** 32-byte randomized stress test with zero data/error mismatches.

**Result:** `31/31 PASSED` with zero compiler warnings.

---

## Quick Start

```bash
# Run full self-checking simulation (31 tests)
make sim

# Run Verilog-2001 RTL lint check
make lint

# Open waveforms in GTKWave
make wave

# Clean build artifacts
make clean
```

---

## License

Licensed under the [MIT License](LICENSE).
