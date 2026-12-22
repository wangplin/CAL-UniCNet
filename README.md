# UniCNet

**A unified, cycle-accurate interconnect simulator for composable chiplet systems with UCIe-based D2D modeling and bit-exact multithreaded execution.**

[![IEEE CAL 2026](https://img.shields.io/badge/IEEE%20CAL-2026-00629B.svg)](https://doi.org/10.1109/LCA.2026.3653809)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-blue.svg)](https://en.cppreference.com/w/cpp/17)
[![License: BSD-2-Clause](https://img.shields.io/badge/License-BSD%202--Clause-orange.svg)](LICENSE.md)

---

## Overview

Built on [BookSim 2.0](https://github.com/booksim/booksim2), **UniCNet** provides a cycle-accurate simulation platform whose workflow directly mirrors modular chiplet design and package-level integration. Each chiplet (and optional active interposer) is configured independently with its own topology, router microarchitecture, VC layout, and link width, and then composed into a full multi-chiplet system via a package integration file.

## Highlights & Recent Additions

Beyond the initial IEEE CAL 2026 paper, UniCNet now includes a UCIe-based D2D stack, physical-channel error modeling, and deterministic multithreaded execution:

- **Modular Chiplet Workflow:** Configure heterogeneous chiplets independently (topologies, routers, VCs, and channel widths) and integrate active- or passive-interposer systems via `integration_file`.
- **UCIe-Based D2D Stack:** Extensible `Interface` abstraction across FDI/RDI boundaries:
  - **Protocol:** Cross-width packet repacking with RAW and 256B latency-optimized Flits (UCIe 2.0 Formats 5 & 6).
  - **Adapter:** CRC, Retry Buffer, ACK/NAK, and replay recovery (UCIe 2.0 §3.7–3.8).
  - **PHY & Channel:** Configurable lane/data-rate serialization (`4–64` lanes × `4–32` GT/s) with noise-driven BER bit-error injection.
- **Bit-Exact Multithreaded Simulation:** Accelerate runs with `sim_threads=N` while preserving identical results to serial BookSim 2.0 execution.

## Architecture

```mermaid
flowchart LR
  subgraph TX["TX Path (Chiplet A)"]
    direction TB
    R0["Boundary / Interposer Router"]
    subgraph IF0["UCIeInterface (TX)"]
      direction TB
      P0["UCIeProtocol (TX FIFO / Repack)"]
      subgraph AD0["UCIeAdapter (TX)"]
        direction TB
        AR0["TX Retry Control & Buffer"]
        AP0["TX Packer"]
        AC0["TX CRC-16"]
        AR0 --> AP0
        AP0 --> AC0
      end
      Y0["UCIePhy (TX Serializer / Pipe)"]
      P0 -- "FDI" --> AD0
      AD0 -- "RDI" --> Y0
    end
    R0 -- "Flit" --> P0
    P0 -. "Credit" .-> R0
  end

  CH["PhyChannel (Latency + BER)"]

  subgraph RX["RX Path (Interposer / Chiplet B)"]
    direction BT
    subgraph IF1["UCIeInterface (RX)"]
      direction BT
      Y1["UCIePhy (RX Pipe / Deserializer)"]
      subgraph AD1["UCIeAdapter (RX)"]
        direction BT
        AU1["RX Unpacker"]
        AC1["RX CRC-16"]
        AR1["RX Retry (ACK/NAK, Cancel)"]
        AU1 --> AC1
        AC1 --> AR1
      end
      P1["UCIeProtocol (FDI Pipe / Unpack / RX Buffer)"]
      Y1 -- "RDI" --> AD1
      AD1 -- "FDI / Cancel" --> P1
    end
    R1["Boundary / Interposer Router"]
    P1 -- "Flit" --> R1
    R1 -. "Credit" .-> P1
  end

  TX -- "TX PHY" --> CH
  CH -- "RX PHY" --> RX
```

## Getting Started

### Build

```bash
git clone https://github.com/wangplin/CAL-UniCNet.git UniCNet
cd UniCNet

sudo apt install build-essential flex bison
make -C src -j$(nproc)
```

### Run Examples

```bash
cd configs

# 1. Active / passive multi-chiplet system (direct boundary links)
../src/booksim UniCNet_active.cfg
../src/booksim UniCNet_passive.cfg

# 2. Heterogeneous channel widths (16B / 32B / 64B) with UCIe D2D stack
../src/booksim UniCNet_active_ucie.cfg
../src/booksim UniCNet_passive_ucie.cfg

# 3. Physical-channel noise (BER) triggering real CRC mismatches, NAKs, and replays
../src/booksim UniCNet_active_ucie.cfg phy_sigma_effective=0.118 injection_rate=0.05 sample_period=1000

# 4. Bit-exact multithreaded simulation
../src/booksim UniCNet_active_ucie.cfg sim_threads=4
```

## Key Configuration Parameters

| Category | Parameter | Default | Description |
| :--- | :--- | :---: | :--- |
| **Chiplet System** | `chiplet_configs` | `none` | List of per-chiplet configuration files |
| | `interposer_config` | `""` | Active interposer configuration (empty = passive) |
| | `integration_file` | `""` | Package-level die-to-die link description |
| | `routing_function_chiplet` | `""` | Inter-chiplet routing function (passive mode) |
| **Interface & Width** | `interface` | `none` | D2D interface type (`none`, `ucie`) |
| | `packet_bytes` / `channel_bytes` | `0` / `0` | Packet payload size and per-chiplet flit width (bytes) |
| **UCIe Protocol** | `ucie_flit_format` | `6` | `1`: RAW; `5` / `6`: 256B Latency-Optimized Flit |
| | `tx_protocol_fifo_size` / `rx_protocol_fifo_size` | `8` / `-1` | Protocol FIFO depth (`-1` = unlimited) |
| | `ucie_tx_pipe_delay` / `ucie_rx_pipe_delay` | `0` / `0` | FDI pipeline delay (cycles) |
| **UCIe Adapter** | `ucie_retry_enable` | `1` | Enable CRC + Retry protocol (`0` / `1`) |
| | `ucie_retry_window` / `ucie_retry_buffer_size` | `16` / `32` | Outstanding window and Retry Buffer capacity (256B Flits) |
| | `ucie_retry_buffer_latency` / `ucie_nak_ignore_window` | `3` / `16` | Replay read delay (cycles) and NAK ignore window (Flit Times) |
| **UCIe PHY & Channel** | `ucie_nominal_lanes` / `ucie_active_lanes` | `64` / `64` | Nominal/active lane mode (`8/4..64/32`) |
| | `ucie_data_rate` | `16` | Per-lane rate in GT/s (`4, 8, 12, 16, 24, 32`) |
| | `phy_voltage_swing` / `phy_sigma_effective` | `1.0` / `0.0` | Normalized swing and effective noise $\sigma$ (`0.0` = ideal) |
| **Parallelism** | `sim_threads` | `1` | Worker threads for bit-exact parallel simulation |

## Repository Structure

```text
UniCNet/
├── src/
│   ├── networks/
│   │   ├── chiplet_network     # Modular chiplet topology & package integration
│   │   └── parallel_workers    # Deterministic multithreaded execution engine
│   ├── routers/                # Router, chiplet, boundary, and interposer routers
│   ├── interfaces/
│   │   ├── interface           # Generic D2D interface abstraction & factory
│   │   ├── ucie_interface      # UCIe Protocol/Adapter/PHY integration
│   │   ├── ucie_protocol       # UCIe Protocol layer (FDI)
│   │   ├── ucie_adapter        # UCIe Adapter layer (CRC-16, ACK/NAK, Retry)
│   │   ├── ucie_phy            # UCIe PHY layer (RDI, SerDes)
│   │   ├── ucie_transport      # Extensible transport abstraction
│   │   ├── packet_transport    # Cross-width packet repacking transport
│   │   ├── ucie_retry_buffer   # UCIe Retry Buffer
│   │   ├── ucie_phy_beat       # Physical-beat representation
│   │   ├── ucie_payload        # Payload metadata and span snapshots
│   │   └── ucie_type           # Shared UCIe data types
│   ├── phy_channel.hpp         # Noisy physical channel (erfc BER bit-flip model)
│   ├── object_pool.hpp         # Thread-local object pool with cross-thread recycling
│   ├── allocators/
│   ├── arbiters/
│   └── power/
└── configs/
    ├── UniCNet_{active,passive}{,_ucie}.cfg  # Active/passive systems, with or without UCIe
    ├── chiplet_{0..3}.cfg                    # Per-chiplet network settings
    ├── chiplet_ucie_{16,32,64}.cfg           # Heterogeneous UCIe channel-width variants
    ├── interposer{,_ucie}.cfg                # Interposer settings
    ├── chiplet_file, interposer_file         # Topology descriptions
    └── integration_{active,passive}_file     # Package-level connections
```

## Citation

If you use UniCNet in your research, we would appreciate citing our IEEE CAL paper:

```bibtex
@ARTICLE{11347548,
  author={Wang, Peilin and Wang, Mingyu and Ye, Zhirong and Lu, Tao and Yu, Zhiyi},
  journal={IEEE Computer Architecture Letters},
  title={UniCNet: Unified Cycle-Accurate Simulation for Composable Chiplet Network With Modular Design-Integration Workflow},
  year={2026},
  volume={25},
  number={1},
  pages={37-40},
  doi={10.1109/LCA.2026.3653809}}
```

## References

[1] Nan Jiang, Daniel U. Becker, George Michelogiannakis, James Balfour, Brian Towles, John Kim, and William J. Dally. *A Detailed and Flexible Cycle-Accurate Network-on-Chip Simulator.* In Proceedings of the 2013 IEEE International Symposium on Performance Analysis of Systems and Software (ISPASS), 2013.

[2] BookSim 2.0: https://github.com/booksim/booksim2

## License

UniCNet is licensed under the [BSD 2-Clause License](LICENSE.md).
