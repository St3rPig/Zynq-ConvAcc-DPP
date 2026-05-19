# Zynq-ConvAcc-DPP

Parameterized INT8 convolution accelerator on ZYNQ xc7z015, achieving
2× DSP efficiency via Dual-Precision Packing (DPP) — two INT8×INT8
multiplications per DSP48E1 with zero computation error.

## Key Features

- **DPP MAC**: 2 INT8 multiplications per DSP48E1 (sign normalisation +
  carry correction, exhaustively verified over 16.7 M input combinations)
- **Parameterized parallelism**: P=1…256 output channels computed in parallel
- **Complete PYNQ flow**: AXI-Lite Python driver, interactive Jupyter demo
- **Hardware verified**: cycle-accurate results on xc7z015 at 50 MHz

## Performance

Test: IC=16, OC=256, H=W=16, 3×3 Conv, stride=1, pad=1 · xc7z015 · 50 MHz

| Config | DSP used | Cycles   | Time (ms) | Throughput     |
|--------|----------|----------|-----------|----------------|
| P=64   | 32 / 160 | 215,041  | 4.30      | 2.194 GMACs/s  |
| P=128  | 64 / 160 | 140,289  | 2.81      | 3.363 GMACs/s  |
| P=256  | 128/ 160 | 102,913  | 2.06      | 4.585 GMACs/s  |

Cycle count only (PS↔PL communication excluded). All values hardware-measured.

## Architecture

```
PS (ARM Cortex-A9)
        │ AXI-Lite  (50 MHz, 6-bit addr)
        ▼
┌───────────────────────────────────┐
│             conv_top              │
│  registers · cycle counter · rst  │
└──────────────┬────────────────────┘
               │
┌──────────────▼────────────────────────────────┐
│            conv_engine_int8                    │
│                                               │
│  ┌──────────┐  ┌──────────┐  ┌────────────┐  │
│  │ P weight │  │  feature │  │    bias    │  │
│  │  BRAMs   │  │   BRAM   │  │  (distrib) │  │
│  └────┬─────┘  └────┬─────┘  └─────┬──────┘  │
│       │             │               │          │
│  ┌────▼─────────────▼────────────┐  │          │
│  │       P/2  ×  dpp_mac         │  │          │
│  │   2 INT8×INT8 per DSP48E1     │  │          │
│  └───────────────┬───────────────┘  │          │
│                  │  P accumulators   │          │
│  ┌───────────────▼───────────────┐  │          │
│  │  + bias  >>>  shift  → clamp  │◄─┘          │
│  └───────────────┬───────────────┘             │
│                  ▼  output BRAM                 │
└────────────────────────────────────────────────┘
```

The FSM per output pixel: `S_IDLE → S_ADDR → S_PIPE → S_MAC(×IC×9) → S_DRAIN → S_DRAIN2 → S_WBACK(×P) → S_DONE`

## Quick Start

**Requirements**: Vivado 2019.1, PYNQ v2.4, xc7z015clg485-2 board

**1. Synthesize and generate bitstream**

Open Vivado 2019.1, create a new project targeting xc7z015clg485-2, add all
files under `rtl/` as sources, create a block design with the ZYNQ7 Processing
System, connect the AXI-Lite interface to `conv_top`, run synthesis and
implementation, and export the bitstream (`.bit`) and hardware handoff (`.hwh`).

**2. Copy to PYNQ board**

```bash
scp conv_acc_dpp_P256.bit conv_acc_dpp_P256.hwh  xilinx@<board-ip>:~/jupyter_notebooks/conv_acc_dpp/
scp driver/conv_acc_driver.py                     xilinx@<board-ip>:~/jupyter_notebooks/conv_acc_dpp/
scp notebooks/conv_acc_demo_dpp.ipynb             xilinx@<board-ip>:~/jupyter_notebooks/conv_acc_dpp/
```

**3. Run on board**

Open `conv_acc_demo_dpp.ipynb` in the PYNQ Jupyter server, run all cells.

## File Structure

```
rtl/
  dpp_mac.v              DPP MAC unit: 2×INT8 per DSP48E1 (fabric carry correction)
  dpp_mac_v2.v           DPP MAC variant: carry correction via DSP48E1 C-port
  conv_engine_int8.v     Parameterized convolution engine + FSM
  conv_top.v             AXI-Lite slave wrapper
  tb_dpp_int8.v          Simulation testbench (Vivado 2019.1)
  tb_dpp_mac_v2.v        Exhaustive testbench for dpp_mac_v2 (requires UNISIM)
driver/
  conv_acc_driver.py     Python MMIO driver (PYNQ)
notebooks/
  conv_acc_demo_dpp.ipynb  Interactive demo + performance analysis
```

## References

[1] J. Li et al., "A 0.6-V 6.4-TOPS/mm² Dual-Precision-Packing CNN Inference
    Accelerator," A-SSCC 2021.

[2] J. Li et al., "A 97.8 GOPS/W FPGA-Based Residual-Block-Aware CNN Accelerator
    Featuring Multi-Clock PW² Pipeline and Adaptive-Resolution Quantization,"
    IEEE TCAS-I, vol. 72, no. 8, Aug. 2025.

