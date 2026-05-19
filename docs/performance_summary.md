# Performance Summary

Hardware platform: xc7z015clg485-2 (ZYNQ-7015), 50 MHz, PYNQ v2.4  
Test configuration: IC=16, OC=256, H=W=16, 3×3 Conv, stride=1, pad=1  
All values are hardware-measured on PYNQ, not simulation estimates.

## Cycle Count and Throughput

| Config | DSP used | Measured cycles | Time (ms) | Throughput     |
|--------|----------|-----------------|-----------|----------------|
| P=64   | 32       | 215,041         | 4.30      | 2.194 GMACs/s  |
| P=128  | 64       | 140,289         | 2.81      | 3.363 GMACs/s  |
| P=256  | 128      | 102,913         | 2.06      | 4.585 GMACs/s  |

DSP count = P/2 because DPP packs 2 INT8 multiplications per DSP48E1.  
P=256 uses 128 DSPs out of the 160 available on xc7z015.

## Theoretical vs Measured

Per output pixel: `S_ADDR(1) + S_PIPE(1) + S_MAC(IC×9-1) + S_DRAIN(1) + S_DRAIN2(1) + S_WBACK(P) = IC×9 + P + 2`

| P   | Theory cycles | Measured | Efficiency |
|-----|--------------|----------|------------|
| 64  | 213,760      | 215,041  | 99.4%      |
| 128 | 139,264      | 140,289  | 99.3%      |
| 256 | 100,352      | 102,913  | 97.5%      |

## DPP DSP Efficiency vs Standard INT8

| Scheme          | Multiplications per DSP | Notes                         |
|-----------------|-------------------------|-------------------------------|
| Standard INT8   | 1                       | One 8×8 multiply per DSP      |
| DPP (this work) | 2                       | Two 8×8 per DSP, zero error   |

The DPP approach requires sign normalisation and carry correction logic
(implemented in `rtl/dpp_mac.v`) to achieve zero computation error for
all signed INT8 inputs (verified exhaustively over 16.5 million cases).
