# DPP Carry Correction: Why We Deviate from the TCAS-I 2025 Formula

## Background

The Dual-Precision Packing (DPP) technique computes two INT8 multiplications in one
DSP48E1 by packing both weight operands into a single wide multiplier input:

```
A_packed = { A1_n[7], A1_n[7:0], 8'b0, A2_n[7:0] }   (25 bits, signed)
B_val    = sign_extend_18(W_n)
```

The 32-bit product window `O = (A_packed * B_val)[31:0]` holds:

```
O[31:16]  =  A1_n × W_n  +  floor( (A2_n × W_n) / 2^16 )
O[15:0]   =  (A2_n × W_n) mod 2^16
```

Because A2_n is guaranteed non-negative by sign normalisation, and
`|A2_n × W_n| ≤ 127 × 127 = 16129 < 2^15`, the lower product fits
exactly in 16 signed bits, so `O[15]` is exactly the sign bit of `A2_n × W_n`.

**The carry correction** subtracts the borrow that leaked from the lower
product into the upper product:

```
Y1_correct = O[31:16] − floor( (A2_n × W_n) / 2^16 )
           = O[31:16] − (−1  if A2_n × W_n < 0, else 0)
           = O[31:16] +  O[15]
```

This is exactly V1's line: `Y1_corr = Y1_raw + {{15{1'b0}}, O[15]}`.

---

## The Paper's Product Compensator Formula

The TCAS-I 2025 paper (Li et al.) describes a **Product Compensator** for
the C-port variant.  For SIGN=1 (signed × signed), Table II states:

```
compensate_bit = W1[MSB] XOR A1[MSB]
```

where `A1` is the lower-slot operand and `W1` is the shared feature.

After sign normalisation in this project's naming: `A2_n` is the lower-slot
operand (`A2_n[7] = 0` always) and `W_n` is the shared feature.  Substituting:

```
compensate_bit = W_n[7] XOR A2_n[7] = W_n[7] XOR 0 = W_n[7]
```

So the paper's formula reduces to: **compensate whenever W is negative**.

---

## Where the Paper's Formula Fails

The formula `W_n[7]` predicts the sign of `A2_n × W_n` from `W_n`'s sign bit
alone.  This prediction is **wrong when `A2_n = 0`**:

| A2_n | W_n | Paper formula | Correct O[15] | Error |
|------|-----|---------------|---------------|-------|
| 0    | < 0 | 1 (compensate)| 0 (no correction) | +1 to Y1 |
| > 0  | < 0 | 1 (compensate)| 1 (compensate)    | ✓ |
| any  | ≥ 0 | 0 (no comp.)  | 0 (no correction) | ✓ |

When `A2_n = 0`, the lower product is 0 regardless of `W_n`.  There is no
borrow, so `O[15] = 0`.  The paper's formula erroneously sets
`compensate_bit = 1`, adding `2^16` to the product.  This increments `Y1`
by 1 above the correct value.

**A2_n = 0 is not a rare edge case.**  It occurs whenever:
- `a2 = 0` (exact zero weight), **or**
- `swapped = 1` and `a1 = 0` (zero weight in the swapped upper channel)

Zero weights appear throughout trained neural networks, so this error is
observable in practice, not theoretical.

---

## Our Fix: Strict Equivalence

The correct signal to place in the C port is exactly `O[15]` — the sign bit
of the lower product — computed *before* the multiply completes.  Since
`A2_n ≥ 0` always, the sign of `A2_n × W_n` is:

```
negative  iff  A2_n > 0  AND  W_n < 0
```

Both conditions are available combinatorially before the DSP multiply:

```verilog
compensate_bit = (A2_n != 8'b0) & W_n[7];
```

The implementation cost is one 8-input OR gate (checking `A2_n != 0`), which
Xilinx Vivado maps to a single 6-LUT.  This is negligible on any target device.

### Proof of Strict Equivalence

Let `q = A2_n * W_n`.  We need to show:
`compensate_bit == O[15]` for all inputs.

- **Case A2_n = 0:** `q = 0`, `O[15] = 0`, `compensate_bit = 0`. ✓
- **Case A2_n > 0, W_n ≥ 0:** `q ≥ 0`, `O[15] = 0`, `compensate_bit = 0`. ✓
- **Case A2_n > 0, W_n < 0:** `q < 0`, `O[15] = 1`, `compensate_bit = 1`. ✓

All three cases match.  V2 is provably equivalent to V1 for all inputs.

---

## Possible Explanation for the Paper's Formula

The TCAS-I 2025 paper may describe a packing scheme where the lower-slot
operand is **not sign-normalised** before packing, and is treated as unsigned.
In that scheme, when both weights are negative the compensation logic differs.
This project's `dpp_mac.v` uses sign normalisation (which allows handling
signed weights cleanly but guarantees `A2_n ≥ 0`), creating the specific
edge case where the formulas diverge.

The paper's formula `W_n[7]` is a correct *sufficient condition* for
compensation under certain assumptions, but it is not a necessary condition
when `A2_n = 0`.  Under those assumptions the paper may still achieve zero
error, but our implementation cannot use those assumptions because it
guarantees sign normalisation.

---

## Summary

| Property | Paper formula `W_n[7]` | Strict formula `(A2_n!=0)&W_n[7]` |
|---|---|---|
| Matches V1 for all inputs | No (+1 error when A2_n=0, W<0) | **Yes** |
| Extra hardware | None | One 6-LUT (OR8) |
| Exhaustive test passes | No | **Yes** |
| Recommended | No | **Yes** |
