# Tracking Parameter Baseline

> Extracted from `Hardware/IR_Grayscale8.c` at commit restoring stable OVL baseline.
> All values confirmed from source. Do not edit based on memory.

## Run_Mode → Function Mapping

| Run_Mode | Function | OLED | File:Line |
|----------|----------|------|-----------|
| 1 | `Gray8_LineTrack()` | IRF | `IR_Grayscale8.c:833` |
| 2 | `Gray8_OvalTrack_V2()` | OVL | `IR_Grayscale8.c:1908` |
| 0 | `Get_RC()` | APP | `control.c:376` |

Dispatch: `control.c:375-379`. Run_Mode init=1 (`control.c:166`), toggled by K2 double-click while stopped (`control.c:361-362`).

## Gray8_LineTrack (IRF TRACK, Run_Mode=1)

### Speed Parameters

| Parameter | Value | File:Line |
|-----------|-------|-----------|
| SPEED_CENTER | 238.0f | `IR_Grayscale8.c:159` |
| SPEED_NEAR_CENTER | 190.0f | `IR_Grayscale8.c:160` |
| SPEED_MEDIUM | 140.0f | `IR_Grayscale8.c:161` |
| SPEED_STRAIGHT_CRUISE | 258.0f | `IR_Grayscale8.c:165` |
| SPEED_SHARP_ENTRY | 86.0f | `IR_Grayscale8.c:171` |
| SPEED_SHARP_DEEP | 88.0f | `IR_Grayscale8.c:172` |
| SPEED_SHARP_ENTRY_DUAL | 110.0f | `IR_Grayscale8.c:173` |
| SPEED_SHARP_DEEP_DUAL | 110.0f | `IR_Grayscale8.c:174` |
| SPEED_REACQUIRE | 70.0f | `IR_Grayscale8.c:168` |

### PD & Correction

| Parameter | Value | File:Line |
|-----------|-------|-----------|
| GRAY_KP_TRACK | 14.0f | `IR_Grayscale8.c:144` |
| GRAY_KD_TRACK | **3.5f** | `IR_Grayscale8.c:1264` |
| GRAY_KD_MAX | 10.0f | `IR_Grayscale8.c:1265` |
| GRAY_CORRECTION_POLARITY | 1.0f | `IR_Grayscale8.c:246` |
| GAIN_CENTER | 1.0f | `IR_Grayscale8.c:177` |
| GAIN_NEAR_CENTER | 1.0f | `IR_Grayscale8.c:178` |
| GAIN_MEDIUM | 1.25f | `IR_Grayscale8.c:179` |
| GAIN_SHARP_ENTRY | 1.4f | `IR_Grayscale8.c:180` |
| GAIN_SHARP_DEEP | 1.5f | `IR_Grayscale8.c:181` |

### Correction Limits

| Parameter | Value | File:Line |
|-----------|-------|-----------|
| GRAY_SAFE_MAX_CORRECT (CENTER) | 33.0f | `IR_Grayscale8.c:146` |
| MAX_CORRECT_CENTER | 25.0f | `IR_Grayscale8.c:184` |
| MAX_CORRECT_NEAR_CENTER | 18.0f | `IR_Grayscale8.c:185` |
| MAX_CORRECT_MEDIUM | 38.0f | `IR_Grayscale8.c:186` |
| MAX_CORRECT_SHARP_ENTRY | 56.0f | `IR_Grayscale8.c:187` |
| MAX_CORRECT_SHARP_DEEP | 73.0f | `IR_Grayscale8.c:188` |

### Inner Wheel Minimum

| Parameter | Value | File:Line |
|-----------|-------|-----------|
| CURVE_INNER_MIN_NORMAL | 15.0f | `IR_Grayscale8.c:191` |
| CURVE_INNER_MIN_ENTRY | 30.0f | `IR_Grayscale8.c:192` |
| CURVE_INNER_MIN_DEEP | 15.0f | `IR_Grayscale8.c:193` |

### SLEW

| Parameter | Value | File:Line |
|-----------|-------|-----------|
| SLEW_DOWN_NORMAL | 8.0f | `IR_Grayscale8.c:201` |
| SLEW_UP_NORMAL | 4.0f | `IR_Grayscale8.c:202` |
| SLEW_DOWN_SHARP | 10.0f | `IR_Grayscale8.c:203` |
| SLEW_UP_SHARP | 4.0f | `IR_Grayscale8.c:204` |
| SLEW_UP_MEDIUM_RECOVERY | 6.0f | `IR_Grayscale8.c:207` |

### CENTER Exit Hysteresis

- 5 samples (25ms) continuous NEAR required to exit CENTER (`IR_Grayscale8.c:1023-1038`)
- MEDIUM/SHARP/lost/corner bypass immediately

### Wheel Target Formula

Single-sided correction: outer wheel = dyn_base, inner wheel = dyn_base - |correction|.
Both capped at dyn_base (line 1430-1431) and inner_min.

### Note on GRAY_KD_TRACK

**GRAY_KD_TRACK=3.5 applies ONLY to Gray8_LineTrack (IRF TRACK, Run_Mode=1).**
It does NOT affect Gray8_OvalTrack_V2 (OVL, Run_Mode=2).

## Gray8_OvalTrack_V2 (OVL Ellipse, Run_Mode=2)

### Speed Anchors (Continuous Interpolation)

| Abs Error (\|e\|) | Speed | File:Line |
|-------------------|-------|-----------|
| 0 | 225.0f | `IR_Grayscale8.c:2181` |
| 2.0 (err_x10=20) | 200.0f | `IR_Grayscale8.c:2179` |
| 4.0 (err_x10=40) | 168.0f | `IR_Grayscale8.c:2177` |
| ≥6.0 (err_x10≥60) | 130.0f | `IR_Grayscale8.c:2175` |

Interpolation: linear between anchors. `IR_Grayscale8.c:2173-2182`.

### base_cmd Slew

| Direction | Max Change per Sample | File:Line |
|-----------|----------------------|-----------|
| Down (slower) | 15.0f | `IR_Grayscale8.c:2186-2188` |
| Up (faster) | 5.0f | `IR_Grayscale8.c:2189-2192` |

### KP (Zoned kp_eff)

| \|error_x10\| | kp_eff | File:Line |
|-------------|--------|-----------|
| ≤ 20 | 4.37f (0.95×4.6) | `IR_Grayscale8.c:2109` |
| 20 < x < 50 | 4.37 + (x-20)×1.63/30 | `IR_Grayscale8.c:2110-2111` |
| ≥ 50 | 6.0f | `IR_Grayscale8.c:2112-2113` |

Formula: `correction = kp_eff × error_x10/10.0 + d_filtered` (`IR_Grayscale8.c:2115`).

### KD (Zoned kd_eff)

| \|error_x10\| | kd_eff | File:Line |
|-------------|--------|-----------|
| ≤ 20 | 0.35f | `IR_Grayscale8.c:2088` |
| 20 < x < 50 | 0.35 - (x-20)×0.05/30 | `IR_Grayscale8.c:2089-2090` |
| ≥ 50 | 0.30f | `IR_Grayscale8.c:2091-2092` |

D-filter: `d_filtered += 0.25 × (d_raw - d_filtered)` (`IR_Grayscale8.c:2099`).

### Constants

| Parameter | Value | File:Line |
|-----------|-------|-----------|
| OVAL_KP | 6.0f | `IR_Grayscale8.c:1719` |
| OVAL_KD | 0.3f | `IR_Grayscale8.c:1720` |
| OVAL_MAX_CORRECTION | 80.0f | `IR_Grayscale8.c:1721` |
| OVAL_LOST_SPEED | 70.0f | `IR_Grayscale8.c:1723` |
| OVAL_RAMP_UP | 3.0f | `IR_Grayscale8.c:1725` |
| OVAL_RAMP_DOWN | 6.0f | `IR_Grayscale8.c:1726` |
| OVAL_EXTREME_OUTER_BOOST | 12.0f | `IR_Grayscale8.c:1728` |
| OVAL_LOST_CYCLES | 40 | `IR_Grayscale8.c:1724` |

### Wheel Target Formula

Symmetric: `left = base_cmd + correction`, `right = base_cmd - correction` (`IR_Grayscale8.c:2141-2142`).
Single X1/X8 outer boost: +12 to outer wheel (`IR_Grayscale8.c:2146-2160`).

### Error Mapping

```
gray_weights = {-7,-5,-3,-1,+1,+3,+5,+7}  (IR_Grayscale8.c:256)
error_x10 = weighted_sum × 10 / active_count  (range -70 to +70)
abs_err = |error_x10| / 10.0  (|e| in formulas above)
```

Physical: probe[0]=leftmost, probe[7]=rightmost. error_x10<0 → line on left → turn left.

### Motor Mapping

MotorA = physical LEFT wheel, MotorB = physical RIGHT wheel.
`MotorA.Target_Encoder = left_target × 0.001` (`IR_Grayscale8.c:2200`).
`MotorB.Target_Encoder = right_target × 0.001` (`IR_Grayscale8.c:2201`).

### Control Period

5ms (TIMG0 periodic ISR, `control.c:328`).

## Shared Infrastructure

Both functions share:
- `Gray8_ReadAll()` sensor reading (`IR_Grayscale8.c:723`)
- `MotorA/MotorB.Target_Encoder` motor output
- `gray_track_left_cmd/right_cmd/correction` diagnostics
- Speed PI, PWM, encoder mapping (in `control.c`)

## Verification Status

- IRF TRACK: KD=3.5 tested; straight-line weaving reduced but not eliminated. CENTER D-blocked (line 1277).
- OVL: **Rolled back** from unstable 235/210/180/150 + kp_eff 7.5/7.0 to stable 225/200/168/130 + kp_eff 4.37→6.0.
- **OVL stable baseline has NOT been re-verified on track since rollback.**
