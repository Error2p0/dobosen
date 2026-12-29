# Dobosen Control

Control program in English for the **Dobosen DBX-A130 / A130X** aluminium channel letter bender
(serial 3B6D6BA8, 2019) with the **ADTECH ADT-8940A1** motion card. It replaces the Chinese program
`弯字系统ADT_V237.exe` and uses the same PC, card, wiring and calibration.

> **Not yet tried on the real machine.** It was tested against a simulated machine and against the last
> job of the original program. The licence USB stick of the original program ("no jms" error) is not needed.
> Do the first run below step by step, with a hand at the red emergency stop.

## Install (Windows 7 or XP)

1. Copy the **whole** original folder (`L-3B6D6BA8-Z`, with all subfolders) from the USB stick to the PC.
2. Copy `DobosenControl.exe` into that folder, next to `SysPara`.
3. Close the original program. Never run both at the same time.
4. Start `DobosenControl.exe` and allow it to run as administrator. The card's driver needs that.
5. If the program says that the card driver is not installed, let it start the ADTECH setup (or run
   `B015-ADT-8940A1...\ADT8940A1_setup(English for XP and WIN7).exe` as administrator). Click through it, accept the
   driver warning, **restart the PC**, and start `DobosenControl.exe` again.

At the bottom left it must say `Machine: ADT-8940A1 card ...`. If it says `SIMULATION`, nothing will move, and the
message at the start says why. *Help > About* and `DobosenControl.log` show the details.

The calibration is imported by itself. The original files are never changed.

### Why the card needs the right files

ADTECH has three versions of `8940A1.dll`, each with its own driver `adtcard.sys`: for XP, for Windows 7 32 bit and
for Windows 7 64 bit. The `8940A1.dll` next to the original program is the one for XP; on Windows 7 it crashes any
program with exception c0000096. This program looks through the folder and its subfolders and takes the one that
fits (`dll...\Win7\8940A1.dll`), so the files can stay where they are. The matching driver comes from the setup.

## Flat strip and folded edge strip

Choose the strip at the top right. Each kind has its own slot, offset and bend strength settings, taken from
the original program's groups 1 (平板, flat) and 2 (边带, strip with edge). Feed calibration and bend table are
shared.

| | Flat strip | Folded edge strip |
|---|---|---|
| Slot | straight, no cutter swing | cutter swings to suit the corner |
| Contour offset | 0 mm | 0.6 mm |

With a folded edge, make one letter with a hole (P, O) and look which way the edge points. If it is wrong on the
hole, select the hole and press *Reverse direction*, or set *Holes* to 1 in the settings. The corners of the hole
are then slotted from the back (step 9 below).

## First run on the machine

Stop at the first step that behaves differently, and note what happened. `DobosenControl.log` records every step.

Choose *Flat strip* first.

1. **No strip, air on, cover closed.** Look at the lamps: pressing the machine's feed button lights *Button*.
2. **Home machine.** Order: cutter up, clamp opens, swing, bender. Each must find its switch and stop.
   If an axis runs the wrong way or into its end: emergency stop.
3. **Clamp** button: the clamp closes and the *Clamped* lamp turns green. Release it again.
4. **Move bender** to 20, then -20, then 0. Check that both directions look right.
5. **Put a strip in**, feed 500 mm and measure. The *Encoder* value should agree. If the length is wrong:
   *Settings > Calibrate feed*.
6. **Test slot.** Check the depth. Depth is *Slot depth, front* in the settings (178 = full stroke).
7. **Test > Test arc**, radius 50. Compare with a drawn circle. If the bend is too weak or too strong, change
   *Bend strength (continuous)* in small steps (0.95, 1.05), or edit the bend table.
8. **A square of 100 x 100 mm**, then a letter with curves.
9. **Inside corners** (purple dots) turn the cutter head by 180 degrees to cut from the back. The original
   program does this with your settings, but your last job did not contain one. Try
   *Test > Turn cutter to the back* without a strip first. If the head cannot turn, set
   *Inside corners* to 1 (cut from the front).

## Daily use

1. *Home machine* after switching on, after a stop and after a fault.
2. Choose the kind of strip. Open a DXF or PLT (1 unit = 1 mm, otherwise set *Scale*).
3. Click the contours to make. The numbers show the order. Right-click sets the start point.
4. Feed the strip until it reaches past the cutter, then *START*.
5. *Pause* waits after the current step. *STOP* or *Esc* stops at once.

After a job the strip ends at the bender. *Retract strip* pulls it back 303 mm to the cutter.

The STOP button depends on Windows. **In danger use the red button on the machine.**

## What the program checks

- No feeding while the cutter is down or the clamp is closed.
- The cutter goes down only when the clamp reports closed and the cutter motor runs.
- Before every cut the strip position is corrected from the encoder. A large difference stops the job.
- An axis that stops early (limit, switch) stops the job.
- After a stop the clamp stays closed if the cutter may still be in the strip. *Home machine* frees it.

## Limits

- DXF: lines, arcs, circles, ellipses, polylines, splines. Blocks, texts and hatches are ignored (explode them
  first). AI files are not read; save them as DXF.
- Curves tighter than 8 mm radius are outside the bend table. Fillets below 4 mm are made as slotted corners.
- The program drives the A130X as delivered: motor lift, double bender, roller feed. Other options are refused.

## The Chinese labels and files

| Chinese | Meaning | | Chinese | Meaning |
|---|---|---|---|---|
| 摆刀 | cutter swing (axis A) | | 电磁阀 | solenoid valve (clamp) |
| 送料 | strip feed (axis X) | | 直流电机 / 铣刀 | cutter motor |
| 升降 | cutter lift (axis Z) | | 夹具 | clamp sensor |
| 折弯 | bender (axis Y) | | 原点 | home switch |
| 进料 / 退料 | feed / pull back | | 备用 | spare |

| File on the USB stick | What it is |
|---|---|
| `弯字系统ADT_V237.exe` | the original control program |
| `SysPara\SYS_n.ini` | machine parameters, group n+1 |
| `SysPara\wanfubiaoP_n / N_n.ini` | bend tables: bender angle, radius |
| `SysPara\pfjj_n.ini` | point spacing by radius |
| `ParaGroup.ini` | selected parameter group and bend table |
| `G5.dat`, `CtrP.dat`, `PointFor*.dat` | last job |
| `B015-ADT-8940A1系列...` | driver, manual and examples of the motion card |
| `dll文件` | card library for XP and Windows 7 |

## Development

`make test` builds and runs the tests on Linux (`make -j4 test` in parallel). `make` builds the EXE with
MinGW-w64; `python3 tests/check_xp.py dist/DobosenControl.exe` checks that it still runs on Windows XP.
`docs/machine.md` describes the machine as found in the original program.
