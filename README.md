# Dobosen Control

Control program in English for the **Dobosen DBX-A130 / A130X** aluminium channel letter bender
(serial 3B6D6BA8, 2019) with the **ADTECH ADT-8940A1** motion card. It replaces the Chinese program
`弯字系统ADT_V237.exe` and uses the same PC, card, wiring and calibration.

![Screenshot](docs/screenshot.png)

> In use on the machine since version 1.3. After a new installation do the first run below step by step, with a
> hand at the red emergency stop. The licence USB stick of the original program ("no jms" error) is not needed.

## Install (Windows 7 or XP)

1. Copy the **whole** original folder (`L-3B6D6BA8-Z`, with all subfolders) from the USB stick to the PC.
2. Copy `DobosenControl.exe` into that folder, next to `SysPara`.
3. Close the original program. Never run both at the same time.
4. Start `DobosenControl.exe` and allow it to run as administrator. The card's driver needs that.
5. If the program says that the card driver is not installed, let it start the ADTECH setup (or run
   `B015-ADT-8940A1...\ADT8940A1_setup(English for XP and WIN7).exe` as administrator). Click through it, accept the
   driver warning, **restart the PC**, and start `DobosenControl.exe` again.

At the top right it must say *Machine connected*. If it says *Simulation*, nothing will move, and the message at the
start says why. *More > About* and `DobosenControl.log` show the details.

The calibration is imported by itself. The original files are never changed.

### Why the card needs the right files

ADTECH has three versions of `8940A1.dll`, each with its own driver `adtcard.sys`: for XP, for Windows 7 32 bit and
for Windows 7 64 bit. The `8940A1.dll` next to the original program is the one for XP; on Windows 7 it crashes any
program with exception c0000096. This program looks through the folder and its subfolders and takes the one that
fits (`dll...\Win7\8940A1.dll`), so the files can stay where they are. The matching driver comes from the setup.

## Strip and cut settings

Press **Settings** in the dark bar at the top. Every kind of strip has its own settings; choose the strip in the list
next to the button. *New strip...* copies the present one, so make one for each material you use, for example
"Flat 0.8 x 80". *Flat strip* and *Folded edge strip* come from the original program (groups 1 and 2).

| Setting | What it does |
|---|---|
| Thickness | Places the strip beside the line (see *Strip lies*). |
| Width (letter depth) | The program warns if the cutter does not travel far enough for it. The guides are set by hand. |
| Strip lies | Outside, on or inside the drawn line. Fills in the offset from the thickness. |
| Offset from the line | The same as a number. |
| Extra length per corner | If finished letters are too small or too large by the same amount at every corner. |
| Feed speed | Slower if the strip slips. |
| Cutter travel (down) | How far the cutter moves down across the strip. 178 mm reaches across every width. |
| Cutting speed (down) | Slower for thick or hard material, or if the slot is rough. |
| Passes per slot | Repeats the cut. It does not get deeper, only cleaner. |
| Slot corners sharper than | Corners below this angle are bent instead of slotted. |
| Swing the cutter | Opens the slot wider for sharp corners. Off for flat strip, as delivered. |
| Inside corners | Slotted from the back (the cutter turns by 180 degrees) or from the front. |
| Holes run | Which way round holes are made. Matters for strip with a folded edge. |
| Plexi router bit | Diameter of the round bit that cuts the plexi faces. Makes the strip shorter where the bit leaves a rounding. 0 = off. See below. |
| Bend strength | More than 100 % bends tighter. Best worked out with a test arc. |

**Cut depth has no motor on this machine.** How deep the cutter goes into the metal is set by hand on the cutter.
Set it for every thickness: cut a *Test slot*, fold it, adjust. A thin skin must remain that folds without breaking.

*More > All machine settings (experts)* has the rest: motor scales, speeds, backlash, distance to the bender.

With a folded edge, make one letter with a hole (P, O) and look which way the edge points. If it is wrong on the
hole, change *Holes run*. The corners of the hole are then slotted from the back (step 9 below).

## First run on the machine

Stop at the first step that behaves differently, and note what happened. `DobosenControl.log` records every step.

Choose *Flat strip* first and enter its thickness and width under *Settings*.

1. **No strip, air on, cover closed.** Look at the lamps: pressing the machine's feed button lights *Button*.
2. **Home machine.** Order: cutter up, clamp opens, swing, bender. Each must find its switch and stop.
   If an axis runs the wrong way or into its end: emergency stop.
3. **Clamp** button: the clamp closes and the *Clamped* lamp turns green. Release it again.
4. **Move bender** to 20, then -20, then 0. Check that both directions look right.
5. **Put a strip in**, feed 500 mm and measure. The *Encoder* value should agree. If the length is wrong:
   *Tests > Calibrate feed length*.
6. **Test slot.** Fold it. If it does not fold cleanly or breaks, adjust the cutter depth by hand and repeat.
7. **Tests > Test arc, left bend**, radius 50. Measure the arc on a drawn circle, then *Tests > Enter test arc result*:
   the program corrects the bend strength. Make another arc to check. Then the same with *right bend*.
8. **A square of 100 x 100 mm**, then a letter with curves.
9. **Inside corners** (purple dots) turn the cutter head by 180 degrees to cut from the back. The original
   program does this with your settings, but your last job did not contain one. Try
   *Tests > Turn cutter to the back* without a strip first. If the head cannot turn, set
   *Inside corners* to *from the front*.

## Daily use

1. *Home machine* after switching on, after a stop and after a fault.
2. Choose the kind of strip. Open a DXF or PLT (1 unit = 1 mm, otherwise set *Scale*).
3. Click the contours to make. The numbers show the order. For each piece:
   - **Start:** click a corner. For any other place, right-click the line and choose *Start exactly here*. Round
     letters like O have no corner, so this is how to place their joint.
   - **Direction:** click the green number or its arrow.
   - Right-click also changes which piece comes first. *Reverse* and *Next corner* act on the piece clicked last.
4. Feed the strip until it reaches past the cutter, then *START*.
5. *Pause* waits after the current step. *STOP* or *Esc* stops at once, also while a message is open.

The green button is the next step: first *Home machine*, then *START*. While a job runs everything else is locked. The
part already cut turns green in the drawing, and the bar below the strip shows the progress.

After a job the strip ends at the bender. *Retract strip* pulls it back 303 mm to the cutter.

The STOP button depends on Windows. **In danger use the red button on the machine.**

### Corners that do not fit the plexi

A round router bit leaves a rounding of its own radius in every inside corner of the plexi (and in the corners of
holes). The folded strip cannot go all the way into it, so it has to be shorter there.

- **All of them:** *Settings > Plexi router bit*, enter the diameter of the bit. The program works out each corner from
  its angle: a 6 mm bit takes 1.4 mm out at a right angle, more at sharper corners. Outside corners stay as they are.
- **One corner:** right-click it, *Make this corner shorter...* and enter the mm. This replaces the automatic value;
  0 switches it off for this corner, an empty field brings the automatic value back.

The yellow labels in the drawing show what is taken out, half on each side of the corner. Values entered by hand belong
to the open drawing and are gone when it is opened again.

### What the direction changes

The size stays the same. The direction decides which face of the strip ends up outside: turn it if the painted face or
the folded edge is on the wrong side. Corners are then slotted from the other face, so red dots (front) become purple
(back) and the cutter head turns by 180 degrees. Up to version 2.0 the direction also moved the offset to the other
side of the line, which made turned letters smaller; this is corrected.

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
