# Honda Bosch predictive PT-bus steering bypass (WIP)

Base stack (the previously tested slowsteer1 combination):

| Repo | Base commit |
|---|---|
| `mvl-boston/openpilot` | `926a1c0429f9732fd8d26acfb1bade84b85640c7` |
| `nkgilley/opendbc` | `8e241edd9252553efef08b8385802024e833b937` |
| `nkgilley/panda` | `8639e863f6511fadbe319551f43af0f289704d0d` |

## What changed

The original bypass fires its direct-to-EPS `STEERING_CONTROL` (0xE4) on the powertrain
bus a fixed delay *after* the radar's frame, then stamps `radar_counter + 1`. That is a
reactive race: when the radar's next frame lands inside the delay window, the radar wins
and the EPS ignores us. This change adds a predictive mode that fires just *before* the
radar's next slot instead.

1. **opendbc `car/honda/values.py`**
   - `HondaFlags.BOSCH_PT_STEER_PREDICTIVE` (65536)
   - `HondaSafetyFlags.BOSCH_PT_STEER_PREDICTIVE` (512)
   - `ACURA_TLX_2G` now opts into the predictive flag (it still carries the PT-bypass
     machinery; only the firmware timing differs).

2. **opendbc `car/honda/interface.py`**
   - the predictive flag sets safety param 512 with stock ACC (and the 3.5 mph floor,
     same as the existing PT-bypass flag).
   - with openpilot longitudinal, neither param is set.

3. **opendbc `car/honda/carcontroller.py`**
   - required ramp fix: keep accumulating `last_torque` while the PT bypass is
     intentionally requesting torque (`CC.latActive && vEgo < 21 m/s`), not only while
     `STEER_CONTROL_ACTIVE` is true. Without this the command is stuck near 76 counts.

4. **opendbc `safety/modes/honda.h`**
   - accepts safety param 512 and grants the same TX rights as param 256
     (`0xE4` on bus 0 and bus 1).

5. **panda `board/drivers/can_common.h`**
   - required delay patch: `HONDA_PT_STEER_BYPASS_DELAY_US` 5000 -> 1000 for the legacy
     post-RX path.
   - new predictive scheduler (param 512): estimates the radar's 100 Hz period from
     counter-advancing `0xE4` RX frames and fires at
     `last_rx + period - HONDA_PT_STEER_LEAD_US` (400 us nominal, so the radar's
     controller sees the bus busy and defers).
   - the phase reference is anchored to the intended slot when the radar's copy arrives
     right after ours, so the arbitration retry does not push the model late.
   - lead feedback from `STEER_STATUS.STEER_CONTROL_ACTIVE` (`0x18F` bit 4.3): when we
     are requesting torque and the EPS is inactive, fire earlier (+50 us); when winning,
     recede slowly (-5 us). Clamped to 300..2500 us.

The proven param-256 path is unchanged apart from the 1 ms delay.

## Camera counter alignment mode (route 0000001b follow-up)

The predictive PT-bus mode still lost at low speed: the radar re-authors its bus-1 `0xE4` from the
camera's bus-2 standby frame (`request=0`), and the EPS follows the radar. Route `0000001b` showed
that at highway the radar relays openpilot's bus-0 frame when its counter matches the camera's
(`OUR - CAM = 0`). This mode pins the bus-0 counter to the camera's:

- `HondaFlags.BOSCH_CAMERA_STEER_ALIGN` (1 << 17), enabled on `ACURA_TLX_2G` in place of the PT flags.
- `carstate.py` parses the camera's bus-2 `STEERING_CONTROL` counter.
- `carcontroller.py` sends the bus-0 `STEERING_CONTROL` from a dedicated packer with that counter.
- No bus-1 injection and no new safety param (stock `0xE4`-on-bus-0 TX rights only).

Test: if the radar's bus-1 frame flips to `request=1` below ~45 mph, the hand-off is confirmed.
If it stays `0`, the radar has a hard speed gate and the next step is replacing/blocking the camera's
frame at the radar input.

## Route 0000001c/1d results — camera alignment does not work

- `0000001c`: predictive build (`flags 68101`, `safety 512`) — EPS active ~1 %.
- `0000001d`: camera-align build (`flags 133637`, `safety 0`) — the radar's bus-1 `0xE4` stayed
  `request=0` on all 5,827 / 5,128 frames, EPS active **0 %**, steering angle frozen.

The pinned bus-0 counter was `OUR-CAM = 3` (pinned to the *last seen* camera counter, one tick
behind), but the decisive result is that the radar never relays regardless of counter. It is a hard
low-speed LKAS gate.

Conclusion: the **PT-bus bypass with the 1 ms post-radar delay + ramp fix** is the only mode with
observed low-speed steering (segment `0000000c`: EPS 100 %, angle tracks the command at 14-26 mph).
The TLX was reverted to `BOSCH_PT_STEER_BYPASS`; the camera-align code remains but is not enabled.
Remaining limit is TLX EPS authority on sharp/high-torque inputs, not the counter.

## TJA investigation (routes 0000000e-00000012)

TJA was enabled on those routes (`BOSCH_TJA_CONTROL`, flags `39429`). Scanning every segment found
**no `FAULT_1` / `TMP_FAULT`**. The "LKAS Fault: Restart the car to engage" was `TJA_LOW_SPEED_LOCKOUT`
(status 1) being classified as a **permanent** fault: `carstate.py` whitelisted that state only for
the MDX. It appears at standstill/low speed even with `STEER_DOWN_TO_ZERO=0` and lateral inactive, so
it is a normal EPS state, not a hardware fault.

Fix applied: `TJA_LOW_SPEED_LOCKOUT` is no longer a permanent fault on any `BOSCH_TJA_CONTROL` car,
and `BOSCH_TJA_CONTROL` is re-enabled on the TLX. This lets TJA be tested without the car latching a
fault. Whether TJA lifts the ~15 mph EPS floor is the open question — the earlier TJA logs never got a
clean engaged low-speed window because the false fault aborted it.

Test: low speed, engaged, hands off. If `STEER_CONTROL_ACTIVE=1` below ~15 mph with
`STEER_DOWN_TO_ZERO=1`, TJA works. If it stays 0, this TLX EPS does not support low-speed TJA.

### TJA bit was being clobbered by the PT-bypass counter stamp

Route `0000001e` showed TJA does lift the floor (EPS 49 % at 10-15 mph, 80 % at 15-20), but the EPS
alternated active/inactive every frame (avg run 1.37, counter parity bias). The frame dump showed our
bus-0 frame with `STEER_DOWN_TO_ZERO=1` and the radar's forwarded frame with `=1`, but our bus-1
injection had `=0`: the panda's counter rewrite did `out.data[4] = next_cnt << 4`, clearing bits 6-7.
Fixed to preserve `0xC0` (TJA + haptic) and only replace the counter. This makes the TJA request
consistent across both frames.

### TJA bit gated to low speed

The factory dash shows hollow lane lines below ~45 mph and solid at 45+, i.e. the camera has its own
~45 mph LKAS gate. Running `STEER_DOWN_TO_ZERO` at highway made high speed feel less reliable than the
pre-TJA build. The bit is now only asserted below 20 m/s (~45 mph); above that the car runs the
normal radar-relay path (0c behavior).

### Counter parity: the EPS accepts only one parity

Route `0000001f` (after the bit fix) showed a clean 50 % split: EPS active when the injected counter
was odd, inactive when even. The firmware forced `radar + 1`, so half the frames were the wrong
parity. The host `RadarSteerBypass` phase model already picks `+1` vs `+2` from EPS feedback; the
firmware was overwriting it. Non-predictive mode now keeps the host's packed counter and checksum
(only the predictive path still stamps `radar + 1`).

## Radar-input MITM

The PT-bus injection always competes with the radar's `req=0` copy below ~45 mph. This mode uses the
existing camera harness instead: while openpilot is laterally active, the panda drops the camera's
`0xE4` from bus 2 -> bus 0 (safety forward hook), so the radar only sees and re-authors openpilot's
bus-0 `STEERING_CONTROL`. No bus-1 injection and no new TX rights.

- `HondaFlags.BOSCH_RADAR_INPUT_MITM` (1 << 18), safety param 1024.
- `honda_bosch_fwd_hook` blocks `(bus_num == 2, addr == 0xE4)` while `controls_allowed_lateral`.
- TLX flags: `BOSCH_ALT_RADAR | BOSCH_TJA_CONTROL | BOSCH_RADAR_INPUT_MITM`.

If the radar relays our `req=1` below 45 mph, bus 1 carries one clean frame and the 50% race disappears.
If it still carries `req=0`, the radar has a hard speed gate and this path is also closed.

**Result (route `00000024`):** with the camera's `0xE4` blocked, the radar still output `req=0` on all
5,837/6,000 bus-1 frames and EPS stayed at 0 %, with no fault. The gate is internal to the radar and
does not depend on its input. MITM is a dead end on the TLX; the TLX was reverted to
`BOSCH_TJA_CONTROL | BOSCH_PT_STEER_BYPASS`.

## Default build + CONTROL_STATE = 2

TLX is back to `BOSCH_ALT_RADAR | BOSCH_PT_STEER_BYPASS` (no TJA, no MITM, no camera-align). The host
`RadarSteerBypass` counter is authoritative; the ramp fix and 1 ms post-radar PT injection remain.

New experiment: the steering frames now send `CONTROL_STATE = 2` (`lka_active`) while active and `1`
(`standby`) when not, instead of `0` (`init`). This tests whether the EPS grants a different authority
map when the frame declares LKA active.

## Enable / revert

Predictive is selected per-platform by `HondaFlags.BOSCH_PT_STEER_PREDICTIVE` in
`opendbc/car/honda/values.py`. To fall back to the tested reactive path for the TLX,
change the `ACURA_TLX_2G` flags back to:

```python
flags=HondaFlags.BOSCH_ALT_RADAR | HondaFlags.BOSCH_PT_STEER_BYPASS,
```

and rebuild both opendbc and the panda firmware.

## First test (parked, then closed course only)

1. Parked, ignition on, radar alive: capture 0xE4 on bus 0/1/2 for 30 s and confirm the
   radar's period and counter cadence. `race_analysis.py` already classifies TX-vs-radar
   ordering.
2. Confirm panda health (`p.health()`) shows no bus errors with predictive enabled.
   Too small a lead shows up as **error frames**, not lost arbitration.
3. Closed course, no traffic: start at ~25 mph, verify `STEER_STATUS.STEER_CONTROL_ACTIVE`
   stays high in hands-off stretches at high torque (the old 40-10% acceptance band).
4. Any `steerUnavailable` / "LKAS Fault: Restart the car to engage" is a stop signal.

## Safety notes

- This only changes *when* the existing bypass frame is transmitted; it does not add new
  message IDs or touch ACC/AEB behaviour.
- The AEB-preserving end state (replace only longitudinal while leaving the radar's
  CMBS/AEB stream alive) is **not** implemented here. It needs the selective-MITM/fwd
  work and a separate validation pass.
- Closed course, no traffic. Keep the rollback path (`touch /data/slowsteer-rollback`) ready.
