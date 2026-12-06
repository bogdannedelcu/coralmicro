# EXP-s288: PX4 pose stream rate on the SentAI link (TELEM2)

Date: 2026-12-06. Board 58eb, PX4 FMUK66-E in HIL, optical HIL rig. Builds 1953-1955.

## Why

The SD recorder of EXP-s287 stamps every camera frame with the pose the board holds and with the tick of
that pose. Flight `sd_s1` (4579 frames per camera, 619 s) showed that the board received a new
LOCAL_POSITION_NED only every 326 ms (median, 3.1 Hz); the pose was 163 ms old at the frame on average
and up to 350 ms. The mapping task runs at 10-20 Hz, so it worked on stale positions.

## What was found

PX4 parameters read over the autopilot's USB port (Unreal stopped, `px4_param.py get ...`):

| Parameter | Before | After |
|---|---|---|
| MAV_1_CONFIG | 102 (TELEM2) | unchanged |
| MAV_1_MODE | 2 (Onboard) | unchanged |
| MAV_1_RATE | 0 (automatic, half of the port capacity) | unchanged |
| MAV_1_FORWARD | 1 | unchanged |
| SER_TEL2_BAUD | 57600 | **921600** |
| SER_TEL1_BAUD (radio) | 57600 | unchanged |

The mode was already "Onboard". At 57600 baud the automatic limit is 2880 B/s, far below what that mode
streams, so PX4 scaled every stream down (position from 30 Hz to 3 Hz). The parameter was written with
PARAM_SET, PX4 was rebooted and the value read back (921600).

## What was changed

1. PX4: `SER_TEL2_BAUD = 921600` (stored in PX4). To go back: `px4_param.py set SER_TEL2_BAUD 57600`,
   reboot, and `sentai.link.init()` without arguments in `/main.py`.
2. Board `/main.py` on the SD card: `sentai.link.init()` -> `sentai.link.init(921600, 1, 191)`. Only that
   line was changed, in the copy downloaded from the card (the card holds exec v6.3, older than the local
   `onboard_mod/main.py` v6.4, which was left alone).
3. Firmware (`sentai_link.cc`):
   - the receive task asks PX4 for ATTITUDE 50 Hz, LOCAL_POSITION_NED 50 Hz and GLOBAL_POSITION_INT
     10 Hz with MAV_CMD_SET_MESSAGE_INTERVAL, at most once every 2 s, while a stream is below target;
   - it measures the rate of the three messages over 1 s windows and the age of the newest one;
   - `sentai_link_send_command_long()` returns **-6** and sends nothing for ARM and for NAV_TAKEOFF
     while attitude or local position is below 20 Hz or older than 300 ms (disarm is always sent).
     This is the only arming path in the firmware (`sentai_link_cmd_arm` has no implementation);
   - frames lost on the wire are counted from the MAVLink sequence numbers of PX4.
   - Script access without new names: `sentai.link.pose(1)` -> (arming_allowed, att_hz, lpos_hz,
     gpos_hz, att_age_ms, lpos_age_ms, gpos_age_ms, requests); `sentai.link.pose(2)` ->
     (px4_frames_decoded, px4_frames_lost, uart_bytes).

## Results (`rate_check.py`, logs `rate_921600_b1954.log`, `rate_921600_b1955.log`)

| | 57600 (flight sd_s1) | 921600 (ground, 8 s) |
|---|---|---|
| LOCAL_POSITION_NED | 3.1 Hz | 43-45 Hz |
| ATTITUDE | not measured (new value in every frame at 7.4 frames/s) | 43-44 Hz |
| GLOBAL_POSITION_INT | at least 5 Hz (new value in 66 % of frames) | 1-8 Hz, gaps up to 0.9 s |
| PX4 frames decoded by the board | not measured | 433 per s, 28.6 kB/s |
| PX4 frames lost | not measured | 6.7 % |

Bench checks: with no pose stream the arm command returns -6 and prints the measured rates; disarm
returns 0. With the stream up the gate opens.

## Open

- GLOBAL_POSITION_INT (relative altitude, used as height by the mapping) arrives irregularly. Not caused
  by the repeated requests (build 1955 sent none and shows the same). The gate therefore only requires it
  to be alive (1 Hz, 3 s). Candidate fix: take height from the local position (44 Hz).
- 6.7 % of PX4 frames are lost. The board reads the UART one byte at a time through the debug console
  (`ConsoleM7::M7ConsoleTaskRxFn` -> `DbgConsole_Getchar`); suspected, not proven. Reducing what PX4
  streams (it sends 433 frames per second, most of them unused here) is the other lever.
- Not yet flown with the new link settings.
- The image-to-pose delay of the optical rig is a separate item (to be calibrated from `sd_s1` and a new
  capture).
