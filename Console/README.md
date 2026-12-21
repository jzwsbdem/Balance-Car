# PC Console

[Project overview](../README.md) · [Android Console](Android/README.md) · [Local Analyst API](#local-analyst-api)

The desktop dashboard runs in a browser. Use a browser with Web Serial for a USB adapter or Web Bluetooth for an HC-08. The dashboard and its local Python service run on the same computer.

![PC Console dashboard](Miscellaneous/pc-console.png)

## Connect

Start the Console from the repository root:

```powershell
python Console/serve.py
```

Open [the local dashboard](http://127.0.0.1:8000/). To use another port, run `python Console/serve.py --port 8001` and open the address printed by the server.

| Link | Vehicle interface | Display |
| --- | --- | --- |
| USB serial | USART1, PA9/PA10, 460800 baud, 8N1 | OLED framebuffer and diagnostic panels |
| HC-08 BLE | USART2, PA2/PA3, 9600 baud, 8N1, GATT FFE0/FFE1 | Locally rendered menu with **VERIFY** and **ALIGN** |

Choose the connection type, click **CONNECT**, select the device and wait for **DEVICE ONLINE**. Use **SYNC** to refresh device data. For untethered track runs, BLE avoids pulling on the vehicle with the USB cable.

## Monitor and tune

- **Waveform** plots telemetry. **REC** and **CSV** record and export data from this browser session. Export before reloading. Mode IV stores its own path on the vehicle.
- **Editor** keeps drafts locally. **APPLY** writes to RAM. Check the confirmed values, then **SAVE** while the vehicle is inactive to persist them in Flash.
- **Mode V PAD** sends throttle and steering. Releasing the controls requests neutral. **CUT OUTPUT** sends a stop command over the current link.
- The V11 catalog includes yaw-rate PID, Speed Feed Forward, separate Mode II and III Goal Decel values, and Mode III Turn Lead. [Mode III geometry and defaults](../README.md#75-logicloop2-mode-iii-figure-eight) explain how the route settings interact.

## Auto PID Analysis

Click **AUTO PID ANALYSIS** at the left of the top controls. Select any combination of parameter groups; their device-confirmed values appear side by side. Editor drafts are not shown as effective values. Disconnected values are marked stale.

Click **ENABLE ANALYSIS** to stream telemetry to the local analyst bridge. The bridge accepts individual and batched Editor writes and fixed-throttle Mode 5 motion tests. Closing the dialog or disconnecting pauses analysis. Each parameter request records its previous value, requested value, device acknowledgement, source and reason. A missing acknowledgement is marked unconfirmed. Records remain in this page only (up to 200 entries).

The bridge accepts one pending request at a time, including a batch of parameter changes. The browser checks the current parameter value again before sending a write, and the firmware validates the requested value. Pending Editor drafts block analyst requests. Motion tests use the existing remote protocol and return the input to neutral after each run. The bridge has no start or Flash save command.

For a batch, post a single object to `/api/pid/commands` with a shared `reason` and a `changes` array of distinct `{group, index, value}` objects. The browser writes in order. Check `result.items` and each item's `attempts` for individual outcomes. Earlier writes remain applied.

Auto PID retries a rejected write once if the device still reports the expected old value. A second rejection advances to the next item. After 1.2 seconds without an acknowledgement, the browser requests a fresh parameter frame and waits up to 1.8 seconds. A matching value is marked `Verified`. An unchanged value allows one retry. Conflicting values are left untouched. Missing both replies stops the batch, as do disconnection, stale telemetry, pause, faults or a busy editor. Manual Editor writes and motion commands are never retried automatically.

Without this server the dialog still displays device parameters and Editor change records, but the analyst bridge is unavailable.

## Local Analyst API

The service listens only on `127.0.0.1`. Read `Console/.pid-bridge-token` locally and send `Authorization: Bearer <token>`. This generated file is ignored by Git. Do not publish it. The API does not enable cross-origin browser access.

- `GET /api/pid/state`: analysis state, current parameters, latest telemetry, up to 3,000 recent samples, and command results. Check `active` and sample timestamps before analysis. Angle fields ending in `Deg` are degrees; speed and position use m/s and m; duty is percent. Samples include device ticks, sequence gaps and balance flags.
- `POST /api/pid/commands`: request `{ "group": 3, "index": 0, "value": -245, "reason": "Reason based on observed telemetry" }`. This example is a format illustration, not a tuning recommendation. Group IDs: Position `0`, Speed `2`, Pitch `3`, Yaw `5`, Yaw Rate Kp `6`, Line Follow `7`, Yaw Rate Ki/Kd `20`, Turn Lead `21`, Mode II/III Goal Decel `22`/`23`, Speed Feed Forward `24`. Read parameter indices and current values from the state response.
- `POST /api/pid/motion` accepts a fixed throttle and a single turn, for example `{"throttle":25,"turn":0,"durationMs":3000,"reason":"Straight braking test"}`. Mode 5 must be balancing with Analysis in the foreground. Each axis uses integer percentages from -100 to 100 of the configured remote limits. Keep the same throttle and travel direction throughout each run. Adjust speed modestly between runs after the vehicle has settled.
- To change steering during a run, replace the single turn and duration with `segments`. Each segment accepts only `turn` and `durationMs`. Use at least 200 ms per segment and at most 4000 ms total. The browser requests braking after 1.2 m of sampled travel or sooner based on speed and deceleration. This estimate cannot guarantee a stop within 2 m. Example with a fixed 25% throttle and three steering segments

```json
{
  "throttle": 25,
  "segments": [
    {"turn": 0, "durationMs": 1500},
    {"turn": 10, "durationMs": 1000},
    {"turn": 0, "durationMs": 1500}
  ],
  "reason": "Compare heading before and after a gentle turn"
}
```

Clear the test area and keep the physical power cutoff within reach. **BRAKE** ends the active test early and requests zero speed and turn while maintaining balance. The configured firmware deceleration still determines how fast the car slows. **CUT OUTPUT** disables motor output and the car can fall. The browser also attempts neutral on completion, interruption, stale telemetry or lost bridge heartbeat. Check telemetry for actual motion and stopping distance. `Sent` and `Brake sent` report transmission only. During a run, check `state.motionProgress` and live samples. The result includes `segmentStarts` in telemetry seconds.

- Poll command results through `/api/pid/state`. Only `Confirmed` with result code `0` means the device acknowledged the change. Queued requests expire after five seconds. Dispatched parameter requests have a separate deadline of one second plus 6.5 seconds per item.

The browser uses `/api/pid/bootstrap` and `/api/pid/tick` internally. Only one enabled analysis window is supported at a time. Keep the tab visible while collecting data; browser background throttling can make the stream stale.
