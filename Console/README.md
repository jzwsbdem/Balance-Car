# Auto PID Analysis

Start the Console from the repository root:

```powershell
python Console/serve.py
```

Open http://127.0.0.1:8000 and connect by USB (Web Serial) or HC-08 (Web Bluetooth). Keep the page connected while recording or tuning. Click **AUTO PID ANALYSIS** at the left of the top controls. Select any combination of parameter groups; their device-confirmed values appear side by side. Editor drafts are not shown as effective values. Disconnected values are marked stale.

Click **ENABLE ANALYSIS** to stream telemetry to the local analyst bridge. This enables an assistant to read recent samples and request individual PID changes; it does not run an autonomous tuning algorithm. Closing the dialog or disconnecting pauses analysis. Each request records its previous value, requested value, device acknowledgement, source and reason. A missing acknowledgement is marked unconfirmed. Records remain in this page only (up to 200 entries).

The bridge accepts one pending PID change at a time, limited to 10% of the current magnitude, with a small allowance of at most 0.01 near zero. The browser checks the current value again before sending. Pending Editor drafts block analyst changes. Vehicle geometry, filters, route parameters, motor start commands and Flash saves are not exposed through this bridge. Use the existing Editor SAVE action separately when appropriate.

Without this server the dialog still displays device parameters and Editor change records, but the analyst bridge is unavailable.

## Local Analyst API

The service listens only on `127.0.0.1`. Read `Console/.pid-bridge-token` locally and send `Authorization: Bearer <token>`. This generated file is ignored by Git. Do not publish it. The API does not enable cross-origin browser access.

- `GET /api/pid/state`: analysis state, current parameters, latest telemetry, up to 3,000 recent samples, and command results. Check `active` and sample timestamps before analysis. Angle fields ending in `Deg` are degrees; speed and position use m/s and m; duty is percent. Samples include device ticks, sequence gaps and balance flags.
- `POST /api/pid/commands`: request `{ "group": 3, "index": 0, "value": -245, "reason": "Reason based on observed telemetry" }`. This example is a format illustration, not a tuning recommendation. Group IDs: Position `0`, Speed `2`, Pitch `3`, Yaw `5`, Yaw Rate `6`, Line Follow `7`. Read parameter indices and current values from the state response.
- Poll command results through `/api/pid/state`. Only `Confirmed` with result code `0` means the device acknowledged the change. Queued requests expire after five seconds. Dispatched requests are never automatically retried; missing results remain unconfirmed.

The browser uses `/api/pid/bootstrap` and `/api/pid/tick` internally. Only one enabled analysis window is supported at a time. Keep the tab visible while collecting data; browser background throttling can make the stream stale.
