# Mini Ground Station API

A read-only FastAPI dashboard that displays vehicle and tracked-person positions received from the
ROS UI bridge over HTTP. The website does not generate sample telemetry or send flight commands.

## Run locally

```bash
cd GroundstationAPI
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
uvicorn main:app --reload
```

In the dev container, `groundstation` runs this app on port 8000 of both loopback addresses
(`--host localhost`: 127.0.0.1 and ::1, because the VS Code port forward may use either).

Open <http://127.0.0.1:8000> for the dashboard or
<http://127.0.0.1:8000/docs> for interactive API documentation. Use
`python -m pip install -r requirements-dev.txt` to install the test tools, then
run `python -m pytest` from this folder.

## Show live data in simulation

Run the API and the live ROS stack in separate terminals inside the dev container:

```bash
groundstation
simstack up
```

`simstack up` starts the simulator, Geolocation, Tracking, and the UI bridge, which forwards
positions to this API. On the Spark profile, live person detection also requires the shared Triton
service. When the ROS publishers or bridge are not running, the dashboard shows that it is waiting
for data; it marks data stale if no update arrives for 5 seconds. The dashboard polls the API every
2 seconds.

The app binds to localhost by default and keeps data only in memory; restarting
it clears the latest sample. This workflow uses simulated telemetry. Do not
expose the unauthenticated API publicly or connect the stack to a real vehicle
without explicit human authorization.

The ROS bridge node in [`UI/`](../UI/README.md) posts live positions to
`http://127.0.0.1:8000/api/telemetry` by default. Override the URL with the
launch argument `api_url:=http://HOST:8000/api/telemetry` when the API is
reachable at a different address. If the bridge and API run in separate
containers, use an address reachable from the bridge's container rather than
`127.0.0.1`.

## API

- `GET /api/health` — reports whether the service is running.
- `POST /api/telemetry` — validates and stores the latest telemetry sample.
- `GET /api/telemetry/latest` — returns the latest sample or `null` if none has
  been received.
- `POST /api/camera/frame` — receives an annotated JPEG frame.
- `GET /api/camera/status` — reports whether a camera frame has been received.
- `GET /api/camera/mjpeg` — streams the latest JPEG frames as MJPEG.

  The bridge supplies vehicle latitude, longitude and altitude from Geolocation,
  tracked-person coordinates from Tracking when available, battery percentage
  and estimated minutes remaining from PX4, and flight time from PX4 takeoff
  timestamps. The bridge calculates target distance from the reported positions.
  Last telemetry time is displayed by the dashboard; no flight-mode or health
  panel is shown.

The `POST /api/telemetry` endpoint is for the ROS bridge; the website only reads
`GET /api/telemetry/latest`.
