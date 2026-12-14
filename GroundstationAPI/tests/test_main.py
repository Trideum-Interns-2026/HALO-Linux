from fastapi.testclient import TestClient

import main
from main import app


client = TestClient(app)


def test_dashboard_and_health_are_available() -> None:
    dashboard = client.get("/")
    health = client.get("/api/health")

    assert dashboard.status_code == 200
    assert "HALO GROUND STATION" in dashboard.text
    assert "Send test telemetry" not in dashboard.text
    assert 'fetch("/api/telemetry/latest"' in dashboard.text
    # the page polls single frames; an endless MJPEG stream starved its telemetry requests
    assert 'fetch("/api/camera/latest.jpg"' in dashboard.text
    assert 'src="/api/camera/mjpeg"' not in dashboard.text
    assert 'method: "POST"' not in dashboard.text
    assert 'id="health-panel"' not in dashboard.text
    assert "Flight mode" not in dashboard.text
    assert "Flight time" in dashboard.text
    assert "Expected time left" in dashboard.text
    assert dashboard.text.index(
        '<section class="panel" id="target-panel">') < dashboard.text.index(
        '<section class="panel" id="battery-panel">')
    assert health.json() == {"status": "ok"}


def test_telemetry_can_be_received_and_read_back() -> None:
    sample = {
        "latitude": 34.7304,
        "longitude": -86.5861,
        "altitude_m": 25,
        "battery_percent": 85,
        "battery_time_remaining_s": 900,
        "target_latitude": 34.7305,
        "target_longitude": -86.586,
        "target_altitude_m": 24,
        "target_distance_m": 4.2,
        "flight_time_s": 125,
    }

    posted = client.post("/api/telemetry", json=sample)
    latest = client.get("/api/telemetry/latest")

    assert posted.status_code == 200
    assert posted.json()["latitude"] == sample["latitude"]
    assert posted.json()["target_distance_m"] == sample["target_distance_m"]
    assert posted.json()["flight_time_s"] == sample["flight_time_s"]
    assert "flight_mode" not in posted.json()
    assert posted.json()["received_at"]
    assert latest.json() == posted.json()


def test_battery_percentage_and_remaining_minutes_fields_are_returned() -> None:
    sample = {
        "latitude": 34.7304,
        "longitude": -86.5861,
        "altitude_m": 25,
        "battery_percent": 84,
        "battery_time_remaining_s": 900,
    }

    response = client.post("/api/telemetry", json=sample)

    assert response.status_code == 200
    for key, value in sample.items():
        assert response.json()[key] == value


def test_tracker_telemetry_includes_optional_target_position() -> None:
    sample = {
        "latitude": 34.7304,
        "longitude": -86.5861,
        "altitude_m": 25,
        "heading_deg": 90,
        "target_latitude": 34.7305,
        "target_longitude": -86.586,
        "target_altitude_m": 24,
        "target_distance_m": 3.5,
    }

    response = client.post("/api/telemetry", json=sample)

    assert response.status_code == 200
    assert response.json()["target_latitude"] == sample["target_latitude"]
    assert response.json()["target_distance_m"] == sample["target_distance_m"]


def test_invalid_telemetry_is_rejected() -> None:
    response = client.post(
        "/api/telemetry",
        json={
            "latitude": 91,
            "longitude": -86,
            "altitude_m": 25,
            "battery_percent": 85,
        },
    )

    assert response.status_code == 422


def test_battery_and_flight_time_are_optional() -> None:
    response = client.post(
        "/api/telemetry",
        json={"latitude": 34.7304, "longitude": -86.5861, "altitude_m": 25},
    )
    assert response.status_code == 200
    assert response.json()["battery_percent"] is None
    assert response.json()["flight_time_s"] is None


def test_camera_frame_can_be_received_and_read_back() -> None:
    frame = b"\xff\xd8\xff\xd9"
    posted = client.post(
        "/api/camera/frame",
        content=frame,
        headers={"Content-Type": "image/jpeg"},
    )
    status = client.get("/api/camera/status")

    assert posted.status_code == 204
    assert status.status_code == 200
    assert status.json()["streaming"] is True
    assert status.json()["received_at"]


def test_latest_camera_frame_is_served_as_one_jpeg(monkeypatch) -> None:
    monkeypatch.setattr(main, "latest_camera_frame", None)
    assert client.get("/api/camera/latest.jpg").status_code == 204

    frame = b"\xff\xd8\xff\xe0frame\xff\xd9"
    client.post("/api/camera/frame", content=frame, headers={"Content-Type": "image/jpeg"})
    latest = client.get("/api/camera/latest.jpg")

    assert latest.status_code == 200
    assert latest.content == frame
    assert latest.headers["content-type"] == "image/jpeg"
    assert latest.headers["cache-control"] == "no-store"


def test_camera_frame_rejects_wrong_type_and_empty_body() -> None:
    wrong_type = client.post(
        "/api/camera/frame",
        content=b"not-jpeg",
        headers={"Content-Type": "text/plain"},
    )
    empty = client.post(
        "/api/camera/frame",
        content=b"",
        headers={"Content-Type": "image/jpeg"},
    )

    assert wrong_type.status_code == 415
    assert empty.status_code == 413
