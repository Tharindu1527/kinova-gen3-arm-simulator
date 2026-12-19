from fastapi.testclient import TestClient

from app.main import app

client = TestClient(app)


def test_health():
    assert client.get("/api/health").json() == {"status": "ok"}


def test_robot_info():
    data = client.get("/api/robot").json()
    assert len(data["joint_limits_deg"]) == 7
    assert "home" in data["presets_deg"]


def test_fk_returns_nine_frames():
    r = client.post("/api/fk", json={"angles_deg": [0, 15, 180, -130, 0, 55, 90]})
    assert r.status_code == 200
    data = r.json()
    assert len(data["frames"]) == 9
    assert len(data["end_effector"]["position"]) == 3
    assert data["manipulability"] > 0


def test_fk_rejects_wrong_joint_count():
    assert client.post("/api/fk", json={"angles_deg": [0, 0, 0]}).status_code == 422


def test_ik_reaches_target():
    target = [0.45, 0.1, 0.35]
    r = client.post("/api/ik", json={"target_position": target, "seed_deg": [0, 15, 180, -130, 0, 55, 90]})
    data = r.json()
    assert data["converged"]
    for a, b in zip(data["end_effector"]["position"], target):
        assert abs(a - b) < 1e-3


def test_trajectory_shape():
    r = client.post(
        "/api/trajectory",
        json={"start_deg": [0] * 7, "end_deg": [0, 15, 180, -130, 0, 55, 90], "duration_s": 2, "steps": 30},
    )
    data = r.json()
    assert len(data["angles_deg"]) == 30
    assert len(data["frames"][0]) == 9
