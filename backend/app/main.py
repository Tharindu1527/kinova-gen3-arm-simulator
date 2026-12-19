"""FastAPI service exposing the Kinova Gen3 kinematics."""
from __future__ import annotations

from pathlib import Path
from typing import Optional

import numpy as np
from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field, field_validator

from . import kinematics as kin

app = FastAPI(
    title="Kinova Gen3 Arm Simulator API",
    description="Forward/inverse kinematics, Jacobian and trajectory planning for a 7-DOF arm.",
    version="1.0.0",
)
app.add_middleware(
    CORSMiddleware,
    allow_origins=["http://localhost:5173", "http://127.0.0.1:5173"],
    allow_methods=["*"],
    allow_headers=["*"],
)

DEG = np.pi / 180.0


# ---------------------------------------------------------------------------
# Schemas (angles in degrees at the API boundary, metres for positions)
# ---------------------------------------------------------------------------
class Joints(BaseModel):
    angles_deg: list[float] = Field(..., description="7 joint angles in degrees")

    @field_validator("angles_deg")
    @classmethod
    def seven(cls, v):
        if len(v) != kin.N_JOINTS:
            raise ValueError(f"expected {kin.N_JOINTS} joint angles, got {len(v)}")
        return v


class IKRequest(BaseModel):
    target_position: list[float] = Field(..., min_length=3, max_length=3, description="x, y, z in metres")
    target_rpy_deg: Optional[list[float]] = Field(None, min_length=3, max_length=3)
    seed_deg: list[float] = Field(default_factory=lambda: [0.0] * 7)


class TrajectoryRequest(BaseModel):
    start_deg: list[float]
    end_deg: list[float]
    duration_s: float = Field(2.0, gt=0, le=30)
    steps: int = Field(60, ge=2, le=600)


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
def _pose_payload(q_rad: np.ndarray) -> dict:
    F = kin.frames(q_rad)
    T = F[-1]
    J = kin.jacobian(q_rad)
    sv = kin.singular_values(J)
    return {
        "angles_deg": (q_rad / DEG).round(4).tolist(),
        "frames": [
            {"name": n, "position": f[:3, 3].round(6).tolist(), "rotation": f[:3, :3].round(6).tolist()}
            for n, f in zip(kin.FRAME_NAMES, F)
        ],
        "end_effector": {
            "position": T[:3, 3].round(6).tolist(),
            "rpy_deg": (kin.rot_to_rpy(T[:3, :3]) / DEG).round(3).tolist(),
            "matrix": T.round(6).tolist(),
        },
        "manipulability": round(kin.manipulability(J), 6),
        "min_singular_value": round(float(sv[-1]), 6),
        "near_singular": bool(sv[-1] < 0.02),
    }


# ---------------------------------------------------------------------------
# Routes
# ---------------------------------------------------------------------------
@app.get("/api/health")
def health():
    return {"status": "ok"}


@app.get("/api/robot")
def robot():
    return {
        "name": "Kinova Gen3 (7-DOF)",
        "joint_limits_deg": (kin.JOINT_LIMITS / DEG).round(2).tolist(),
        "presets_deg": kin.PRESETS_DEG,
        "dh_table_zero": [
            {"theta_deg": round(t / DEG, 2), "d": round(d, 4), "a": a, "alpha_deg": round(al / DEG, 2)}
            for t, d, a, al in kin.dh_table(np.zeros(7))
        ],
    }


@app.post("/api/fk")
def forward(req: Joints):
    return _pose_payload(np.array(req.angles_deg) * DEG)


@app.post("/api/jacobian")
def jac(req: Joints):
    q = np.array(req.angles_deg) * DEG
    J = kin.jacobian(q)
    return {
        "jacobian": J.round(6).tolist(),
        "manipulability": round(kin.manipulability(J), 6),
        "singular_values": kin.singular_values(J).round(6).tolist(),
    }


@app.post("/api/ik")
def inverse(req: IKRequest):
    if len(req.seed_deg) != kin.N_JOINTS:
        raise HTTPException(422, "seed_deg must have 7 angles")
    rpy = None if req.target_rpy_deg is None else np.array(req.target_rpy_deg) * DEG
    q, ok, iters, pos_err, rot_err = kin.ik(req.target_position, np.array(req.seed_deg) * DEG, rpy)
    out = _pose_payload(q)
    out.update(
        converged=ok,
        iterations=iters,
        position_error_m=round(pos_err, 6),
        orientation_error_rad=round(rot_err, 6),
    )
    return out


@app.post("/api/trajectory")
def trajectory(req: TrajectoryRequest):
    if len(req.start_deg) != kin.N_JOINTS or len(req.end_deg) != kin.N_JOINTS:
        raise HTTPException(422, "start_deg and end_deg must have 7 angles")
    t, q, qd = kin.quintic_trajectory(
        np.array(req.start_deg) * DEG, np.array(req.end_deg) * DEG, req.duration_s, req.steps
    )
    return {
        "times": t.round(4).tolist(),
        "angles_deg": (q / DEG).round(4).tolist(),
        "velocities_deg_s": (qd / DEG).round(4).tolist(),
        "frames": [[f[:3, 3].round(6).tolist() for f in kin.frames(qi)] for qi in q],
    }


# ---------------------------------------------------------------------------
# Serve the built frontend (single-container deployment)
# ---------------------------------------------------------------------------
STATIC_DIR = Path(__file__).resolve().parent.parent / "static"
if STATIC_DIR.is_dir():
    app.mount("/assets", StaticFiles(directory=STATIC_DIR / "assets"), name="assets")

    @app.get("/{path:path}", include_in_schema=False)
    def spa(path: str):
        file = STATIC_DIR / path
        if path and file.is_file():
            return FileResponse(file)
        return FileResponse(STATIC_DIR / "index.html")
