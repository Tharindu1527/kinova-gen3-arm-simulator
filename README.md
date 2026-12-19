# Kinova Gen3 · 7-DOF Robot Arm Simulator

Interactive 3D simulator for the **Kinova Gen3** 7-DOF robot arm, with forward kinematics, a geometric Jacobian, manipulability and singularity analysis, inverse kinematics and smooth trajectory planning.

The kinematic model comes from my own derivation in the *Robotics and Automation* module at the University of Ruhuna: a homogeneous transformation matrix (HTM) for each joint, derived in Maple. The test suite checks this hand-derived chain against Kinova's published DH parameters, and the two agree to machine precision.

![Joint control](docs/screenshot-joint-control.png)

## Features

| | |
|---|---|
| **Forward kinematics** | Joint-by-joint HTM chain (base → J1 → … → J7 → end effector). It shows the end-effector position and roll-pitch-yaw angles live. |
| **Model validation** | The hand-derived HTMs are tested against Kinova's classic DH table at 25 random poses. |
| **Jacobian** | 6×7 geometric Jacobian, checked against finite differences in tests. |
| **Manipulability** | Yoshikawa index w = √det(JJᵀ) and the smallest singular value, with a warning near singular poses. |
| **Inverse kinematics** | Damped least squares (Levenberg–Marquardt style), for position only or full 6-D pose, within joint limits. |
| **Trajectory planning** | Quintic polynomial in joint space, with zero velocity and acceleration at both ends. The path the end effector traces is drawn in 3D. |
| **3D UI** | React Three Fiber: joint sliders, preset poses, a draggable IK target and optional joint frames. |

| Coordinate frames | Inverse kinematics |
|---|---|
| ![Frames](docs/screenshot-frames.png) | ![IK](docs/screenshot-ik.png) |

## How it works

### 1. Forward kinematics
Each joint `i` has a relative transform of the form `Rz(θᵢ) · (constant part)`. The end-effector pose is the product of all of them:

```
ᴮT_E(q) = ᴮA₁ · ¹A₂(θ₁) · ²A₃(θ₂) · … · ⁷A_E(θ₇)
```

Link lengths (m) come from the Kinova Gen3 user guide: 0.1564, 0.1284, 0.0054, 0.0064, 0.2104, 0.2104, 0.0064, 0.0064, 0.2084, 0.1059, 0.1059 and 0.0615. With every joint at 0° the arm points straight up, and the end effector sits 1.187 m above the base.

**Cross-check, classic DH table** (θᵢ is the joint variable):

| i | θ | d (m) | a | α |
|---|---|---|---|---|
| B→1 | 0 | 0 | 0 | π |
| 1→2 | θ₁ | −0.2848 | 0 | π/2 |
| 2→3 | θ₂ + π | −0.0118 | 0 | π/2 |
| 3→4 | θ₃ + π | −0.4208 | 0 | π/2 |
| 4→5 | θ₄ + π | −0.0128 | 0 | π/2 |
| 5→6 | θ₅ + π | −0.3143 | 0 | π/2 |
| 6→7 | θ₆ + π | 0 | 0 | π/2 |
| 7→E | θ₇ + π | −0.1674 | 0 | π |

### 2. Jacobian and manipulability
Every joint is revolute, so column `i` of the geometric Jacobian is

```
Jᵢ = [ zᵢ × (o_E − oᵢ) ;  zᵢ ]
```

where `zᵢ` and `oᵢ` are the axis and origin of joint `i`. Manipulability is `w = √det(JJᵀ)`. With all joints at 0° the arm is fully stretched and `w = 0`, a singular configuration, which a test checks.

### 3. Inverse kinematics: damped least squares
```
Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e
```
`e` is the position error, plus the axis-angle orientation error when an orientation is given. The damping `λ` keeps the solver stable near singular poses. Each step is limited in size, and the joints are kept within their limits.

### 4. Trajectory: quintic polynomial
```
q(t) = q₀ + (q₁ − q₀)(10τ³ − 15τ⁴ + 6τ⁵),   τ = t / T
```
Velocity and acceleration are zero at the start and at the end, so the motion is smooth.

## Run it

**Backend** (Python 3.10+)
```bash
cd backend
pip install -r requirements.txt
uvicorn app.main:app --reload        # API on http://localhost:8000, docs at /docs
```

**Frontend** (Node 18+), in a second terminal
```bash
cd frontend
npm install
npm run dev                          # open http://localhost:5173
```

**Or with Docker** (one container serves both the API and the UI)
```bash
docker build -t gen3-sim .
docker run -p 8000:8000 gen3-sim     # open http://localhost:8000
```

**Tests**
```bash
cd backend
pip install -r requirements-dev.txt
pytest -q                            # 86 tests
```

## API

| Method | Endpoint | Purpose |
|---|---|---|
| GET | `/api/robot` | Joint limits, presets, DH table |
| POST | `/api/fk` | `{angles_deg: [7]}` → all frames, end-effector pose, manipulability |
| POST | `/api/jacobian` | 6×7 Jacobian, manipulability and singular values |
| POST | `/api/ik` | `{target_position, target_rpy_deg?, seed_deg}` → joint solution |
| POST | `/api/trajectory` | Quintic joint trajectory with the frame positions at each step |

Interactive docs are at `http://localhost:8000/docs`.

## Project structure
```
backend/
  app/kinematics.py   HTM chain, DH cross-check, Jacobian, IK, trajectory
  app/main.py         FastAPI routes (+ serves the built UI)
  tests/              86 pytest tests (model, Jacobian, IK, API)
frontend/
  src/components/     Arm and Scene (React Three Fiber)
  src/App.jsx         Control panel and animation
Dockerfile            Single-container build
```

## Author
**Tharindu Dhanushka**, Computer Engineering, University of Ruhuna
[GitHub](https://github.com/Tharindu1527) · [LinkedIn](https://linkedin.com/in/tharindu15n)

MIT License
