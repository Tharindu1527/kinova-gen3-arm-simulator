import { useCallback, useEffect, useRef, useState } from "react";
import Scene from "./components/Scene.jsx";
import { api } from "./api.js";

const ZERO = [0, 0, 0, 0, 0, 0, 0];
const fmt = (v, d = 1) => (Number.isFinite(v) ? v.toFixed(d) : "–");

export default function App() {
  const [robot, setRobot] = useState(null);
  const [angles, setAngles] = useState([0, 15, 180, -130, 0, 55, 90]);
  const [pose, setPose] = useState(null);
  const [frames, setFrames] = useState([]);
  const [showFrames, setShowFrames] = useState(false);
  const [mode, setMode] = useState("joint");
  const [target, setTarget] = useState([0.45, 0.1, 0.35]);
  const [trail, setTrail] = useState([]);
  const [busy, setBusy] = useState(false);
  const [status, setStatus] = useState("");
  const [active, setActive] = useState(null);
  const [error, setError] = useState("");
  const seq = useRef(0);

  // fetch the pose for the current joint angles (drops out-of-order replies)
  const refresh = useCallback(async (a) => {
    const id = ++seq.current;
    try {
      const p = await api.fk(a);
      if (id !== seq.current) return;
      setPose(p);
      setFrames(p.frames);
      setError("");
    } catch {
      setError("Backend not reachable – start it with: uvicorn app.main:app --reload");
    }
  }, []);

  useEffect(() => {
    api.robot().then(setRobot).catch(() => setError("Backend not reachable – start it with: uvicorn app.main:app --reload"));
  }, []);
  useEffect(() => {
    if (!busy) refresh(angles);
  }, [angles, busy, refresh]);

  const animateTo = async (goal, label) => {
    setBusy(true);
    setStatus(label);
    try {
      const tr = await api.trajectory(angles, goal, 2, 90);
      const eeTrail = [];
      const t0 = performance.now();
      const n = tr.times.length;
      const T = tr.times[n - 1] * 1000;
      await new Promise((resolve) => {
        const step = (now) => {
          const k = Math.min(n - 1, Math.round(((now - t0) / T) * (n - 1)));
          const pts = tr.frames[k];
          setFrames(pts.map((p) => ({ position: p })));
          eeTrail.push(pts[pts.length - 1]);
          setTrail([...eeTrail]);
          if (k < n - 1) requestAnimationFrame(step);
          else resolve();
        };
        requestAnimationFrame(step);
      });
      setAngles(goal.map((v) => +v.toFixed(2)));
    } catch (e) {
      setError(String(e.message || e));
    } finally {
      setBusy(false);
    }
  };

  const solveIK = async () => {
    setStatus("Solving IK…");
    try {
      const r = await api.ik(target, angles);
      if (!r.converged) {
        setStatus(`IK did not converge (error ${(r.position_error_m * 1000).toFixed(1)} mm) – target may be out of reach`);
        return;
      }
      await animateTo(r.angles_deg, "Moving along a quintic trajectory…");
      setStatus(`Reached target in ${r.iterations} iterations (error ${(r.position_error_m * 1000).toFixed(2)} mm)`);
    } catch (e) {
      setError(String(e.message || e));
    }
  };

  const limits = robot?.joint_limits_deg ?? Array(7).fill([-180, 180]);
  const ee = pose?.end_effector;
  const w = pose?.manipulability ?? 0;

  return (
    <div className="layout">
      <div className="viewport">
        <Scene
          frames={frames}
          showFrames={showFrames && !busy}
          trail={trail}
          target={target}
          onTargetChange={(p) => setTarget(p.map((v) => +v.toFixed(4)))}
          ikMode={mode === "ik"}
          highlight={active}
        />
        <div className="overlay">
          <h1>Kinova Gen3 · 7-DOF Arm Simulator</h1>
          <p>Forward &amp; inverse kinematics · Jacobian · quintic trajectory planning</p>
        </div>
        {error && <div className="error">{error}</div>}
      </div>

      <aside className="panel">
        <div className="tabs">
          <button className={mode === "joint" ? "on" : ""} onClick={() => setMode("joint")}>Joint control</button>
          <button className={mode === "ik" ? "on" : ""} onClick={() => setMode("ik")}>Inverse kinematics</button>
        </div>

        {mode === "joint" && (
          <section>
            {angles.map((a, i) => (
              <div className="slider" key={i} onMouseEnter={() => setActive(i)} onMouseLeave={() => setActive(null)}>
                <label>
                  J{i + 1} <span>{fmt(a, 1)}°</span>
                </label>
                <input
                  type="range"
                  min={limits[i][0]}
                  max={limits[i][1]}
                  step={0.5}
                  value={a}
                  disabled={busy}
                  onChange={(e) => {
                    const next = [...angles];
                    next[i] = +e.target.value;
                    setAngles(next);
                    setTrail([]);
                  }}
                />
              </div>
            ))}
            <div className="row">
              {robot &&
                Object.entries(robot.presets_deg).map(([name, q]) => (
                  <button key={name} disabled={busy} onClick={() => animateTo(q, `Moving to ${name}…`).then(() => setStatus(""))}>
                    {name}
                  </button>
                ))}
            </div>
          </section>
        )}

        {mode === "ik" && (
          <section>
            <p className="hint">Drag the green target in the 3D view, or type a position. The solver uses damped least squares from the current pose.</p>
            <div className="xyz">
              {["x", "y", "z"].map((axis, i) => (
                <label key={axis}>
                  {axis} (mm)
                  <input
                    type="number"
                    step={10}
                    value={Math.round(target[i] * 1000)}
                    onChange={(e) => {
                      const t = [...target];
                      t[i] = +e.target.value / 1000;
                      setTarget(t);
                    }}
                  />
                </label>
              ))}
            </div>
            <button className="primary" disabled={busy} onClick={solveIK}>Solve IK &amp; move</button>
          </section>
        )}

        {status && <div className="status">{status}</div>}

        <section className="readout">
          <h3>End effector</h3>
          <table>
            <tbody>
              <tr><td>Position (mm)</td><td>{ee ? ee.position.map((v) => fmt(v * 1000, 1)).join(", ") : "–"}</td></tr>
              <tr><td>Roll, pitch, yaw (°)</td><td>{ee ? ee.rpy_deg.map((v) => fmt(v, 1)).join(", ") : "–"}</td></tr>
            </tbody>
          </table>
          <h3>Manipulability</h3>
          <div className="meter"><div style={{ width: `${Math.min(100, (w / 0.12) * 100)}%` }} /></div>
          <p className="small">
            w = √det(JJᵀ) = {fmt(w, 4)} · σ<sub>min</sub> = {fmt(pose?.min_singular_value, 4)}
            {pose?.near_singular && <span className="warn"> · near a singularity</span>}
          </p>
          <label className="check">
            <input type="checkbox" checked={showFrames} onChange={(e) => setShowFrames(e.target.checked)} /> Show joint frames
          </label>
          <button className="ghost" disabled={busy} onClick={() => { setAngles(ZERO); setTrail([]); }}>Reset to zero</button>
        </section>
      </aside>
    </div>
  );
}
