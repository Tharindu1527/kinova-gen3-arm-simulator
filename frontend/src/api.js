const BASE = import.meta.env.VITE_API_URL ?? "";

async function call(path, body) {
  const res = await fetch(`${BASE}/api${path}`, {
    method: body ? "POST" : "GET",
    headers: body ? { "Content-Type": "application/json" } : undefined,
    body: body ? JSON.stringify(body) : undefined,
  });
  if (!res.ok) throw new Error(`${path} failed: ${res.status}`);
  return res.json();
}

export const api = {
  robot: () => call("/robot"),
  fk: (angles_deg) => call("/fk", { angles_deg }),
  ik: (target_position, seed_deg, target_rpy_deg = null) =>
    call("/ik", { target_position, seed_deg, target_rpy_deg }),
  trajectory: (start_deg, end_deg, duration_s = 2, steps = 90) =>
    call("/trajectory", { start_deg, end_deg, duration_s, steps }),
};
