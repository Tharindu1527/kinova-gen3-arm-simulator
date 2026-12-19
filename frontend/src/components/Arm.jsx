import { useMemo } from "react";
import * as THREE from "three";
import { Line } from "@react-three/drei";

const LINK_COLORS = ["#3b4452", "#d9dde3", "#3b4452", "#d9dde3", "#3b4452", "#d9dde3", "#3b4452", "#d9dde3"];
const UP = new THREE.Vector3(0, 1, 0);

function Link({ a, b, radius, color }) {
  const { position, quaternion, length } = useMemo(() => {
    const va = new THREE.Vector3(...a);
    const vb = new THREE.Vector3(...b);
    const dir = vb.clone().sub(va);
    const len = dir.length();
    const q = new THREE.Quaternion().setFromUnitVectors(UP, dir.clone().normalize());
    return { position: va.clone().add(vb).multiplyScalar(0.5), quaternion: q, length: len };
  }, [a, b]);
  if (length < 1e-4) return null;
  return (
    <mesh position={position} quaternion={quaternion} castShadow>
      <cylinderGeometry args={[radius, radius, length, 32]} />
      <meshStandardMaterial color={color} metalness={0.35} roughness={0.35} />
    </mesh>
  );
}

function Axes({ position, rotation, size = 0.13 }) {
  // rotation is a 3x3 row-major matrix; its columns are the frame axes
  const cols = [0, 1, 2].map((c) => [rotation[0][c], rotation[1][c], rotation[2][c]]);
  const colors = ["#ef4444", "#22c55e", "#3b82f6"];
  return cols.map((v, i) => (
    <Line
      key={i}
      points={[position, [position[0] + v[0] * size, position[1] + v[1] * size, position[2] + v[2] * size]]}
      color={colors[i]}
      lineWidth={3}
      depthTest={false}
      renderOrder={10}
    />
  ));
}

/** Draws the arm from frame origins given in the robot (z-up) frame. */
export default function Arm({ frames, showFrames, highlight }) {
  if (!frames?.length) return null;
  const pts = frames.map((f) => f.position);
  return (
    <group>
      {/* base plate */}
      <mesh position={[0, 0, 0.01]} rotation={[Math.PI / 2, 0, 0]} receiveShadow>
        <cylinderGeometry args={[0.09, 0.1, 0.02, 48]} />
        <meshStandardMaterial color="#1f2937" metalness={0.5} roughness={0.4} />
      </mesh>
      {pts.slice(0, -1).map((p, i) => (
        <Link key={i} a={p} b={pts[i + 1]} radius={i < 4 ? 0.042 : 0.034} color={LINK_COLORS[i]} />
      ))}
      {pts.slice(1, 8).map((p, i) => (
        <mesh key={`j${i}`} position={p} castShadow>
          <sphereGeometry args={[i < 4 ? 0.05 : 0.042, 32, 32]} />
          <meshStandardMaterial
            color={highlight === i ? "#f59e0b" : "#2563eb"}
            emissive={highlight === i ? "#f59e0b" : "#000000"}
            emissiveIntensity={highlight === i ? 0.4 : 0}
            metalness={0.3}
            roughness={0.3}
          />
        </mesh>
      ))}
      {/* end effector */}
      <mesh position={pts[pts.length - 1]}>
        <sphereGeometry args={[0.022, 24, 24]} />
        <meshStandardMaterial color="#f97316" emissive="#f97316" emissiveIntensity={0.5} />
      </mesh>
      {showFrames &&
        frames.map((f, i) => f.rotation && <Axes key={`a${i}`} position={f.position} rotation={f.rotation} />)}
    </group>
  );
}
