import { useState } from "react";
import { Canvas } from "@react-three/fiber";
import { OrbitControls, Grid, Line, TransformControls } from "@react-three/drei";
import Arm from "./Arm.jsx";

// robot frame (z-up) <-> three.js world (y-up)
const toWorld = ([x, y, z]) => [x, z, -y];
const toRobot = ([x, y, z]) => [x, -z, y];

function Target({ position, onChange }) {
  const [mesh, setMesh] = useState(null);
  return (
    <>
      <mesh ref={setMesh} position={toWorld(position)}>
        <sphereGeometry args={[0.025, 24, 24]} />
        <meshStandardMaterial color="#10b981" emissive="#10b981" emissiveIntensity={0.4} />
      </mesh>
      {mesh && (
        <TransformControls
          object={mesh}
          size={0.6}
          onMouseUp={() => onChange(toRobot([mesh.position.x, mesh.position.y, mesh.position.z]))}
        />
      )}
    </>
  );
}

export default function Scene({ frames, showFrames, trail, target, onTargetChange, ikMode, highlight }) {
  return (
    <Canvas shadows camera={{ position: [1.6, 1.15, 1.6], fov: 42 }} gl={{ preserveDrawingBuffer: true }}>
      <color attach="background" args={["#0b1220"]} />
      <hemisphereLight intensity={0.55} groundColor="#0b1220" />
      <directionalLight position={[2, 4, 2]} intensity={1.4} castShadow shadow-mapSize={[2048, 2048]} />
      <directionalLight position={[-3, 2, -2]} intensity={0.35} />
      <Grid
        args={[4, 4]}
        cellSize={0.1}
        sectionSize={0.5}
        cellColor="#1e293b"
        sectionColor="#334155"
        fadeDistance={6}
        infiniteGrid
      />
      {/* robot model is z-up; three.js is y-up */}
      <group rotation={[-Math.PI / 2, 0, 0]}>
        <Arm frames={frames} showFrames={showFrames} highlight={highlight} />
        {trail.length > 1 && <Line points={trail} color="#f97316" lineWidth={2} dashed={false} />}
      </group>
      {ikMode && <Target position={target} onChange={onTargetChange} />}
      <OrbitControls makeDefault target={[0, 0.45, 0]} enableDamping />
    </Canvas>
  );
}
