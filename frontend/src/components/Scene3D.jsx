import React, { useRef, useMemo, useEffect } from 'react'
import * as THREE from 'three'
import Robot3D from './Robot3D'

const AW = 10, AH = 6

export default function Scene3D({ state }) {
  const robotRef = useRef()
  // Ref ini akan terus diupdate oleh React (20fps), 
  // tapi akan dibaca oleh Three.js (60fps) di dalam Robot3D
  const target = useRef({ x: 0.5, z: 0.5, yaw: 0 })

  useEffect(() => {
    if (state) {
      target.current.x = state.rear_x
      target.current.z = state.rear_y
      target.current.yaw = -state.yaw
    }
  }, [state])

  // Trajectory geometry
  const trajGeo = useMemo(() => {
    const geo = new THREE.BufferGeometry()
    const positions = new Float32Array(5000 * 3)
    const colors = new Float32Array(5000 * 3)
    geo.setAttribute('position', new THREE.BufferAttribute(positions, 3))
    geo.setAttribute('color', new THREE.BufferAttribute(colors, 3))
    geo.setDrawRange(0, 0)
    return geo
  }, [])

  useEffect(() => {
    if (!state || !state.trajectory || !trajGeo) return
    const traj = state.trajectory
    const pos = trajGeo.attributes.position.array
    const col = trajGeo.attributes.color.array
    const n = Math.min(traj.length, 5000)
    for (let i = 0; i < n; i++) {
      pos[i*3]   = traj[i][0]
      pos[i*3+1] = 0.005
      pos[i*3+2] = traj[i][1]
      
      const t = i / n
      col[i*3]   = 0.1 + 0.5 * t
      col[i*3+1] = 0.3 * (1-t)
      col[i*3+2] = 0.8 * (1-t) + 0.2
    }
    trajGeo.attributes.position.needsUpdate = true
    trajGeo.attributes.color.needsUpdate = true
    trajGeo.setDrawRange(0, n)
  }, [state?.trajectory, trajGeo])

  const gridGeo = useMemo(() => {
    const pts = []
    for (let x = 0; x <= AW; x++) { pts.push(x, 0.002, 0, x, 0.002, AH) }
    for (let z = 0; z <= AH; z++) { pts.push(0, 0.002, z, AW, 0.002, z) }
    const geo = new THREE.BufferGeometry()
    geo.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3))
    return geo
  }, [])

  const boundGeo = useMemo(() => {
    const pts = [0,0.01,0, AW,0.01,0, AW,0.01,AH, 0,0.01,AH, 0,0.01,0]
    const geo = new THREE.BufferGeometry()
    geo.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3))
    return geo
  }, [])

  const pathGeo = useMemo(() => {
    if (!state?.path) return new THREE.BufferGeometry()
    const pts = []
    for (const p of state.path) pts.push(p[0], 0.003, p[1])
    const geo = new THREE.BufferGeometry()
    geo.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3))
    return geo
  }, [state?.path])

  const plantPositions = useMemo(() => {
    if (!state?.plant_points) return []
    return state.plant_points.map(p => [p[0], 0.02, p[1]])
  }, [state?.plant_points])

  const plantedPositions = useMemo(() => {
    if (!state?.sf_planted) return []
    return state.sf_planted.map(p => [p[0], 0.04, p[1]])
  }, [state?.sf_planted])

  const targetPos = state?.sf_target ? [state.sf_target[0], 0.03, state.sf_target[1]] : null
  const lookPos = state?.sf_last_look ? [state.sf_last_look[0], 0.007, state.sf_last_look[1]] : null

  return (
    <>
      <ambientLight intensity={0.4} />
      <directionalLight
        position={[8, 12, 6]} intensity={1.2}
        castShadow
        shadow-mapSize-width={2048}
        shadow-mapSize-height={2048}
        shadow-camera-left={-12} shadow-camera-right={12}
        shadow-camera-top={8} shadow-camera-bottom={-8}
        shadow-camera-near={0.5} shadow-camera-far={30}
      />
      <directionalLight position={[-5, 8, -4]} intensity={0.3} />

      <mesh rotation={[-Math.PI/2, 0, 0]} position={[AW/2, -0.001, AH/2]} receiveShadow>
        <planeGeometry args={[30, 20]} />
        <meshStandardMaterial color="#0d0d1a" roughness={1} />
      </mesh>

      <mesh rotation={[-Math.PI/2, 0, 0]} position={[AW/2, 0, AH/2]} receiveShadow>
        <planeGeometry args={[AW, AH]} />
        <meshStandardMaterial color="#1a3a15" roughness={0.95} />
      </mesh>

      <lineSegments geometry={gridGeo}>
        <lineBasicMaterial color="#2a4a25" transparent opacity={0.5} />
      </lineSegments>

      <lineSegments geometry={boundGeo}>
        <lineBasicMaterial color="#ffffff" transparent opacity={0.25} />
      </lineSegments>

      {state?.path && (
        <line geometry={pathGeo}>
          <lineBasicMaterial color="#00e5ff" transparent opacity={0.5} linewidth={1} />
        </line>
      )}

      {state?.path?.map((p, i) => (
        <mesh key={'wp'+i} position={[p[0], 0.008, p[1]]}>
          <sphereGeometry args={[0.03, 8, 8]} />
          <meshStandardMaterial color="#00e5ff" emissive="#00e5ff" emissiveIntensity={0.3} />
        </mesh>
      ))}

      {plantPositions.map((p, i) => (
        <mesh key={'pp'+i} position={p}>
          <cylinderGeometry args={[0.04, 0.04, 0.02, 8]} />
          <meshStandardMaterial color="#ff9800" emissive="#ff6600" emissiveIntensity={0.2} />
        </mesh>
      ))}

      {plantedPositions.map((p, i) => (
        <mesh key={'pl'+i} position={p}>
          <coneGeometry args={[0.04, 0.06, 6]} />
          <meshStandardMaterial color="#4CAF50" emissive="#2e7d32" emissiveIntensity={0.3} />
        </mesh>
      ))}

      {targetPos && (
        <mesh position={targetPos}>
          <octahedronGeometry args={[0.06, 0]} />
          <meshStandardMaterial color="#f44336" emissive="#f44336" emissiveIntensity={0.6} />
        </mesh>
      )}

      {lookPos && (
        <mesh position={lookPos}>
          <sphereGeometry args={[0.035, 8, 8]} />
          <meshStandardMaterial color="#ff1744" emissive="#ff1744" emissiveIntensity={0.5} />
        </mesh>
      )}

      <line geometry={trajGeo}>
        <lineBasicMaterial vertexColors transparent opacity={0.8} />
      </line>

      {/* PERHATIAN: target dikirim TANPA .current */}
      <Robot3D
        ref={robotRef}
        target={target}
        steer={state?.steer || 0}
        sfState={state?.sf_state || 'IDLE'}
        stepperPos={state?.sf_stepper_pos || 0}
        mode={state?.mode || 'IDLE'}
      />

      <group position={[-0.5, 0.01, -0.5]}>
        <line>
          <bufferGeometry>
            <bufferAttribute attach="attributes-position" array={new Float32Array([0,0,0, 0.5,0,0])} count={2} itemSize={3} />
          </bufferGeometry>
          <lineBasicMaterial color="#f44336" />
        </line>
        <line>
          <bufferGeometry>
            <bufferAttribute attach="attributes-position" array={new Float32Array([0,0,0, 0,0,0.5])} count={2} itemSize={3} />
          </bufferGeometry>
          <lineBasicMaterial color="#4CAF50" />
        </line>
      </group>
    </>
  )
}