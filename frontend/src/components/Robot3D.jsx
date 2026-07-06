import React, { useRef, forwardRef, useImperativeHandle, useState, useEffect, useMemo } from 'react'
import * as THREE from 'three'
import { useFrame } from '@react-three/fiber'
import { STLLoader } from 'three/addons/loaders/STLLoader.js'

// ============================================
// POSISI STL YANG SUDAH DISEMPURNAKAN
// Z = 0.20 artinya mengangkat setengah tinggi model ke atas
// (Karena setelah rotasi Z=-90, sumbu lokal Z menjadi sumbu dunia Y ke atas)
// ============================================
const STL_POS = { x: -0.16, y: 0.08, z: 0.00 } 
const STL_ROT = { x: -90, y: 0, z: -90 }
const LOOKAHEAD_R = 0.8

function bodyColor(sfState, mode) {
  if (sfState === 'DONE') return '#4CAF50'
  if (['STEPPER_DOWN','HOLDING','STEPPER_UP'].includes(sfState)) return '#E040FB'
  if (['STOPPING','WAITING','APPROACHING'].includes(sfState)) return '#FF8C00'
  if (sfState === 'MOVING') return '#FFD700'
  if (mode === 'SIM') return '#2196F3'
  if (mode === 'CEILING') return '#9C27B0'
  return '#777777'
}

function lerpAngle(a, b, t) {
  let d = b - a
  while (d > Math.PI) d -= 2 * Math.PI
  while (d < -Math.PI) d += 2 * Math.PI
  return a + d * t
}

const Robot3D = forwardRef(function Robot3D({ target, sfState, mode }, ref) {
  const groupRef = useRef()
  const colorRef = useRef('#777')
  const [stlGeometry, setStlGeometry] = useState(null)

  const lookGeo = useMemo(() => {
    const pts = []
    const seg = 64
    for (let i = 0; i <= seg; i++) {
      const a = (i / seg) * Math.PI * 2
      pts.push(Math.cos(a) * LOOKAHEAD_R, 0.006, Math.sin(a) * LOOKAHEAD_R)
    }
    const geo = new THREE.BufferGeometry()
    geo.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3))
    return geo
  }, [])

  useEffect(() => {
    const loader = new STLLoader()
    loader.load(
      '/models/robot.stl',
      (geometry) => {
        // 1. Centerkan model di titik 0,0,0
        geometry.computeBoundingBox()
        const center = new THREE.Vector3()
        geometry.boundingBox.getCenter(center)
        geometry.translate(-center.x, -center.y, -center.z)
        
        // 2. Auto-scale agar ukurannya pas (0.4 meter)
        const size = new THREE.Vector3()
        geometry.boundingBox.getSize(size)
        const maxDim = Math.max(size.x, size.y, size.z)
        if (maxDim > 0) {
          const targetSize = 0.4 
          const autoScale = targetSize / maxDim
          geometry.scale(autoScale, autoScale, autoScale)
        }
        
        // JANGAN translate Y di sini! Karena akan salah arah setelah rotasi.
        // Kita atur ketinggiannya langsung di STL_POS.z di bawah nanti.

        setStlGeometry(geometry)
      },
      undefined,
      (err) => console.error("Gagal memuat STL:", err)
    )
  }, [])

  useImperativeHandle(ref, () => groupRef.current)

  useFrame((_, delta) => {
    if (!groupRef.current) return
    const g = groupRef.current
    const f = 1 - Math.exp(-10 * delta)
    const t = target.current

    g.position.x = THREE.MathUtils.lerp(g.position.x, t.x, f)
    g.position.z = THREE.MathUtils.lerp(g.position.z, t.z, f)
    g.rotation.y = lerpAngle(g.rotation.y, t.yaw, f)

    const c = bodyColor(sfState, mode)
    if (colorRef.current !== c) {
      colorRef.current = c
      g.traverse(child => {
        if (child.isMesh && child.userData.isBody) {
          child.material.color.set(c)
          child.material.emissive.set(c)
          child.material.emissiveIntensity = 0.15
        }
      })
    }
  })

  return (
    <group ref={groupRef} position={[0, 0, 0]} rotation-y={0} castShadow>
      {stlGeometry ? (
        <mesh
          geometry={stlGeometry}
          position={[STL_POS.x, STL_POS.y, STL_POS.z]}
          rotation={[
            STL_ROT.x * Math.PI / 180, 
            STL_ROT.y * Math.PI / 180, 
            STL_ROT.z * Math.PI / 180
          ]}
          castShadow
          userData={{ isBody: true }}
        >
          <meshStandardMaterial color="#2196F3" metalness={0.6} roughness={0.4} />
        </mesh>
      ) : null}

      <line geometry={lookGeo}>
        <lineBasicMaterial color="#2196F3" transparent opacity={0.35} />
      </line>
    </group>
  )
})

export default Robot3D