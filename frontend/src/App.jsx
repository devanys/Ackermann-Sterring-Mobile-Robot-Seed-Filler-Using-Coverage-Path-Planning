import React, { useState, useEffect, useRef, useCallback } from 'react'
import { Canvas } from '@react-three/fiber'
import { OrbitControls } from '@react-three/drei'
import * as THREE from 'three'
import Scene3D from './components/Scene3D'
import useWebSocket from './hooks/useWebSocket'
import { Line } from 'react-chartjs-2'
import {
  Chart as ChartJS, LineElement, PointElement,
  LinearScale, CategoryScale, Filler
} from 'chart.js'
ChartJS.register(LineElement, PointElement, LinearScale, CategoryScale, Filler)

function App() {
  const { state, connected, send } = useWebSocket()
  const [toast, setToast] = useState(null)
  const camRef = useRef()

  useEffect(() => {
    if (toast) { const t = setTimeout(() => setToast(null), 3000); return () => clearTimeout(t) }
  }, [toast])

  const setCam = useCallback((pos, target) => {
    if (!camRef.current) return
    const c = camRef.current
    c.position.set(...pos)
    c.target.set(...target)
    c.update()
  }, [])

  return (
    <div className="app">
      <div className="canvas-wrap">
        <Canvas
          shadows
          camera={{ position:[5, 9, 9], fov:50, near:0.1, far:100 }}
          gl={{ antialias:true, alpha:false }}
          onCreated={({ camera }) => { camRef.current = camera }}
        >
          <color attach="background" args={['#0a0a1a']} />
          <fog attach="fog" args={['#0a0a1a', 20, 40]} />
          <Scene3D state={state} />
          <OrbitControls
            makeDefault
            target={[5, 0, 3]}
            maxPolarAngle={Math.PI / 2.1}
            minDistance={2}
            maxDistance={25}
          />
        </Canvas>
      </div>

      <div className="hud">
        <div className="top-bar">
          <div className="top-left">
            <h1>Seed Filler 3D</h1>
            <span className={'mode-badge ' + (state?.mode || 'IDLE')}>
              {state?.mode || 'IDLE'}
            </span>
          </div>
          <div className="top-right">
            <span>{state?.is_running ? 'RUNNING' : 'STOPPED'}</span>
            <span className={'ws-dot ' + (connected ? 'on' : 'off')} />
          </div>
        </div>

        {state && (
          <div className="progress-bar">
            <span>{state.sf_plant_count}/{state.sf_total}</span>
            <div className="progress-track">
              <div className="progress-fill" style={{
                width: (state.sf_total > 0 ? (state.sf_plant_count / state.sf_total * 100) : 0) + '%'
              }} />
            </div>
            <span>{state.sf_total > 0 ? (state.sf_plant_count / state.sf_total * 100).toFixed(1) : 0}%</span>
          </div>
        )}

        <div className="cam-presets">
          <button className="cam-btn" onClick={() => setCam([5, 9, 9], [5, 0, 3])}>Isometric</button>
          <button className="cam-btn" onClick={() => setCam([5, 14, 3.01], [5, 0, 3])}>Top Down</button>
          <button className="cam-btn" onClick={() => setCam([0.5, 3, -1], [2, 0, 0.5])}>Follow</button>
          <button className="cam-btn" onClick={() => setCam([10, 4, 6], [5, 0, 3])}>Side</button>
        </div>

        {state && <Terminal state={state} />}
        {state && <Charts state={state} />}

        <div className="ctrl-panel">
          <button className="btn btn-blue" onClick={() => send({ cmd:'start_sim' })}>START SIM</button>
          <button className="btn btn-red" onClick={() => send({ cmd:'stop' })}>STOP</button>
          <button className="btn btn-orange" onClick={() => send({ cmd:'reset' })}>RESET</button>
        </div>
      </div>

      {toast && <div className="toast">{toast}</div>}
    </div>
  )
}

/* ===== Terminal Component ===== */
function Terminal({ state }) {
  const s = state
  const barLen = 20
  const filled = Math.round(barLen * s.sf_plant_count / Math.max(1, s.sf_total))
  const bar = '#'.repeat(filled) + '-'.repeat(barLen - filled)
  const pct = s.sf_total > 0 ? (s.sf_plant_count / s.sf_total * 100).toFixed(1) : '0.0'
  const st = s.sf_stepper_pos > 0.5 ? 'DOWN' : 'UP'

  const text =
`STATE: ${s.sf_state}
MODE:  ${s.mode}
 ${'-'*32}
[FILLER]
Planted : ${s.sf_plant_count}/${s.sf_total}
[${bar}] ${pct}%

[STEPPER]
Pos     : ${(s.sf_stepper_pos*100).toFixed(0)}% (${st})
Timer   : ${s.sf_stepper_timer.toFixed(2)}s

[COMMAND]
Servo   : ${s.servo_deg}
PWM     : ${s.motor_pwm}
Dir     : ${s.motor_dir===1?'FWD':'REV'}

[POSITION]
X,Y     : (${s.rear_x.toFixed(2)}, ${s.rear_y.toFixed(2)})
Yaw     : ${(s.yaw*180/Math.PI).toFixed(1)} deg
Seg     : ${s.sf_current_seg}

[VELOCITY]
Lin     : ${s.v_linear.toFixed(2)} m/s
Ang     : ${s.w_angular.toFixed(2)} rad/s`

  return (
    <div className="terminal">
      <div className="title">TELEMETRY</div>
      <pre>{text}</pre>
    </div>
  )
}

function miniChart(data, color, label, yMin, yMax) {
  return {
    type: 'line',
    data: {
      labels: data.map((_,i) => i),
      datasets: [{
        data, borderColor: color, borderWidth: 1.2,
        pointRadius: 0, fill: true,
        backgroundColor: color.replace('1)', '0.1)'),
        tension: 0.3,
      }]
    },
    options: {
      responsive: true, maintainAspectRatio: false, animation: false,
      plugins: {
        legend: { display: false },
        title: { display: true, text: label, color: '#666', font: { size: 8 }, padding: 1 }
      },
      scales: {
        x: { display: false },
        y: { min: yMin, max: yMax, display: true,
          grid: { color: 'rgba(255,255,255,0.04)' },
          ticks: { color: '#555', font: { size: 7 }, maxTicksLimit: 3 }
        }
      }
    }
  }
}

function Charts({ state }) {
  const s = state
  return (
    <div className="charts">
      <div className="chart-box">
        <Line {...miniChart(s.history_v, 'rgba(33,150,243,1)', 'Vel m/s', -0.1, 1)} />
      </div>
      <div className="chart-box">
        <Line {...miniChart(s.history_enc1, 'rgba(244,67,54,1)', 'Enc 1', 0, 100)} />
      </div>
      <div className="chart-box">
        <Line {...miniChart(s.history_servo, 'rgba(76,175,80,1)', 'Steer', -40, 40)} />
      </div>
      <div className="chart-box">
        <Line {...miniChart(s.history_stepper, 'rgba(156,39,176,1)', 'Stepper', -0.1, 1.1)} />
      </div>
    </div>
  )
}

export default App