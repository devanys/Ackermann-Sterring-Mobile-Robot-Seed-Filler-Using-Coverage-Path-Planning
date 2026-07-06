import { useState, useEffect, useRef, useCallback } from 'react'

const defaultState = {
  rear_x: 0.5, rear_y: 0.5, yaw: 0, v_linear: 0, w_angular: 0,
  steer: 0, servo_deg: 90, motor_pwm: 0, motor_dir: 1,
  mode: 'IDLE', is_running: false, robot_online: false, path_done: false,
  trajectory: [], 
  history_v: [], 
  history_enc1: [], // <-- DITAMBAHKAN
  history_enc2: [], // <-- DITAMBAHKAN
  history_servo: [], 
  history_stepper: [],
  vision_detected: false, vision_confidence: 0, 
  vision_x: null, vision_y: null, vision_yaw: null,
  sf_state: 'IDLE', sf_plant_count: 0, sf_total: 0,
  sf_stepper_pos: 0, sf_stepper_timer: 0, sf_stop_timer: 0, sf_current_seg: 0,
  sf_planted: [], sf_target: null, sf_last_look: null,
  hw_cmd_success: false, hw_cmd_count: 0, hw_fail_count: 0,
}

export default function useWebSocket() {
  const [state, setState] = useState(defaultState)
  const [connected, setConnected] = useState(false)
  const wsRef = useRef(null)
  const reconnectRef = useRef(null)

  const send = useCallback((data) => {
    if (wsRef.current && wsRef.current.readyState === WebSocket.OPEN) {
      wsRef.current.send(JSON.stringify(data))
    }
  }, [])

  useEffect(() => {
    let dead = false

    function connect() {
      if (dead) return
      const proto = location.protocol === 'https:' ? 'wss' : 'ws'
      const ws = new WebSocket(proto + '://' + location.host + '/ws')
      wsRef.current = ws

      ws.onopen = () => { setConnected(true) }

      ws.onclose = () => {
        setConnected(false)
        if (!dead) reconnectRef.current = setTimeout(connect, 1500)
      }

      ws.onerror = () => {
        setConnected(false)
        ws.close()
      }

      ws.onmessage = (e) => {
        try {
          const d = JSON.parse(e.data)
          if (d.type === 'state') {
            setState({
              rear_x: d.rear_x, rear_y: d.rear_y, yaw: d.yaw,
              v_linear: d.v_linear, w_angular: d.w_angular,
              steer: d.steer, servo_deg: d.servo_deg,
              motor_pwm: d.motor_pwm, motor_dir: d.motor_dir,
              mode: d.mode, is_running: d.is_running,
              robot_online: d.robot_online, path_done: d.path_done,
              trajectory: d.trajectory || [],
              history_v: d.history_v || [],
              history_enc1: d.history_enc1 || [], // <-- DITAMBAHKAN
              history_enc2: d.history_enc2 || [], // <-- DITAMBAHKAN
              history_servo: d.history_servo || [],
              history_stepper: d.history_stepper || [],
              vision_detected: d.vision_detected,
              vision_confidence: d.vision_confidence,
              vision_x: d.vision_x, vision_y: d.vision_y, vision_yaw: d.vision_yaw,
              sf_state: d.sf_state,
              sf_plant_count: d.sf_plant_count, sf_total: d.sf_total,
              sf_stepper_pos: d.sf_stepper_pos, sf_stepper_timer: d.sf_stepper_timer,
              sf_stop_timer: d.sf_stop_timer, sf_current_seg: d.sf_current_seg,
              sf_planted: d.sf_planted || [],
              sf_target: d.sf_target,
              sf_last_look: d.sf_last_look,
              hw_cmd_success: d.hw_cmd_success,
              hw_cmd_count: d.hw_cmd_count,
              hw_fail_count: d.hw_fail_count,
              path: d.path,
              plant_points: d.plant_points,
            })
          }
        } catch(err) { console.error(err) }
      }
    }

    connect()
    return () => { dead = true; clearTimeout(reconnectRef.current); wsRef.current?.close() }
  }, [])

  return { state, connected, send }
}