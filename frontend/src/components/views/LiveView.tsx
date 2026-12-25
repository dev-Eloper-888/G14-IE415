import React, { useEffect, useState } from 'react';
import axios from 'axios';
import { Radio, Wifi, WifiOff } from 'lucide-react';
import { API_ORIGIN } from '../../api/client';

const API = `${API_ORIGIN}/api/v1/live`;

interface LiveState {
  session_id: string;
  connected: boolean;
  status: string;
  device?: string;
  resolution: [number, number];
  elapsed_s: number;
  frames: number;
  frames_with_markers: number;
  fps: number;
  accel_hz: number;
  gyro_hz: number;
  rx_kbps: number;
  proc_ms: number | null;
  visible_markers: number[];
  landmarks: { id: number; position: [number, number, number]; observations: number }[];
  trajectory: [number, number, number][];
  pose: [number, number, number] | null;
  marker_updates?: number;
}

export const LiveView: React.FC = () => {
  const [status, setStatus] = useState<{ port: number; laptop_ips: string[]; listening: boolean } | null>(null);
  const [state, setState] = useState<LiveState | null>(null);
  const [tick, setTick] = useState(0);

  useEffect(() => {
    axios.get(`${API}/status`).then((r) => setStatus(r.data)).catch(() => setStatus(null));
    const id = setInterval(() => {
      axios
        .get<LiveState>(`${API}/state`)
        .then((r) => setState(r.data))
        .catch(() => {});
      setTick((t) => t + 1);
    }, 300);
    return () => clearInterval(id);
  }, []);

  // top-down view (x, y) of the gravity-aligned frame
  const pts = state?.trajectory ?? [];
  const lms = state?.landmarks ?? [];
  const all = [...pts.map((p) => [p[0], p[1]]), ...lms.map((l) => [l.position[0], l.position[1]])];
  const xs = all.map((p) => p[0]);
  const ys = all.map((p) => p[1]);
  const minX = Math.min(-1, ...xs), maxX = Math.max(1, ...xs);
  const minY = Math.min(-1, ...ys), maxY = Math.max(1, ...ys);
  const span = Math.max(maxX - minX, maxY - minY) + 0.5;
  const cx = (minX + maxX) / 2, cy = (minY + maxY) / 2;
  const S = 460;
  const toSvg = (x: number, y: number) => [S / 2 + ((x - cx) / span) * S, S / 2 - ((y - cy) / span) * S];

  const stat = (k: string, v: React.ReactNode) => (
    <div className="flex justify-between text-xs py-1 border-b border-slate-800">
      <span className="text-slate-400">{k}</span>
      <span className="font-mono text-slate-100">{v}</span>
    </div>
  );

  return (
    <div className="space-y-4 max-w-7xl mx-auto">
      <div className="bg-slate-800/60 border border-slate-700 rounded-xl p-4 flex flex-wrap items-center justify-between gap-3">
        <div className="flex items-center gap-2 text-sky-400 font-bold text-sm">
          <Radio className="w-5 h-5" /> Live stream from the Android app (camera + IMU) → online VI-SLAM
        </div>
        <div className="text-xs font-mono text-slate-300">
          {status?.listening ? (
            <>In the app enter: <span className="text-sky-300">{status.laptop_ips.join(' or ')}</span> port <span className="text-sky-300">{status.port}</span></>
          ) : (
            <span className="text-rose-400">Ingest server not running</span>
          )}
        </div>
      </div>

      {!state ? (
        <div className="bg-slate-800/40 border border-slate-700 rounded-xl p-10 text-center text-slate-400 text-sm">
          Waiting for a phone to connect… (or run <code className="text-sky-300">python scripts/replay_live_stream.py opencamera_20261208_035232</code>)
        </div>
      ) : (
        <div className="grid grid-cols-1 lg:grid-cols-3 gap-4">
          <div className="lg:col-span-2 bg-slate-800/60 border border-slate-700 rounded-xl p-4">
            <div className="text-xs text-slate-400 mb-2">Top-down map (gravity-aligned, origin marker 0 / first marker, 1 m grid)</div>
            <svg viewBox={`0 0 ${S} ${S}`} className="w-full max-h-[520px] bg-slate-950 rounded-lg">
              {Array.from({ length: Math.ceil(span) + 2 }, (_, i) => Math.floor(cx - span / 2) + i).map((g) => {
                const [gx] = toSvg(g, 0);
                const [, gy] = toSvg(0, g);
                return (
                  <g key={g} stroke="#27272a">
                    <line x1={gx} y1={0} x2={gx} y2={S} />
                    <line x1={0} y1={gy} x2={S} y2={gy} />
                  </g>
                );
              })}
              {pts.length > 1 && (
                <polyline fill="none" stroke="#2dd4bf" strokeWidth={2}
                  points={pts.map((p) => toSvg(p[0], p[1]).join(',')).join(' ')} />
              )}
              {lms.map((l) => {
                const [x, y] = toSvg(l.position[0], l.position[1]);
                const vis = state.visible_markers.includes(l.id);
                return (
                  <g key={l.id}>
                    <rect x={x - 6} y={y - 6} width={12} height={12} fill={vis ? '#f59e0b' : '#e4e4e7'} />
                    <text x={x + 9} y={y - 8} fill="#e4e4e7" fontSize={12}>ID {l.id}</text>
                  </g>
                );
              })}
              {state.pose && (() => {
                const [x, y] = toSvg(state.pose[0], state.pose[1]);
                return <circle cx={x} cy={y} r={6} fill="#ef4444" stroke="white" strokeWidth={1.5} />;
              })()}
            </svg>
          </div>

          <div className="space-y-4">
            <div className="bg-slate-800/60 border border-slate-700 rounded-xl p-3">
              <img src={`${API}/frame.jpg?t=${tick}`} alt="latest frame" className="w-full rounded-md bg-black min-h-[120px]" />
            </div>
            <div className="bg-slate-800/60 border border-slate-700 rounded-xl p-4">
              <div className="flex items-center gap-2 mb-2 text-sm font-semibold">
                {state.connected ? <Wifi className="w-4 h-4 text-emerald-400" /> : <WifiOff className="w-4 h-4 text-slate-500" />}
                <span className={state.connected ? 'text-emerald-400' : 'text-slate-400'}>
                  {state.connected ? 'Connected' : 'Disconnected'} · {state.status}
                </span>
              </div>
              {stat('Session (saved as dataset)', state.session_id)}
              {stat('Device', state.device ?? '-')}
              {stat('Resolution', state.resolution?.join('×'))}
              {stat('Frames (with markers)', `${state.frames} (${state.frames_with_markers})`)}
              {stat('Camera rate', `${state.fps} fps`)}
              {stat('Accel / gyro rate', `${state.accel_hz} / ${state.gyro_hz} Hz`)}
              {stat('Bandwidth', `${state.rx_kbps} kbit/s`)}
              {stat('Processing per frame', state.proc_ms != null ? `${state.proc_ms} ms` : '-')}
              {stat('Visible markers', state.visible_markers.join(', ') || 'none')}
              {stat('Mapped landmarks', lms.map((l) => l.id).join(', ') || 'none')}
              {stat('Marker updates', state.marker_updates ?? 0)}
              {stat('Position', state.pose ? state.pose.map((v) => v.toFixed(2)).join(', ') + ' m' : 'waiting for marker')}
            </div>
          </div>
        </div>
      )}
    </div>
  );
};
