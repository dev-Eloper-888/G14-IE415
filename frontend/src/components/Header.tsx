import React from 'react';
import { Activity, ShieldCheck, Smartphone } from 'lucide-react';
import { API_ORIGIN } from '../api/client';

interface HeaderProps {
  backendOnline: boolean;
  phase: string;
  storageLocation?: string;
  deviceName?: string;
}

export const Header: React.FC<HeaderProps> = ({ backendOnline, deviceName }) => {
  return (
    <header className="border-b border-slate-800 bg-slate-900/80 backdrop-blur sticky top-0 z-50 px-6 py-3 flex flex-wrap items-center justify-between gap-3">
      <div className="flex items-center space-x-3 shrink-0">
        <div className="p-2 bg-sky-500/10 rounded-lg border border-sky-500/20 text-sky-400">
          <Activity className="w-6 h-6" />
        </div>
        <div>
          <h1 className="text-lg font-bold tracking-tight text-white flex items-center gap-2 whitespace-nowrap">
            IE415 Visual-Inertial SLAM
            <span className="text-xs px-2 py-0.5 rounded-full bg-sky-500/20 text-sky-300 font-mono">
              ArUco VI-SLAM
            </span>
          </h1>
          <p className="text-xs text-slate-400 whitespace-nowrap flex items-center gap-1">
            <Smartphone className="w-3 h-3" /> {deviceName || 'No dataset selected'} • Fiducial Landmark Anchors
          </p>
        </div>
      </div>

      <div className="flex flex-wrap items-center gap-2 text-xs font-mono">

        <div className="flex items-center space-x-2 px-3 py-1.5 rounded-md bg-slate-800 border border-slate-700">
          <span className={`w-2 h-2 rounded-full ${backendOnline ? 'bg-emerald-400 animate-pulse' : 'bg-rose-500'}`} />
          <span className={backendOnline ? 'text-emerald-400' : 'text-rose-400'}>
            {backendOnline ? `Backend Online (${API_ORIGIN.replace(/^https?:\/\//, '')})` : 'Backend Disconnected'}
          </span>
        </div>

        <div className="flex items-center space-x-1.5 text-slate-400">
          <ShieldCheck className="w-4 h-4 text-sky-400" />
          <span>Real Sensor Data Mode</span>
        </div>
      </div>
    </header>
  );
};

