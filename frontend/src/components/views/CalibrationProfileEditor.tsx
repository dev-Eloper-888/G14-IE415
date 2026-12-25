import React, { useEffect, useState } from 'react';
import { CheckCircle2, Download, FileUp, History, Save, SlidersHorizontal, Upload } from 'lucide-react';
import {
  apiClient,
  extractApiErrorMessage,
  CalibrationProfileEdit,
  CalibrationProfileSummary,
} from '../../api/client';
import { CalibrationProfile } from '../../types/dataset';

interface Props {
  profile: CalibrationProfile | null;
  onProfileChanged: (p: CalibrationProfile) => void;
}

const EMPTY: CalibrationProfileEdit = {
  device_model: 'Samsung Galaxy S21 FE',
  image_width: 1920,
  image_height: 1080,
  fx: 0, fy: 0, cx: 0, cy: 0,
  k1: 0, k2: 0, p1: 0, p2: 0, k3: 0,
};

function toEdit(p: CalibrationProfile): CalibrationProfileEdit {
  return {
    device_model: p.device_model,
    image_width: p.image_resolution[0],
    image_height: p.image_resolution[1],
    ...p.camera_matrix,
    ...p.distortion_coefficients,
  };
}

const FIELDS: { key: keyof CalibrationProfileEdit; label: string; group: 'res' | 'K' | 'D' }[] = [
  { key: 'image_width', label: 'Width [px]', group: 'res' },
  { key: 'image_height', label: 'Height [px]', group: 'res' },
  { key: 'fx', label: 'fx', group: 'K' },
  { key: 'fy', label: 'fy', group: 'K' },
  { key: 'cx', label: 'cx', group: 'K' },
  { key: 'cy', label: 'cy', group: 'K' },
  { key: 'k1', label: 'k1', group: 'D' },
  { key: 'k2', label: 'k2', group: 'D' },
  { key: 'p1', label: 'p1', group: 'D' },
  { key: 'p2', label: 'p2', group: 'D' },
  { key: 'k3', label: 'k3', group: 'D' },
];

export const CalibrationProfileEditor: React.FC<Props> = ({ profile, onProfileChanged }) => {
  const [form, setForm] = useState<CalibrationProfileEdit>(EMPTY);
  const [dirty, setDirty] = useState(false);
  const [yamlText, setYamlText] = useState('');
  const [history, setHistory] = useState<CalibrationProfileSummary[]>([]);
  const [busy, setBusy] = useState(false);
  const [message, setMessage] = useState<{ ok: boolean; text: string } | null>(null);

  const loadHistory = async () => {
    try {
      setHistory(await apiClient.listCalibrationProfiles());
    } catch {
      setHistory([]);
    }
  };

  useEffect(() => {
    if (profile && !dirty) setForm(toEdit(profile));
  }, [profile]); // eslint-disable-line react-hooks/exhaustive-deps

  useEffect(() => {
    loadHistory();
  }, []);

  const apply = (p: CalibrationProfile, text: string) => {
    onProfileChanged(p);
    setForm(toEdit(p));
    setDirty(false);
    setMessage({ ok: true, text: `${text} Active profile: ${p.calibration_id}` });
    loadHistory();
  };

  const run = async (fn: () => Promise<void>, failText: string) => {
    setBusy(true);
    setMessage(null);
    try {
      await fn();
    } catch (err) {
      setMessage({ ok: false, text: extractApiErrorMessage(err, failText) });
    } finally {
      setBusy(false);
    }
  };

  const handleSave = () =>
    run(async () => {
      if (form.fx <= 0 || form.fy <= 0) throw new Error('fx and fy must be positive.');
      apply(await apiClient.saveCalibrationProfile({ ...form, source: 'MANUAL_EDIT' }), 'Saved.');
    }, 'Failed to save calibration profile.');

  const handleImport = () =>
    run(async () => {
      apply(await apiClient.importCalibrationYaml(yamlText, form.device_model), 'Imported.');
      setYamlText('');
    }, 'Failed to import calibration YAML.');

  const handleFile = (e: React.ChangeEvent<HTMLInputElement>) => {
    const f = e.target.files?.[0];
    if (!f) return;
    f.text().then(setYamlText);
    e.target.value = '';
  };

  const handleActivate = (id: string) =>
    run(async () => apply(await apiClient.activateCalibrationProfile(id), 'Activated.'), 'Failed to activate profile.');

  const set = (key: keyof CalibrationProfileEdit, value: string) => {
    setDirty(true);
    setForm((f) => ({ ...f, [key]: key === 'device_model' ? value : Number(value) }));
  };

  const input =
    'w-full px-2 py-1.5 bg-slate-900 border border-slate-700 rounded-md text-xs font-mono text-slate-100 focus:outline-none focus:border-sky-500';

  return (
    <div className="bg-slate-800/60 border border-slate-700/80 rounded-xl p-6 space-y-5">
      <div className="flex flex-wrap items-center justify-between gap-3">
        <div className="flex items-center space-x-2 text-sky-400 font-bold text-sm">
          <SlidersHorizontal className="w-5 h-5" />
          <span>Calibration Profile — input, edit &amp; export</span>
        </div>
        <div className="flex items-center gap-2 text-xs">
          {profile && (
            <span className="px-2 py-1 rounded bg-slate-900 border border-slate-700 font-mono text-slate-300">
              active: {profile.calibration_id}
            </span>
          )}
          <a
            href={apiClient.calibrationYamlUrl()}
            className="flex items-center gap-1 px-3 py-1.5 rounded-lg bg-slate-700 hover:bg-slate-600 text-slate-100"
          >
            <Download className="w-3.5 h-3.5" /> Export YAML
          </a>
        </div>
      </div>

      <div className="grid grid-cols-1 xl:grid-cols-3 gap-5">
        {/* Editable profile */}
        <div className="xl:col-span-2 space-y-3">
          <div className="text-[11px] uppercase tracking-wider text-slate-500">Edit active profile</div>
          <label className="block text-xs text-slate-400">
            Device
            <input className={input} value={form.device_model} onChange={(e) => set('device_model', e.target.value)} />
          </label>
          {(['res', 'K', 'D'] as const).map((g) => (
            <div key={g}>
              <div className="text-[11px] text-slate-500 mb-1">
                {g === 'res' ? 'Image resolution' : g === 'K' ? 'Intrinsics K [px]' : 'Distortion (radial-tangential)'}
              </div>
              <div className="grid grid-cols-2 md:grid-cols-5 gap-2">
                {FIELDS.filter((f) => f.group === g).map((f) => (
                  <label key={f.key} className="text-[11px] text-slate-400 font-mono">
                    {f.label}
                    <input
                      type="number"
                      step="any"
                      className={input}
                      value={form[f.key] as number}
                      onChange={(e) => set(f.key, e.target.value)}
                    />
                  </label>
                ))}
              </div>
            </div>
          ))}
          <div className="flex items-center gap-2">
            <button
              onClick={handleSave}
              disabled={busy || !dirty}
              className="flex items-center gap-2 px-4 py-2 bg-sky-600 hover:bg-sky-500 disabled:bg-slate-700 disabled:text-slate-400 text-white rounded-lg text-xs font-medium"
            >
              <Save className="w-4 h-4" /> Save as new active profile
            </button>
            {dirty && (
              <button
                onClick={() => {
                  if (profile) setForm(toEdit(profile));
                  setDirty(false);
                }}
                className="px-3 py-2 text-xs text-slate-400 hover:text-white"
              >
                Discard changes
              </button>
            )}
          </div>
          <p className="text-[11px] text-slate-500">
            Each save creates a new profile id, so marker detections are recomputed with the new intrinsics on the next
            map / VI-SLAM run.
          </p>
        </div>

        {/* Import + history */}
        <div className="space-y-4">
          <div className="space-y-2">
            <div className="text-[11px] uppercase tracking-wider text-slate-500">Import calibration file</div>
            <textarea
              className={`${input} h-28 resize-none`}
              placeholder="Paste Kalibr camchain, ORB-SLAM3 settings or OpenCV YAML…"
              value={yamlText}
              onChange={(e) => setYamlText(e.target.value)}
            />
            <div className="flex items-center gap-2">
              <label className="flex items-center gap-1 px-3 py-1.5 rounded-lg bg-slate-700 hover:bg-slate-600 text-xs text-slate-100 cursor-pointer">
                <FileUp className="w-3.5 h-3.5" /> Choose .yaml
                <input type="file" accept=".yaml,.yml,.txt" className="hidden" onChange={handleFile} />
              </label>
              <button
                onClick={handleImport}
                disabled={busy || !yamlText.trim()}
                className="flex items-center gap-1 px-3 py-1.5 rounded-lg bg-sky-600 hover:bg-sky-500 disabled:bg-slate-700 disabled:text-slate-400 text-xs text-white"
              >
                <Upload className="w-3.5 h-3.5" /> Import &amp; activate
              </button>
            </div>
          </div>

          <div className="space-y-2">
            <div className="text-[11px] uppercase tracking-wider text-slate-500 flex items-center gap-1">
              <History className="w-3.5 h-3.5" /> Profiles
            </div>
            <div className="max-h-48 overflow-y-auto space-y-1.5 pr-1">
              {history.length === 0 && <div className="text-xs text-slate-500">No saved profiles yet.</div>}
              {history.map((h) => (
                <div
                  key={h.calibration_id}
                  className={`p-2 rounded-lg border text-[11px] font-mono flex items-center justify-between gap-2 ${
                    h.is_active ? 'border-sky-500/50 bg-sky-500/10' : 'border-slate-700 bg-slate-900/60'
                  }`}
                >
                  <div className="min-w-0">
                    <div className="text-slate-200 truncate">{h.calibration_id}</div>
                    <div className="text-slate-500">
                      {h.image_resolution[0]}×{h.image_resolution[1]} · fx {h.camera_matrix.fx.toFixed(1)}
                    </div>
                  </div>
                  {h.is_active ? (
                    <CheckCircle2 className="w-4 h-4 text-sky-400 shrink-0" />
                  ) : (
                    <button
                      onClick={() => handleActivate(h.calibration_id)}
                      disabled={busy}
                      className="px-2 py-1 rounded bg-slate-700 hover:bg-slate-600 text-slate-100 shrink-0"
                    >
                      Activate
                    </button>
                  )}
                </div>
              ))}
            </div>
          </div>
        </div>
      </div>

      {message && (
        <div
          className={`p-3 rounded-lg text-xs border ${
            message.ok ? 'bg-emerald-500/10 border-emerald-500/30 text-emerald-300' : 'bg-rose-500/10 border-rose-500/30 text-rose-300'
          }`}
        >
          {message.text}
        </div>
      )}
    </div>
  );
};
