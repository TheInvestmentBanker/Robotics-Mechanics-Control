import { Play, RotateCcw, Square } from 'lucide-react';
import { useState } from 'react';
import { useFactoryStore } from '../../store/useFactoryStore';
import { useNetworkStore } from '../../store/useNetworkStore';

const QUALITY_BADGE: Record<string, string> = {
  Good: 'bg-emerald-500/20 border-emerald-500/45 text-emerald-300',
  Uncertain: 'bg-amber-500/20 border-amber-500/45 text-amber-300',
  Stale: 'bg-amber-950/50 border-amber-400 text-amber-200',
  Bad: 'bg-rose-500/20 border-rose-500/50 text-rose-200',
};

export function ScadaOverviewPanel() {
  const sys = useNetworkStore((s) => s.sys);
  useNetworkStore((s) => s.netVersion);
  const fSim = useFactoryStore((s) => s.sim);
  useFactoryStore((s) => s.simVersion);

  const issueScadaCommand = useNetworkStore((s) => s.issueScadaCommand);

  return (
    <div className="space-y-3 text-[11px] max-w-7xl mx-auto">
      {/* Supervisory Control Bar */}
      <div className="p-3 rounded-md bg-[#26394D] border border-slate-800 flex flex-wrap items-center justify-between gap-2">
        <div>
          <span className="font-semibold text-slate-100 block">
            SCADA Supervisory Station (Network-Routed Commands Only)
          </span>
          <span className="text-[10px] text-slate-400">
            Production State: <strong className={sys.supervisoryRunning ? 'text-emerald-300' : 'text-amber-300'}>{sys.supervisoryRunning ? 'RUNNING' : 'STOPPED'}</strong> · Active Alarms: {sys.plc1.alarms.getUnresolved().length} · Comm Timeout Hold: {sys.handshake.commTimeoutHoldActive ? 'ACTIVE' : 'Clear'}
          </span>
        </div>

        <div className="flex flex-wrap gap-1.5 text-[10px]">
          <button
            type="button"
            onClick={() => issueScadaCommand('START_PRODUCTION')}
            className="flex items-center gap-1 px-2.5 py-1.5 rounded bg-emerald-400 text-slate-950 font-semibold cursor-pointer"
          >
            <Play className="w-3 h-3" /> Start Production
          </button>
          <button
            type="button"
            onClick={() => issueScadaCommand('STOP_PRODUCTION')}
            className="flex items-center gap-1 px-2.5 py-1.5 rounded bg-slate-700 text-slate-100 font-semibold cursor-pointer"
          >
            <Square className="w-3 h-3" /> Stop Production
          </button>
          <button
            type="button"
            onClick={() => issueScadaCommand('ACK_ALARMS')}
            className="px-2.5 py-1.5 rounded bg-amber-500/20 border border-amber-500/45 text-amber-200 cursor-pointer"
          >
            Ack Alarms
          </button>
          <button
            type="button"
            onClick={() => issueScadaCommand('RESUME_RECOVERY')}
            className="flex items-center gap-1 px-2.5 py-1.5 rounded bg-[#71899B] text-slate-950 font-semibold cursor-pointer"
          >
            <RotateCcw className="w-3 h-3" /> Recover &amp; Resume
          </button>
        </div>
      </div>

      {/* Live SCADA Tag Database with Data Quality */}
      <div className="p-3 rounded-md bg-[#26394D] border border-slate-800 space-y-2">
        <div className="flex justify-between items-center">
          <span className="font-semibold text-slate-200">
            Live SCADA Tag Database ({sys.scadaTags.length} Registered Tags)
          </span>
          <span className="font-mono text-[10px] text-[#E8E9E2]">
            Jobs Done {fSim.kpis.completedJobs}/{fSim.jobs.length} · Belt {fSim.conveyors[0]?.direction ?? 'stopped'}
          </span>
        </div>

        <div className="overflow-x-auto">
          <table className="w-full text-left font-mono text-[10px] border-collapse">
            <thead>
              <tr className="text-slate-400 border-b border-slate-800 font-sans">
                <th className="py-1.5">Tag Name</th>
                <th className="py-1.5">Type</th>
                <th className="py-1.5">Source Device</th>
                <th className="py-1.5">Address / Node</th>
                <th className="py-1.5">Live Value</th>
                <th className="py-1.5">Quality</th>
              </tr>
            </thead>
            <tbody>
              {sys.scadaTags.map((t) => (
                <tr key={t.id} className="border-b border-slate-800/50 text-slate-200">
                  <td className="py-1 text-[#E8E9E2]">{t.tagName}</td>
                  <td className="py-1 text-slate-400">{t.dataType}</td>
                  <td className="py-1">{t.sourceDeviceId}</td>
                  <td className="py-1 text-slate-400">{t.sourceAddress}</td>
                  <td className="py-1 text-amber-200">
                    {t.quality === 'Bad' ? '???' : `${String(t.value)} ${t.unit !== 'bool' && t.unit !== 'state' ? t.unit : ''}`}
                  </td>
                  <td className="py-1">
                    <span className={`px-1.5 py-0.5 rounded border text-[9px] font-semibold ${QUALITY_BADGE[t.quality] ?? ''}`}>
                      {t.quality.toUpperCase()}
                    </span>
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      </div>
    </div>
  );
}

export function ProcessGraphicsPanel() {
  const sys = useNetworkStore((s) => s.sys);
  useNetworkStore((s) => s.netVersion);
  const updateProcessSymbol = useNetworkStore((s) => s.updateProcessSymbol);

  const [selSymId, setSelSymId] = useState(sys.processSymbols[0]?.id ?? 'sym-conv');
  const tagMap = new Map(sys.scadaTags.map((t) => [t.id, t]));
  const selSym = sys.processSymbols.find((s) => s.id === selSymId);

  return (
    <div className="grid grid-cols-1 lg:grid-cols-12 gap-3 text-[11px] max-w-7xl mx-auto">
      <div className="lg:col-span-8 p-3 rounded-md bg-[#26394D] border border-slate-800 space-y-2">
        <span className="font-semibold text-slate-200 block">
          SCADA Process Overview Diagram (Live Tag-Driven Symbols)
        </span>
        <svg viewBox="0 0 720 265" className="w-full h-72 bg-[#141E2B] border border-slate-800 rounded">
          {/* Process Flow Piping/Belt Backbone */}
          <line x1="75" y1="120" x2="625" y2="120" stroke="#405B72" strokeWidth="6" />

          {sys.processSymbols
            .filter((s) => s.visible)
            .map((sym) => {
              const tag = tagMap.get(sym.tagId);
              const bad = tag?.quality === 'Bad' || tag?.quality === 'Stale';
              const alarm =
                bad ||
                (sym.alarmOnTrue && tag?.value === true) ||
                (sym.highThreshold !== undefined && typeof tag?.value === 'number' && tag.value >= sym.highThreshold);
              const stroke = alarm ? '#ef4444' : tag?.value === true || tag?.value === 'executing' ? '#10b981' : '#38bdf8';

              return (
                <g key={sym.id} transform={`translate(${sym.x}, ${sym.y})`} onClick={() => setSelSymId(sym.id)} className="cursor-pointer">
                  <rect
                    x="-42"
                    y="-26"
                    width="84"
                    height="52"
                    rx="6"
                    fill="#26394D"
                    stroke={sym.id === selSymId ? '#f59e0b' : stroke}
                    strokeWidth={sym.id === selSymId ? 2.4 : 1.5}
                  />
                  <text x="0" y="-10" textAnchor="middle" fill="#B2C1C5" fontSize="8" fontFamily="monospace">
                    [{sym.kind.toUpperCase()}]
                  </text>
                  <text x="0" y="3" textAnchor="middle" fill="#E8E9E2" fontSize="9.2" fontWeight="bold">
                    {sym.label.slice(0, 14)}
                  </text>
                  <text x="0" y="17" textAnchor="middle" fill={alarm ? '#fca5a5' : '#67e8f9'} fontSize="9" fontFamily="monospace">
                    {bad ? `${tag?.quality}` : `${String(tag?.value ?? '—')} ${tag?.unit !== 'bool' && tag?.unit !== 'state' ? tag?.unit ?? '' : ''}`}
                  </text>
                </g>
              );
            })}
        </svg>
      </div>

      {/* Editable Symbol Configurator */}
      <div className="lg:col-span-4 p-3 rounded-md bg-[#26394D] border border-slate-800 space-y-2.5">
        <span className="font-semibold text-amber-300 block">Edit Process Graphic Symbol</span>
        {selSym && (
          <div className="space-y-2 text-[10px]">
            <label className="text-slate-400 space-y-0.5 block">
              <span>Symbol Label</span>
              <input
                value={selSym.label}
                onChange={(e) => updateProcessSymbol(selSym.id, { label: e.target.value })}
                className="w-full px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200"
              />
            </label>
            <label className="text-slate-400 space-y-0.5 block">
              <span>High Alarm Threshold (Optional)</span>
              <input
                type="number"
                value={selSym.highThreshold ?? 55}
                onChange={(e) => updateProcessSymbol(selSym.id, { highThreshold: Number(e.target.value) })}
                className="w-full px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200 font-mono"
              />
            </label>
            <label className="flex items-center gap-2 text-slate-300 cursor-pointer">
              <input
                type="checkbox"
                checked={selSym.visible}
                onChange={(e) => updateProcessSymbol(selSym.id, { visible: e.target.checked })}
                className="accent-[#71899B]"
              />
              Visible on Process Screen
            </label>
          </div>
        )}
      </div>
    </div>
  );
}

export function DistributedPlcPanel() {
  const sys = useNetworkStore((s) => s.sys);
  useNetworkStore((s) => s.netVersion);
  const hs = sys.handshake;

  return (
    <div className="space-y-3 text-[11px] max-w-6xl mx-auto">
      <div className="grid grid-cols-1 md:grid-cols-3 gap-3">
        {[
          { plc: sys.plc1, role: 'Conveyor & Material Infeed', unit: 1 },
          { plc: sys.plc2, role: 'Robot Sorting & Assembly', unit: 2 },
          { plc: sys.plc3, role: 'QC Inspection & Packaging', unit: 3 },
        ].map(({ plc, role, unit }) => {
          const online = sys.net.topology.devices.find((d) => d.id === plc.id)?.online ?? true;
          return (
            <div key={plc.id} className="p-3 rounded-md bg-[#26394D] border border-slate-800 space-y-1.5">
              <div className="flex items-center justify-between">
                <span className="font-semibold text-slate-100">{plc.id.toUpperCase()} (Unit {unit})</span>
                <span className={`px-1.5 py-0.5 rounded font-mono text-[9px] border ${online ? 'bg-emerald-500/20 border-emerald-500/45 text-emerald-200' : 'bg-rose-500/20 border-rose-500/45 text-rose-200'}`}>
                  {online ? plc.mode : 'NET OFFLINE'}
                </span>
              </div>
              <div className="text-[10px] text-[#E8E9E2]">{role}</div>
              <div className="font-mono text-[9.5px] text-slate-400">
                Scans: {plc.diagnostics.scanCount} · SFC: {plc.sfcRuntime.activeStepId}
              </div>
            </div>
          );
        })}
      </div>

      {/* Network Handshake Status */}
      <div className="p-3 rounded-md bg-[#26394D] border border-slate-800 space-y-2">
        <span className="font-semibold text-slate-200 block">
          Network-Routed PLC-to-PLC Handshake Matrix
        </span>
        <div className="grid grid-cols-2 sm:grid-cols-3 gap-2 font-mono text-[10px]">
          {[
            ['PLC-1 ↔ PLC-2 Link', hs.plc1ToPlc2CommHealthy],
            ['PLC-2 ↔ PLC-3 Link', hs.plc2ToPlc3CommHealthy],
            ['Req: Material Ready', hs.plc1MaterialReadyReq],
            ['Ack: Robot Sort Ack', hs.plc2SortAck],
            ['Ack: QC Data Consumed', hs.plc3ConsumedAck],
            ['Comm Timeout Safe Hold', hs.commTimeoutHoldActive],
          ].map(([label, val]) => (
            <div key={String(label)} className="flex justify-between px-2 py-1.5 rounded bg-[#141E2B] border border-slate-800">
              <span className="font-sans text-slate-300">{label}</span>
              <span className={label === 'Comm Timeout Safe Hold' ? (val ? 'text-rose-300 font-bold' : 'text-emerald-300') : val ? 'text-emerald-300' : 'text-slate-500'}>
                {val ? 'TRUE' : 'FALSE'}
              </span>
            </div>
          ))}
        </div>
      </div>
    </div>
  );
}
