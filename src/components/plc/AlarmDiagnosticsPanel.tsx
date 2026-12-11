import { useState } from 'react';
import { Bell, Check, Cpu } from 'lucide-react';
import type { AlarmLifecycleState } from '../../simulation/plc/alarms';
import { usePlcStore } from '../../store/usePlcStore';

export function AlarmDiagnosticsPanel() {
  const plc = usePlcStore((s) => s.plc);
  usePlcStore((s) => s.plcVersion);
  const acknowledgeAlarm = usePlcStore((s) => s.acknowledgeAlarm);
  const acknowledgeAllAlarms = usePlcStore((s) => s.acknowledgeAllAlarms);

  const [filter, setFilter] = useState<'all' | AlarmLifecycleState>('all');
  const d = plc.diagnostics;

  const shownAlarms = plc.alarms.records
    .filter((a) => filter === 'all' || a.state === filter)
    .slice()
    .reverse();

  return (
    <div className="grid grid-cols-1 lg:grid-cols-12 gap-3 text-[11px] max-w-6xl mx-auto">
      {/* Centralized Alarm Console & History */}
      <div className="lg:col-span-7 p-3 rounded-md bg-[#26394D] border border-slate-800 space-y-2.5">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <span className="font-semibold text-slate-200 flex items-center gap-1.5">
            <Bell className="w-3.5 h-3.5 text-amber-400" />
            Industrial Alarm Monitor ({plc.alarms.records.length} logged)
          </span>
          <div className="flex items-center gap-1 text-[10px]">
            {(['all', 'active', 'acknowledged', 'cleared'] as const).map((f) => (
              <button
                key={f}
                type="button"
                onClick={() => setFilter(f)}
                className={`px-2 py-0.5 rounded border uppercase font-mono cursor-pointer ${
                  filter === f
                    ? 'bg-amber-500/20 border-amber-400 text-amber-200'
                    : 'bg-[#141E2B] border-slate-800 text-slate-400'
                }`}
              >
                {f}
              </button>
            ))}
            <button
              type="button"
              onClick={acknowledgeAllAlarms}
              className="px-2 py-0.5 rounded bg-emerald-400 text-slate-950 font-semibold cursor-pointer ml-1"
            >
              Ack All
            </button>
          </div>
        </div>

        <div className="space-y-1.5 max-h-72 overflow-y-auto">
          {shownAlarms.length === 0 ? (
            <div className="text-slate-500 text-[10px] py-4 text-center">
              No alarms match filter "{filter}".
            </div>
          ) : (
            shownAlarms.map((a) => (
              <div
                key={a.id}
                className={`p-2 rounded border flex items-center justify-between gap-2 text-[10px] ${
                  a.state === 'active'
                    ? 'bg-rose-950/30 border-rose-500/50 text-rose-200'
                    : a.state === 'acknowledged'
                    ? 'bg-amber-950/25 border-amber-500/40 text-amber-200'
                    : 'bg-[#141E2B] border-slate-800 text-slate-400'
                }`}
              >
                <div>
                  <div className="font-mono">
                    <strong>{a.id}</strong> · {a.source} · t={a.activatedAtS.toFixed(1)}s ·{' '}
                    <span className="uppercase font-semibold">{a.state}</span>
                  </div>
                  <div>{a.description}</div>
                </div>
                {a.state === 'active' && (
                  <button
                    type="button"
                    onClick={() => acknowledgeAlarm(a.id)}
                    className="flex items-center gap-1 px-2 py-1 rounded bg-emerald-400 text-slate-950 font-semibold shrink-0 cursor-pointer"
                  >
                    <Check className="w-3 h-3" /> Ack
                  </button>
                )}
              </div>
            ))
          )}
        </div>
      </div>

      {/* Virtual PLC Controller Diagnostics */}
      <div className="lg:col-span-5 p-3 rounded-md bg-[#26394D] border border-slate-800 space-y-2.5">
        <span className="font-semibold text-[#E8E9E2] flex items-center gap-1.5">
          <Cpu className="w-3.5 h-3.5" />
          Virtual PLC Scan Diagnostics
        </span>

        <div className="grid grid-cols-2 gap-1.5 font-mono text-[10px]">
          {[
            ['Controller ID', plc.id],
            ['PLC Mode', plc.mode],
            ['Scan Count', String(d.scanCount)],
            ['Fixed Scan dt', `${(d.scanIntervalS * 1000).toFixed(0)} ms`],
            ['Last Scan Sim t', `${d.lastScanTimeS.toFixed(2)} s`],
            ['Virtual Exec (Sim)', `${d.lastExecDurationUs} µs (proxy)`],
            ['Program Rungs', String(d.rungCount)],
            ['Active DI / DO', `${d.activeInputCount} / ${d.activeOutputCount}`],
          ].map(([k, v]) => (
            <div key={k} className="p-2 rounded bg-[#141E2B] border border-slate-800">
              <div className="text-slate-500 text-[9px] font-sans">{k}</div>
              <div className="text-slate-100 font-semibold">{v}</div>
            </div>
          ))}
        </div>

        <div className="p-2 rounded bg-[#141E2B] border border-slate-800 text-[9.5px] text-slate-400">
          All scan times and µs execution estimates represent deterministic virtual controller telemetry—not physical PLC scan jitter or real hardware fieldbus latency.
        </div>

        <div className="space-y-1">
          <span className="font-semibold text-slate-300 text-[10px] block">Mode &amp; Fault Log</span>
          <div className="max-h-28 overflow-y-auto space-y-0.5 font-mono text-[9px] text-slate-400">
            {plc.executionLog.slice(-10).reverse().map((l, idx) => (
              <div key={idx}>
                t={l.timeS.toFixed(1)}s [Scan {l.scan}] · {l.message}
              </div>
            ))}
          </div>
        </div>
      </div>
    </div>
  );
}
