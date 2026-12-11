import { CircuitBoard, Factory, Play, ShieldCheck, StepForward } from 'lucide-react';
import { useEffect } from 'react';
import { useFactoryStore } from '../../store/useFactoryStore';
import { PlcSubTab, usePlcStore } from '../../store/usePlcStore';
import { AlarmDiagnosticsPanel } from './AlarmDiagnosticsPanel';
import { FbdEditorPanel, IoConfigPanel } from './FbdAndIoPanels';
import { LadderEditorPanel } from './LadderEditorPanel';
import { HmiOperatorPanel, RobotProgramPanel, SfcInterlocksPanel } from './SfcRobotHmiPanels';

interface PlcStudioViewProps {
  onOpenFactoryView: () => void;
}

export function PlcStudioView({ onOpenFactoryView }: PlcStudioViewProps) {
  const activeSubTab = usePlcStore((s) => s.activeSubTab);
  const plc = usePlcStore((s) => s.plc);
  usePlcStore((s) => s.plcVersion);
  const plcAuthorityEnabled = usePlcStore((s) => s.plcAuthorityEnabled);
  const statusBanner = usePlcStore((s) => s.statusBanner);

  const factorySim = useFactoryStore((s) => s.sim);
  useFactoryStore((s) => s.simVersion);

  const setActiveSubTab = usePlcStore((s) => s.setActiveSubTab);
  const setPlcMode = usePlcStore((s) => s.setPlcMode);
  const setPlcAuthorityEnabled = usePlcStore((s) => s.setPlcAuthorityEnabled);
  const stepPlcScanOnce = usePlcStore((s) => s.stepPlcScanOnce);
  const stepFactoryWithPlcOnce = usePlcStore((s) => s.stepFactoryWithPlcOnce);
  const clearStatusBanner = usePlcStore((s) => s.clearStatusBanner);

  useEffect(() => {
    if (!statusBanner) return;
    const t = window.setTimeout(() => clearStatusBanner(), 3500);
    return () => window.clearTimeout(t);
  }, [statusBanner, clearStatusBanner]);

  const tabs: Array<[PlcSubTab, string]> = [
    ['ladder', 'PLC & Ladder'],
    ['fbd', 'Function Blocks'],
    ['io', 'I/O & Analog'],
    ['sfc', 'SFC & Interlocks'],
    ['robot', 'Robot Prog'],
    ['hmi', 'HMI Panel'],
    ['alarms', 'Alarms & Diag'],
  ];

  const activeAlarmCount = plc.alarms.getUnresolved().length;

  return (
    <main className="flex-1 min-h-0 flex flex-col bg-[#141E2B] overflow-hidden relative">
      {/* PLC Controller Header Strip */}
      <div className="px-4 py-2 bg-[#141E2B] border-b border-slate-800/90 flex flex-wrap items-center justify-between gap-2 text-[11px]">
        <div className="flex flex-wrap items-center gap-3">
          <span className="font-semibold text-slate-100 flex items-center gap-1.5">
            <CircuitBoard className="w-4 h-4 text-[#B2C1C5]" />
            {plc.name}
          </span>

          <div className="flex items-center gap-1 bg-[#141E2B] p-0.5 rounded border border-slate-800 font-mono text-[10px]">
            {(['RUN', 'PAUSE', 'STOP'] as const).map((m) => (
              <button
                key={m}
                type="button"
                onClick={() => setPlcMode(m)}
                className={`px-2 py-0.5 rounded cursor-pointer ${
                  plc.mode === m
                    ? m === 'RUN'
                      ? 'bg-emerald-500 text-slate-950 font-bold'
                      : m === 'PAUSE'
                      ? 'bg-amber-400 text-slate-950 font-bold'
                      : 'bg-slate-600 text-white font-bold'
                    : 'text-slate-400 hover:text-slate-200'
                }`}
              >
                {m}
              </button>
            ))}
            {plc.mode === 'FAULT' && (
              <span className="px-2 py-0.5 rounded bg-rose-500 text-white font-bold">FAULT</span>
            )}
          </div>

          <button
            type="button"
            onClick={() => setPlcAuthorityEnabled(!plcAuthorityEnabled)}
            className={`flex items-center gap-1 px-2 py-1 rounded border text-[10px] cursor-pointer ${
              plcAuthorityEnabled
                ? 'bg-emerald-500/15 border-emerald-500/45 text-emerald-200'
                : 'bg-[#141E2B] border-slate-700 text-slate-400'
            }`}
          >
            <ShieldCheck className="w-3.5 h-3.5" />
            PLC Controls Factory: {plcAuthorityEnabled ? 'ON' : 'OFF'}
          </button>
        </div>

        <div className="flex flex-wrap items-center gap-1.5 text-[10px]">
          <span className="font-mono text-slate-400 mr-1">
            Scan #{plc.diagnostics.scanCount} · Plant t={factorySim.simTimeS.toFixed(1)}s
          </span>
          <button
            type="button"
            onClick={() => stepPlcScanOnce()}
            className="flex items-center gap-1 px-2 py-1 rounded bg-[#26394D] border border-slate-700 hover:border-[#71899B] text-slate-200 cursor-pointer"
          >
            <StepForward className="w-3 h-3 text-[#B2C1C5]" /> Scan 1x
          </button>
          <button
            type="button"
            onClick={() => stepFactoryWithPlcOnce(0.2)}
            className="flex items-center gap-1 px-2 py-1 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-slate-950 font-semibold cursor-pointer"
          >
            <Play className="w-3 h-3" /> Step Coupled (0.2s)
          </button>
          <button
            type="button"
            onClick={onOpenFactoryView}
            className="flex items-center gap-1 px-2.5 py-1 rounded bg-amber-500/15 border border-amber-500/45 hover:bg-amber-500/25 text-amber-200 cursor-pointer"
          >
            <Factory className="w-3 h-3" /> View 3D Factory
          </button>
        </div>
      </div>

      {/* Sub-tab Ribbon */}
      <div className="px-4 py-1.5 bg-[#141E2B] border-b border-slate-800/80 flex flex-wrap items-center gap-1.5">
        {tabs.map(([id, label]) => {
          const active = activeSubTab === id;
          return (
            <button
              key={id}
              type="button"
              onClick={() => setActiveSubTab(id)}
              className={`px-2.5 py-1 rounded text-[11px] font-medium border cursor-pointer transition-colors ${
                active
                  ? 'bg-[#71899B]/35 border-[#71899B] text-[#E8E9E2]'
                  : 'bg-[#141E2B] border-slate-800 text-slate-400 hover:text-slate-200'
              }`}
            >
              {label}
              {id === 'alarms' && activeAlarmCount > 0 && (
                <span className="ml-1.5 px-1.5 py-0.2 rounded-full bg-rose-500 text-white text-[9px] font-mono">
                  {activeAlarmCount}
                </span>
              )}
            </button>
          );
        })}
      </div>

      {/* Main Content Area */}
      <div className="flex-1 min-h-0 overflow-y-auto p-3 flex flex-col">
        {activeSubTab === 'ladder' && <LadderEditorPanel />}
        {activeSubTab === 'fbd' && <FbdEditorPanel />}
        {activeSubTab === 'io' && <IoConfigPanel />}
        {activeSubTab === 'sfc' && <SfcInterlocksPanel />}
        {activeSubTab === 'robot' && <RobotProgramPanel />}
        {activeSubTab === 'hmi' && <HmiOperatorPanel />}
        {activeSubTab === 'alarms' && <AlarmDiagnosticsPanel />}
      </div>

      {statusBanner && (
        <div
          role="status"
          aria-live="polite"
          className="fixed bottom-4 right-4 z-40 max-w-md px-3.5 py-2 text-xs text-slate-100 bg-[#26394D] border border-[#71899B] rounded-md shadow-lg"
        >
          {statusBanner}
        </div>
      )}
    </main>
  );
}
