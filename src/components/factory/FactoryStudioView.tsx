import { Camera, Factory } from 'lucide-react';
import { useEffect } from 'react';
import { FactoryCameraPreset, FactorySubTab, useFactoryStore } from '../../store/useFactoryStore';
import {
  DigitalTwinDashboardPanel,
  QualityFaultsPanel,
  WorkflowDesignerPanel,
} from './FactoryAnalyticsPanels';
import {
  FactoryDesignerPanel,
  FactoryOverviewPanel,
  JobsSchedulingPanel,
  WorkstationsConveyorsPanel,
} from './FactoryPanels';
import { FactoryViewport3D } from './FactoryViewport3D';

export function FactoryStudioView() {
  const activeSubTab = useFactoryStore((s) => s.activeSubTab);
  const sim = useFactoryStore((s) => s.sim);
  useFactoryStore((s) => s.simVersion);
  const statusBanner = useFactoryStore((s) => s.statusBanner);
  const setActiveSubTab = useFactoryStore((s) => s.setActiveSubTab);
  const setCameraPreset = useFactoryStore((s) => s.setCameraPreset);
  const clearStatusBanner = useFactoryStore((s) => s.clearStatusBanner);

  useEffect(() => {
    if (!statusBanner) return;
    const t = window.setTimeout(() => clearStatusBanner(), 3500);
    return () => window.clearTimeout(t);
  }, [statusBanner, clearStatusBanner]);

  const tabs: Array<[FactorySubTab, string]> = [
    ['overview', 'Overview'],
    ['designer', 'Designer'],
    ['stations', 'Stations/Belt'],
    ['jobs', 'Jobs/Sched'],
    ['quality', 'QC/Faults'],
    ['twin', 'Twin/OEE'],
    ['workflow', 'Workflow'],
  ];

  const camPresets: Array<[FactoryCameraPreset, string]> = [
    ['iso', 'Iso'],
    ['top', 'Top'],
    ['line', 'Line'],
    ['inspect', 'Inspect'],
  ];

  return (
    <main className="flex-1 min-h-0 flex flex-col lg:flex-row overflow-hidden bg-[#141E2B] relative">
      {/* Left / Main Hero: 3D Smart Factory Digital Twin Viewport */}
      <section className="flex-1 min-w-0 min-h-[320px] relative">
        <FactoryViewport3D />

        {/* Live Telemetry HUD Bar */}
        <div className="absolute top-3 left-3 right-3 flex flex-wrap items-center justify-between gap-2 pointer-events-none">
          <div className="pointer-events-auto flex flex-wrap items-center gap-3 px-3 py-1.5 rounded-md bg-[#141E2B]/90 border border-slate-800 text-[11px] backdrop-blur">
            <span className="flex items-center gap-1.5 font-semibold text-slate-100">
              <Factory className="w-3.5 h-3.5 text-[#B2C1C5]" />
              {sim.layout.name}
            </span>
            <span className="font-mono text-[#E8E9E2]">t = {sim.simTimeS.toFixed(1)}s</span>
            <span className="font-mono text-emerald-300">
              Jobs {sim.kpis.completedJobs}/{sim.jobs.length}
            </span>
            <span className="font-mono text-[#E8E9E2]">OEE {sim.kpis.oee.oeePct.toFixed(1)}%</span>
            {sim.activeFaults.length > 0 && (
              <span className="px-1.5 py-0.5 rounded bg-rose-500/20 border border-rose-500/50 text-rose-200 font-mono text-[10px]">
                {sim.activeFaults.length} Fault(s)
              </span>
            )}
          </div>

          <div className="pointer-events-auto flex items-center gap-1 px-2 py-1 rounded-md bg-[#141E2B]/90 border border-slate-800 text-[10px]">
            <Camera className="w-3 h-3 text-[#B2C1C5] mr-1" />
            {camPresets.map(([preset, label]) => (
              <button
                key={preset}
                type="button"
                onClick={() => setCameraPreset(preset)}
                className="px-1.5 py-0.5 rounded hover:bg-slate-800 text-slate-300 hover:text-[#E8E9E2] cursor-pointer"
              >
                {label}
              </button>
            ))}
          </div>
        </div>

        {statusBanner && (
          <div
            role="status"
            aria-live="polite"
            className="absolute bottom-3 left-3 max-w-md px-3 py-1.5 text-xs text-slate-100 bg-[#26394D] border border-[#71899B] rounded-md shadow-lg"
          >
            {statusBanner}
          </div>
        )}
      </section>

      {/* Right Studio Control & Analytics Drawer */}
      <aside className="w-full lg:w-[400px] xl:w-[420px] shrink-0 h-[46vh] lg:h-full bg-[#26394D] border-t lg:border-t-0 lg:border-l border-slate-800/90 flex flex-col">
        <div className="p-2 border-b border-slate-800/90 bg-[#141E2B]">
          <div className="flex flex-wrap gap-1">
            {tabs.map(([id, label]) => {
              const active = activeSubTab === id;
              return (
                <button
                  key={id}
                  type="button"
                  onClick={() => setActiveSubTab(id)}
                  className={`px-2 py-1 text-[10px] font-medium rounded border cursor-pointer transition-colors ${
                    active
                      ? 'bg-[#71899B]/35 text-[#E8E9E2] border-[#71899B]'
                      : 'bg-[#141E2B] text-slate-400 hover:text-slate-200 border-slate-800'
                  }`}
                >
                  {label}
                </button>
              );
            })}
          </div>
        </div>

        <div className="flex-1 overflow-y-auto p-3">
          {activeSubTab === 'overview' && <FactoryOverviewPanel />}
          {activeSubTab === 'designer' && <FactoryDesignerPanel />}
          {activeSubTab === 'stations' && <WorkstationsConveyorsPanel />}
          {activeSubTab === 'jobs' && <JobsSchedulingPanel />}
          {activeSubTab === 'quality' && <QualityFaultsPanel />}
          {activeSubTab === 'twin' && <DigitalTwinDashboardPanel />}
          {activeSubTab === 'workflow' && <WorkflowDesignerPanel />}
        </div>
      </aside>
    </main>
  );
}
