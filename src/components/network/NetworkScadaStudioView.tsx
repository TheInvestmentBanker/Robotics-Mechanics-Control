import React, { useEffect, useRef } from 'react';
import {
  Activity,
  Cpu,
  Database,
  Factory,
  FileCode2,
  FolderTree,
  LayoutGrid,
  Monitor,
  Network,
  Pause,
  Play,
  RotateCcw,
  ShieldAlert,
  StepForward,
  Terminal,
  WifiOff,
  X,
} from 'lucide-react';
import { getNetworkMetricsSnapshot } from '../../simulation/network/networkEngine';
import { useFactoryStore } from '../../store/useFactoryStore';
import { NetworkSubTab, useNetworkStore } from '../../store/useNetworkStore';
import { MessageMonitorPanel, SecurityAndFaultsPanel } from './DiagnosticsSecurityTracePanels';
import { NetworkTopologyRegistryPanel } from './NetworkTopologyRegistryPanel';
import { HistorianPanel, ModbusPanel, OpcUaExplorerPanel } from './ProtocolsAndHistorianPanels';
import { DistributedPlcPanel, ProcessGraphicsPanel, ScadaOverviewPanel } from './ScadaAndProcessPanels';

interface NetworkScadaStudioViewProps {
  onOpenFactoryView?: () => void;
  onOpenPlcView?: () => void;
}

const SUB_TABS: Array<{ id: NetworkSubTab; label: string; icon: React.ComponentType<{ className?: string }> }> = [
  { id: 'topology', label: 'Topology & IP', icon: Network },
  { id: 'scada', label: 'SCADA Overview', icon: Monitor },
  { id: 'graphics', label: 'Process Graphics', icon: LayoutGrid },
  { id: 'distributed', label: 'Distributed PLCs', icon: Cpu },
  { id: 'modbus', label: 'Modbus TCP / RTU', icon: FileCode2 },
  { id: 'opcua', label: 'OPC UA Model', icon: FolderTree },
  { id: 'historian', label: 'Historian & Trends', icon: Database },
  { id: 'security', label: 'Diagnostics & Security', icon: ShieldAlert },
  { id: 'trace', label: 'Traffic Monitor', icon: Terminal },
];

export const NetworkScadaStudioView: React.FC<NetworkScadaStudioViewProps> = ({
  onOpenFactoryView,
  onOpenPlcView,
}) => {
  const {
    activeSubTab,
    setActiveSubTab,
    sys,
    playing,
    setPlaying,
    stepNetworkAndFactory,
    runSignatureDistributedDemo,
    injectPartitionDemo,
    restoreAndRecoverNetwork,
    statusBanner,
    clearStatusBanner,
  } = useNetworkStore();

  const factorySim = useFactoryStore((s) => s.sim);
  const rafRef = useRef<number | null>(null);
  const lastFrameTimeRef = useRef<number>(0);

  // Single shared simulation clock loop when running in Net / SCADA studio
  useEffect(() => {
    if (!playing) {
      if (rafRef.current !== null) cancelAnimationFrame(rafRef.current);
      rafRef.current = null;
      return;
    }

    lastFrameTimeRef.current = performance.now();
    let accum = 0;

    const tick = (now: number) => {
      const dtSec = Math.min(0.1, (now - lastFrameTimeRef.current) / 1000);
      lastFrameTimeRef.current = now;
      accum += dtSec;

      if (accum >= 0.1) {
        const stepDt = Math.min(0.25, accum);
        accum = 0;
        useNetworkStore.getState().stepNetworkAndFactory(stepDt);
      }
      rafRef.current = requestAnimationFrame(tick);
    };

    rafRef.current = requestAnimationFrame(tick);
    return () => {
      if (rafRef.current !== null) cancelAnimationFrame(rafRef.current);
      rafRef.current = null;
    };
  }, [playing]);

  const metrics = getNetworkMetricsSnapshot(sys.net);

  return (
    <div className="flex flex-col h-full bg-slate-950 text-slate-100 overflow-hidden">
      {/* Header & Coupled Simulation Clock Bar */}
      <div className="shrink-0 border-b border-slate-800 bg-slate-900/95 px-4 py-2.5 flex flex-wrap items-center justify-between gap-3">
        <div>
          <div className="flex items-center gap-2">
            <Network className="w-4 h-4 text-[#B2C1C5]" />
            <h2 className="text-sm font-bold text-slate-100">
              Industrial Communication Networks, SCADA &amp; Distributed Automation Studio
            </h2>
          </div>
          <p className="text-[11px] text-slate-400">
            Single synchronized clock: t = {factorySim.simTimeS.toFixed(1)}s | Preset: {sys.net.topology.topologyKind.toUpperCase()} | Delivery: {metrics.deliveryRatioPct}% ({metrics.deliveredCount} msgs) | Historian Points: {Object.values(sys.historian.recordsByTag).reduce((s, a) => s + a.length, 0)}
          </p>
        </div>

        <div className="flex flex-wrap items-center gap-1.5">
          <button
            type="button"
            onClick={() => setPlaying(!playing)}
            className={`inline-flex items-center gap-1 px-2.5 py-1.5 rounded text-xs font-medium ${
              playing
                ? 'bg-amber-600 hover:bg-amber-500 text-white'
                : 'bg-emerald-600 hover:bg-emerald-500 text-white'
            }`}
          >
            {playing ? <Pause className="w-3.5 h-3.5" /> : <Play className="w-3.5 h-3.5" />}
            {playing ? 'Pause Clock' : 'Run Coupled Clock'}
          </button>

          <button
            type="button"
            onClick={() => stepNetworkAndFactory(0.2)}
            className="inline-flex items-center gap-1 px-2.5 py-1.5 rounded bg-slate-800 hover:bg-slate-700 border border-slate-700 text-xs text-slate-200"
          >
            <StepForward className="w-3.5 h-3.5" /> Step +0.2s
          </button>

          <button
            type="button"
            onClick={runSignatureDistributedDemo}
            className="inline-flex items-center gap-1 px-2.5 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] text-xs font-semibold"
          >
            <Activity className="w-3.5 h-3.5" /> Start Distributed Smart Factory
          </button>

          <button
            type="button"
            onClick={injectPartitionDemo}
            className="inline-flex items-center gap-1 px-2.5 py-1.5 rounded bg-rose-600/80 hover:bg-rose-500 text-white text-xs font-medium"
          >
            <WifiOff className="w-3.5 h-3.5" /> Partition PLC-1↔PLC-2
          </button>

          <button
            type="button"
            onClick={restoreAndRecoverNetwork}
            className="inline-flex items-center gap-1 px-2.5 py-1.5 rounded bg-emerald-700/80 hover:bg-emerald-600 text-white text-xs font-medium"
          >
            <RotateCcw className="w-3.5 h-3.5" /> Restore Network
          </button>

          {onOpenFactoryView && (
            <button
              type="button"
              onClick={onOpenFactoryView}
              className="inline-flex items-center gap-1 px-2.5 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] text-xs font-medium"
            >
              <Factory className="w-3.5 h-3.5" /> View 3D Factory
            </button>
          )}
          {onOpenPlcView && (
            <button
              type="button"
              onClick={onOpenPlcView}
              className="inline-flex items-center gap-1 px-2.5 py-1.5 rounded bg-slate-800 hover:bg-slate-700 border border-slate-700 text-slate-200 text-xs font-medium"
            >
              <Cpu className="w-3.5 h-3.5" /> PLC Studio
            </button>
          )}
        </div>
      </div>

      {/* Sub-navigation Tabs */}
      <div className="shrink-0 border-b border-slate-800 bg-slate-900/70 px-4 py-1.5 flex flex-wrap gap-1">
        {SUB_TABS.map((t) => {
          const Icon = t.icon;
          const active = activeSubTab === t.id;
          return (
            <button
              key={t.id}
              type="button"
              onClick={() => setActiveSubTab(t.id)}
              className={`inline-flex items-center gap-1.5 px-2.5 py-1.5 rounded-md text-xs font-medium transition ${
                active
                  ? 'bg-[#71899B]/30 text-[#E8E9E2] border border-[#71899B]'
                  : 'text-slate-400 hover:text-slate-200 hover:bg-slate-800/70 border border-transparent'
              }`}
            >
              <Icon className="w-3.5 h-3.5" />
              {t.label}
            </button>
          );
        })}
      </div>

      {/* Status Notification Banner */}
      {statusBanner && (
        <div className="shrink-0 bg-[#405B72]/80 border-b border-[#71899B] px-4 py-1.5 flex items-center justify-between text-xs text-[#E8E9E2]">
          <span>{statusBanner}</span>
          <button
            type="button"
            onClick={clearStatusBanner}
            className="text-[#B2C1C5] hover:text-white p-0.5"
            aria-label="Dismiss banner"
          >
            <X className="w-3.5 h-3.5" />
          </button>
        </div>
      )}

      {/* Main Content Area */}
      <div className="flex-1 min-h-0 overflow-y-auto p-4">
        {activeSubTab === 'topology' && <NetworkTopologyRegistryPanel />}
        {activeSubTab === 'scada' && <ScadaOverviewPanel />}
        {activeSubTab === 'graphics' && <ProcessGraphicsPanel />}
        {activeSubTab === 'distributed' && <DistributedPlcPanel />}
        {activeSubTab === 'modbus' && <ModbusPanel />}
        {activeSubTab === 'opcua' && <OpcUaExplorerPanel />}
        {activeSubTab === 'historian' && <HistorianPanel />}
        {activeSubTab === 'security' && <SecurityAndFaultsPanel />}
        {activeSubTab === 'trace' && <MessageMonitorPanel />}
      </div>
    </div>
  );
};
