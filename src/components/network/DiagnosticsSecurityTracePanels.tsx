import React, { useState } from 'react';
import {
  Lock,
  Network,
  ShieldAlert,
  ShieldCheck,
  Terminal,
  Wifi,
  WifiOff,
} from 'lucide-react';
import { getNetworkMetricsSnapshot } from '../../simulation/network/networkEngine';
import { useNetworkStore } from '../../store/useNetworkStore';

export const SecurityAndFaultsPanel: React.FC = () => {
  const {
    sys,
    lastPingReport,
    runPingDiagnostic,
    setNetworkFaultParams,
    runSecurityExperiment,
    injectPartitionDemo,
    restoreAndRecoverNetwork,
    stepNetworkAndFactory,
  } = useNetworkStore();

  const devices = sys.net.topology.devices;
  const [pingSrc, setPingSrc] = useState('scada-srv');
  const [pingDst, setPingDst] = useState('plc-2');

  return (
    <div className="space-y-4">
      <div className="grid grid-cols-1 lg:grid-cols-2 gap-4">
        {/* Ping, Fault Injection & Redundant Failover */}
        <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
          <h3 className="text-sm font-semibold text-[#E8E9E2] flex items-center gap-2">
            <Wifi className="w-4 h-4" />
            Diagnostics, Fault Injection & Failover Control
          </h3>

          <div className="flex flex-wrap items-end gap-2 text-xs">
            <label className="space-y-1">
              <span className="text-slate-400 block">Ping Source</span>
              <select
                value={pingSrc}
                onChange={(e) => setPingSrc(e.target.value)}
                className="px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100"
              >
                {devices.map((d) => (
                  <option key={d.id} value={d.id}>
                    {d.id} ({d.ip})
                  </option>
                ))}
              </select>
            </label>
            <label className="space-y-1">
              <span className="text-slate-400 block">Ping Target</span>
              <select
                value={pingDst}
                onChange={(e) => setPingDst(e.target.value)}
                className="px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100"
              >
                {devices.map((d) => (
                  <option key={d.id} value={d.id}>
                    {d.id} ({d.ip})
                  </option>
                ))}
              </select>
            </label>
            <button
              type="button"
              onClick={() => runPingDiagnostic(pingSrc, pingDst)}
              className="px-3 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] font-medium"
            >
              Ping / Trace Route
            </button>
          </div>

          {lastPingReport && (
            <div className="rounded border border-[#71899B] bg-slate-950/90 p-2.5 text-xs font-mono text-[#E8E9E2]">
              {lastPingReport}
            </div>
          )}

          {/* Sliders for Packet Loss, Latency Boost & Jitter */}
          <div className="space-y-2 pt-2 border-t border-slate-800 text-xs">
            <div className="flex items-center justify-between">
              <span className="text-slate-300">
                Simulated Packet Loss: {(sys.net.forcedPacketLossProb * 100).toFixed(0)}%
              </span>
              <input
                type="range"
                min={0}
                max={0.8}
                step={0.05}
                value={sys.net.forcedPacketLossProb}
                onChange={(e) => setNetworkFaultParams({ packetLoss: Number(e.target.value) })}
                className="w-48 accent-rose-500"
              />
            </div>
            <div className="flex items-center justify-between">
              <span className="text-slate-300">
                Latency Spike (+ms): {sys.net.latencyBoostMs} ms
              </span>
              <input
                type="range"
                min={0}
                max={500}
                step={10}
                value={sys.net.latencyBoostMs}
                onChange={(e) => setNetworkFaultParams({ latencyBoostMs: Number(e.target.value) })}
                className="w-48 accent-amber-500"
              />
            </div>
            <div className="flex items-center justify-between">
              <span className="text-slate-300">
                Jitter Injection (ms): {sys.net.jitterSpikeMs} ms
              </span>
              <input
                type="range"
                min={0}
                max={100}
                step={5}
                value={sys.net.jitterSpikeMs}
                onChange={(e) => setNetworkFaultParams({ jitterMs: Number(e.target.value) })}
                className="w-48 accent-[#71899B]"
              />
            </div>
          </div>

          <div className="flex flex-wrap gap-2 pt-2">
            <button
              type="button"
              onClick={injectPartitionDemo}
              className="px-3 py-1.5 rounded bg-rose-600/80 hover:bg-rose-500 text-white text-xs font-medium inline-flex items-center gap-1"
            >
              <WifiOff className="w-3.5 h-3.5" /> Partition PLC-1 ↔ PLC-2
            </button>
            <button
              type="button"
              onClick={restoreAndRecoverNetwork}
              className="px-3 py-1.5 rounded bg-emerald-600 hover:bg-emerald-500 text-white text-xs font-medium inline-flex items-center gap-1"
            >
              <Network className="w-3.5 h-3.5" /> Restore All Links & Recover
            </button>
          </div>
        </div>

        {/* Defensive Industrial Cybersecurity Education Lab */}
        <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
          <div className="flex items-center justify-between">
            <h3 className="text-sm font-semibold text-amber-300 flex items-center gap-2">
              <Lock className="w-4 h-4" />
              Defensive OT Cybersecurity Lab (Educational)
            </h3>
            <span className="text-[10px] font-mono text-slate-400">Defensive Only</span>
          </div>
          <p className="text-[11px] text-slate-400">
            Demonstrates access permissions, read-only vs read-write separation, invalid device authentication rejection, and VLAN segmentation enforcement.
          </p>

          <div className="flex items-center justify-between bg-slate-950/80 border border-slate-800 rounded p-2.5 text-xs">
            <span className="text-slate-200 flex items-center gap-2">
              <ShieldCheck className="w-4 h-4 text-emerald-400" />
              Enforce OT-CELL / OT-SUPERVISORY VLAN Segmentation
            </span>
            <input
              type="checkbox"
              checked={sys.net.securityConfig.enforceVlanSegmentation}
              onChange={(e) => setNetworkFaultParams({ enforceVlan: e.target.checked })}
              className="accent-[#71899B]"
            />
          </div>

          <div className="flex flex-wrap gap-2">
            <button
              type="button"
              onClick={() => {
                runSecurityExperiment('unauth-write');
                stepNetworkAndFactory(0.2);
              }}
              className="px-3 py-1.5 rounded bg-amber-600/80 hover:bg-amber-500 text-white text-xs font-medium inline-flex items-center gap-1"
            >
              <ShieldAlert className="w-3.5 h-3.5" /> Test Unauthorized Write
            </button>
            <button
              type="button"
              onClick={() => runSecurityExperiment('invalid-token')}
              className="px-3 py-1.5 rounded bg-rose-600/80 hover:bg-rose-500 text-white text-xs font-medium"
            >
              Test Invalid Device Token
            </button>
            <button
              type="button"
              onClick={() => runSecurityExperiment('vlan-violation')}
              className="px-3 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] text-xs font-medium"
            >
              Test Cross-VLAN Segmentation
            </button>
          </div>

          {/* Security Audit Log */}
          <div className="rounded border border-slate-800 bg-slate-950/90 p-2.5 max-h-56 overflow-y-auto space-y-1.5">
            <div className="text-[11px] font-semibold text-slate-300">
              Security Audit Trail ({sys.net.securityLogs.length} Events)
            </div>
            {sys.net.securityLogs.slice().reverse().slice(0, 20).map((ev) => (
              <div
                key={ev.id}
                className="text-[11px] font-mono p-2 rounded border border-slate-800 bg-slate-900/70 flex flex-col gap-0.5"
              >
                <div className="flex items-center justify-between">
                  <span className="text-slate-200">
                    {ev.sourceDeviceId} → {ev.destinationDeviceId} [{ev.operation}]
                  </span>
                  <span
                    className={`px-1.5 py-0.5 rounded text-[10px] ${
                      ev.result === 'DENIED'
                        ? 'bg-rose-500/20 text-rose-300'
                        : 'bg-emerald-500/20 text-emerald-300'
                    }`}
                  >
                    {ev.result}
                  </span>
                </div>
                <div className="text-slate-400">
                  @{ev.timeS.toFixed(2)}s — {ev.reason}
                </div>
              </div>
            ))}
            {sys.net.securityLogs.length === 0 && (
              <div className="text-[11px] text-slate-500 py-3 text-center">
                Trigger a security test above to observe denied-operation audit logging.
              </div>
            )}
          </div>
        </div>
      </div>
    </div>
  );
};

export const MessageMonitorPanel: React.FC = () => {
  const { sys } = useNetworkStore();
  const metrics = getNetworkMetricsSnapshot(sys.net);

  return (
    <div className="space-y-4">
      <div className="grid grid-cols-2 sm:grid-cols-4 lg:grid-cols-6 gap-3 text-xs">
        <div className="rounded-lg border border-slate-700/70 bg-slate-900/80 p-3">
          <div className="text-slate-400">Delivery Ratio</div>
          <div className="text-lg font-mono text-emerald-300">{metrics.deliveryRatioPct}%</div>
        </div>
        <div className="rounded-lg border border-slate-700/70 bg-slate-900/80 p-3">
          <div className="text-slate-400">Avg / Max Latency</div>
          <div className="text-lg font-mono text-[#E8E9E2]">
            {metrics.avgLatencyMs} / {metrics.maxLatencyMs} ms
          </div>
        </div>
        <div className="rounded-lg border border-slate-700/70 bg-slate-900/80 p-3">
          <div className="text-slate-400">Delivered / Sent</div>
          <div className="text-lg font-mono text-slate-100">
            {metrics.deliveredCount} / {metrics.totalSent}
          </div>
        </div>
        <div className="rounded-lg border border-slate-700/70 bg-slate-900/80 p-3">
          <div className="text-slate-400">Retries / Timeouts</div>
          <div className="text-lg font-mono text-amber-300">
            {metrics.retryCount} / {metrics.timeoutCount}
          </div>
        </div>
        <div className="rounded-lg border border-slate-700/70 bg-slate-900/80 p-3">
          <div className="text-slate-400">Dropped / Rejected</div>
          <div className="text-lg font-mono text-rose-300">
            {metrics.droppedCount} / {metrics.rejectedCount}
          </div>
        </div>
        <div className="rounded-lg border border-slate-700/70 bg-slate-900/80 p-3">
          <div className="text-slate-400">Queue / Failovers</div>
          <div className="text-lg font-mono text-[#B2C1C5]">
            {metrics.queueOccupancy} / {metrics.failoverEventsCount}
          </div>
        </div>
      </div>

      {/* Bounded Message Lifecycle Trace Table */}
      <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-2">
        <div className="flex items-center justify-between">
          <h4 className="text-xs font-semibold text-slate-200 uppercase tracking-wider flex items-center gap-1.5">
            <Terminal className="w-4 h-4 text-[#E8E9E2]" />
            Protocol Message Lifecycle Trace (Newest 35)
          </h4>
          <span className="text-[11px] font-mono text-slate-400">
            Queued: {sys.net.queue.length} | History Cap: 240
          </span>
        </div>

        <div className="overflow-x-auto max-h-96 overflow-y-auto">
          <table className="w-full text-left text-[11px] font-mono">
            <thead className="text-slate-400 border-b border-slate-800">
              <tr>
                <th className="py-1.5 px-2">Seq</th>
                <th className="py-1.5 px-2">Protocol</th>
                <th className="py-1.5 px-2">Src → Dst</th>
                <th className="py-1.5 px-2">Type</th>
                <th className="py-1.5 px-2">State</th>
                <th className="py-1.5 px-2">Retries</th>
                <th className="py-1.5 px-2">Latency</th>
                <th className="py-1.5 px-2">Path / Reason</th>
              </tr>
            </thead>
            <tbody className="divide-y divide-slate-800/70">
              {[...sys.net.queue, ...sys.net.history]
                .sort((a, b) => b.seq - a.seq)
                .slice(0, 35)
                .map((m) => (
                  <tr key={m.id} className="hover:bg-slate-800/30">
                    <td className="py-1.5 px-2 text-[#E8E9E2]">#{m.seq}</td>
                    <td className="py-1.5 px-2 text-[#B2C1C5]">{m.protocol}</td>
                    <td className="py-1.5 px-2 text-slate-200">
                      {m.sourceDeviceId} → {m.destinationDeviceId}
                    </td>
                    <td className="py-1.5 px-2 text-slate-300">{m.messageType}</td>
                    <td className="py-1.5 px-2">
                      <span
                        className={`px-1.5 py-0.5 rounded ${
                          m.state === 'acknowledged' || m.state === 'delivered'
                            ? 'bg-emerald-500/20 text-emerald-300'
                            : m.state === 'queued' || m.state === 'transmitted'
                              ? 'bg-[#71899B]/30 text-[#B2C1C5]'
                              : 'bg-rose-500/20 text-rose-300'
                        }`}
                      >
                        {m.state}
                      </span>
                    </td>
                    <td className="py-1.5 px-2 text-slate-300">{m.retries}</td>
                    <td className="py-1.5 px-2 text-slate-300">
                      {m.latencyMs !== null ? `${m.latencyMs.toFixed(1)}ms` : '—'}
                    </td>
                    <td className="py-1.5 px-2 text-slate-400">
                      {m.failureReason
                        ? m.failureReason
                        : `${m.routeLinks.join(', ') || 'local'}${m.usedBackupLink ? ' [BACKUP]' : ''}`}
                    </td>
                  </tr>
                ))}
            </tbody>
          </table>
        </div>
      </div>
    </div>
  );
};
