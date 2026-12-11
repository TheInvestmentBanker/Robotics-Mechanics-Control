import { Download, Plus, Trash2, Upload, Wifi, WifiOff } from 'lucide-react';
import { useState } from 'react';
import { computeSubnetInfo } from '../../math/network/ipAddressing';
import {
  NetworkDeviceKind,
  NetworkTopologyKind,
  validateNetworkTopology,
} from '../../math/network/topology';
import { useNetworkStore } from '../../store/useNetworkStore';

export function NetworkTopologyRegistryPanel() {
  const sys = useNetworkStore((s) => s.sys);
  useNetworkStore((s) => s.netVersion);
  const selectedDeviceId = useNetworkStore((s) => s.selectedDeviceId);

  const selectDevice = useNetworkStore((s) => s.selectDevice);
  const loadTopologyPreset = useNetworkStore((s) => s.loadTopologyPreset);
  const addNetworkDevice = useNetworkStore((s) => s.addNetworkDevice);
  const deleteNetworkDevice = useNetworkStore((s) => s.deleteNetworkDevice);
  const updateDeviceConfig = useNetworkStore((s) => s.updateDeviceConfig);
  const connectDevices = useNetworkStore((s) => s.connectDevices);
  const toggleLinkAvailable = useNetworkStore((s) => s.toggleLinkAvailable);
  const toggleDeviceOnline = useNetworkStore((s) => s.toggleDeviceOnline);
  const exportTopologyJSON = useNetworkStore((s) => s.exportTopologyJSON);
  const importTopologyJSON = useNetworkStore((s) => s.importTopologyJSON);

  const [newKind, setNewKind] = useState<NetworkDeviceKind>('sensor');
  const [newName, setNewName] = useState('Aux Sensor #2');
  const [newIp, setNewIp] = useState('192.168.10.65');
  const [linkFrom, setLinkFrom] = useState('sw-core');
  const [linkTo, setLinkTo] = useState('plc-1');
  const [subIp, setSubIp] = useState('192.168.10.21');
  const [subMask, setSubMask] = useState('255.255.255.0');

  const top = sys.net.topology;
  const valReport = validateNetworkTopology(top);
  const selDev = top.devices.find((d) => d.id === selectedDeviceId) ?? top.devices[0];
  const subCalc = computeSubnetInfo(subIp, subMask);

  return (
    <div className="grid grid-cols-1 lg:grid-cols-12 gap-3 text-[11px] max-w-7xl mx-auto">
      {/* Left Interactive Network SVG Canvas */}
      <div className="lg:col-span-7 bg-[#26394D] border border-slate-800 rounded-md p-3 flex flex-col gap-2.5">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <span className="font-semibold text-slate-100">
            Interactive Industrial Network Topology ({top.topologyKind.toUpperCase()})
          </span>
          <select
            aria-label="Network topology preset"
            value={top.topologyKind}
            onChange={(e) => loadTopologyPreset(e.target.value as NetworkTopologyKind)}
            className="px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200 text-[10px]"
          >
            <option value="hierarchical">Hierarchical + Ring Backup</option>
            <option value="star">Star Switch Cell</option>
            <option value="ring">Redundant Industrial Ring</option>
            <option value="line">Linear Daisy Chain</option>
            <option value="bus">Half-Duplex Fieldbus Trunk</option>
          </select>
        </div>

        <svg viewBox="0 0 680 340" className="w-full h-72 bg-[#141E2B] border border-slate-800 rounded">
          {top.links.map((l) => {
            const a = top.devices.find((d) => d.id === l.fromDeviceId);
            const b = top.devices.find((d) => d.id === l.toDeviceId);
            if (!a || !b) return null;
            const stroke = !l.available
              ? '#ef4444'
              : l.isBackupLink
              ? '#f59e0b'
              : '#38bdf8';
            return (
              <g key={l.id} onClick={() => toggleLinkAvailable(l.id)} className="cursor-pointer">
                <line
                  x1={a.x}
                  y1={a.y}
                  x2={b.x}
                  y2={b.y}
                  stroke={stroke}
                  strokeWidth={l.available ? 2.4 : 1.8}
                  strokeDasharray={!l.available ? '5,4' : l.isBackupLink ? '4,3' : undefined}
                />
                <text
                  x={(a.x + b.x) * 0.5}
                  y={(a.y + b.y) * 0.5 - 4}
                  fill="#B2C1C5"
                  fontSize="8.5"
                  textAnchor="middle"
                  fontFamily="monospace"
                >
                  {l.available ? `${l.latencyMs}ms` : 'DOWN'}
                </text>
              </g>
            );
          })}

          {top.devices.map((d) => {
            const isSel = d.id === selDev?.id;
            const fill = !d.online ? '#3f151d' : d.kind === 'switch' || d.kind === 'gateway' ? '#405B72' : '#26394D';
            const border = isSel ? '#f59e0b' : !d.online ? '#ef4444' : '#22d3ee';
            return (
              <g key={d.id} transform={`translate(${d.x}, ${d.y})`} onClick={() => selectDevice(d.id)} className="cursor-pointer">
                <rect x="-46" y="-19" width="92" height="38" rx="6" fill={fill} stroke={border} strokeWidth={isSel ? 2.2 : 1.4} />
                <text x="0" y="-3" textAnchor="middle" fill="#E8E9E2" fontSize="9.2" fontWeight="bold">
                  {d.name.slice(0, 15)}
                </text>
                <text x="0" y="10" textAnchor="middle" fill="#B2C1C5" fontSize="8" fontFamily="monospace">
                  {d.ip} {d.online ? '' : '(OFF)'}
                </text>
              </g>
            );
          })}
        </svg>

        <div className="text-[9.5px] text-slate-400">
          Tip: Click any link in the graph to toggle UP/DOWN fault state; Cyan = Primary link, Amber dashed = Redundant backup path, Red dashed = Disconnected.
        </div>

        {/* Connect / Add Device Controls */}
        <div className="grid grid-cols-1 sm:grid-cols-4 gap-1.5 text-[10px]">
          <select value={newKind} onChange={(e) => setNewKind(e.target.value as NetworkDeviceKind)} className="px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200">
            {['switch', 'plc', 'remote-io', 'robot-controller', 'hmi', 'scada', 'engineering-ws', 'sensor', 'gateway'].map((k) => (
              <option key={k} value={k}>{k}</option>
            ))}
          </select>
          <input value={newName} onChange={(e) => setNewName(e.target.value)} className="px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200" placeholder="Device name" />
          <input value={newIp} onChange={(e) => setNewIp(e.target.value)} className="px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200 font-mono" placeholder="192.168.10.65" />
          <button type="button" onClick={() => addNetworkDevice(newKind, newName, newIp)} className="flex items-center justify-center gap-1 px-2 py-1 rounded bg-[#71899B] text-slate-950 font-semibold cursor-pointer">
            <Plus className="w-3 h-3" /> Add Device
          </button>
        </div>

        <div className="grid grid-cols-1 sm:grid-cols-3 gap-1.5 text-[10px]">
          <select value={linkFrom} onChange={(e) => setLinkFrom(e.target.value)} className="px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200">
            {top.devices.map((d) => <option key={d.id} value={d.id}>From: {d.name}</option>)}
          </select>
          <select value={linkTo} onChange={(e) => setLinkTo(e.target.value)} className="px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200">
            {top.devices.map((d) => <option key={d.id} value={d.id}>To: {d.name}</option>)}
          </select>
          <button type="button" onClick={() => connectDevices(linkFrom, linkTo, false)} className="px-2 py-1 rounded bg-[#141E2B] border border-amber-500/45 text-amber-200 cursor-pointer">
            + Connect Link
          </button>
        </div>
      </div>

      {/* Right Device Property Inspector, Addressing & Validation */}
      <div className="lg:col-span-5 space-y-2.5">
        {selDev && (
          <div className="p-3 rounded-md bg-[#26394D] border border-amber-500/40 space-y-2">
            <div className="flex items-center justify-between">
              <span className="font-semibold text-amber-200">{selDev.name} ({selDev.kind})</span>
              <div className="flex gap-1">
                <button
                  type="button"
                  onClick={() => toggleDeviceOnline(selDev.id)}
                  className={`flex items-center gap-1 px-2 py-0.5 rounded border text-[9.5px] cursor-pointer ${
                    selDev.online
                      ? 'bg-emerald-500/20 border-emerald-500/45 text-emerald-200'
                      : 'bg-rose-500/20 border-rose-500/45 text-rose-200'
                  }`}
                >
                  {selDev.online ? <Wifi className="w-3 h-3" /> : <WifiOff className="w-3 h-3" />}
                  {selDev.online ? 'ONLINE' : 'OFFLINE'}
                </button>
                <button
                  type="button"
                  onClick={() => deleteNetworkDevice(selDev.id)}
                  className="p-1 rounded bg-[#141E2B] border border-slate-700 text-rose-400 cursor-pointer"
                  title="Delete device"
                >
                  <Trash2 className="w-3 h-3" />
                </button>
              </div>
            </div>

            <div className="grid grid-cols-2 gap-1.5 text-[10px] font-mono">
              <label className="text-slate-400 space-y-0.5">
                <span className="font-sans">IPv4 Address</span>
                <input value={selDev.ip} onChange={(e) => updateDeviceConfig(selDev.id, { ip: e.target.value })} className="w-full px-1.5 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-100" />
              </label>
              <label className="text-slate-400 space-y-0.5">
                <span className="font-sans">Subnet Mask</span>
                <input value={selDev.subnetMask} onChange={(e) => updateDeviceConfig(selDev.id, { subnetMask: e.target.value })} className="w-full px-1.5 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-100" />
              </label>
              <label className="text-slate-400 space-y-0.5">
                <span className="font-sans">VLAN / Segment</span>
                <input value={selDev.vlanSegment} onChange={(e) => updateDeviceConfig(selDev.id, { vlanSegment: e.target.value })} className="w-full px-1.5 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-100" />
              </label>
              <label className="text-slate-400 space-y-0.5">
                <span className="font-sans">MAC (Metadata)</span>
                <input value={selDev.mac} readOnly className="w-full px-1.5 py-1 rounded bg-[#141E2B] border border-slate-800 text-slate-400" />
              </label>
            </div>
          </div>
        )}

        {/* Validation & Partitions */}
        <div className="p-3 rounded-md bg-[#26394D] border border-slate-800 space-y-1.5">
          <span className="font-semibold text-slate-200 block">
            Topology Validation &amp; Partitions ({valReport.partitions.length} Island{valReport.partitions.length === 1 ? '' : 's'})
          </span>
          {valReport.errors.length === 0 && valReport.warnings.length === 0 ? (
            <div className="text-[10px] text-emerald-300">All device IPs, subnets, and links connected &amp; valid.</div>
          ) : (
            <div className="space-y-1 max-h-24 overflow-y-auto text-[9.5px]">
              {valReport.errors.map((e, i) => <div key={`e${i}`} className="text-rose-300">• {e}</div>)}
              {valReport.warnings.map((w, i) => <div key={`w${i}`} className="text-amber-300">• {w}</div>)}
            </div>
          )}
        </div>

        {/* Educational IPv4 Subnet Calculator */}
        <div className="p-3 rounded-md bg-[#26394D] border border-slate-800 space-y-2">
          <span className="font-semibold text-[#E8E9E2] block">Educational IPv4 Subnet Calculator</span>
          <div className="grid grid-cols-2 gap-1.5 text-[10px] font-mono">
            <input value={subIp} onChange={(e) => setSubIp(e.target.value)} className="px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200" placeholder="Host IPv4" />
            <input value={subMask} onChange={(e) => setSubMask(e.target.value)} className="px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200" placeholder="Subnet Mask" />
          </div>
          {subCalc.valid ? (
            <div className="grid grid-cols-2 gap-1 font-mono text-[9.5px] text-slate-300">
              <div>Network: <strong className="text-[#E8E9E2]">{subCalc.networkAddress}/{subCalc.cidr}</strong></div>
              <div>Broadcast: <strong className="text-amber-300">{subCalc.broadcastAddress}</strong></div>
              <div>Host Range: {subCalc.firstHost} – {subCalc.lastHost}</div>
              <div>Usable Hosts: <strong>{subCalc.usableHostCount}</strong></div>
            </div>
          ) : (
            <div className="text-[9.5px] text-rose-300">{subCalc.error}</div>
          )}

          <div className="grid grid-cols-2 gap-1.5 pt-1 border-t border-slate-800 text-[10px]">
            <button
              type="button"
              onClick={() => {
                const blob = new Blob([exportTopologyJSON()], { type: 'application/json' });
                const url = URL.createObjectURL(blob);
                const a = document.createElement('a');
                a.href = url;
                a.download = 'network-topology.json';
                a.click();
                URL.revokeObjectURL(url);
              }}
              className="flex items-center justify-center gap-1 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200 cursor-pointer"
            >
              <Download className="w-3 h-3 text-[#B2C1C5]" /> Save Topology
            </button>
            <label className="flex items-center justify-center gap-1 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200 cursor-pointer">
              <Upload className="w-3 h-3 text-amber-400" /> Load JSON
              <input
                type="file"
                accept="application/json"
                className="hidden"
                onChange={(e) => {
                  const f = e.target.files?.[0];
                  if (f) f.text().then((t) => importTopologyJSON(t));
                }}
              />
            </label>
          </div>
        </div>
      </div>
    </div>
  );
}
