import React, { useMemo, useState } from 'react';
import {
  Activity,
  CheckCircle2,
  Database,
  Download,
  FileCode2,
  FolderTree,
  Play,
  Radio,
  Send,
} from 'lucide-react';
import {
  formatModbusRefNotation,
  ModbusFunctionCode,
} from '../../math/network/modbusTcp';
import { SerialPortConfig } from '../../math/network/modbusRtu';
import { browseOpcUaChildren, OpcUaNode } from '../../math/network/opcUa';
import { queryHistorianStats } from '../../simulation/network/historian';
import { useNetworkStore } from '../../store/useNetworkStore';

export const ModbusPanel: React.FC = () => {
  const {
    sys,
    lastRtuReport,
    sendModbusTcpClientReq,
    testModbusRtuSerial,
    stepNetworkAndFactory,
  } = useNetworkStore();

  const [sourceId, setSourceId] = useState('scada-srv');
  const [targetDevId, setTargetDevId] = useState('plc-1');
  const [unitId, setUnitId] = useState(1);
  const [fc, setFc] = useState<ModbusFunctionCode>(3);
  const [startAddr, setStartAddr] = useState(0);
  const [qtyOrVal, setQtyOrVal] = useState(4);

  const [rtuSlave, setRtuSlave] = useState(1);
  const [rtuFc, setRtuFc] = useState<ModbusFunctionCode>(3);
  const [rtuStart, setRtuStart] = useState(0);
  const [rtuQtyOrVal, setRtuQtyOrVal] = useState(3);
  const [baudRate, setBaudRate] = useState<SerialPortConfig['baudRate']>(19200);
  const [parity, setParity] = useState<SerialPortConfig['parity']>('even');
  const [timeoutMs, setTimeoutMs] = useState(250);
  const [corruptCrc, setCorruptCrc] = useState(false);

  const devices = sys.net.topology.devices;
  const activeBank = sys.modbusBanks[unitId] ?? sys.modbusBanks[1];

  return (
    <div className="space-y-4">
      <div className="grid grid-cols-1 xl:grid-cols-2 gap-4">
        {/* Modbus TCP Client & Diagnostics */}
        <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
          <div className="flex items-center justify-between">
            <h3 className="text-sm font-semibold text-[#E8E9E2] flex items-center gap-2">
              <FileCode2 className="w-4 h-4" />
              Modbus TCP Client (MBAP + PDU Simulator)
            </h3>
            <span className="text-[11px] font-mono text-slate-400">Port 502 (Sim)</span>
          </div>
          <p className="text-[11px] text-slate-400">
            Supports educational function codes FC01, FC02, FC03, FC04, FC05, FC06, FC15, FC16 routed strictly through the simulated network queue with exception codes (0x01/0x02/0x03/0x04).
          </p>

          <div className="grid grid-cols-2 md:grid-cols-3 gap-2 text-xs">
            <label className="space-y-1">
              <span className="text-slate-400 block">Source Node</span>
              <select
                value={sourceId}
                onChange={(e) => setSourceId(e.target.value)}
                className="w-full px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100"
              >
                {devices.map((d) => (
                  <option key={d.id} value={d.id}>
                    {d.id} ({d.ip})
                  </option>
                ))}
              </select>
            </label>
            <label className="space-y-1">
              <span className="text-slate-400 block">Target Device</span>
              <select
                value={targetDevId}
                onChange={(e) => {
                  const dev = devices.find((d) => d.id === e.target.value);
                  setTargetDevId(e.target.value);
                  if (dev && dev.modbusUnitId !== undefined && dev.modbusUnitId > 0) setUnitId(dev.modbusUnitId);
                }}
                className="w-full px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100"
              >
                {devices.filter((d) => (d.modbusUnitId ?? 0) > 0).map((d) => (
                  <option key={d.id} value={d.id}>
                    {d.name} (Unit {d.modbusUnitId})
                  </option>
                ))}
              </select>
            </label>
            <label className="space-y-1">
              <span className="text-slate-400 block">Unit ID</span>
              <input
                type="number"
                min={1}
                max={247}
                value={unitId}
                onChange={(e) => setUnitId(Number(e.target.value) || 1)}
                className="w-full px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100 font-mono"
              />
            </label>
            <label className="space-y-1">
              <span className="text-slate-400 block">Function Code</span>
              <select
                value={fc}
                onChange={(e) => setFc(Number(e.target.value) as ModbusFunctionCode)}
                className="w-full px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100 font-mono"
              >
                <option value={1}>FC01 Read Coils (0x)</option>
                <option value={2}>FC02 Read Discrete Inputs (1x)</option>
                <option value={3}>FC03 Read Holding Registers (4x)</option>
                <option value={4}>FC04 Read Input Registers (3x)</option>
                <option value={5}>FC05 Write Single Coil (0/1)</option>
                <option value={6}>FC06 Write Single Holding Reg</option>
                <option value={15}>FC15 Write Multiple Coils</option>
                <option value={16}>FC16 Write Multiple Holding Regs</option>
              </select>
            </label>
            <label className="space-y-1">
              <span className="text-slate-400 block">Start Address</span>
              <input
                type="number"
                min={0}
                max={64}
                value={startAddr}
                onChange={(e) => setStartAddr(Number(e.target.value) || 0)}
                className="w-full px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100 font-mono"
              />
            </label>
            <label className="space-y-1">
              <span className="text-slate-400 block">
                {fc === 5 || fc === 6 ? 'Write Value' : 'Qty / Count'}
              </span>
              <input
                type="number"
                min={0}
                max={65535}
                value={qtyOrVal}
                onChange={(e) => setQtyOrVal(Number(e.target.value) || 0)}
                className="w-full px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100 font-mono"
              />
            </label>
          </div>

          <div className="flex flex-wrap items-center gap-2">
            <button
              type="button"
              onClick={() => {
                sendModbusTcpClientReq({
                  sourceId,
                  targetDevId,
                  unitId,
                  fc,
                  startAddr,
                  qtyOrVal,
                });
                stepNetworkAndFactory(0.2);
              }}
              className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] text-xs font-medium"
            >
              <Send className="w-3.5 h-3.5" />
              Send Modbus TCP Frame
            </button>
            <span className="text-[11px] font-mono text-slate-400">
              Ref: {formatModbusRefNotation(
                fc === 1 || fc === 5 || fc === 15
                  ? 'coils'
                  : fc === 2
                    ? 'discreteInputs'
                    : fc === 4
                      ? 'inputRegisters'
                      : 'holdingRegisters',
                startAddr
              )}
            </span>
          </div>

          {/* Register Bank Live Inspector */}
          {activeBank && (
            <div className="rounded border border-slate-800 bg-slate-950/70 p-2.5 space-y-1.5">
              <div className="flex items-center justify-between text-[11px]">
                <span className="font-semibold text-slate-300">
                  Live Register Table — Unit {activeBank.unitId} ({activeBank.deviceId})
                </span>
                <span className="text-slate-500 font-mono">0x/1x/3x/4x</span>
              </div>
              <div className="grid grid-cols-2 sm:grid-cols-4 gap-2 text-[11px] font-mono">
                <div>
                  <div className="text-slate-500">Coils (0x00–07)</div>
                  <div className="text-emerald-300">
                    {activeBank.coils.slice(0, 8).map((c) => (c ? '1' : '0')).join(' ')}
                  </div>
                </div>
                <div>
                  <div className="text-slate-500">Discrete (1x00–07)</div>
                  <div className="text-[#B2C1C5]">
                    {activeBank.discreteInputs.slice(0, 8).map((c) => (c ? '1' : '0')).join(' ')}
                  </div>
                </div>
                <div>
                  <div className="text-slate-500">Input Regs (3x00–03)</div>
                  <div className="text-amber-300">{activeBank.inputRegisters.slice(0, 4).join(', ')}</div>
                </div>
                <div>
                  <div className="text-slate-500">Holding Regs (4x00–03)</div>
                  <div className="text-[#E8E9E2]">{activeBank.holdingRegisters.slice(0, 4).join(', ')}</div>
                </div>
              </div>
            </div>
          )}
        </div>

        {/* Modbus RTU Serial & CRC-16 Simulator */}
        <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
          <div className="flex items-center justify-between">
            <h3 className="text-sm font-semibold text-amber-300 flex items-center gap-2">
              <Radio className="w-4 h-4" />
              Modbus RTU Serial Simulator (CRC-16 0xA001)
            </h3>
            <span className="text-[11px] font-mono text-slate-400">RS-485 Approximated</span>
          </div>
          <p className="text-[11px] text-slate-400">
            Explicitly models serial byte framing, little-endian CRC-16/MODBUS (polynomial 0xA001), T3.5 inter-frame silence, and CRC corruption rejection. (Simulated — no physical COM port.)
          </p>

          <div className="grid grid-cols-2 md:grid-cols-3 gap-2 text-xs">
            <label className="space-y-1">
              <span className="text-slate-400 block">Slave Addr (1–247)</span>
              <input
                type="number"
                min={1}
                max={247}
                value={rtuSlave}
                onChange={(e) => setRtuSlave(Number(e.target.value) || 1)}
                className="w-full px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100 font-mono"
              />
            </label>
            <label className="space-y-1">
              <span className="text-slate-400 block">RTU Function</span>
              <select
                value={rtuFc}
                onChange={(e) => setRtuFc(Number(e.target.value) as ModbusFunctionCode)}
                className="w-full px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100 font-mono"
              >
                <option value={3}>FC03 Read Holding</option>
                <option value={4}>FC04 Read Input</option>
                <option value={6}>FC06 Write Register</option>
                <option value={1}>FC01 Read Coils</option>
              </select>
            </label>
            <label className="space-y-1">
              <span className="text-slate-400 block">Start / Value</span>
              <div className="flex gap-1">
                <input
                  type="number"
                  min={0}
                  max={31}
                  value={rtuStart}
                  onChange={(e) => setRtuStart(Number(e.target.value) || 0)}
                  className="w-1/2 px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100 font-mono"
                />
                <input
                  type="number"
                  min={1}
                  max={500}
                  value={rtuQtyOrVal}
                  onChange={(e) => setRtuQtyOrVal(Number(e.target.value) || 1)}
                  className="w-1/2 px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100 font-mono"
                />
              </div>
            </label>
            <label className="space-y-1">
              <span className="text-slate-400 block">Baud Rate</span>
              <select
                value={baudRate}
                onChange={(e) => setBaudRate(Number(e.target.value) as SerialPortConfig['baudRate'])}
                className="w-full px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100 font-mono"
              >
                <option value={9600}>9600 bps</option>
                <option value={19200}>19200 bps</option>
                <option value={38400}>38400 bps</option>
                <option value={57600}>57600 bps</option>
                <option value={115200}>115200 bps</option>
              </select>
            </label>
            <label className="space-y-1">
              <span className="text-slate-400 block">Parity</span>
              <select
                value={parity}
                onChange={(e) => setParity(e.target.value as SerialPortConfig['parity'])}
                className="w-full px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100 font-mono"
              >
                <option value="even">Even (8E1)</option>
                <option value="none">None (8N1)</option>
                <option value="odd">Odd (8O1)</option>
              </select>
            </label>
            <label className="space-y-1">
              <span className="text-slate-400 block">Response Timeout (ms)</span>
              <input
                type="number"
                min={1}
                max={5000}
                value={timeoutMs}
                onChange={(e) => setTimeoutMs(Number(e.target.value) || 250)}
                className="w-full px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100 font-mono"
              />
            </label>
          </div>

          <div className="flex flex-wrap items-center gap-3">
            <label className="flex items-center gap-1.5 text-xs text-slate-300 cursor-pointer">
              <input
                type="checkbox"
                checked={corruptCrc}
                onChange={(e) => setCorruptCrc(e.target.checked)}
                className="rounded border-slate-600 bg-slate-950"
              />
              Corrupt Frame CRC-16 (Fault Test)
            </label>
            <button
              type="button"
              onClick={() =>
                testModbusRtuSerial({
                  slaveAddr: rtuSlave,
                  fc: rtuFc,
                  startAddr: rtuStart,
                  qtyOrVal: rtuQtyOrVal,
                  cfg: { baudRate, dataBits: 8, parity, stopBits: 1, timeoutMs },
                  corruptCrc,
                })
              }
              className="px-3 py-1.5 rounded bg-amber-600 hover:bg-amber-500 text-white text-xs font-medium"
            >
              Transmit RTU Frame
            </button>
          </div>

          {lastRtuReport && (
            <div className="rounded border border-amber-500/40 bg-slate-950/90 p-2.5 text-[11px] font-mono text-amber-200 break-all">
              {lastRtuReport}
            </div>
          )}
        </div>
      </div>

      {/* Modbus TCP Frame & Transaction Log Table */}
      <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-2">
        <h4 className="text-xs font-semibold text-slate-200 uppercase tracking-wider">
          Modbus TCP Transaction & MBAP/PDU Diagnostic Log ({sys.modbusLogs.length})
        </h4>
        <div className="overflow-x-auto max-h-64 overflow-y-auto">
          <table className="w-full text-left text-[11px] font-mono">
            <thead className="text-slate-400 border-b border-slate-800">
              <tr>
                <th className="py-1.5 px-2">TxID</th>
                <th className="py-1.5 px-2">Time(s)</th>
                <th className="py-1.5 px-2">Source</th>
                <th className="py-1.5 px-2">Unit</th>
                <th className="py-1.5 px-2">FC / Ref</th>
                <th className="py-1.5 px-2">State</th>
                <th className="py-1.5 px-2">ADU Hex & Response</th>
              </tr>
            </thead>
            <tbody className="divide-y divide-slate-800/70">
              {sys.modbusLogs.slice().reverse().slice(0, 25).map((log) => (
                <tr key={log.transactionId} className="hover:bg-slate-800/30">
                  <td className="py-1.5 px-2 text-[#E8E9E2]">#{log.transactionId}</td>
                  <td className="py-1.5 px-2 text-slate-300">{log.timeS.toFixed(2)}</td>
                  <td className="py-1.5 px-2 text-slate-200">{log.sourceId}</td>
                  <td className="py-1.5 px-2 text-slate-200">{log.unitId}</td>
                  <td className="py-1.5 px-2 text-slate-200">
                    FC{String(log.functionCode).padStart(2, '0')} ({log.registerRange})
                  </td>
                  <td className="py-1.5 px-2">
                    <span
                      className={`px-1.5 py-0.5 rounded ${
                        log.deliveryState === 'acknowledged' && log.response && !log.response.isException
                          ? 'bg-emerald-500/20 text-emerald-300'
                          : 'bg-rose-500/20 text-rose-300'
                      }`}
                    >
                      {log.deliveryState}
                      {log.response?.isException ? ` EX 0x0${log.response.exceptionCode}` : ''}
                    </span>
                  </td>
                  <td className="py-1.5 px-2 text-slate-400">
                    {log.response?.rawAduHex ?? log.response?.exceptionMessage ?? 'Pending / Dropped'}
                    {log.response && !log.response.isException && log.response.registerValues
                      ? ` => [${log.response.registerValues.join(', ')}]`
                      : ''}
                    {log.response && !log.response.isException && log.response.boolValues
                      ? ` => [${log.response.boolValues.map((b) => (b ? '1' : '0')).join(', ')}]`
                      : ''}
                  </td>
                </tr>
              ))}
              {sys.modbusLogs.length === 0 && (
                <tr>
                  <td colSpan={7} className="py-4 text-center text-slate-500">
                    No Modbus TCP transactions yet. Send a frame above to inspect MBAP + PDU decoding.
                  </td>
                </tr>
              )}
            </tbody>
          </table>
        </div>
      </div>
    </div>
  );
};

export const OpcUaExplorerPanel: React.FC = () => {
  const { sys, writeOpcUaVar, stepNetworkAndFactory } = useNetworkStore();
  const [selectedNodeId, setSelectedNodeId] = useState('ns=2;s=Conv.SpeedMps');
  const [writeValInput, setWriteValInput] = useState('1.8');
  const [writeMsg, setWriteMsg] = useState<string | null>(null);

  const selectedNode = useMemo(
    () => sys.opcUaNodes.find((n) => n.nodeId === selectedNodeId) ?? sys.opcUaNodes[0],
    [sys.opcUaNodes, selectedNodeId]
  );

  const renderTree = (parentId: string | null, depth = 0): React.ReactNode => {
    const children = browseOpcUaChildren(sys.opcUaNodes, parentId);
    return children.map((node: OpcUaNode) => {
      const isSelected = node.nodeId === selectedNodeId;
      return (
        <div key={node.nodeId}>
          <button
            type="button"
            onClick={() => {
              setSelectedNodeId(node.nodeId);
              if (node.value !== undefined) setWriteValInput(String(node.value));
              setWriteMsg(null);
            }}
            style={{ paddingLeft: `${depth * 16 + 8}px` }}
            className={`w-full text-left py-1.5 px-2 rounded text-xs flex items-center justify-between transition ${
              isSelected
                ? 'bg-[#71899B]/30 text-[#E8E9E2] border border-[#71899B]'
                : 'hover:bg-slate-800/70 text-slate-300'
            }`}
          >
            <span className="truncate font-mono">
              {node.nodeClass === 'Object' ? '📁 ' : node.nodeClass === 'Property' ? '🏷️ ' : '🔹 '}
              {node.browseName}
            </span>
            <span className="text-[10px] font-mono shrink-0 ml-2 text-slate-400">
              {node.value !== undefined ? String(node.value) : node.nodeClass}
            </span>
          </button>
          {renderTree(node.nodeId, depth + 1)}
        </div>
      );
    });
  };

  const handleOpcUaWrite = () => {
    if (!selectedNode) return;
    let parsed: boolean | number | string = writeValInput;
    if (selectedNode.dataType === 'Boolean') {
      parsed = writeValInput.toLowerCase() === 'true' || writeValInput === '1';
    } else if (selectedNode.dataType === 'Int32' || selectedNode.dataType === 'Double') {
      const n = Number(writeValInput);
      parsed = Number.isFinite(n) ? n : 0;
    }
    const res = writeOpcUaVar(selectedNode.nodeId, parsed);
    setWriteMsg(res.ok ? `Write OK -> ${selectedNode.nodeId} = ${String(parsed)}` : `ERROR: ${res.error}`);
  };

  const sub = sys.opcUaSubscription;

  return (
    <div className="space-y-4">
      <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-3 text-xs text-slate-300 flex flex-wrap items-center justify-between gap-2">
        <div className="flex items-center gap-2">
          <FolderTree className="w-4 h-4 text-[#E8E9E2]" />
          <span>
            <strong>OPC UA Educational Address-Space Simulator</strong> (Objects, Variables, Properties, Read/Write permissions & Monitored Subscriptions — explicitly scoped as educational simulation, NOT full IEC 62541 server).
          </span>
        </div>
        <button
          type="button"
          onClick={() => stepNetworkAndFactory(0.25)}
          className="px-2.5 py-1 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] text-xs font-medium inline-flex items-center gap-1"
        >
          <Play className="w-3 h-3" /> Step Publish Interval
        </button>
      </div>

      <div className="grid grid-cols-1 lg:grid-cols-12 gap-4">
        {/* Address Space Tree */}
        <div className="lg:col-span-5 rounded-lg border border-slate-700/70 bg-slate-900/70 p-3 max-h-[420px] overflow-y-auto space-y-1">
          <div className="text-xs font-semibold text-slate-300 mb-2">
            Address Space Hierarchy ({sys.opcUaNodes.length} Nodes)
          </div>
          {renderTree(null)}
        </div>

        {/* Attribute Inspector & Write Panel */}
        <div className="lg:col-span-7 space-y-4">
          {selectedNode && (
            <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
              <div className="flex items-center justify-between">
                <h4 className="text-sm font-semibold text-[#E8E9E2]">{selectedNode.displayName}</h4>
                <span
                  className={`px-2 py-0.5 rounded text-[11px] font-mono ${
                    selectedNode.accessLevel === 'RW'
                      ? 'bg-emerald-500/20 text-emerald-300'
                      : 'bg-amber-500/20 text-amber-300'
                  }`}
                >
                  {selectedNode.accessLevel}
                </span>
              </div>

              <div className="grid grid-cols-2 gap-2 text-xs font-mono bg-slate-950/70 p-3 rounded border border-slate-800">
                <div>
                  <span className="text-slate-500">NodeId:</span>{' '}
                  <span className="text-slate-200 break-all">{selectedNode.nodeId}</span>
                </div>
                <div>
                  <span className="text-slate-500">NodeClass:</span>{' '}
                  <span className="text-slate-200">{selectedNode.nodeClass}</span>
                </div>
                <div>
                  <span className="text-slate-500">DataType:</span>{' '}
                  <span className="text-slate-200">{selectedNode.dataType ?? 'Object'}</span>
                </div>
                <div>
                  <span className="text-slate-500">ReferenceType:</span>{' '}
                  <span className="text-slate-200">{selectedNode.referenceType}</span>
                </div>
                <div>
                  <span className="text-slate-500">Value:</span>{' '}
                  <span className="text-emerald-300">
                    {selectedNode.value !== undefined ? String(selectedNode.value) : '—'}
                  </span>
                </div>
                <div>
                  <span className="text-slate-500">Status / Time:</span>{' '}
                  <span className="text-[#B2C1C5]">
                    {selectedNode.statusQuality} @ {selectedNode.timestampS.toFixed(2)}s
                  </span>
                </div>
              </div>

              <div className="flex flex-wrap items-center gap-2">
                <input
                  type="text"
                  value={writeValInput}
                  onChange={(e) => setWriteValInput(e.target.value)}
                  className="px-2.5 py-1.5 rounded bg-slate-950 border border-slate-700 text-xs font-mono text-slate-100 w-44"
                  placeholder="New value..."
                />
                <button
                  type="button"
                  onClick={handleOpcUaWrite}
                  className="px-3 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] text-xs font-medium"
                >
                  Write Node Value (Test RO/RW)
                </button>
              </div>
              {writeMsg && (
                <div
                  className={`p-2 rounded text-xs font-mono ${
                    writeMsg.startsWith('ERROR')
                      ? 'bg-rose-500/20 text-rose-300 border border-rose-500/40'
                      : 'bg-emerald-500/20 text-emerald-300 border border-emerald-500/40'
                  }`}
                >
                  {writeMsg}
                </div>
              )}
            </div>
          )}

          {/* Monitored Subscription Feed */}
          <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-2">
            <div className="flex items-center justify-between text-xs">
              <span className="font-semibold text-slate-200 flex items-center gap-1.5">
                <Activity className="w-4 h-4 text-emerald-400" />
                Subscription `{sub.id}` (Publish {sub.publishingIntervalS}s, Lifetime {sub.lifetimeS}s)
              </span>
              <span
                className={`px-2 py-0.5 rounded font-mono text-[10px] ${
                  sub.expired ? 'bg-rose-500/20 text-rose-300' : 'bg-emerald-500/20 text-emerald-300'
                }`}
              >
                {sub.expired ? 'EXPIRED' : 'ACTIVE'}
              </span>
            </div>
            <div className="max-h-40 overflow-y-auto space-y-1 text-[11px] font-mono">
              {sub.notifications.slice().reverse().slice(0, 15).map((n, idx) => (
                <div
                  key={`${n.nodeId}-${n.timeS}-${idx}`}
                  className="flex items-center justify-between bg-slate-950/70 px-2.5 py-1 rounded border border-slate-800/80"
                >
                  <span className="text-[#E8E9E2]">{n.nodeId}</span>
                  <span className="text-slate-200">{String(n.value)}</span>
                  <span className="text-slate-400">
                    {n.quality} @ {n.timeS.toFixed(2)}s
                  </span>
                </div>
              ))}
              {sub.notifications.length === 0 && (
                <div className="text-slate-500 py-3 text-center">
                  Start simulation or step publish interval to receive DataChange notifications.
                </div>
              )}
            </div>
          </div>
        </div>
      </div>
    </div>
  );
};

export const HistorianPanel: React.FC = () => {
  const { sys, setHistorianConfig, exportHistorianData, stepNetworkAndFactory } = useNetworkStore();
  const [selectedTagId, setSelectedTagId] = useState(sys.scadaTags[1]?.id ?? 'tag-belt-speed');
  const [exportPreview, setExportPreview] = useState<string>('');
  const [exportFmt, setExportFmt] = useState<'csv' | 'json' | null>(null);

  const hist = sys.historian;
  const stats = useMemo(
    () => queryHistorianStats(hist, selectedTagId, 0, Infinity),
    [hist, selectedTagId, sys.net.simTimeS]
  );

  const records = hist.recordsByTag[selectedTagId] ?? [];

  // Multi-tag SVG chart (normalize 0..1 inside local bounds for clean sparkline)
  const tagIdsForChart = ['tag-belt-speed', 'tag-throughput', 'tag-oee', 'tag-motor-temp'];
  const colors = ['#22d3ee', '#34d399', '#a78bfa', '#fbbf24'];

  const handleExport = (fmt: 'csv' | 'json') => {
    const content = exportHistorianData(fmt);
    setExportFmt(fmt);
    setExportPreview(content.slice(0, 1600));
    try {
      const blob = new Blob([content], { type: fmt === 'csv' ? 'text/csv' : 'application/json' });
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url;
      a.download = `historian-export.${fmt}`;
      a.click();
      URL.revokeObjectURL(url);
    } catch {
      // Headless fallback cleanly retains inline preview
    }
  };

  return (
    <div className="space-y-4">
      <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <div className="flex items-center gap-2">
            <Database className="w-4 h-4 text-[#E8E9E2]" />
            <h3 className="text-sm font-semibold text-[#E8E9E2]">
              In-Memory Industrial Data Historian & Trend Charting
            </h3>
          </div>
          <span className="text-[11px] text-slate-400">
            Explicitly in-memory session storage (max {hist.config.maxSamplesPerTag} pts/tag) — does NOT imply external SQL/TSDB durability.
          </span>
        </div>

        <div className="flex flex-wrap items-end gap-3 text-xs">
          <label className="space-y-1">
            <span className="text-slate-400 block">Sampling Mode</span>
            <select
              value={hist.config.samplingMode}
              onChange={(e) =>
                setHistorianConfig(
                  e.target.value as 'periodic' | 'cov',
                  hist.config.samplingIntervalS,
                  hist.config.deadband
                )
              }
              className="px-2.5 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100"
            >
              <option value="periodic">Periodic Interval</option>
              <option value="cov">Change-of-Value (COV Deadband)</option>
            </select>
          </label>
          <label className="space-y-1">
            <span className="text-slate-400 block">Interval (s)</span>
            <input
              type="number"
              step={0.1}
              min={0.1}
              max={10}
              value={hist.config.samplingIntervalS}
              onChange={(e) =>
                setHistorianConfig(
                  hist.config.samplingMode,
                  Number(e.target.value) || 0.5,
                  hist.config.deadband
                )
              }
              className="w-24 px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100 font-mono"
            />
          </label>
          <label className="space-y-1">
            <span className="text-slate-400 block">COV Deadband</span>
            <input
              type="number"
              step={0.01}
              min={0}
              max={10}
              value={hist.config.deadband}
              onChange={(e) =>
                setHistorianConfig(
                  hist.config.samplingMode,
                  hist.config.samplingIntervalS,
                  Number(e.target.value) || 0.05
                )
              }
              className="w-24 px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100 font-mono"
            />
          </label>
          <label className="space-y-1">
            <span className="text-slate-400 block">Inspected Tag</span>
            <select
              value={selectedTagId}
              onChange={(e) => setSelectedTagId(e.target.value)}
              className="px-2.5 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100"
            >
              {sys.scadaTags.map((t) => (
                <option key={t.id} value={t.id}>
                  {t.tagName} ({t.unit || 'bool/str'})
                </option>
              ))}
            </select>
          </label>
          <button
            type="button"
            onClick={() => stepNetworkAndFactory(0.5)}
            className="px-3 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] font-medium"
          >
            Sample +0.5s
          </button>
          <button
            type="button"
            onClick={() => handleExport('csv')}
            className="px-3 py-1.5 rounded bg-emerald-600 hover:bg-emerald-500 text-white font-medium inline-flex items-center gap-1"
          >
            <Download className="w-3.5 h-3.5" /> Export CSV
          </button>
          <button
            type="button"
            onClick={() => handleExport('json')}
            className="px-3 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] font-medium inline-flex items-center gap-1"
          >
            <Download className="w-3.5 h-3.5" /> Export JSON
          </button>
        </div>

        {/* Aggregated Range Stats */}
        <div className="grid grid-cols-2 sm:grid-cols-5 gap-2 text-xs">
          <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
            <div className="text-slate-400">Samples Logged</div>
            <div className="text-base font-mono text-[#E8E9E2]">{stats.count}</div>
          </div>
          <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
            <div className="text-slate-400">Min Value</div>
            <div className="text-base font-mono text-slate-100">{stats.min}</div>
          </div>
          <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
            <div className="text-slate-400">Max Value</div>
            <div className="text-base font-mono text-slate-100">{stats.max}</div>
          </div>
          <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
            <div className="text-slate-400">Average</div>
            <div className="text-base font-mono text-amber-300">{stats.avg}</div>
          </div>
          <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
            <div className="text-slate-400">Latest ({stats.latestQuality ?? '—'})</div>
            <div className="text-base font-mono text-emerald-300">
              {stats.latest !== null ? String(stats.latest) : '—'}
            </div>
          </div>
        </div>

        {/* Multi-Tag Trend SVG */}
        <div className="rounded border border-slate-800 bg-slate-950 p-3">
          <div className="flex flex-wrap items-center justify-between mb-2 text-[11px]">
            <span className="text-slate-300 font-semibold">Normalized Multi-Tag Trend Overlay</span>
            <div className="flex gap-3">
              {tagIdsForChart.map((tid, i) => (
                <span key={tid} className="flex items-center gap-1 font-mono" style={{ color: colors[i] }}>
                  <span className="w-2 h-2 rounded-full inline-block" style={{ backgroundColor: colors[i] }} />
                  {tid.replace('tag-', '')}
                </span>
              ))}
            </div>
          </div>
          <svg viewBox="0 0 600 150" className="w-full h-36 bg-slate-950">
            <line x1={0} y1={135} x2={600} y2={135} stroke="#71899B" strokeWidth={1} />
            <line x1={0} y1={75} x2={600} y2={75} stroke="#405B72" strokeDasharray="3,3" strokeWidth={1} />
            <line x1={0} y1={15} x2={600} y2={15} stroke="#405B72" strokeDasharray="3,3" strokeWidth={1} />
            {tagIdsForChart.map((tid, idx) => {
              const pts = hist.recordsByTag[tid] ?? [];
              if (pts.length < 2) return null;
              const vals = pts.map((p) => p.numericValue);
              const lo = Math.min(...vals);
              const hi = Math.max(...vals);
              const span = Math.max(0.01, hi - lo);
              const path = pts
                .map((p, i) => {
                  const x = (i / Math.max(1, pts.length - 1)) * 590 + 5;
                  const y = 130 - ((p.numericValue - lo) / span) * 110;
                  return `${i === 0 ? 'M' : 'L'}${x.toFixed(1)},${y.toFixed(1)}`;
                })
                .join(' ');
              return (
                <path
                  key={tid}
                  d={path}
                  fill="none"
                  stroke={colors[idx]}
                  strokeWidth={2}
                />
              );
            })}
          </svg>
        </div>

        {/* Export Preview & Latest Rows */}
        {exportPreview && (
          <div className="rounded border border-emerald-500/40 bg-slate-950 p-3 space-y-1">
            <div className="flex items-center justify-between text-xs text-emerald-300">
              <span>Exported {exportFmt?.toUpperCase()} Snapshot (first 1600 chars)</span>
              <CheckCircle2 className="w-4 h-4" />
            </div>
            <pre className="text-[11px] font-mono text-slate-300 overflow-x-auto max-h-40">{exportPreview}</pre>
          </div>
        )}

        <div className="text-[11px] font-mono text-slate-400">
          Recent points for <span className="text-[#E8E9E2]">{selectedTagId}</span> ({records.length}):{' '}
          {records
            .slice(-6)
            .map((r) => `${r.simTimeS.toFixed(1)}s=${r.value}(${r.quality})`)
            .join(' | ') || 'none yet'}
        </div>
      </div>
    </div>
  );
};
