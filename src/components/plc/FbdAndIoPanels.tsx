import { useState } from 'react';
import { scaleAnalogToEngineering } from '../../math/plc/analog';
import {
  validateFunctionBlockGraph,
  type FunctionBlockType,
} from '../../math/plc/functionBlocks';
import type { IoDirection } from '../../math/plc/types';
import { usePlcStore } from '../../store/usePlcStore';
import { EquationBlock } from '../MathTex';

export function FbdEditorPanel() {
  const plc = usePlcStore((s) => s.plc);
  usePlcStore((s) => s.plcVersion);
  const addFbdBlock = usePlcStore((s) => s.addFbdBlock);
  const connectFbdBlocks = usePlcStore((s) => s.connectFbdBlocks);

  const [bType, setBType] = useState<FunctionBlockType>('AND');
  const [bLabel, setBLabel] = useState('Interlock Gate');
  const [fromId, setFromId] = useState(plc.fbdGraph.blocks[0]?.id ?? '');
  const [toId, setToId] = useState(plc.fbdGraph.blocks[1]?.id ?? '');

  const val = validateFunctionBlockGraph(plc.fbdGraph);

  return (
    <div className="space-y-3 text-[11px] max-w-5xl mx-auto">
      <EquationBlock
        compact
        variant="equation"
        title="Educational Function-Block Subset"
        math={String.raw`\text{FBD} \subseteq \{\text{AND, OR, NOT, R/F\_TRIG, TON, TOF, TP, CTU, CTD, GT, LT, EQ, SCALE, ADD, SUB, LIMIT}\}`}
        explanation="Typed function-block DAG validates pin data compatibility (bool vs real) and cycles deterministically—explicitly a curated educational subset, not full IEC 61131-3."
      />

      <div className="p-3 rounded-md bg-[#26394D] border border-slate-800 space-y-2.5">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <span className="font-semibold text-slate-200">
            Typed Function-Block Diagram ({plc.fbdGraph.blocks.length} blocks)
          </span>
          <span
            className={`px-2 py-0.5 rounded font-mono text-[9.5px] border ${
              val.valid
                ? 'bg-emerald-500/20 border-emerald-500/45 text-emerald-200'
                : 'bg-rose-500/20 border-rose-500/45 text-rose-200'
            }`}
          >
            {val.valid ? 'GRAPH VALID (DAG)' : val.errors[0]}
          </span>
        </div>

        <svg viewBox="0 0 650 185" className="w-full h-44 bg-[#141E2B] border border-slate-800 rounded">
          {plc.fbdGraph.wires.map((w) => {
            const a = plc.fbdGraph.blocks.find((b) => b.id === w.fromBlockId);
            const b = plc.fbdGraph.blocks.find((bl) => bl.id === w.toBlockId);
            if (!a || !b) return null;
            return (
              <line
                key={w.id}
                x1={a.x + 115}
                y1={a.y + 22}
                x2={b.x}
                y2={b.y + 22}
                stroke="#38bdf8"
                strokeWidth="2"
              />
            );
          })}
          {plc.fbdGraph.blocks.map((b) => {
            const realOut = plc.fbdRuntime.lastRealOutputs[b.id];
            const boolOut = plc.fbdRuntime.lastBoolOutputs[b.id];
            const valLabel =
              realOut !== undefined
                ? realOut.toFixed(2)
                : boolOut !== undefined
                ? boolOut
                  ? 'TRUE'
                  : 'FALSE'
                : '—';
            return (
              <g key={b.id} transform={`translate(${b.x}, ${b.y})`}>
                <rect
                  width="115"
                  height="46"
                  rx="5"
                  fill="#26394D"
                  stroke={boolOut ? '#10b981' : '#f59e0b'}
                  strokeWidth="1.5"
                />
                <text x="8" y="15" fill="#22d3ee" fontSize="9.5" fontFamily="monospace" fontWeight="bold">
                  {b.type}
                </text>
                <text x="8" y="28" fill="#E8E9E2" fontSize="8.5">
                  {b.label.slice(0, 18)}
                </text>
                <text x="8" y="40" fill="#fde68a" fontSize="9" fontFamily="monospace">
                  Out: {valLabel} {b.outAddress ? `→ ${b.outAddress}` : ''}
                </text>
              </g>
            );
          })}
        </svg>

        <div className="grid grid-cols-1 sm:grid-cols-6 gap-1.5 text-[10px]">
          <select
            value={bType}
            onChange={(e) => setBType(e.target.value as FunctionBlockType)}
            className="px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200 font-mono"
          >
            {['AND', 'OR', 'NOT', 'R_TRIG', 'F_TRIG', 'TON', 'TOF', 'TP', 'CTU', 'CTD', 'GT', 'LT', 'EQ', 'SCALE', 'ADD', 'SUB', 'LIMIT'].map((t) => (
              <option key={t} value={t}>
                {t}
              </option>
            ))}
          </select>
          <input
            value={bLabel}
            onChange={(e) => setBLabel(e.target.value)}
            className="px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200"
            placeholder="Block label"
          />
          <button
            type="button"
            onClick={() => addFbdBlock(bType, bLabel)}
            className="px-2 py-1 rounded bg-[#71899B] text-slate-950 font-semibold cursor-pointer"
          >
            + Add Block
          </button>
          <select
            value={fromId}
            onChange={(e) => setFromId(e.target.value)}
            className="px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200"
          >
            {plc.fbdGraph.blocks.map((b) => (
              <option key={b.id} value={b.id}>
                Src: {b.label}
              </option>
            ))}
          </select>
          <select
            value={toId}
            onChange={(e) => setToId(e.target.value)}
            className="px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200"
          >
            {plc.fbdGraph.blocks.map((b) => (
              <option key={b.id} value={b.id}>
                Dst: {b.label}
              </option>
            ))}
          </select>
          <button
            type="button"
            onClick={() => connectFbdBlocks(fromId, toId, 1)}
            className="px-2 py-1 rounded bg-[#141E2B] border border-amber-500/45 text-amber-200 cursor-pointer"
          >
            Wire Pin 1
          </button>
        </div>
      </div>
    </div>
  );
}

export function IoConfigPanel() {
  const plc = usePlcStore((s) => s.plc);
  usePlcStore((s) => s.plcVersion);
  const toggleForceIoBool = usePlcStore((s) => s.toggleForceIoBool);
  const setAnalogRawValue = usePlcStore((s) => s.setAnalogRawValue);
  const addIoChannel = usePlcStore((s) => s.addIoChannel);

  const [newAddr, setNewAddr] = useState('%IX1.3');
  const [newName, setNewName] = useState('Aux_PhotoEye');
  const [newDir, setNewDir] = useState<IoDirection>('DI');

  return (
    <div className="space-y-3 text-[11px] max-w-6xl mx-auto">
      {/* Add Custom Channel */}
      <div className="p-2.5 rounded-md bg-[#26394D] border border-slate-800 flex flex-wrap items-center gap-2 text-[10px]">
        <span className="font-semibold text-slate-200">Register I/O Tag:</span>
        <input
          value={newAddr}
          onChange={(e) => setNewAddr(e.target.value)}
          className="w-24 px-2 py-1 rounded bg-[#141E2B] border border-slate-700 font-mono text-slate-200"
          placeholder="%IX1.3"
        />
        <input
          value={newName}
          onChange={(e) => setNewName(e.target.value)}
          className="w-40 px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200"
          placeholder="Channel Name"
        />
        <select
          value={newDir}
          onChange={(e) => setNewDir(e.target.value as IoDirection)}
          className="px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200"
        >
          <option value="DI">DI (Digital Input)</option>
          <option value="DO">DO (Digital Output)</option>
          <option value="AI">AI (Analog Input)</option>
          <option value="AO">AO (Analog Output)</option>
        </select>
        <button
          type="button"
          onClick={() => addIoChannel(newAddr, newName, newDir)}
          className="px-3 py-1 rounded bg-[#71899B] text-slate-950 font-semibold cursor-pointer"
        >
          + Add Channel
        </button>
      </div>

      {/* Digital I/O Table with Forced vs Natural Distinction */}
      <div className="p-2.5 rounded-md bg-[#26394D] border border-slate-800 space-y-2">
        <span className="font-semibold text-slate-200 block">
          Digital I/O Image Table (Forced vs Simulated Field Signals)
        </span>
        <div className="grid grid-cols-1 md:grid-cols-2 gap-1.5 text-[10px]">
          {plc.ioChannels
            .filter((c) => c.direction === 'DI' || c.direction === 'DO')
            .map((ch) => {
              const liveVal =
                ch.direction === 'DI'
                  ? Boolean(plc.inputSnapshot[ch.address])
                  : Boolean(plc.outputImage[ch.address]);
              return (
                <div
                  key={ch.id}
                  className="flex items-center justify-between gap-2 px-2 py-1.5 rounded bg-[#141E2B] border border-slate-800"
                >
                  <div className="min-w-0">
                    <div className="flex items-center gap-1.5">
                      <span className="font-mono text-[#E8E9E2] font-semibold">{ch.address}</span>
                      <span className="text-slate-200 truncate">{ch.name}</span>
                      <span
                        className={`px-1 py-0.5 rounded font-mono text-[8px] border ${
                          ch.forced
                            ? 'bg-amber-500/20 border-amber-400 text-amber-200'
                            : 'bg-slate-800 border-slate-700 text-slate-400'
                        }`}
                      >
                        {ch.forced ? 'FORCED' : 'SIMULATED'}
                      </span>
                    </div>
                    <div className="text-[9px] text-slate-500 truncate">{ch.equipmentBinding ?? 'Custom Tag'}</div>
                  </div>
                  <div className="flex items-center gap-1 shrink-0">
                    <span
                      className={`px-1.5 py-0.5 rounded font-mono text-[9px] font-semibold ${
                        liveVal
                          ? 'bg-emerald-500/25 text-emerald-200 border border-emerald-500/45'
                          : 'bg-slate-800 text-slate-400 border border-slate-700'
                      }`}
                    >
                      {liveVal ? 'TRUE' : 'FALSE'}
                    </span>
                    <button
                      type="button"
                      onClick={() => toggleForceIoBool(ch.id, !ch.forced, !liveVal)}
                      className="px-1.5 py-0.5 rounded bg-[#26394D] border border-slate-700 hover:border-amber-500/50 text-amber-200 text-[9px] cursor-pointer"
                    >
                      {ch.forced ? 'Unforce' : 'Force'}
                    </button>
                    {ch.forced && (
                      <button
                        type="button"
                        onClick={() => toggleForceIoBool(ch.id, true, !ch.forcedBoolValue)}
                        className="px-1.5 py-0.5 rounded bg-amber-500 text-slate-950 font-semibold text-[9px] cursor-pointer"
                      >
                        Flip
                      </button>
                    )}
                  </div>
                </div>
              );
            })}
        </div>
      </div>

      {/* Simulated Analog I/O Scaling (0-10V & 4-20mA) */}
      <div className="p-2.5 rounded-md bg-[#26394D] border border-slate-800 space-y-2">
        <span className="font-semibold text-slate-200 block">
          Simulated Analog I/O Channels (0–10 V / 4–20 mA Engineering Scaling)
        </span>
        <div className="space-y-1.5 text-[10px]">
          {plc.ioChannels
            .filter((c) => c.direction === 'AI' || c.direction === 'AO')
            .map((ch) => {
              const raw = ch.forced ? ch.forcedNumericValue : (plc.simAnalogRaw[ch.address] ?? ch.forcedNumericValue);
              const scaled = scaleAnalogToEngineering(raw, {
                standard: ch.analogStandard ?? '0-10V',
                rawMin: ch.rawMin ?? 0,
                rawMax: ch.rawMax ?? 10,
                engMin: ch.engMin ?? 0,
                engMax: ch.engMax ?? 100,
              });
              return (
                <div
                  key={ch.id}
                  className="p-2 rounded bg-[#141E2B] border border-slate-800 grid grid-cols-1 md:grid-cols-4 gap-2 items-center"
                >
                  <div>
                    <div className="font-mono text-[#E8E9E2] font-semibold">
                      {ch.address} · {ch.analogStandard}
                    </div>
                    <div className="text-slate-300">{ch.name}</div>
                  </div>
                  <div className="font-mono text-slate-300">
                    Raw: {raw.toFixed(2)} {ch.analogStandard === '4-20mA' ? 'mA' : 'V'}
                  </div>
                  <div className="font-mono text-amber-200">
                    Eng: {scaled.valid ? scaled.engineeringValue.toFixed(2) : 'ERR'} {ch.unit ?? ''}
                    {scaled.wireBreakFault && (
                      <span className="ml-1.5 text-rose-400 font-semibold">WIRE BREAK</span>
                    )}
                  </div>
                  <input
                    type="range"
                    min={ch.analogStandard === '4-20mA' ? 2 : 0}
                    max={ch.analogStandard === '4-20mA' ? 21 : 10}
                    step={0.2}
                    value={raw}
                    onChange={(e) => setAnalogRawValue(ch.id, Number(e.target.value), true)}
                    className="w-full accent-amber-400"
                  />
                </div>
              );
            })}
        </div>
      </div>
    </div>
  );
}
