import {
  ArrowDown,
  ArrowUp,
  Download,
  GitBranch,
  Plus,
  Trash2,
  Upload,
} from 'lucide-react';
import { useState } from 'react';
import type {
  LadderCoilKind,
  LadderConditionNode,
  LadderContactKind,
} from '../../math/plc/types';
import { usePlcStore } from '../../store/usePlcStore';

function renderConditionElements(
  node: LadderConditionNode,
  powerMap: Record<string, boolean>,
  plcTimers: Record<string, { accumulatedS: number; presetS: number; done: boolean }>,
  plcCounters: Record<string, { currentValue: number; presetValue: number; doneUp: boolean }>,
  boolValues: Record<string, boolean>
) {
  if (node.kind === 'contact') {
    const active = Boolean(powerMap[node.id]);
    const raw = Boolean(boolValues[node.operand]);
    const sym =
      node.contactType === 'NO'
        ? '—| |—'
        : node.contactType === 'NC'
        ? '—|/|—'
        : node.contactType === 'P_TRIG'
        ? '—|P|—'
        : '—|N|—';
    return (
      <div
        key={node.id}
        className={`px-2 py-1 rounded border font-mono text-[10px] shrink-0 transition-colors ${
          active
            ? 'bg-emerald-500/20 border-emerald-400 text-emerald-200'
            : raw
            ? 'bg-[#405B72]/80 border-[#71899B] text-[#E8E9E2]'
            : 'bg-[#141E2B] border-slate-700 text-slate-400'
        }`}
      >
        <div className="text-[8.5px] opacity-75">{node.contactType}</div>
        <div>{sym}</div>
        <div className="text-[9.5px] font-semibold">{node.operand}</div>
      </div>
    );
  }

  if (node.kind === 'timer') {
    const tm = plcTimers[node.timerId];
    const done = Boolean(powerMap[node.id]);
    return (
      <div
        key={node.id}
        className={`px-2 py-1 rounded border font-mono text-[10px] shrink-0 ${
          done
            ? 'bg-emerald-500/20 border-emerald-400 text-emerald-200'
            : 'bg-amber-950/25 border-amber-500/45 text-amber-200'
        }`}
      >
        <div className="font-semibold">
          {node.timerType} ({node.timerId})
        </div>
        <div className="text-[9px]">
          ET {(tm?.accumulatedS ?? 0).toFixed(2)}s / {node.presetS.toFixed(1)}s
        </div>
      </div>
    );
  }

  if (node.kind === 'counter') {
    const cnt = plcCounters[node.counterId];
    const done = Boolean(powerMap[node.id]);
    return (
      <div
        key={node.id}
        className={`px-2 py-1 rounded border font-mono text-[10px] shrink-0 ${
          done
            ? 'bg-emerald-500/20 border-emerald-400 text-emerald-200'
            : 'bg-[#405B72]/60 border-[#71899B] text-[#B2C1C5]'
        }`}
      >
        <div className="font-semibold">
          {node.counterType} ({node.counterId})
        </div>
        <div className="text-[9px]">
          CV {cnt?.currentValue ?? 0} / PV {node.presetValue}
        </div>
      </div>
    );
  }

  if (node.kind === 'series') {
    return (
      <div key={node.id} className="flex items-center gap-1.5 flex-wrap">
        {node.items.map((it, idx) => (
          <div key={it.id} className="flex items-center gap-1.5">
            {idx > 0 && <span className="h-[2px] w-2 bg-slate-600 inline-block" />}
            {renderConditionElements(it, powerMap, plcTimers, plcCounters, boolValues)}
          </div>
        ))}
      </div>
    );
  }

  return (
    <div
      key={node.id}
      className="flex flex-col gap-1 pl-2 pr-2 py-1 border-l-2 border-r-2 border-[#71899B] rounded bg-[#141E2B]"
    >
      <span className="text-[8px] font-mono text-[#B2C1C5] uppercase flex items-center gap-0.5">
        <GitBranch className="w-2.5 h-2.5" /> OR Branch
      </span>
      {node.branches.map((br) => (
        <div key={br.id} className="flex items-center gap-1">
          {renderConditionElements(br, powerMap, plcTimers, plcCounters, boolValues)}
        </div>
      ))}
    </div>
  );
}

export function LadderEditorPanel() {
  const plc = usePlcStore((s) => s.plc);
  usePlcStore((s) => s.plcVersion);
  const selectedRungId = usePlcStore((s) => s.selectedRungId);

  const selectRung = usePlcStore((s) => s.selectRung);
  const addLadderRung = usePlcStore((s) => s.addLadderRung);
  const deleteLadderRung = usePlcStore((s) => s.deleteLadderRung);
  const moveLadderRung = usePlcStore((s) => s.moveLadderRung);
  const insertContactInRung = usePlcStore((s) => s.insertContactInRung);
  const insertParallelBranchContact = usePlcStore((s) => s.insertParallelBranchContact);
  const insertTimerInRung = usePlcStore((s) => s.insertTimerInRung);
  const insertCounterInRung = usePlcStore((s) => s.insertCounterInRung);
  const updateRungCoil = usePlcStore((s) => s.updateRungCoil);
  const exportLadderProgramJSON = usePlcStore((s) => s.exportLadderProgramJSON);
  const importLadderProgramJSON = usePlcStore((s) => s.importLadderProgramJSON);

  const [newOperand, setNewOperand] = useState('%IX0.3');
  const [timerPreset, setTimerPreset] = useState(0.5);
  const [counterPreset, setCounterPreset] = useState(5);
  const [coilType, setCoilType] = useState<LadderCoilKind>('COIL');
  const [coilAddr, setCoilAddr] = useState('%QX0.0');
  const [ioMsg, setIoMsg] = useState<string | null>(null);

  const selectedRung = plc.program.rungs.find((r) => r.id === selectedRungId) ?? plc.program.rungs[0];
  const combinedBool: Record<string, boolean> = {
    ...plc.inputSnapshot,
    ...plc.outputImage,
    ...plc.ladderMem.boolMemory,
  };

  return (
    <div className="flex-1 min-h-0 flex flex-col gap-2.5 text-[11px]">
      {/* Main 3-Pane Ladder Engineering Workspace */}
      <div className="flex-1 min-h-0 grid grid-cols-1 lg:grid-cols-12 gap-2.5">
        {/* Left Palette & Rung Navigator */}
        <div className="lg:col-span-3 bg-[#26394D] border border-slate-800 rounded-md p-2.5 flex flex-col gap-2 overflow-y-auto">
          <div className="font-semibold text-slate-200 flex items-center justify-between">
            <span>Instruction Palette</span>
            <button
              type="button"
              onClick={() => addLadderRung()}
              className="flex items-center gap-1 px-2 py-0.5 rounded bg-[#71899B] text-slate-950 font-semibold text-[10px] cursor-pointer"
            >
              <Plus className="w-3 h-3" /> Rung
            </button>
          </div>

          <label className="space-y-0.5 text-[10px] text-slate-400">
            <span>Operand Address</span>
            <select
              value={newOperand}
              onChange={(e) => setNewOperand(e.target.value)}
              className="w-full px-1.5 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200 font-mono"
            >
              {plc.ioChannels
                .filter((c) => c.direction === 'DI' || c.direction === 'DO')
                .map((c) => (
                  <option key={c.id} value={c.address}>
                    {c.address} ({c.name})
                  </option>
                ))}
              <option value="%MX0.0">%MX0.0 (Auto Latch)</option>
              <option value="%MX0.1">%MX0.1 (Cycle Count Done)</option>
              <option value="%MX0.2">%MX0.2 (FBD Permissive)</option>
            </select>
          </label>

          {selectedRung && (
            <div className="grid grid-cols-2 gap-1 text-[10px]">
              {(
                [
                  ['NO', 'Insert —| |—'],
                  ['NC', 'Insert —|/|—'],
                  ['P_TRIG', 'Insert —|P|—'],
                  ['N_TRIG', 'Insert —|N|—'],
                ] as Array<[LadderContactKind, string]>
              ).map(([cType, label]) => (
                <button
                  key={cType}
                  type="button"
                  onClick={() => insertContactInRung(selectedRung.id, cType, newOperand)}
                  className="px-1.5 py-1 rounded bg-[#141E2B] border border-slate-700 hover:border-[#71899B] text-slate-200 font-mono cursor-pointer"
                >
                  {label}
                </button>
              ))}
              <button
                type="button"
                onClick={() => insertParallelBranchContact(selectedRung.id, newOperand)}
                className="col-span-2 px-1.5 py-1 rounded bg-[#141E2B] border border-amber-500/45 text-amber-200 font-mono cursor-pointer"
              >
                + Parallel OR Branch ({newOperand})
              </button>
              <button
                type="button"
                onClick={() =>
                  insertTimerInRung(selectedRung.id, 'TON', `T${Object.keys(plc.ladderMem.timers).length + 2}`, timerPreset)
                }
                className="px-1.5 py-1 rounded bg-[#141E2B] border border-slate-700 text-amber-300 font-mono cursor-pointer"
              >
                + TON ({timerPreset}s)
              </button>
              <button
                type="button"
                onClick={() =>
                  insertCounterInRung(selectedRung.id, 'CTU', `C${Object.keys(plc.ladderMem.counters).length + 2}`, counterPreset)
                }
                className="px-1.5 py-1 rounded bg-[#141E2B] border border-slate-700 text-[#B2C1C5] font-mono cursor-pointer"
              >
                + CTU (PV={counterPreset})
              </button>
            </div>
          )}

          {/* Save & Load JSON */}
          <div className="pt-2 border-t border-slate-800 space-y-1.5">
            <span className="font-semibold text-slate-300 block text-[10px]">Project Persistence</span>
            <div className="grid grid-cols-2 gap-1 text-[10px]">
              <button
                type="button"
                onClick={() => {
                  const blob = new Blob([exportLadderProgramJSON()], { type: 'application/json' });
                  const url = URL.createObjectURL(blob);
                  const a = document.createElement('a');
                  a.href = url;
                  a.download = 'plc-ladder-program.json';
                  a.click();
                  URL.revokeObjectURL(url);
                }}
                className="flex items-center justify-center gap-1 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200 cursor-pointer"
              >
                <Download className="w-3 h-3 text-[#B2C1C5]" /> Export
              </button>
              <label className="flex items-center justify-center gap-1 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200 cursor-pointer">
                <Upload className="w-3 h-3 text-amber-400" /> Import
                <input
                  type="file"
                  accept="application/json"
                  className="hidden"
                  onChange={(e) => {
                    const f = e.target.files?.[0];
                    if (!f) return;
                    f.text().then((txt) => {
                      const res = importLadderProgramJSON(txt);
                      setIoMsg(res.ok ? 'Ladder program imported.' : res.error ?? 'Import error');
                    });
                  }}
                />
              </label>
            </div>
            {ioMsg && <div className="text-[9.5px] text-[#E8E9E2]">{ioMsg}</div>}
          </div>
        </div>

        {/* Center Live Ladder Diagram Editor */}
        <div className="lg:col-span-6 bg-[#141E2B] border border-slate-800 rounded-md p-3 overflow-y-auto space-y-2.5">
          <div className="flex items-center justify-between text-xs font-semibold text-slate-200">
            <span>Ladder Logic Diagram ({plc.program.rungs.length} Rungs)</span>
            <span className="font-mono text-[10px] text-emerald-300">
              Power Flow: Scan #{plc.diagnostics.scanCount}
            </span>
          </div>

          {[...plc.program.rungs]
            .sort((a, b) => a.order - b.order)
            .map((rung) => {
              const trace = plc.lastRungTraces.find((t) => t.rungId === rung.id);
              const energized = Boolean(trace?.powerOut);
              const isSel = rung.id === selectedRung?.id;

              return (
                <div
                  key={rung.id}
                  onClick={() => selectRung(rung.id)}
                  className={`p-2 rounded border cursor-pointer transition-colors ${
                    isSel
                      ? 'bg-[#405B72]/80 border-[#B2C1C5]'
                      : 'bg-[#141E2B] border-slate-800 hover:border-slate-700'
                  }`}
                >
                  <div className="flex items-center justify-between text-[9.5px] text-slate-400 mb-1.5">
                    <span>
                      <strong className="text-[#E8E9E2] font-mono">R{rung.order}</strong> · {rung.comment}
                    </span>
                    <div className="flex items-center gap-1" onClick={(e) => e.stopPropagation()}>
                      <button
                        type="button"
                        onClick={() => moveLadderRung(rung.id, -1)}
                        className="p-0.5 rounded hover:bg-slate-800 text-slate-400 cursor-pointer"
                        title="Move Up"
                      >
                        <ArrowUp className="w-3 h-3" />
                      </button>
                      <button
                        type="button"
                        onClick={() => moveLadderRung(rung.id, 1)}
                        className="p-0.5 rounded hover:bg-slate-800 text-slate-400 cursor-pointer"
                        title="Move Down"
                      >
                        <ArrowDown className="w-3 h-3" />
                      </button>
                      <button
                        type="button"
                        onClick={() => deleteLadderRung(rung.id)}
                        className="p-0.5 rounded hover:bg-rose-950 text-rose-400 cursor-pointer"
                        title="Delete Rung"
                      >
                        <Trash2 className="w-3 h-3" />
                      </button>
                    </div>
                  </div>

                  {/* Rail L+ -> Condition Graph -> Coils -> Rail L- */}
                  <div className="flex items-center justify-between gap-2 overflow-x-auto pb-1">
                    <div className="flex items-center gap-1.5">
                      <span className="w-1.5 h-8 bg-emerald-400/80 rounded-sm shrink-0" title="Power Rail L+" />
                      {renderConditionElements(
                        rung.condition,
                        trace?.nodePowerMap ?? {},
                        plc.ladderMem.timers,
                        plc.ladderMem.counters,
                        combinedBool
                      )}
                    </div>

                    <div className="flex items-center gap-1.5 shrink-0">
                      <span className={`h-[2px] w-4 ${energized ? 'bg-emerald-400' : 'bg-slate-700'}`} />
                      {rung.coils.map((c) => {
                        const outVal = Boolean(combinedBool[c.operand]);
                        return (
                          <div
                            key={c.id}
                            className={`px-2 py-1 rounded border font-mono text-[10px] text-center ${
                              outVal
                                ? 'bg-emerald-500/25 border-emerald-400 text-emerald-200 font-semibold'
                                : 'bg-[#141E2B] border-slate-700 text-slate-400'
                            }`}
                          >
                            <div className="text-[8px]">
                              {c.coilType === 'SET'
                                ? '—(S)—'
                                : c.coilType === 'RESET'
                                ? '—(R)—'
                                : c.coilType === 'NEG_COIL'
                                ? '—(/)—'
                                : '—( )—'}
                            </div>
                            <div>{c.operand}</div>
                          </div>
                        );
                      })}
                      <span className="w-1.5 h-8 bg-slate-600 rounded-sm shrink-0" title="Return Rail L-" />
                    </div>
                  </div>
                </div>
              );
            })}
        </div>

        {/* Right Rung Properties & Live Variable Monitor */}
        <div className="lg:col-span-3 bg-[#26394D] border border-slate-800 rounded-md p-2.5 flex flex-col gap-2.5 overflow-y-auto">
          {selectedRung && (
            <div className="space-y-1.5 pb-2 border-b border-slate-800">
              <span className="font-semibold text-amber-300 block">
                Selected: Rung {selectedRung.order}
              </span>
              <div className="grid grid-cols-2 gap-1 text-[10px]">
                <label className="text-slate-400 space-y-0.5">
                  <span>Timer PT (s)</span>
                  <input
                    type="number"
                    step={0.1}
                    min={0.1}
                    value={timerPreset}
                    onChange={(e) => setTimerPreset(Math.max(0.1, Number(e.target.value) || 0.5))}
                    className="w-full px-1.5 py-0.5 rounded bg-[#141E2B] border border-slate-700 text-slate-200 font-mono"
                  />
                </label>
                <label className="text-slate-400 space-y-0.5">
                  <span>Counter PV</span>
                  <input
                    type="number"
                    min={1}
                    value={counterPreset}
                    onChange={(e) => setCounterPreset(Math.max(1, Number(e.target.value) || 1))}
                    className="w-full px-1.5 py-0.5 rounded bg-[#141E2B] border border-slate-700 text-slate-200 font-mono"
                  />
                </label>
              </div>
              <div className="grid grid-cols-2 gap-1 text-[10px] pt-1">
                <select
                  value={coilType}
                  onChange={(e) => setCoilType(e.target.value as LadderCoilKind)}
                  className="px-1.5 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200 font-mono"
                >
                  <option value="COIL">( ) Std Coil</option>
                  <option value="SET">(S) Set</option>
                  <option value="RESET">(R) Reset</option>
                  <option value="NEG_COIL">(/) Negated</option>
                </select>
                <input
                  value={coilAddr}
                  onChange={(e) => setCoilAddr(e.target.value)}
                  className="px-1.5 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200 font-mono"
                />
              </div>
              <button
                type="button"
                onClick={() => updateRungCoil(selectedRung.id, coilType, coilAddr)}
                className="w-full py-1 rounded bg-[#141E2B] border border-[#71899B] text-[#E8E9E2] text-[10px] cursor-pointer"
              >
                Update Rung Primary Coil
              </button>
            </div>
          )}

          {/* Validation Diagnostics */}
          <div className="space-y-1">
            <span className="font-semibold text-slate-200 block">Program Validation</span>
            {plc.validationIssues.length === 0 ? (
              <div className="p-1.5 rounded bg-emerald-950/30 border border-emerald-500/40 text-emerald-200 text-[9.5px]">
                0 validation issues — Ladder AST clean.
              </div>
            ) : (
              <div className="space-y-1 max-h-24 overflow-y-auto">
                {plc.validationIssues.map((iss, i) => (
                  <div
                    key={i}
                    className={`p-1.5 rounded border text-[9.5px] ${
                      iss.severity === 'error'
                        ? 'bg-rose-950/30 border-rose-500/45 text-rose-200'
                        : 'bg-amber-950/30 border-amber-500/45 text-amber-200'
                    }`}
                  >
                    <strong>{iss.code}:</strong> {iss.message}
                  </div>
                ))}
              </div>
            )}
          </div>

          {/* Live Variable Monitor */}
          <div className="space-y-1 flex-1 min-h-0 overflow-y-auto">
            <span className="font-semibold text-slate-200 block">Live Variable Watch</span>
            <div className="grid grid-cols-2 gap-1 font-mono text-[9.5px]">
              {Object.entries(combinedBool)
                .slice(0, 14)
                .map(([addr, val]) => (
                  <div
                    key={addr}
                    className="flex justify-between px-1.5 py-0.5 rounded bg-[#141E2B] border border-slate-800"
                  >
                    <span className="text-slate-400">{addr}</span>
                    <span className={val ? 'text-emerald-300 font-semibold' : 'text-slate-500'}>
                      {val ? '1' : '0'}
                    </span>
                  </div>
                ))}
            </div>
          </div>
        </div>
      </div>
    </div>
  );
}
