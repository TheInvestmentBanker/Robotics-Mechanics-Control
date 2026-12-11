import { useEffect, useState } from 'react';
import { ChevronDown, ChevronRight, FolderOpen, RotateCcw, Save } from 'lucide-react';
import { effectiveDHValues } from '../math/dh';
import { DEG2RAD, RAD2DEG } from '../math/matrix';
import { ROBOT_PRESETS } from '../math/robots';
import { MILESTONE_ROBOT_IDS, useLabStore } from '../store/useLabStore';
import { MathTex } from './MathTex';

interface NumericInputProps {
  value: number;
  step?: number;
  min?: number;
  max?: number;
  decimals?: number;
  onCommit: (val: number) => void;
  ariaLabel: string;
  className?: string;
}

function NumericInput({
  value,
  step = 0.01,
  min,
  max,
  decimals = 3,
  onCommit,
  ariaLabel,
  className = '',
}: NumericInputProps) {
  const formatted = Number.isFinite(value) ? Number(value.toFixed(decimals)).toString() : '0';
  const [draft, setDraft] = useState(formatted);
  const [focused, setFocused] = useState(false);

  useEffect(() => {
    if (!focused) setDraft(formatted);
  }, [formatted, focused]);

  const commit = (raw: string) => {
    const parsed = Number(raw);
    if (!Number.isFinite(parsed) || raw.trim() === '') {
      setDraft(formatted);
      return;
    }
    let clamped = parsed;
    if (min !== undefined) clamped = Math.max(min, clamped);
    if (max !== undefined) clamped = Math.min(max, clamped);
    onCommit(clamped);
    setDraft(Number(clamped.toFixed(decimals)).toString());
  };

  return (
    <input
      type="text"
      inputMode="decimal"
      aria-label={ariaLabel}
      value={draft}
      onFocus={() => setFocused(true)}
      onChange={(e) => {
        const next = e.target.value;
        setDraft(next);
        if (/^-?\d+(\.\d+)?$/.test(next.trim())) {
          const parsed = Number(next);
          if (Number.isFinite(parsed)) {
            let clamped = parsed;
            if (min !== undefined) clamped = Math.max(min, clamped);
            if (max !== undefined) clamped = Math.min(max, clamped);
            onCommit(clamped);
          }
        }
      }}
      onBlur={() => {
        setFocused(false);
        commit(draft);
      }}
      onKeyDown={(e) => {
        if (e.key === 'Enter') {
          commit(draft);
          (e.currentTarget as HTMLInputElement).blur();
        } else if (e.key === 'ArrowUp') {
          e.preventDefault();
          const next = value + step;
          onCommit(max !== undefined ? Math.min(max, next) : next);
        } else if (e.key === 'ArrowDown') {
          e.preventDefault();
          const next = value - step;
          onCommit(min !== undefined ? Math.max(min, next) : next);
        }
      }}
      className={`bg-[#141E2B] border border-[#71899B]/45 focus:border-[#E8E9E2] focus:outline-none rounded px-1.5 py-1 font-mono tabular-nums text-[11px] text-[#E8E9E2] ${className}`}
    />
  );
}

export function RobotConfigPanel() {
  const robotId = useLabStore((s) => s.robotId);
  const dhRows = useLabStore((s) => s.dhRows);
  const isCustomDH = useLabStore((s) => s.isCustomDH);
  const q = useLabStore((s) => s.q);
  const baseHeight = useLabStore((s) => s.baseHeight);
  const baseRadius = useLabStore((s) => s.baseRadius);
  const selectedFrameIndex = useLabStore((s) => s.selectedFrameIndex);
  const hasSavedConfig = useLabStore((s) => s.hasSavedConfig);

  const selectRobot = useLabStore((s) => s.selectRobot);
  const setJointValue = useLabStore((s) => s.setJointValue);
  const setJointLimits = useLabStore((s) => s.setJointLimits);
  const setBaseDimensions = useLabStore((s) => s.setBaseDimensions);
  const updateDHParam = useLabStore((s) => s.updateDHParam);
  const resetDHToPreset = useLabStore((s) => s.resetDHToPreset);
  const setSelectedFrameIndex = useLabStore((s) => s.setSelectedFrameIndex);
  const saveConfiguration = useLabStore((s) => s.saveConfiguration);
  const restoreConfiguration = useLabStore((s) => s.restoreConfiguration);

  const [dimsOpen, setDimsOpen] = useState(true);
  const [dhOpen, setDhOpen] = useState(false);

  const activePreset = ROBOT_PRESETS[robotId];

  return (
    <aside className="w-full lg:w-[264px] xl:w-[278px] shrink-0 bg-[#26394D] border-r border-slate-800/90 flex flex-col h-full overflow-hidden">
      <div className="flex-1 overflow-y-auto px-3.5 py-3.5 space-y-4">
        {/* Prominent Manipulator Selector */}
        <section>
          <div className="flex items-baseline justify-between mb-2">
            <h2 className="text-xs font-semibold text-slate-200 tracking-wide">
              Manipulator
            </h2>
            <span className="text-[11px] font-mono text-slate-400">
              {activePreset.dof}-DOF · {dhRows.map((r) => r.jointType).join('-')}
            </span>
          </div>

          <div className="grid grid-cols-3 gap-1 p-1 bg-[#141E2B] border border-slate-800/90 rounded-md">
            {MILESTONE_ROBOT_IDS.map((id) => {
              const active = id === robotId;
              const label =
                id === 'planar-2r'
                  ? 'Planar 2R'
                  : id === 'rrp-spherical'
                  ? 'RRP'
                  : id === 'rpp-cylindrical'
                  ? 'RPP'
                  : id === 'scara'
                  ? 'SCARA'
                  : 'PUMA 560';
              return (
                <button
                  key={id}
                  type="button"
                  onClick={() => selectRobot(id)}
                  className={`px-2 py-1.5 text-[11px] font-medium rounded transition-colors whitespace-nowrap cursor-pointer ${
                    active
                      ? 'bg-[#71899B] text-[#141E2B] border border-[#71899B] font-semibold'
                      : 'text-[#B2C1C5] hover:text-[#E8E9E2] hover:bg-[#405B72]/50 border border-transparent'
                  }`}
                >
                  {label}
                </button>
              );
            })}
          </div>

          <div className="mt-2 flex items-center justify-between gap-2">
            <span className="text-[10px] font-medium px-1.5 py-0.5 rounded bg-[#141E2B] border border-[#71899B]/45 text-[#E8E9E2]">
              {activePreset.provenanceLabel}
            </span>
            <span className="text-[10px] font-mono text-[#B2C1C5] truncate">
              {activePreset.configuration}
            </span>
          </div>
          <p className="mt-1.5 text-[10px] text-slate-400 leading-relaxed">
            {activePreset.provenanceNote}
          </p>
        </section>

        <div className="border-t border-slate-800/80" />

        {/* Joint Controls (Always visible for zero-friction manipulation) */}
        <section>
          <div className="flex items-baseline justify-between mb-2.5">
            <h2 className="text-xs font-semibold text-slate-200 tracking-wide">
              Joint Controls
            </h2>
            <span className="text-[11px] text-slate-500">Click row to select</span>
          </div>

          <div className="space-y-2.5">
            {dhRows.map((row, idx) => {
              const val = q[idx] ?? row.home;
              const isRev = row.jointType === 'R';
              const displayVal = isRev ? val * RAD2DEG : val;
              const minDisp = isRev ? row.min * RAD2DEG : row.min;
              const maxDisp = isRev ? row.max * RAD2DEG : row.max;
              const isSelected = selectedFrameIndex === idx + 1;

              return (
                <div
                  key={row.id}
                  onClick={() => setSelectedFrameIndex(idx + 1)}
                  className={`p-2.5 rounded-md border transition-colors ${
                    isSelected
                      ? 'bg-[#405B72]/80 border-[#B2C1C5]'
                      : 'bg-[#141E2B] border-[#71899B]/35 hover:border-[#71899B]/70'
                  }`}
                >
                  <div className="flex items-center justify-between gap-1.5 mb-2">
                    <div className="min-w-0">
                      <div className="flex items-center gap-1.5 text-xs">
                        <span className="font-medium text-slate-100 truncate">
                          J{idx + 1} · {row.name.replace(/\s*\(.*\)/, '')}
                        </span>
                        <span
                          className={`font-mono text-[10px] font-semibold ${
                            isRev ? 'text-[#E8E9E2]' : 'text-[#B2C1C5]'
                          }`}
                        >
                          {isRev ? 'R' : 'P'}
                        </span>
                      </div>
                      {isRev && (
                        <div className="text-[10px] font-mono tabular-nums text-slate-500">
                          {val.toFixed(3)} rad
                        </div>
                      )}
                    </div>

                    <div className="flex items-center gap-1 shrink-0">
                      <NumericInput
                        value={displayVal}
                        min={minDisp}
                        max={maxDisp}
                        step={isRev ? 1 : 0.01}
                        decimals={isRev ? 1 : 3}
                        ariaLabel={`Joint ${idx + 1} value`}
                        onCommit={(v) => setJointValue(idx, isRev ? v * DEG2RAD : v)}
                        className="w-[58px] text-right"
                      />
                      <span className="text-[11px] font-mono text-slate-400 w-3.5">
                        {isRev ? '°' : 'm'}
                      </span>
                    </div>
                  </div>

                  <input
                    type="range"
                    aria-label={`Joint ${idx + 1} slider`}
                    min={minDisp}
                    max={maxDisp}
                    step={isRev ? 0.5 : 0.005}
                    value={displayVal}
                    onChange={(e) => {
                      const v = Number(e.target.value);
                      setJointValue(idx, isRev ? v * DEG2RAD : v);
                    }}
                    className={`eng-slider ${isRev ? '' : 'eng-slider-amber'}`}
                  />

                  <div className="flex justify-between text-[10px] font-mono tabular-nums text-slate-500 mt-1">
                    <span>
                      {minDisp.toFixed(isRev ? 0 : 2)}
                      {isRev ? '°' : ' m'}
                    </span>
                    <span>
                      {maxDisp.toFixed(isRev ? 0 : 2)}
                      {isRev ? '°' : ' m'}
                    </span>
                  </div>
                </div>
              );
            })}
          </div>
        </section>

        <div className="border-t border-slate-800/80" />

        {/* Collapsible Mechanical Dimensions & Joint Limits */}
        <section>
          <button
            type="button"
            onClick={() => setDimsOpen((v) => !v)}
            className="w-full flex items-center justify-between text-left py-1 text-xs font-semibold text-[#E8E9E2] hover:text-[#B2C1C5] transition-colors cursor-pointer"
            aria-expanded={dimsOpen}
          >
            <span>Dimensions & Limits</span>
            {dimsOpen ? <ChevronDown className="w-3.5 h-3.5 text-slate-400" /> : <ChevronRight className="w-3.5 h-3.5 text-slate-400" />}
          </button>

          {dimsOpen && (
            <div className="mt-2.5 space-y-3">
              {/* Link lengths / fixed offsets */}
              <div className="space-y-1.5">
                <div className="text-[11px] text-slate-400">Link Lengths & Offsets (m)</div>
                {dhRows.map((row, idx) => {
                  const isLinkLength = row.a > 0 || robotId === 'planar-2r';
                  const isFixedOffset = row.jointType === 'R' && !isLinkLength;
                  if (!isLinkLength && !isFixedOffset) return null;
                  return (
                    <div key={row.id} className="flex items-center justify-between gap-2 text-xs">
                      <span className="text-slate-300 font-mono text-[11px]">
                        {isLinkLength ? `Link ${idx + 1} (a${idx + 1})` : `Offset ${idx + 1} (d${idx + 1})`}
                      </span>
                      <div className="flex items-center gap-1">
                        <NumericInput
                          value={isLinkLength ? row.a : row.dOffset}
                          min={0}
                          max={1.0}
                          step={0.02}
                          decimals={4}
                          ariaLabel={`Link ${idx + 1} dimension`}
                          onCommit={(v) =>
                            updateDHParam(idx, isLinkLength ? 'a' : 'dOffset', v)
                          }
                          className="w-[64px] text-right"
                        />
                        <span className="text-[10px] font-mono text-slate-500">m</span>
                      </div>
                    </div>
                  );
                })}
              </div>

              {/* Base mount dimensions */}
              <div className="pt-2 border-t border-slate-800/70 space-y-1.5">
                <div className="text-[11px] text-slate-400">Base Pedestal Mount</div>
                <div className="flex items-center justify-between gap-2">
                  <span className="text-[11px] text-slate-300">Height</span>
                  <div className="flex items-center gap-1">
                    <NumericInput
                      value={baseHeight}
                      min={0.04}
                      max={0.85}
                      step={0.02}
                      decimals={2}
                      ariaLabel="Base height"
                      onCommit={(v) => setBaseDimensions(v, baseRadius)}
                      className="w-[64px] text-right"
                    />
                    <span className="text-[10px] font-mono text-slate-500">m</span>
                  </div>
                </div>
                <div className="flex items-center justify-between gap-2">
                  <span className="text-[11px] text-slate-300">Radius</span>
                  <div className="flex items-center gap-1">
                    <NumericInput
                      value={baseRadius}
                      min={0.1}
                      max={0.26}
                      step={0.01}
                      decimals={2}
                      ariaLabel="Base radius"
                      onCommit={(v) => setBaseDimensions(baseHeight, v)}
                      className="w-[64px] text-right"
                    />
                    <span className="text-[10px] font-mono text-slate-500">m</span>
                  </div>
                </div>
              </div>

              {/* Joint Limits */}
              <div className="pt-2 border-t border-slate-800/70 space-y-1.5">
                <div className="text-[11px] text-slate-400">Joint Limits</div>
                {dhRows.map((row, idx) => {
                  const isRev = row.jointType === 'R';
                  const minV = isRev ? row.min * RAD2DEG : row.min;
                  const maxV = isRev ? row.max * RAD2DEG : row.max;
                  return (
                    <div key={row.id} className="flex items-center justify-between gap-1.5 text-[11px]">
                      <span className="font-mono text-slate-400 w-7">J{idx + 1}</span>
                      <div className="flex items-center gap-1">
                        <NumericInput
                          value={minV}
                          min={isRev ? -360 : 0}
                          max={maxV - (isRev ? 5 : 0.05)}
                          step={isRev ? 10 : 0.05}
                          decimals={isRev ? 0 : 2}
                          ariaLabel={`Joint ${idx + 1} min limit`}
                          onCommit={(v) =>
                            setJointLimits(idx, isRev ? v * DEG2RAD : v, row.max)
                          }
                          className="w-[54px] text-right"
                        />
                        <span className="text-slate-600">to</span>
                        <NumericInput
                          value={maxV}
                          min={minV + (isRev ? 5 : 0.05)}
                          max={isRev ? 360 : 1.2}
                          step={isRev ? 10 : 0.05}
                          decimals={isRev ? 0 : 2}
                          ariaLabel={`Joint ${idx + 1} max limit`}
                          onCommit={(v) =>
                            setJointLimits(idx, row.min, isRev ? v * DEG2RAD : v)
                          }
                          className="w-[54px] text-right"
                        />
                        <span className="font-mono text-[10px] text-slate-500 w-3">
                          {isRev ? '°' : 'm'}
                        </span>
                      </div>
                    </div>
                  );
                })}
              </div>
            </div>
          )}
        </section>

        <div className="border-t border-slate-800/80" />

        {/* Collapsible Standard DH Parameter Table */}
        <section>
          <div className="flex items-center justify-between">
            <button
              type="button"
              onClick={() => setDhOpen((v) => !v)}
              className="flex items-center gap-1.5 py-1 text-xs font-semibold text-[#E8E9E2] hover:text-[#B2C1C5] transition-colors cursor-pointer"
              aria-expanded={dhOpen}
            >
              {dhOpen ? <ChevronDown className="w-3.5 h-3.5 text-slate-400" /> : <ChevronRight className="w-3.5 h-3.5 text-slate-400" />}
              <span>Standard DH Table</span>
            </button>
            {isCustomDH && (
              <button
                type="button"
                onClick={resetDHToPreset}
                className="text-[11px] text-[#B2C1C5] hover:text-[#E8E9E2] underline cursor-pointer"
              >
                Defaults
              </button>
            )}
          </div>

          {dhOpen && (
            <div className="mt-2 space-y-2">
              <div className="text-[11px] text-slate-400 overflow-x-auto">
                <MathTex math={String.raw`A_i = R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i)`} />
              </div>

              <div className="border border-slate-800/90 rounded-md overflow-x-auto bg-[#141E2B]">
                <table className="w-full text-left border-collapse">
                  <thead>
                    <tr className="border-b border-slate-800/90 text-[10px] font-mono text-[#B2C1C5] bg-[#405B72]/50">
                      <th className="py-1.5 px-1 font-medium">i</th>
                      <th className="py-1.5 px-1 font-medium">a(m)</th>
                      <th className="py-1.5 px-1 font-medium">α(°)</th>
                      <th className="py-1.5 px-1 font-medium">d(m)</th>
                      <th className="py-1.5 px-1 font-medium">θ(°)</th>
                    </tr>
                  </thead>
                  <tbody className="divide-y divide-slate-800/70">
                    {dhRows.map((row, idx) => {
                      const eff = effectiveDHValues(row, q[idx] ?? row.home);
                      const isRev = row.jointType === 'R';
                      return (
                        <tr key={row.id} className="text-[11px]">
                          <td className="py-1.5 px-1 font-mono text-slate-400 whitespace-nowrap">
                            {idx + 1}
                            <span className={isRev ? 'text-[#E8E9E2] ml-0.5' : 'text-[#B2C1C5] ml-0.5'}>
                              {row.jointType}
                            </span>
                          </td>
                          <td className="py-1.5 px-0.5">
                            <NumericInput
                              value={row.a}
                              min={0}
                              max={1.2}
                              step={0.02}
                              decimals={2}
                              ariaLabel={`DH a ${idx + 1}`}
                              onCommit={(v) => updateDHParam(idx, 'a', v)}
                              className="w-[46px] text-right px-1"
                            />
                          </td>
                          <td className="py-1.5 px-0.5">
                            <NumericInput
                              value={row.alpha * RAD2DEG}
                              min={-180}
                              max={180}
                              step={15}
                              decimals={0}
                              ariaLabel={`DH alpha ${idx + 1}`}
                              onCommit={(v) => updateDHParam(idx, 'alpha', v * DEG2RAD)}
                              className="w-[42px] text-right px-1"
                            />
                          </td>
                          <td className="py-1.5 px-0.5">
                            <NumericInput
                              value={eff.d}
                              min={isRev ? -0.8 : row.min + row.dOffset}
                              max={isRev ? 0.9 : row.max + row.dOffset}
                              step={0.02}
                              decimals={2}
                              ariaLabel={`DH d ${idx + 1}`}
                              onCommit={(v) => {
                                if (isRev) updateDHParam(idx, 'dOffset', v);
                                else setJointValue(idx, v - row.dOffset);
                              }}
                              className={`w-[46px] text-right px-1 ${
                                !isRev ? 'border-[#B2C1C5]/75 text-[#E8E9E2]' : ''
                              }`}
                            />
                          </td>
                          <td className="py-1.5 px-0.5">
                            <NumericInput
                              value={eff.theta * RAD2DEG}
                              min={-360}
                              max={360}
                              step={5}
                              decimals={0}
                              ariaLabel={`DH theta ${idx + 1}`}
                              onCommit={(v) => {
                                if (isRev) setJointValue(idx, v * DEG2RAD - row.thetaOffset);
                                else updateDHParam(idx, 'thetaOffset', v * DEG2RAD);
                              }}
                              className={`w-[46px] text-right px-1 ${
                                isRev ? 'border-[#71899B] text-[#E8E9E2]' : ''
                              }`}
                            />
                          </td>
                        </tr>
                      );
                    })}
                  </tbody>
                </table>
              </div>
            </div>
          )}
        </section>
      </div>

      {/* Footer Persistence Actions */}
      <div className="px-3 py-2.5 border-t border-slate-800/90 bg-[#141E2B] flex items-center gap-1.5">
        <button
          type="button"
          onClick={saveConfiguration}
          className="flex-1 flex items-center justify-center gap-1 px-2 py-1.5 text-[11px] font-medium text-[#E8E9E2] bg-[#405B72] hover:bg-[#71899B]/55 border border-[#71899B]/60 rounded transition-colors whitespace-nowrap cursor-pointer"
        >
          <Save className="w-3 h-3 text-[#B2C1C5]" />
          <span>Save</span>
        </button>
        <button
          type="button"
          onClick={restoreConfiguration}
          disabled={!hasSavedConfig}
          className={`flex-1 flex items-center justify-center gap-1 px-2 py-1.5 text-[11px] font-medium rounded border transition-colors whitespace-nowrap ${
            hasSavedConfig
              ? 'text-[#E8E9E2] bg-[#405B72] hover:bg-[#71899B]/55 border-[#71899B]/60 cursor-pointer'
              : 'text-[#71899B] bg-[#26394D]/60 border-[#71899B]/30 cursor-not-allowed'
          }`}
        >
          <FolderOpen className="w-3 h-3" />
          <span>Restore</span>
        </button>
        <button
          type="button"
          onClick={resetDHToPreset}
          title="Reset configuration to defaults"
          className="flex items-center justify-center gap-1 px-2 py-1.5 text-[11px] font-medium text-[#E8E9E2] bg-[#405B72] hover:bg-[#71899B]/55 border border-[#71899B]/60 rounded transition-colors whitespace-nowrap cursor-pointer"
        >
          <RotateCcw className="w-3 h-3" />
          <span>Reset</span>
        </button>
      </div>
    </aside>
  );
}
