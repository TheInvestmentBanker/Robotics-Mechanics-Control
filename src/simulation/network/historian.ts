/**
 * Simulated In-Memory Industrial Historian (Periodic + COV Deadband Sampling, Aggregation & Export)
 * Pure TypeScript — explicitly distinguished from persistent external SQL/time-series databases.
 */

import type { ScadaDataQuality, ScadaTag } from '../../math/network/tagsAndQuality';

export type HistorianSamplingMode = 'periodic' | 'cov';

export interface HistorianConfig {
  samplingMode: HistorianSamplingMode;
  samplingIntervalS: number;
  deadband: number;
  maxSamplesPerTag: number;
}

export interface HistorianRecord {
  seq: number;
  tagId: string;
  tagName: string;
  value: boolean | number | string;
  numericValue: number;
  quality: ScadaDataQuality;
  simTimeS: number;
}

export interface HistorianRangeStats {
  tagId: string;
  count: number;
  min: number;
  max: number;
  avg: number;
  latest: boolean | number | string | null;
  latestQuality: ScadaDataQuality | null;
}

export interface HistorianRuntimeState {
  config: HistorianConfig;
  recordsByTag: Record<string, HistorianRecord[]>;
  lastSampleTimeByTag: Record<string, number>;
  lastSampleValByTag: Record<string, boolean | number | string>;
  nextSeq: number;
}

export function createHistorianRuntime(cfg?: Partial<HistorianConfig>): HistorianRuntimeState {
  return {
    config: {
      samplingMode: cfg?.samplingMode ?? 'periodic',
      samplingIntervalS: Math.max(0.1, cfg?.samplingIntervalS ?? 0.5),
      deadband: Math.max(0, cfg?.deadband ?? 0.05),
      maxSamplesPerTag: Math.max(20, Math.min(1000, cfg?.maxSamplesPerTag ?? 200)),
    },
    recordsByTag: {},
    lastSampleTimeByTag: {},
    lastSampleValByTag: {},
    nextSeq: 1,
  };
}

function toNumeric(v: boolean | number | string): number {
  if (typeof v === 'number') return v;
  if (typeof v === 'boolean') return v ? 1 : 0;
  return v === 'executing' ? 2 : v === 'ready' ? 1 : 0;
}

export function stepHistorianSampling(
  hist: HistorianRuntimeState,
  tags: ScadaTag[],
  simTimeS: number
): void {
  const cfg = hist.config;
  for (const tag of tags) {
    const lastT = hist.lastSampleTimeByTag[tag.id] ?? -100;
    const prevV = hist.lastSampleValByTag[tag.id];
    let shouldRecord = false;

    if (cfg.samplingMode === 'periodic') {
      if (simTimeS - lastT + 1e-9 >= cfg.samplingIntervalS) shouldRecord = true;
    } else {
      // Change-of-Value (COV) with numeric deadband
      if (prevV === undefined) {
        shouldRecord = true;
      } else if (typeof tag.value === 'number' && typeof prevV === 'number') {
        if (Math.abs(tag.value - prevV) >= cfg.deadband) shouldRecord = true;
      } else if (tag.value !== prevV) {
        shouldRecord = true;
      }
    }

    if (!shouldRecord) continue;

    hist.lastSampleTimeByTag[tag.id] = simTimeS;
    hist.lastSampleValByTag[tag.id] = tag.value;
    if (!hist.recordsByTag[tag.id]) hist.recordsByTag[tag.id] = [];
    const arr = hist.recordsByTag[tag.id];
    arr.push({
      seq: hist.nextSeq++,
      tagId: tag.id,
      tagName: tag.tagName,
      value: tag.value,
      numericValue: toNumeric(tag.value),
      quality: tag.quality,
      simTimeS: Number(simTimeS.toFixed(3)),
    });
    if (arr.length > cfg.maxSamplesPerTag) {
      arr.shift();
    }
  }
}

export function queryHistorianStats(
  hist: HistorianRuntimeState,
  tagId: string,
  startTimeS = 0,
  endTimeS = Infinity
): HistorianRangeStats {
  const recs = (hist.recordsByTag[tagId] ?? []).filter(
    (r) => r.simTimeS >= startTimeS - 1e-9 && r.simTimeS <= endTimeS + 1e-9
  );
  if (recs.length === 0) {
    return { tagId, count: 0, min: 0, max: 0, avg: 0, latest: null, latestQuality: null };
  }
  let min = Infinity;
  let max = -Infinity;
  let sum = 0;
  for (const r of recs) {
    if (r.numericValue < min) min = r.numericValue;
    if (r.numericValue > max) max = r.numericValue;
    sum += r.numericValue;
  }
  const last = recs[recs.length - 1];
  return {
    tagId,
    count: recs.length,
    min: Number(min.toFixed(3)),
    max: Number(max.toFixed(3)),
    avg: Number((sum / recs.length).toFixed(3)),
    latest: last.value,
    latestQuality: last.quality,
  };
}

export function exportHistorianCSV(hist: HistorianRuntimeState, tagId?: string): string {
  const rows: HistorianRecord[] = tagId
    ? hist.recordsByTag[tagId] ?? []
    : Object.values(hist.recordsByTag).flat().sort((a, b) => a.simTimeS - b.simTimeS || a.seq - b.seq);
  const header = 'Seq,SimTimeS,TagID,TagName,Value,Quality\n';
  const lines = rows.map(
    (r) => `${r.seq},${r.simTimeS.toFixed(3)},${r.tagId},${r.tagName},"${String(r.value)}",${r.quality}`
  );
  return header + lines.join('\n');
}

export function exportHistorianJSON(hist: HistorianRuntimeState, tagId?: string): string {
  const records = tagId
    ? hist.recordsByTag[tagId] ?? []
    : Object.values(hist.recordsByTag).flat().sort((a, b) => a.simTimeS - b.simTimeS || a.seq - b.seq);
  return JSON.stringify(
    {
      note: 'In-memory educational Historian export (JSON). Does not imply external SQL/TSDB durability.',
      config: hist.config,
      recordCount: records.length,
      records,
    },
    null,
    2
  );
}
