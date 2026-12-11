/**
 * Reusable Research Experiment Data Acquisition (DAQ) Engine
 * Pure TypeScript — separates simulated time from browser time, bounds samples (MAX_DAQ_SAMPLES = 4000),
 * rejects invalid numerical values explicitly, and preserves simulated vs imported provenance.
 */

export const MAX_DAQ_SAMPLES = 4000;

export type ResearchChannelId =
  | 'joint-pos'
  | 'joint-vel'
  | 'joint-acc'
  | 'joint-torque'
  | 'ee-x'
  | 'ee-y'
  | 'ee-z'
  | 'motor-cmd'
  | 'tracking-err'
  | 'sensor-out'
  | 'conveyor-speed'
  | 'mobile-x'
  | 'mobile-theta'
  | 'mobile-v'
  | 'plc-coil'
  | 'factory-throughput';

export interface ChannelDescriptor {
  id: ResearchChannelId;
  label: string;
  unit: string;
  sourceSystem: string;
}

export const RESEARCH_CHANNELS: ChannelDescriptor[] = [
  { id: 'joint-pos', label: 'Joint 1 Position', unit: 'rad', sourceSystem: 'Manipulator / Closed-Loop Control' },
  { id: 'joint-vel', label: 'Joint 1 Velocity', unit: 'rad/s', sourceSystem: 'Manipulator / Trajectory' },
  { id: 'joint-acc', label: 'Joint 1 Acceleration', unit: 'rad/s^2', sourceSystem: 'Manipulator / RNEA' },
  { id: 'joint-torque', label: 'Joint 1 Torque', unit: 'N*m', sourceSystem: 'RNEA Inverse Dynamics' },
  { id: 'ee-x', label: 'End-Effector X', unit: 'm', sourceSystem: 'Forward Kinematics' },
  { id: 'ee-y', label: 'End-Effector Y', unit: 'm', sourceSystem: 'Forward Kinematics' },
  { id: 'ee-z', label: 'End-Effector Z', unit: 'm', sourceSystem: 'Forward Kinematics' },
  { id: 'motor-cmd', label: 'Actuator Command / Input u', unit: 'V_or_Nm', sourceSystem: 'Controller / Excitation' },
  { id: 'tracking-err', label: 'Tracking Error', unit: 'rad', sourceSystem: 'PID / Computed-Torque Loop' },
  { id: 'sensor-out', label: 'Sensor Reading', unit: 'rad', sourceSystem: 'Sensor Noise & Kalman Simulator' },
  { id: 'conveyor-speed', label: 'Factory Conveyor Speed', unit: 'm/s', sourceSystem: 'Smart Factory Adapter' },
  { id: 'mobile-x', label: 'Mobile Base X', unit: 'm', sourceSystem: 'Differential-Drive Kinematics' },
  { id: 'mobile-theta', label: 'Mobile Heading Theta', unit: 'rad', sourceSystem: 'Differential-Drive Kinematics' },
  { id: 'mobile-v', label: 'Mobile Linear Velocity', unit: 'm/s', sourceSystem: 'Differential-Drive Kinematics' },
  { id: 'plc-coil', label: 'PLC Run Output', unit: 'bool', sourceSystem: 'Virtual PLC Controller' },
  { id: 'factory-throughput', label: 'Factory Throughput', unit: 'units/min', sourceSystem: 'Factory KPI Engine' },
];

export type DaqTriggerMode = 'immediate' | 'threshold-rising' | 'time-window';

export interface DaqConfig {
  experimentId: string;
  sampleRateHz: number;
  maxSamples: number;
  selectedChannels: ResearchChannelId[];
  triggerMode: DaqTriggerMode;
  triggerThreshold: number;
  triggerStartS: number;
}

export interface DaqSample {
  seq: number;
  experimentId: string;
  simTimeS: number;
  channelId: ResearchChannelId;
  value: number;
  unit: string;
  quality: 'good' | 'bad' | 'interpolated';
  sourceKind: 'simulated' | 'imported';
}

export interface DaqDataset {
  id: string;
  name: string;
  experimentId: string;
  sourceKind: 'simulated' | 'imported';
  sampleRateHz: number;
  channels: ResearchChannelId[];
  unitsByChannel: Partial<Record<ResearchChannelId, string>>;
  samples: DaqSample[];
  rejectedCount: number;
  warnings: string[];
}

export function getChannelUnit(channelId: ResearchChannelId): string {
  return RESEARCH_CHANNELS.find((c) => c.id === channelId)?.unit ?? 'unit';
}

export function createDaqDataset(params: {
  id: string;
  name: string;
  experimentId: string;
  sourceKind?: 'simulated' | 'imported';
  sampleRateHz?: number;
  channels: ResearchChannelId[];
}): DaqDataset {
  const units: Partial<Record<ResearchChannelId, string>> = {};
  for (const ch of params.channels) units[ch] = getChannelUnit(ch);
  return {
    id: params.id,
    name: params.name,
    experimentId: params.experimentId,
    sourceKind: params.sourceKind ?? 'simulated',
    sampleRateHz: Math.max(1, params.sampleRateHz ?? 50),
    channels: [...params.channels],
    unitsByChannel: units,
    samples: [],
    rejectedCount: 0,
    warnings: [],
  };
}

export function appendDaqSample(
  dataset: DaqDataset,
  sample: Omit<DaqSample, 'seq' | 'sourceKind'>
): boolean {
  if (!Number.isFinite(sample.simTimeS) || sample.simTimeS < 0 || !Number.isFinite(sample.value)) {
    dataset.rejectedCount += 1;
    dataset.warnings.push(`Rejected invalid sample on "${sample.channelId}" at t=${String(sample.simTimeS)} val=${String(sample.value)}.`);
    if (dataset.warnings.length > 30) dataset.warnings.shift();
    return false;
  }
  if (dataset.samples.length >= MAX_DAQ_SAMPLES) {
    dataset.warnings.push(`Dataset bounded at ${MAX_DAQ_SAMPLES} samples; oldest overflow dropped.`);
    if (dataset.warnings.length > 30) dataset.warnings.shift();
    dataset.samples.shift();
  }
  const seq = (dataset.samples[dataset.samples.length - 1]?.seq ?? 0) + 1;
  dataset.samples.push({
    ...sample,
    seq,
    sourceKind: dataset.sourceKind,
  });
  return true;
}

export function extractChannelSeries(
  dataset: DaqDataset,
  channelId: ResearchChannelId
): { t: number[]; values: number[]; unit: string } {
  const rows = dataset.samples.filter((s) => s.channelId === channelId && s.quality !== 'bad');
  return {
    t: rows.map((r) => r.simTimeS),
    values: rows.map((r) => r.value),
    unit: dataset.unitsByChannel[channelId] ?? getChannelUnit(channelId),
  };
}

export function shouldTriggerAcquisition(
  cfg: DaqConfig,
  simTimeS: number,
  signalVal: number,
  alreadyTriggered: boolean
): boolean {
  if (alreadyTriggered || cfg.triggerMode === 'immediate') return true;
  if (cfg.triggerMode === 'time-window') return simTimeS >= cfg.triggerStartS;
  return Number.isFinite(signalVal) && signalVal >= cfg.triggerThreshold;
}

export function exportDaqDatasetCSV(dataset: DaqDataset): string {
  const header = 'Seq,ExperimentID,SimTimeS,ChannelID,Value,Unit,Quality,SourceKind\n';
  const rows = dataset.samples.map(
    (s) =>
      `${s.seq},${s.experimentId},${s.simTimeS.toFixed(6)},${s.channelId},${s.value},${s.unit},${s.quality},${s.sourceKind}`
  );
  return header + rows.join('\n');
}

export function exportDaqDatasetJSON(dataset: DaqDataset): string {
  return JSON.stringify(
    {
      schema: 'rmc-daq-v1',
      sourceNotice:
        dataset.sourceKind === 'simulated'
          ? 'SYNTHETIC_SIMULATED_DATASET: Generated by educational simulation adapters — NOT physical hardware telemetry.'
          : 'IMPORTED_USER_DATASET: Imported externally via CSV/JSON.',
      dataset,
    },
    null,
    2
  );
}

const VALID_CHANNELS = new Set<string>(RESEARCH_CHANNELS.map((c) => c.id));

/** Strict CSV importer rejecting missing headers, non-finite values, decreasing channel timestamps, and incompatible units. */
export function importDaqDatasetCSV(
  rawCsv: string,
  name = 'Imported CSV Dataset',
  experimentId = 'imported'
): { ok: true; dataset: DaqDataset } | { ok: false; error: string } {
  const lines = rawCsv
    .split(/\r?\n/)
    .map((l) => l.trim())
    .filter((l) => l.length > 0);
  if (lines.length < 2) {
    return { ok: false, error: 'CSV must include header row and at least 1 data row.' };
  }
  const cols = lines[0].split(',').map((c) => c.trim().toLowerCase());
  const timeIdx = cols.indexOf('simtimes');
  const chIdx = cols.indexOf('channelid');
  const valIdx = cols.indexOf('value');
  const unitIdx = cols.indexOf('unit');

  if (timeIdx < 0 || chIdx < 0 || valIdx < 0 || unitIdx < 0) {
    return { ok: false, error: 'Missing required CSV columns: SimTimeS, ChannelID, Value, Unit.' };
  }

  const ds = createDaqDataset({
    id: `ds-imp-${Date.now()}`,
    name,
    experimentId,
    sourceKind: 'imported',
    sampleRateHz: 50,
    channels: [],
  });

  const lastTimeByCh: Record<string, number> = {};
  for (let i = 1; i < lines.length && ds.samples.length < MAX_DAQ_SAMPLES; i++) {
    const parts = lines[i].split(',').map((p) => p.trim());
    const t = Number(parts[timeIdx]);
    const ch = parts[chIdx] as ResearchChannelId;
    const val = Number(parts[valIdx]);
    const unit = parts[unitIdx];

    if (!Number.isFinite(t) || t < 0 || !Number.isFinite(val)) {
      return { ok: false, error: `Invalid numeric timestamp or value at CSV row ${i + 1}.` };
    }
    if (!VALID_CHANNELS.has(ch)) {
      return { ok: false, error: `Unsupported ChannelID "${ch}" at row ${i + 1}.` };
    }
    const expectedUnit = getChannelUnit(ch);
    if (unit !== expectedUnit) {
      return {
        ok: false,
        error: `Incompatible unit "${unit}" for channel "${ch}" at row ${i + 1} (expected "${expectedUnit}"; silent unit conversion is disallowed).`,
      };
    }
    if (lastTimeByCh[ch] !== undefined && t <= lastTimeByCh[ch]) {
      return {
        ok: false,
        error: `Non-increasing timestamp (${t} <= ${lastTimeByCh[ch]}) on channel "${ch}" at row ${i + 1}.`,
      };
    }
    lastTimeByCh[ch] = t;
    if (!ds.channels.includes(ch)) {
      ds.channels.push(ch);
      ds.unitsByChannel[ch] = expectedUnit;
    }
    appendDaqSample(ds, {
      experimentId,
      simTimeS: t,
      channelId: ch,
      value: val,
      unit,
      quality: 'good',
    });
  }
  return { ok: true, dataset: ds };
}

export function importDaqDatasetJSON(
  rawJson: string
): { ok: true; dataset: DaqDataset } | { ok: false; error: string } {
  try {
    const parsed = JSON.parse(rawJson) as { dataset?: DaqDataset } | DaqDataset;
    const dsObj = 'dataset' in parsed && parsed.dataset ? parsed.dataset : (parsed as DaqDataset);
    if (!dsObj || !Array.isArray(dsObj.samples)) {
      return { ok: false, error: 'JSON does not contain valid samples array.' };
    }
    const out = createDaqDataset({
      id: dsObj.id || `ds-json-${Date.now()}`,
      name: `${dsObj.name || 'Imported'} (Imported)`,
      experimentId: dsObj.experimentId || 'imported',
      sourceKind: 'imported',
      sampleRateHz: dsObj.sampleRateHz || 50,
      channels: [],
    });
    for (let i = 0; i < dsObj.samples.length && out.samples.length < MAX_DAQ_SAMPLES; i++) {
      const s = dsObj.samples[i];
      if (!s || !VALID_CHANNELS.has(s.channelId)) {
        return { ok: false, error: `Unsupported channelId at sample ${i}.` };
      }
      if (!Number.isFinite(s.simTimeS) || !Number.isFinite(s.value)) {
        return { ok: false, error: `Non-finite numeric timestamp/value at sample ${i}.` };
      }
      const expected = getChannelUnit(s.channelId);
      if (s.unit !== expected) {
        return { ok: false, error: `Incompatible unit "${s.unit}" on "${s.channelId}" (expected "${expected}").` };
      }
      if (!out.channels.includes(s.channelId)) {
        out.channels.push(s.channelId);
        out.unitsByChannel[s.channelId] = expected;
      }
      appendDaqSample(out, {
        experimentId: out.experimentId,
        simTimeS: s.simTimeS,
        channelId: s.channelId,
        value: s.value,
        unit: s.unit,
        quality: s.quality ?? 'good',
      });
    }
    return { ok: true, dataset: out };
  } catch (err) {
    return { ok: false, error: err instanceof Error ? err.message : 'Invalid JSON dataset.' };
  }
}
