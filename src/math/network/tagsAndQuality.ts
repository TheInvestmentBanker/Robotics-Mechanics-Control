/**
 * SCADA Tag Registry, Data Quality State Model & Process Graphic Symbols
 * Pure TypeScript — zero React, Zustand, Three.js, or DOM imports.
 */

export type ScadaTagDataType = 'boolean' | 'integer' | 'float' | 'string';
export type ScadaDataQuality = 'Good' | 'Uncertain' | 'Bad' | 'Stale';

export interface ScadaTag {
  id: string;
  tagName: string;
  dataType: ScadaTagDataType;
  sourceDeviceId: string;
  sourceAddress: string; // Modbus reg, PLC addr, or OPC UA NodeId
  unit: string;
  value: boolean | number | string;
  quality: ScadaDataQuality;
  lastUpdatedSimTimeS: number;
  staleThresholdS: number;
}

export type ProcessSymbolKind =
  | 'conveyor'
  | 'motor'
  | 'valve'
  | 'tank'
  | 'robot'
  | 'sensor'
  | 'pump'
  | 'workstation'
  | 'status-lamp';

export interface ProcessGraphicSymbol {
  id: string;
  kind: ProcessSymbolKind;
  label: string;
  tagId: string;
  x: number;
  y: number;
  highThreshold?: number;
  alarmOnTrue?: boolean;
  visible: boolean;
}

/** Derives truthful SCADA tag quality from device availability, partition state, and age. */
export function evaluateTagQuality(params: {
  sourceOnline: boolean;
  networkReachable: boolean;
  lastUpdatedSimTimeS: number;
  currentSimTimeS: number;
  staleThresholdS: number;
  degradedJitter?: boolean;
}): ScadaDataQuality {
  if (!params.sourceOnline || !params.networkReachable) {
    return 'Bad';
  }
  const age = Math.max(0, params.currentSimTimeS - params.lastUpdatedSimTimeS);
  if (age > params.staleThresholdS) {
    return 'Stale';
  }
  if (params.degradedJitter) {
    return 'Uncertain';
  }
  return 'Good';
}

export function buildDefaultScadaTags(): ScadaTag[] {
  return [
    { id: 'tag-belt-run', tagName: 'Line.Conveyor_Running', dataType: 'boolean', sourceDeviceId: 'plc-1', sourceAddress: 'FC01:00001', unit: 'bool', value: false, quality: 'Good', lastUpdatedSimTimeS: 0, staleThresholdS: 1.5 },
    { id: 'tag-belt-speed', tagName: 'Line.Conveyor_Speed', dataType: 'float', sourceDeviceId: 'plc-1', sourceAddress: 'FC03:40001', unit: 'm/s', value: 0.55, quality: 'Good', lastUpdatedSimTimeS: 0, staleThresholdS: 1.5 },
    { id: 'tag-jam-fault', tagName: 'Line.Jam_Alarm', dataType: 'boolean', sourceDeviceId: 'rio-1', sourceAddress: 'FC02:10002', unit: 'bool', value: false, quality: 'Good', lastUpdatedSimTimeS: 0, staleThresholdS: 1.5 },
    { id: 'tag-entry-sens', tagName: 'Infeed.Entry_Sensor', dataType: 'boolean', sourceDeviceId: 'rio-1', sourceAddress: 'FC02:10003', unit: 'bool', value: false, quality: 'Good', lastUpdatedSimTimeS: 0, staleThresholdS: 1.5 },
    { id: 'tag-plc1-p2-hs', tagName: 'Dist.PLC1_to_PLC2_Ready', dataType: 'boolean', sourceDeviceId: 'plc-1', sourceAddress: 'FC03:40002', unit: 'bool', value: false, quality: 'Good', lastUpdatedSimTimeS: 0, staleThresholdS: 1.5 },
    { id: 'tag-scara-state', tagName: 'Cell.SCARA_State', dataType: 'string', sourceDeviceId: 'plc-2', sourceAddress: 'ns=2;s=Robot.SCARA.State', unit: 'state', value: 'ready', quality: 'Good', lastUpdatedSimTimeS: 0, staleThresholdS: 1.5 },
    { id: 'tag-puma-state', tagName: 'Cell.PUMA560_State', dataType: 'string', sourceDeviceId: 'rob-ctrl', sourceAddress: 'ns=2;s=Robot.PUMA.State', unit: 'state', value: 'ready', quality: 'Good', lastUpdatedSimTimeS: 0, staleThresholdS: 1.5 },
    { id: 'tag-ws-util', tagName: 'Cell.Workstation_Util', dataType: 'float', sourceDeviceId: 'plc-2', sourceAddress: 'FC03:40004', unit: '%', value: 0, quality: 'Good', lastUpdatedSimTimeS: 0, staleThresholdS: 1.5 },
    { id: 'tag-accepted', tagName: 'QC.Accepted_Units', dataType: 'integer', sourceDeviceId: 'plc-3', sourceAddress: 'FC03:40005', unit: 'units', value: 0, quality: 'Good', lastUpdatedSimTimeS: 0, staleThresholdS: 1.5 },
    { id: 'tag-rejected', tagName: 'QC.Rejected_Units', dataType: 'integer', sourceDeviceId: 'plc-3', sourceAddress: 'FC03:40006', unit: 'units', value: 0, quality: 'Good', lastUpdatedSimTimeS: 0, staleThresholdS: 1.5 },
    { id: 'tag-throughput', tagName: 'Line.Throughput', dataType: 'float', sourceDeviceId: 'plc-3', sourceAddress: 'ns=2;s=Line.ThroughputPerMin', unit: 'u/min', value: 0, quality: 'Good', lastUpdatedSimTimeS: 0, staleThresholdS: 1.5 },
    { id: 'tag-oee', tagName: 'Line.OEE', dataType: 'float', sourceDeviceId: 'plc-3', sourceAddress: 'ns=2;s=Line.OEE_Pct', unit: '%', value: 0, quality: 'Good', lastUpdatedSimTimeS: 0, staleThresholdS: 1.5 },
    { id: 'tag-motor-temp', tagName: 'Motor.Winding_Temp', dataType: 'float', sourceDeviceId: 'vis-sens', sourceAddress: 'FC04:30002', unit: '°C', value: 34.0, quality: 'Good', lastUpdatedSimTimeS: 0, staleThresholdS: 1.5 },
    { id: 'tag-net-lat', tagName: 'Net.Avg_Latency', dataType: 'float', sourceDeviceId: 'sw-core', sourceAddress: 'DIAG:LAT_MS', unit: 'ms', value: 0, quality: 'Good', lastUpdatedSimTimeS: 0, staleThresholdS: 2.0 },
    { id: 'tag-comm-qual', tagName: 'Net.Comm_Quality', dataType: 'float', sourceDeviceId: 'sw-core', sourceAddress: 'DIAG:DELIV_PCT', unit: '%', value: 100, quality: 'Good', lastUpdatedSimTimeS: 0, staleThresholdS: 2.0 },
  ];
}

export function buildDefaultProcessSymbols(): ProcessGraphicSymbol[] {
  return [
    { id: 'sym-tank', kind: 'tank', label: 'Raw Hopper Level', tagId: 'tag-accepted', x: 55, y: 120, visible: true },
    { id: 'sym-pump', kind: 'pump', label: 'Infeed Drive', tagId: 'tag-belt-speed', x: 145, y: 120, visible: true },
    { id: 'sym-sens1', kind: 'sensor', label: 'Entry PE', tagId: 'tag-entry-sens', x: 225, y: 70, alarmOnTrue: false, visible: true },
    { id: 'sym-conv', kind: 'conveyor', label: 'Main Transfer Belt', tagId: 'tag-belt-run', x: 295, y: 120, visible: true },
    { id: 'sym-motor', kind: 'motor', label: 'Drive Temp', tagId: 'tag-motor-temp', x: 295, y: 205, highThreshold: 55, visible: true },
    { id: 'sym-rob1', kind: 'robot', label: 'SCARA Sorter', tagId: 'tag-scara-state', x: 420, y: 100, visible: true },
    { id: 'sym-ws1', kind: 'workstation', label: 'PUMA Assembly', tagId: 'tag-puma-state', x: 535, y: 100, visible: true },
    { id: 'sym-valve', kind: 'valve', label: 'Reject Diverter', tagId: 'tag-rejected', x: 535, y: 205, visible: true },
    { id: 'sym-lamp', kind: 'status-lamp', label: 'Jam Alarm', tagId: 'tag-jam-fault', x: 645, y: 120, alarmOnTrue: true, visible: true },
  ];
}
