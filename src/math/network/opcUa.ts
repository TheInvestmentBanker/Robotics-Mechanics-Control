/**
 * Educational OPC UA-Inspired Information Model & Monitored Subscriptions
 * Pure TypeScript — zero React, Zustand, Three.js, or DOM imports.
 * Explicitly scoped as an educational address-space simulator — NOT a full IEC 62541 server.
 */

export type OpcUaNodeClass = 'Object' | 'Variable' | 'Method' | 'Property';
export type OpcUaDataType = 'Boolean' | 'Int32' | 'Double' | 'String';
export type OpcUaAccessLevel = 'RO' | 'RW';
export type OpcUaValue = boolean | number | string;

export interface OpcUaNode {
  nodeId: string; // e.g. ns=2;s=ProductionLine.Throughput
  parentId: string | null;
  browseName: string;
  displayName: string;
  nodeClass: OpcUaNodeClass;
  dataType?: OpcUaDataType;
  value?: OpcUaValue;
  accessLevel: OpcUaAccessLevel;
  timestampS: number;
  statusQuality: 'Good' | 'Uncertain' | 'Bad';
  referenceType: 'Organizes' | 'HasComponent' | 'HasProperty';
}

export interface OpcUaMonitoredItem {
  id: string;
  nodeId: string;
  samplingIntervalS: number;
  lastSampleTimeS: number;
  lastSampledValue: OpcUaValue | undefined;
}

export interface OpcUaSubscription {
  id: string;
  publishingIntervalS: number;
  lifetimeS: number;
  lastPublishTimeS: number;
  lastActivityTimeS: number;
  expired: boolean;
  items: OpcUaMonitoredItem[];
  notifications: Array<{ timeS: number; nodeId: string; value: OpcUaValue; quality: string }>;
}

export function createDefaultOpcUaAddressSpace(): OpcUaNode[] {
  const mkObj = (id: string, parentId: string | null, name: string, ref: OpcUaNode['referenceType'] = 'Organizes'): OpcUaNode => ({
    nodeId: id,
    parentId,
    browseName: name,
    displayName: name,
    nodeClass: 'Object',
    accessLevel: 'RO',
    timestampS: 0,
    statusQuality: 'Good',
    referenceType: ref,
  });

  const mkVar = (
    id: string,
    parentId: string,
    name: string,
    dataType: OpcUaDataType,
    value: OpcUaValue,
    accessLevel: OpcUaAccessLevel = 'RO',
    nodeClass: 'Variable' | 'Property' = 'Variable'
  ): OpcUaNode => ({
    nodeId: id,
    parentId,
    browseName: name,
    displayName: name,
    nodeClass,
    dataType,
    value,
    accessLevel,
    timestampS: 0,
    statusQuality: 'Good',
    referenceType: nodeClass === 'Property' ? 'HasProperty' : 'HasComponent',
  });

  return [
    mkObj('ns=0;s=Objects', null, 'Root Objects'),

    // 1. PLC Controller Object
    mkObj('ns=2;s=PLC_Controller', 'ns=0;s=Objects', 'PLC Controller Cluster'),
    mkVar('ns=2;s=PLC.Mode', 'ns=2;s=PLC_Controller', 'OperatingMode', 'String', 'RUN', 'RO'),
    mkVar('ns=2;s=PLC.ScanCount', 'ns=2;s=PLC_Controller', 'ScanCount', 'Int32', 0, 'RO'),
    mkVar('ns=2;s=PLC.CycleSetpointS', 'ns=2;s=PLC_Controller', 'CycleTimeSetpoint_s', 'Double', 1.0, 'RW'),

    // 2. Conveyor Object
    mkObj('ns=2;s=Conveyor_System', 'ns=0;s=Objects', 'Conveyor Network'),
    mkVar('ns=2;s=Conv.SpeedMps', 'ns=2;s=Conveyor_System', 'BeltSpeed_mps', 'Double', 0.55, 'RW'),
    mkVar('ns=2;s=Conv.Running', 'ns=2;s=Conveyor_System', 'BeltRunning', 'Boolean', false, 'RO'),
    mkVar('ns=2;s=Conv.JamAlarm', 'ns=2;s=Conveyor_System', 'JamActive', 'Boolean', false, 'RO'),

    // 3. Robot Workstation Object
    mkObj('ns=2;s=Robot_Workstations', 'ns=0;s=Objects', 'Robot Workstations'),
    mkVar('ns=2;s=Robot.SCARA.State', 'ns=2;s=Robot_Workstations', 'SCARA_SorterState', 'String', 'ready', 'RO'),
    mkVar('ns=2;s=Robot.PUMA.State', 'ns=2;s=Robot_Workstations', 'PUMA560_AssemblyState', 'String', 'ready', 'RO'),
    { nodeId: 'ns=2;s=Robot.HomeMethod', parentId: 'ns=2;s=Robot_Workstations', browseName: 'RequestHome()', displayName: 'RequestHome()', nodeClass: 'Method', accessLevel: 'RW', timestampS: 0, statusQuality: 'Good', referenceType: 'HasComponent' },

    // 4. Inspection Station Object
    mkObj('ns=2;s=Inspection_Station', 'ns=0;s=Objects', 'Vision Quality Station'),
    mkVar('ns=2;s=Inspect.AcceptedCount', 'ns=2;s=Inspection_Station', 'AcceptedUnits', 'Int32', 0, 'RO'),
    mkVar('ns=2;s=Inspect.RejectedCount', 'ns=2;s=Inspection_Station', 'RejectedUnits', 'Int32', 0, 'RO'),
    mkVar('ns=2;s=Inspect.DefectThreshold', 'ns=2;s=Inspection_Station', 'SyntheticDefectRate', 'Double', 0.14, 'RW', 'Property'),

    // 5. Production Line Summary
    mkObj('ns=2;s=Production_Line', 'ns=0;s=Objects', 'Smart Production Line'),
    mkVar('ns=2;s=Line.ThroughputPerMin', 'ns=2;s=Production_Line', 'Throughput_upm', 'Double', 0, 'RO'),
    mkVar('ns=2;s=Line.OEE_Pct', 'ns=2;s=Production_Line', 'OEE_Percent', 'Double', 0, 'RO'),

    // 6. Factory Energy Monitoring Object (Educational estimate)
    mkObj('ns=2;s=Energy_Monitor', 'ns=0;s=Objects', 'Factory Energy Monitor (Sim)'),
    mkVar('ns=2;s=Energy.PowerKW', 'ns=2;s=Energy_Monitor', 'EstimatedPower_kW', 'Double', 1.45, 'RO'),
    mkVar('ns=2;s=Energy.VoltageV', 'ns=2;s=Energy_Monitor', 'BusVoltage_V', 'Double', 400.0, 'RO', 'Property'),
  ];
}

export function browseOpcUaChildren(nodes: OpcUaNode[], parentId: string | null): OpcUaNode[] {
  return nodes.filter((n) => n.parentId === parentId);
}

export function readOpcUaNode(nodes: OpcUaNode[], nodeId: string): OpcUaNode | undefined {
  return nodes.find((n) => n.nodeId === nodeId);
}

export function writeOpcUaNodeValue(
  nodes: OpcUaNode[],
  nodeId: string,
  newValue: OpcUaValue,
  simTimeS: number
): { ok: boolean; error?: string } {
  const node = nodes.find((n) => n.nodeId === nodeId);
  if (!node) return { ok: false, error: `OPC UA Node "${nodeId}" not found.` };
  if (node.nodeClass !== 'Variable' && node.nodeClass !== 'Property') {
    return { ok: false, error: `Node "${node.browseName}" is ${node.nodeClass}, not writable variable.` };
  }
  if (node.accessLevel !== 'RW') {
    return { ok: false, error: `Bad_NotWritable: "${node.browseName}" accessLevel is RO.` };
  }
  node.value = newValue;
  node.timestampS = simTimeS;
  node.statusQuality = 'Good';
  return { ok: true };
}

export function createOpcUaSubscription(params: {
  id: string;
  publishingIntervalS?: number;
  lifetimeS?: number;
  nodeIds: string[];
  simTimeS: number;
}): OpcUaSubscription {
  return {
    id: params.id,
    publishingIntervalS: Math.max(0.05, params.publishingIntervalS ?? 0.5),
    lifetimeS: Math.max(0.5, params.lifetimeS ?? 12.0),
    lastPublishTimeS: params.simTimeS,
    lastActivityTimeS: params.simTimeS,
    expired: false,
    items: params.nodeIds.map((nid, idx) => ({
      id: `${params.id}-mi-${idx + 1}`,
      nodeId: nid,
      samplingIntervalS: 0.2,
      lastSampleTimeS: -1,
      lastSampledValue: undefined,
    })),
    notifications: [],
  };
}

export function stepOpcUaSubscription(
  sub: OpcUaSubscription,
  nodes: OpcUaNode[],
  simTimeS: number,
  renewKeepAlive = false
): OpcUaSubscription {
  if (renewKeepAlive) {
    sub.lastActivityTimeS = simTimeS;
    sub.expired = false;
  }
  if (simTimeS - sub.lastActivityTimeS > sub.lifetimeS) {
    sub.expired = true;
    return sub;
  }

  const changedPending: Array<{ timeS: number; nodeId: string; value: OpcUaValue; quality: string }> = [];
  for (const item of sub.items) {
    if (simTimeS - item.lastSampleTimeS + 1e-9 >= item.samplingIntervalS) {
      item.lastSampleTimeS = simTimeS;
      const node = readOpcUaNode(nodes, item.nodeId);
      if (node && node.value !== undefined && node.value !== item.lastSampledValue) {
        item.lastSampledValue = node.value;
        changedPending.push({
          timeS: simTimeS,
          nodeId: node.nodeId,
          value: node.value,
          quality: node.statusQuality,
        });
      }
    }
  }

  if (simTimeS - sub.lastPublishTimeS + 1e-9 >= sub.publishingIntervalS && changedPending.length > 0) {
    sub.lastPublishTimeS = simTimeS;
    sub.lastActivityTimeS = simTimeS;
    sub.notifications.push(...changedPending);
    if (sub.notifications.length > 80) {
      sub.notifications.splice(0, sub.notifications.length - 80);
    }
  }
  return sub;
}
