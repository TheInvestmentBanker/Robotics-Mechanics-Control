/**
 * Industrial Network Topology Designer, Shortest-Path Routing & Failover Validation
 * Pure TypeScript — zero React, Zustand, Three.js, or DOM imports.
 */

import {
  areSameSubnet,
  computeSubnetInfo,
  isValidGatewayForHost,
  isValidMacAddress,
} from './ipAddressing';

export type NetworkDeviceKind =
  | 'switch'
  | 'plc'
  | 'remote-io'
  | 'robot-controller'
  | 'hmi'
  | 'scada'
  | 'engineering-ws'
  | 'sensor'
  | 'gateway';

export type NetworkTopologyKind = 'star' | 'line' | 'ring' | 'bus' | 'hierarchical';
export type DuplexMode = 'full' | 'half';

export interface NetworkDeviceSpec {
  id: string;
  name: string;
  kind: NetworkDeviceKind;
  ip: string;
  subnetMask: string;
  gateway: string;
  mac: string; // Educational MAC string
  vlanSegment: string;
  modbusUnitId?: number;
  serialSlaveId?: number;
  online: boolean;
  x: number; // Canvas layout coordinate
  y: number;
  authToken: string; // Simulated educational fictional token
  allowRemoteWrite: boolean;
}

export interface NetworkLinkSpec {
  id: string;
  fromDeviceId: string;
  toDeviceId: string;
  bandwidthMbps: number; // Mbps (> 0)
  latencyMs: number; // Propagation latency (>= 0 ms)
  jitterMs: number; // Random bounded variation (+/- ms)
  queueCapacity: number; // Max frames buffered on link
  packetLossProb: number; // [0..1]
  available: boolean;
  duplex: DuplexMode;
  isBackupLink?: boolean;
}

export interface NetworkTopology {
  id: string;
  name: string;
  topologyKind: NetworkTopologyKind;
  devices: NetworkDeviceSpec[];
  links: NetworkLinkSpec[];
}

export interface TopologyValidationReport {
  valid: boolean;
  errors: string[];
  warnings: string[];
  partitions: string[][];
}

export interface RouteResult {
  reachable: boolean;
  pathDeviceIds: string[];
  pathLinkIds: string[];
  totalLatencyMs: number;
  usedBackupLink: boolean;
  reason?: string;
}

export function buildNetworkTopologyPreset(kind: NetworkTopologyKind = 'hierarchical'): NetworkTopology {
  const baseDevices: NetworkDeviceSpec[] = [
    { id: 'sw-core', name: 'Core L2 Switch', kind: 'switch', ip: '192.168.10.1', subnetMask: '255.255.255.0', gateway: '192.168.10.254', mac: '02:00:00:10:00:01', vlanSegment: 'OT-CELL', online: true, x: 340, y: 120, authToken: 'cell-net-demo', allowRemoteWrite: false },
    { id: 'scada-srv', name: 'SCADA Server', kind: 'scada', ip: '192.168.10.10', subnetMask: '255.255.255.0', gateway: '192.168.10.254', mac: '02:00:00:10:00:10', vlanSegment: 'OT-SUPERVISORY', online: true, x: 160, y: 40, authToken: 'scada-op-demo', allowRemoteWrite: true },
    { id: 'eng-ws', name: 'Engineering WS', kind: 'engineering-ws', ip: '192.168.10.11', subnetMask: '255.255.255.0', gateway: '192.168.10.254', mac: '02:00:00:10:00:11', vlanSegment: 'OT-SUPERVISORY', online: true, x: 520, y: 40, authToken: 'eng-token-demo', allowRemoteWrite: true },
    { id: 'hmi-op', name: 'Operator HMI', kind: 'hmi', ip: '192.168.10.12', subnetMask: '255.255.255.0', gateway: '192.168.10.254', mac: '02:00:00:10:00:12', vlanSegment: 'OT-CELL', online: true, x: 340, y: 35, authToken: 'hmi-op-demo', allowRemoteWrite: true },
    { id: 'plc-1', name: 'PLC-1 Conveyor/Infeed', kind: 'plc', ip: '192.168.10.21', subnetMask: '255.255.255.0', gateway: '192.168.10.254', mac: '02:00:00:10:00:21', vlanSegment: 'OT-CELL', modbusUnitId: 1, online: true, x: 110, y: 195, authToken: 'plc-ctrl-demo', allowRemoteWrite: true },
    { id: 'plc-2', name: 'PLC-2 Robot Sort/Asm', kind: 'plc', ip: '192.168.10.22', subnetMask: '255.255.255.0', gateway: '192.168.10.254', mac: '02:00:00:10:00:22', vlanSegment: 'OT-CELL', modbusUnitId: 2, online: true, x: 340, y: 215, authToken: 'plc-ctrl-demo', allowRemoteWrite: true },
    { id: 'plc-3', name: 'PLC-3 QC/Packaging', kind: 'plc', ip: '192.168.10.23', subnetMask: '255.255.255.0', gateway: '192.168.10.254', mac: '02:00:00:10:00:23', vlanSegment: 'OT-CELL', modbusUnitId: 3, online: true, x: 570, y: 195, authToken: 'plc-ctrl-demo', allowRemoteWrite: true },
    { id: 'rio-1', name: 'Remote I/O Rack', kind: 'remote-io', ip: '192.168.10.31', subnetMask: '255.255.255.0', gateway: '192.168.10.254', mac: '02:00:00:10:00:31', vlanSegment: 'OT-CELL', modbusUnitId: 4, serialSlaveId: 1, online: true, x: 110, y: 285, authToken: 'rio-demo', allowRemoteWrite: false },
    { id: 'rob-ctrl', name: 'Robot Controller', kind: 'robot-controller', ip: '192.168.10.41', subnetMask: '255.255.255.0', gateway: '192.168.10.254', mac: '02:00:00:10:00:41', vlanSegment: 'OT-CELL', online: true, x: 340, y: 295, authToken: 'rob-demo', allowRemoteWrite: true },
    { id: 'vis-sens', name: 'Vision Camera Sensor', kind: 'sensor', ip: '192.168.10.51', subnetMask: '255.255.255.0', gateway: '192.168.10.254', mac: '02:00:00:10:00:51', vlanSegment: 'OT-CELL', serialSlaveId: 2, online: true, x: 570, y: 285, authToken: 'sens-demo', allowRemoteWrite: false },
  ];

  const mkLink = (
    id: string,
    a: string,
    b: string,
    latencyMs = 4,
    isBackupLink = false
  ): NetworkLinkSpec => ({
    id,
    fromDeviceId: a,
    toDeviceId: b,
    bandwidthMbps: 100,
    latencyMs,
    jitterMs: 1,
    queueCapacity: 32,
    packetLossProb: 0,
    available: true,
    duplex: 'full',
    isBackupLink,
  });

  if (kind === 'star') {
    const links = baseDevices
      .filter((d) => d.id !== 'sw-core')
      .map((d, idx) => mkLink(`lnk-star-${idx + 1}`, 'sw-core', d.id, 4));
    return { id: 'net-star', name: 'Industrial Star Switch Cell', topologyKind: 'star', devices: baseDevices, links };
  }

  if (kind === 'line') {
    const order = ['scada-srv', 'hmi-op', 'eng-ws', 'plc-1', 'rio-1', 'plc-2', 'rob-ctrl', 'plc-3', 'vis-sens'];
    const devs = baseDevices.filter((d) => order.includes(d.id));
    const links = order.slice(0, -1).map((id, i) => mkLink(`lnk-line-${i + 1}`, id, order[i + 1], 6));
    return { id: 'net-line', name: 'Daisy-Chain Linear Topology', topologyKind: 'line', devices: devs, links };
  }

  if (kind === 'ring') {
    const ringOrder = ['sw-core', 'scada-srv', 'plc-1', 'plc-2', 'plc-3', 'eng-ws'];
    const devs = baseDevices.filter((d) => ringOrder.includes(d.id) || d.id === 'rio-1' || d.id === 'rob-ctrl' || d.id === 'vis-sens' || d.id === 'hmi-op');
    const links = [
      mkLink('lnk-ring-1', 'sw-core', 'scada-srv', 4),
      mkLink('lnk-ring-2', 'scada-srv', 'plc-1', 5),
      mkLink('lnk-ring-3', 'plc-1', 'plc-2', 5),
      mkLink('lnk-ring-4', 'plc-2', 'plc-3', 5),
      mkLink('lnk-ring-5', 'plc-3', 'eng-ws', 5),
      mkLink('lnk-ring-6', 'eng-ws', 'sw-core', 4, true), // Ring redundancy closing link
      mkLink('lnk-ring-hmi', 'sw-core', 'hmi-op', 3),
      mkLink('lnk-ring-rio', 'plc-1', 'rio-1', 3),
      mkLink('lnk-ring-rob', 'plc-2', 'rob-ctrl', 3),
      mkLink('lnk-ring-vis', 'plc-3', 'vis-sens', 3),
    ];
    return { id: 'net-ring', name: 'Redundant Industrial Ring Network', topologyKind: 'ring', devices: devs, links };
  }

  if (kind === 'bus') {
    const gw: NetworkDeviceSpec = {
      id: 'gw-bus',
      name: 'Fieldbus Trunk Tap',
      kind: 'gateway',
      ip: '192.168.10.2',
      subnetMask: '255.255.255.0',
      gateway: '192.168.10.254',
      mac: '02:00:00:10:00:02',
      vlanSegment: 'OT-CELL',
      online: true,
      x: 340,
      y: 120,
      authToken: 'gw-demo',
      allowRemoteWrite: false,
    };
    const devs = [gw, ...baseDevices.filter((d) => d.id !== 'sw-core')];
    const links = devs
      .filter((d) => d.id !== 'gw-bus')
      .map((d, i) => ({
        ...mkLink(`lnk-bus-${i + 1}`, 'gw-bus', d.id, 8),
        duplex: 'half' as const,
        bandwidthMbps: 12,
      }));
    return { id: 'net-bus', name: 'Half-Duplex Industrial Fieldbus Trunk', topologyKind: 'bus', devices: devs, links };
  }

  // Hierarchical Factory Control Network (Default for Signature Demo)
  return {
    id: 'net-hierarchical',
    name: 'Distributed Cell Ethernet + Ring Backup',
    topologyKind: 'hierarchical',
    devices: baseDevices,
    links: [
      mkLink('lnk-scada', 'sw-core', 'scada-srv', 4),
      mkLink('lnk-eng', 'sw-core', 'eng-ws', 4),
      mkLink('lnk-hmi', 'sw-core', 'hmi-op', 3),
      mkLink('lnk-plc1', 'sw-core', 'plc-1', 5),
      mkLink('lnk-plc2', 'sw-core', 'plc-2', 5),
      mkLink('lnk-plc3', 'sw-core', 'plc-3', 5),
      mkLink('lnk-p1-p2', 'plc-1', 'plc-2', 4), // Direct cell link between PLC-1 & PLC-2
      mkLink('lnk-p2-p3', 'plc-2', 'plc-3', 4),
      mkLink('lnk-rio', 'plc-1', 'rio-1', 3),
      mkLink('lnk-rob', 'plc-2', 'rob-ctrl', 3),
      mkLink('lnk-vis', 'plc-3', 'vis-sens', 3),
      mkLink('lnk-backup', 'plc-1', 'plc-3', 10, true), // Redundant path around PLC-2
    ],
  };
}

/** Dijkstra/minimum-latency pathfinder honoring link/device availability; prefers primary links cleanly over backups. */
export function findNetworkRoute(
  topology: NetworkTopology,
  srcId: string,
  dstId: string,
  allowBackupLinks = true
): RouteResult {
  const devMap = new Map(topology.devices.map((d) => [d.id, d]));
  const src = devMap.get(srcId);
  const dst = devMap.get(dstId);
  if (!src || !dst) {
    return { reachable: false, pathDeviceIds: [], pathLinkIds: [], totalLatencyMs: Infinity, usedBackupLink: false, reason: 'Unknown source or destination device.' };
  }
  if (!src.online) {
    return { reachable: false, pathDeviceIds: [], pathLinkIds: [], totalLatencyMs: Infinity, usedBackupLink: false, reason: `Source "${src.name}" is OFFLINE.` };
  }
  if (!dst.online) {
    return { reachable: false, pathDeviceIds: [], pathLinkIds: [], totalLatencyMs: Infinity, usedBackupLink: false, reason: `Destination "${dst.name}" is OFFLINE.` };
  }
  if (srcId === dstId) {
    return { reachable: true, pathDeviceIds: [srcId], pathLinkIds: [], totalLatencyMs: 0, usedBackupLink: false };
  }
  if (!areSameSubnet(src.ip, dst.ip, src.subnetMask) && !topology.devices.some((d) => d.kind === 'gateway' && d.online)) {
    return {
      reachable: false,
      pathDeviceIds: [],
      pathLinkIds: [],
      totalLatencyMs: Infinity,
      usedBackupLink: false,
      reason: `Subnet mismatch (${src.ip} vs ${dst.ip}) without active gateway.`,
    };
  }

  const adj = new Map<string, Array<{ nextId: string; link: NetworkLinkSpec }>>();
  for (const d of topology.devices) adj.set(d.id, []);
  for (const lnk of topology.links) {
    if (!lnk.available) continue;
    if (lnk.isBackupLink && !allowBackupLinks) continue;
    adj.get(lnk.fromDeviceId)?.push({ nextId: lnk.toDeviceId, link: lnk });
    adj.get(lnk.toDeviceId)?.push({ nextId: lnk.fromDeviceId, link: lnk });
  }

  const dist = new Map<string, number>([[srcId, 0]]);
  const prev = new Map<string, { id: string; link: NetworkLinkSpec }>();
  const unvisited = new Set(topology.devices.map((d) => d.id));

  while (unvisited.size > 0) {
    let bestId: string | null = null;
    let bestCost = Infinity;
    for (const id of unvisited) {
      const c = dist.get(id) ?? Infinity;
      if (c < bestCost) {
        bestCost = c;
        bestId = id;
      }
    }
    if (!bestId || bestCost === Infinity || bestId === dstId) break;
    unvisited.delete(bestId);

    for (const edge of adj.get(bestId) ?? []) {
      const nd = devMap.get(edge.nextId);
      if (!nd || !nd.online) continue;
      // Switches, gateways, PLCs, and dual-port nodes in Line/Ring topologies forward traffic
      if (
        edge.nextId !== dstId &&
        nd.kind !== 'switch' &&
        nd.kind !== 'gateway' &&
        nd.kind !== 'plc' &&
        topology.topologyKind !== 'ring' &&
        topology.topologyKind !== 'line'
      ) {
        continue;
      }
      const weight = edge.link.latencyMs + (edge.link.isBackupLink ? 500 : 0);
      const alt = bestCost + weight;
      if (alt < (dist.get(edge.nextId) ?? Infinity)) {
        dist.set(edge.nextId, alt);
        prev.set(edge.nextId, { id: bestId, link: edge.link });
      }
    }
  }

  if (!prev.has(dstId)) {
    return {
      reachable: false,
      pathDeviceIds: [],
      pathLinkIds: [],
      totalLatencyMs: Infinity,
      usedBackupLink: false,
      reason: `Network partition: no available route from "${src.name}" to "${dst.name}".`,
    };
  }

  const pathDeviceIds: string[] = [dstId];
  const pathLinkIds: string[] = [];
  let totalLatencyMs = 0;
  let usedBackupLink = false;
  let cur = dstId;
  while (cur !== srcId) {
    const step = prev.get(cur)!;
    pathDeviceIds.unshift(step.id);
    pathLinkIds.unshift(step.link.id);
    totalLatencyMs += step.link.latencyMs;
    if (step.link.isBackupLink) usedBackupLink = true;
    cur = step.id;
  }

  return { reachable: true, pathDeviceIds, pathLinkIds, totalLatencyMs, usedBackupLink };
}

export function validateNetworkTopology(topology: NetworkTopology): TopologyValidationReport {
  const errors: string[] = [];
  const warnings: string[] = [];
  const devMap = new Map(topology.devices.map((d) => [d.id, d]));

  const seenIps = new Map<string, string>();
  const seenUnits = new Map<number, string>();

  for (const d of topology.devices) {
    const sub = computeSubnetInfo(d.ip, d.subnetMask);
    if (!sub.valid) {
      errors.push(`Device "${d.name}": ${sub.error}`);
    } else {
      const dup = seenIps.get(sub.ip);
      if (dup) errors.push(`Duplicate IPv4 address ${sub.ip} assigned to "${dup}" and "${d.name}".`);
      else seenIps.set(sub.ip, d.name);
    }
    if (!isValidMacAddress(d.mac)) {
      warnings.push(`Device "${d.name}" has non-standard MAC format "${d.mac}".`);
    }
    if (!isValidGatewayForHost(d.ip, d.subnetMask, d.gateway)) {
      warnings.push(`Device "${d.name}" gateway ${d.gateway} lies outside host subnet.`);
    }
    if (d.modbusUnitId !== undefined) {
      const prevU = seenUnits.get(d.modbusUnitId);
      if (prevU) warnings.push(`Duplicate Modbus Unit ID ${d.modbusUnitId} on "${prevU}" and "${d.name}".`);
      else seenUnits.set(d.modbusUnitId, d.name);
    }
  }

  for (const lnk of topology.links) {
    if (!devMap.has(lnk.fromDeviceId) || !devMap.has(lnk.toDeviceId)) {
      errors.push(`Link "${lnk.id}" connects to nonexistent device.`);
    }
    if (lnk.fromDeviceId === lnk.toDeviceId) {
      errors.push(`Link "${lnk.id}" is a self-loop.`);
    }
    if (lnk.packetLossProb < 0 || lnk.packetLossProb > 1 || lnk.latencyMs < 0) {
      errors.push(`Link "${lnk.id}" has invalid latency/loss parameter.`);
    }
  }

  // Compute connected components (active links between online devices) -> detect partitions!
  const adj = new Map<string, string[]>();
  for (const d of topology.devices) adj.set(d.id, []);
  for (const lnk of topology.links) {
    if (!lnk.available) continue;
    const da = devMap.get(lnk.fromDeviceId);
    const db = devMap.get(lnk.toDeviceId);
    if (da?.online && db?.online) {
      adj.get(da.id)?.push(db.id);
      adj.get(db.id)?.push(da.id);
    }
  }

  const visited = new Set<string>();
  const partitions: string[][] = [];
  for (const d of topology.devices) {
    if (visited.has(d.id)) continue;
    const comp: string[] = [];
    const stack = [d.id];
    while (stack.length > 0) {
      const cur = stack.pop()!;
      if (visited.has(cur)) continue;
      visited.add(cur);
      comp.push(cur);
      for (const nxt of adj.get(cur) ?? []) stack.push(nxt);
    }
    partitions.push(comp);
  }

  if (partitions.length > 1) {
    warnings.push(`Network partitioned into ${partitions.length} disconnected island(s).`);
  }

  return {
    valid: errors.length === 0,
    errors,
    warnings,
    partitions,
  };
}

export function serializeNetworkTopology(top: NetworkTopology): string {
  return JSON.stringify(top, null, 2);
}

export function parseNetworkTopology(raw: string): { ok: true; topology: NetworkTopology } | { ok: false; error: string } {
  try {
    const p = JSON.parse(raw) as Partial<NetworkTopology>;
    if (!p || !Array.isArray(p.devices) || !Array.isArray(p.links)) {
      return { ok: false, error: 'Invalid topology JSON: devices and links arrays required.' };
    }
    return {
      ok: true,
      topology: {
        id: typeof p.id === 'string' ? p.id : 'imported-net',
        name: typeof p.name === 'string' ? p.name : 'Imported Network',
        topologyKind: p.topologyKind ?? 'hierarchical',
        devices: p.devices,
        links: p.links,
      },
    };
  } catch (err) {
    return { ok: false, error: err instanceof Error ? err.message : 'Malformed JSON.' };
  }
}
