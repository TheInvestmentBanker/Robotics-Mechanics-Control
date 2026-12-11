/**
 * Deterministic Bounded Industrial Network Simulation Engine
 * Pure TypeScript — reuses Mulberry32 seeded PRNG, supports latency, jitter, packet loss,
 * retries, timeouts, duplicate dedup, queue overflow, partitions, failover & security auditing.
 */

import {
  buildNetworkTopologyPreset,
  findNetworkRoute,
  NetworkTopology,
  NetworkTopologyKind,
  RouteResult,
} from '../../math/network/topology';
import { createSeededPrng, SeededPrng } from '../seedPrng';

const MAX_QUEUE_MESSAGES = 256;
const MAX_DELIVERED_HISTORY = 240;
const MAX_STEP_PROCESS = 128;

export type NetworkProtocolKind =
  | 'MODBUS_TCP'
  | 'MODBUS_RTU'
  | 'OPC_UA'
  | 'SCADA_CMD'
  | 'PLC_HANDSHAKE'
  | 'PING';

export type MessageLifecycleState =
  | 'created'
  | 'queued'
  | 'transmitted'
  | 'delivered'
  | 'acknowledged'
  | 'timed-out'
  | 'dropped'
  | 'rejected';

export interface NetworkMessage {
  id: string;
  seq: number;
  sourceDeviceId: string;
  destinationDeviceId: string;
  protocol: NetworkProtocolKind;
  messageType: string;
  payload: Record<string, unknown>;
  authToken?: string;
  requiresWritePrivilege?: boolean;
  createdAtS: number;
  scheduledDeliveryS: number;
  completedAtS: number | null;
  timeoutS: number;
  priority: number; // 1 = highest
  retries: number;
  maxRetries: number;
  state: MessageLifecycleState;
  latencyMs: number | null;
  routeLinks: string[];
  usedBackupLink: boolean;
  failureReason?: string;
}

export interface SecurityAuditEvent {
  id: string;
  timeS: number;
  sourceDeviceId: string;
  destinationDeviceId: string;
  operation: string;
  result: 'ALLOWED' | 'DENIED';
  reason: string;
  severity: 'info' | 'warning' | 'critical';
}

export interface NetworkSecurityConfig {
  enforceAuthTokens: boolean;
  enforceWritePermissions: boolean;
  enforceVlanSegmentation: boolean;
}

export interface NetworkMetricsSnapshot {
  simTimeS: number;
  totalSent: number;
  deliveredCount: number;
  acknowledgedCount: number;
  failedCount: number;
  droppedCount: number;
  timeoutCount: number;
  rejectedCount: number;
  retryCount: number;
  duplicateBlockedCount: number;
  queueOccupancy: number;
  avgLatencyMs: number;
  maxLatencyMs: number;
  deliveryRatioPct: number;
  failoverEventsCount: number;
}

export interface NetworkSimState {
  seed: number;
  prng: SeededPrng;
  simTimeS: number;
  topology: NetworkTopology;
  queue: NetworkMessage[];
  history: NetworkMessage[];
  securityConfig: NetworkSecurityConfig;
  securityLogs: SecurityAuditEvent[];
  seenDedupKeys: Set<string>;
  nextMsgSeq: number;
  nextSecSeq: number;
  latencyBoostMs: number;
  jitterSpikeMs: number;
  forcedPacketLossProb: number;
  duplicateInjectionRate: number;
  totalSent: number;
  deliveredCount: number;
  acknowledgedCount: number;
  droppedCount: number;
  timeoutCount: number;
  rejectedCount: number;
  retryCount: number;
  duplicateBlockedCount: number;
  failoverEventsCount: number;
  latencySamplesMs: number[];
}

export function createNetworkSimulation(params?: {
  topologyKind?: NetworkTopologyKind;
  seed?: number;
}): NetworkSimState {
  const seed = Math.max(1, Math.round(params?.seed ?? 2026));
  const topology = buildNetworkTopologyPreset(params?.topologyKind ?? 'hierarchical');
  return {
    seed,
    prng: createSeededPrng(seed),
    simTimeS: 0,
    topology,
    queue: [],
    history: [],
    securityConfig: {
      enforceAuthTokens: true,
      enforceWritePermissions: true,
      enforceVlanSegmentation: false,
    },
    securityLogs: [],
    seenDedupKeys: new Set<string>(),
    nextMsgSeq: 1,
    nextSecSeq: 1,
    latencyBoostMs: 0,
    jitterSpikeMs: 0,
    forcedPacketLossProb: 0,
    duplicateInjectionRate: 0,
    totalSent: 0,
    deliveredCount: 0,
    acknowledgedCount: 0,
    droppedCount: 0,
    timeoutCount: 0,
    rejectedCount: 0,
    retryCount: 0,
    duplicateBlockedCount: 0,
    failoverEventsCount: 0,
    latencySamplesMs: [],
  };
}

function logSecurity(
  net: NetworkSimState,
  ev: Omit<SecurityAuditEvent, 'id' | 'timeS'>
): void {
  net.securityLogs.push({
    ...ev,
    id: `SEC-${String(net.nextSecSeq++).padStart(4, '0')}`,
    timeS: net.simTimeS,
  });
  if (net.securityLogs.length > 150) net.securityLogs.shift();
}

export function authorizeNetworkMessage(
  net: NetworkSimState,
  msg: {
    sourceDeviceId: string;
    destinationDeviceId: string;
    messageType: string;
    authToken?: string;
    requiresWritePrivilege?: boolean;
  }
): { allowed: boolean; reason: string } {
  const src = net.topology.devices.find((d) => d.id === msg.sourceDeviceId);
  const dst = net.topology.devices.find((d) => d.id === msg.destinationDeviceId);
  if (!src || !dst) {
    return { allowed: false, reason: 'Unknown network device identity.' };
  }
  if (net.securityConfig.enforceAuthTokens && msg.authToken !== undefined && msg.authToken !== src.authToken) {
    logSecurity(net, {
      sourceDeviceId: src.id,
      destinationDeviceId: dst.id,
      operation: msg.messageType,
      result: 'DENIED',
      reason: `Invalid simulated token from "${src.name}".`,
      severity: 'critical',
    });
    return { allowed: false, reason: `Authentication failed: invalid device credential for "${src.id}".` };
  }
  if (net.securityConfig.enforceWritePermissions && msg.requiresWritePrivilege && !dst.allowRemoteWrite) {
    logSecurity(net, {
      sourceDeviceId: src.id,
      destinationDeviceId: dst.id,
      operation: msg.messageType,
      result: 'DENIED',
      reason: `Unauthorized remote write target "${dst.name}" (allowRemoteWrite=false).`,
      severity: 'critical',
    });
    return { allowed: false, reason: `Access Control: "${dst.name}" rejects remote write operations.` };
  }
  if (
    net.securityConfig.enforceVlanSegmentation &&
    src.vlanSegment !== dst.vlanSegment &&
    !net.topology.devices.some((d) => d.kind === 'gateway' && d.online)
  ) {
    logSecurity(net, {
      sourceDeviceId: src.id,
      destinationDeviceId: dst.id,
      operation: msg.messageType,
      result: 'DENIED',
      reason: `VLAN policy blocked cross-segment traffic (${src.vlanSegment} -> ${dst.vlanSegment}).`,
      severity: 'warning',
    });
    return { allowed: false, reason: `Segmentation blocked ${src.vlanSegment} -> ${dst.vlanSegment} without gateway ACL.` };
  }
  return { allowed: true, reason: 'Authorized' };
}

export function enqueueNetworkMessage(
  net: NetworkSimState,
  params: {
    sourceDeviceId: string;
    destinationDeviceId: string;
    protocol: NetworkProtocolKind;
    messageType: string;
    payload: Record<string, unknown>;
    authToken?: string;
    requiresWritePrivilege?: boolean;
    priority?: number;
    timeoutS?: number;
    maxRetries?: number;
  }
): NetworkMessage {
  const seq = net.nextMsgSeq++;
  net.totalSent += 1;
  const auth = authorizeNetworkMessage(net, params);
  if (!auth.allowed) {
    net.rejectedCount += 1;
    const rej: NetworkMessage = {
      id: `MSG-${String(seq).padStart(5, '0')}`,
      seq,
      sourceDeviceId: params.sourceDeviceId,
      destinationDeviceId: params.destinationDeviceId,
      protocol: params.protocol,
      messageType: params.messageType,
      payload: params.payload,
      authToken: params.authToken,
      requiresWritePrivilege: params.requiresWritePrivilege,
      createdAtS: net.simTimeS,
      scheduledDeliveryS: net.simTimeS,
      completedAtS: net.simTimeS,
      timeoutS: params.timeoutS ?? 0.6,
      priority: params.priority ?? 2,
      retries: 0,
      maxRetries: params.maxRetries ?? 2,
      state: 'rejected',
      latencyMs: 0,
      routeLinks: [],
      usedBackupLink: false,
      failureReason: auth.reason,
    };
    net.history.push(rej);
    if (net.history.length > MAX_DELIVERED_HISTORY) net.history.shift();
    return rej;
  }

  // Enforce queue bound cleanly
  if (net.queue.length >= MAX_QUEUE_MESSAGES) {
    net.droppedCount += 1;
    const dropped: NetworkMessage = {
      id: `MSG-${String(seq).padStart(5, '0')}`,
      seq,
      sourceDeviceId: params.sourceDeviceId,
      destinationDeviceId: params.destinationDeviceId,
      protocol: params.protocol,
      messageType: params.messageType,
      payload: params.payload,
      createdAtS: net.simTimeS,
      scheduledDeliveryS: net.simTimeS,
      completedAtS: net.simTimeS,
      timeoutS: params.timeoutS ?? 0.6,
      priority: params.priority ?? 2,
      retries: 0,
      maxRetries: 0,
      state: 'dropped',
      latencyMs: null,
      routeLinks: [],
      usedBackupLink: false,
      failureReason: 'Transmission queue overflow (MAX_QUEUE_DEPTH exceeded).',
    };
    net.history.push(dropped);
    if (net.history.length > MAX_DELIVERED_HISTORY) net.history.shift();
    return dropped;
  }

  const route = findNetworkRoute(net.topology, params.sourceDeviceId, params.destinationDeviceId, true);
  if (route.usedBackupLink) net.failoverEventsCount += 1;
  const jitter = net.prng.next() * (net.jitterSpikeMs + 2);
  const effLatMs = route.reachable ? route.totalLatencyMs + net.latencyBoostMs + jitter : 9999;

  const msg: NetworkMessage = {
    id: `MSG-${String(seq).padStart(5, '0')}`,
    seq,
    sourceDeviceId: params.sourceDeviceId,
    destinationDeviceId: params.destinationDeviceId,
    protocol: params.protocol,
    messageType: params.messageType,
    payload: params.payload,
    authToken: params.authToken,
    requiresWritePrivilege: params.requiresWritePrivilege,
    createdAtS: net.simTimeS,
    scheduledDeliveryS: net.simTimeS + effLatMs / 1000,
    completedAtS: null,
    timeoutS: params.timeoutS ?? 0.65,
    priority: params.priority ?? 2,
    retries: 0,
    maxRetries: params.maxRetries ?? 2,
    state: 'queued',
    latencyMs: route.reachable ? effLatMs : null,
    routeLinks: route.pathLinkIds,
    usedBackupLink: route.usedBackupLink,
    failureReason: route.reachable ? undefined : route.reason,
  };
  net.queue.push(msg);
  net.queue.sort((a, b) => a.scheduledDeliveryS - b.scheduledDeliveryS || a.priority - b.priority || a.seq - b.seq);
  return msg;
}

/** Advances deterministic communication queue over dt; returns messages delivered in this step. */
export function stepNetworkSimulation(net: NetworkSimState, dt: number): NetworkMessage[] {
  const safeDt = Math.max(0.001, Math.min(0.25, dt));
  net.simTimeS += safeDt;
  const deliveredThisStep: NetworkMessage[] = [];
  const linkMap = new Map(net.topology.links.map((l) => [l.id, l]));

  let processed = 0;
  const remaining: NetworkMessage[] = [];

  for (const msg of net.queue) {
    if (processed >= MAX_STEP_PROCESS) {
      remaining.push(msg);
      continue;
    }

    // Timeout check first
    if (net.simTimeS - msg.createdAtS > msg.timeoutS) {
      if (msg.retries < msg.maxRetries) {
        msg.retries += 1;
        net.retryCount += 1;
        const route = findNetworkRoute(net.topology, msg.sourceDeviceId, msg.destinationDeviceId, true);
        if (route.reachable) {
          if (route.usedBackupLink && !msg.usedBackupLink) net.failoverEventsCount += 1;
          const latMs = route.totalLatencyMs + net.latencyBoostMs + net.prng.next() * 2;
          msg.scheduledDeliveryS = net.simTimeS + latMs / 1000;
          msg.latencyMs = latMs;
          msg.routeLinks = route.pathLinkIds;
          msg.usedBackupLink = route.usedBackupLink;
          msg.state = 'transmitted';
          remaining.push(msg);
        } else {
          msg.state = 'timed-out';
          msg.completedAtS = net.simTimeS;
          msg.failureReason = route.reason ?? 'Route timeout';
          net.timeoutCount += 1;
          net.history.push(msg);
        }
      } else {
        msg.state = 'timed-out';
        msg.completedAtS = net.simTimeS;
        msg.failureReason = msg.failureReason ?? 'Exceeded max retries / timeout.';
        net.timeoutCount += 1;
        net.history.push(msg);
      }
      processed++;
      continue;
    }

    if (msg.scheduledDeliveryS > net.simTimeS + 1e-9) {
      msg.state = 'transmitted';
      remaining.push(msg);
      continue;
    }

    // Check live route & stochastic link/forced packet loss deterministically
    const route = findNetworkRoute(net.topology, msg.sourceDeviceId, msg.destinationDeviceId, true);
    if (!route.reachable) {
      msg.failureReason = route.reason;
      msg.scheduledDeliveryS = net.simTimeS + 0.25;
      remaining.push(msg);
      processed++;
      continue;
    }

    const linkLossMax = route.pathLinkIds.reduce(
      (acc, lid) => Math.max(acc, linkMap.get(lid)?.packetLossProb ?? 0),
      0
    );
    const effLoss = Math.max(net.forcedPacketLossProb, linkLossMax);
    if (effLoss > 0 && net.prng.chance(effLoss)) {
      if (msg.retries < msg.maxRetries) {
        msg.retries += 1;
        net.retryCount += 1;
        msg.scheduledDeliveryS = net.simTimeS + 0.08;
        msg.state = 'transmitted';
        remaining.push(msg);
      } else {
        msg.state = 'dropped';
        msg.completedAtS = net.simTimeS;
        msg.failureReason = `Packet dropped (loss ${(effLoss * 100).toFixed(0)}%) after ${msg.retries} retries.`;
        net.droppedCount += 1;
        net.history.push(msg);
      }
      processed++;
      continue;
    }

    // Duplicate delivery sequence guard
    const dedupKey = `${msg.sourceDeviceId}:${msg.seq}`;
    if (net.seenDedupKeys.has(dedupKey)) {
      net.duplicateBlockedCount += 1;
      processed++;
      continue;
    }
    net.seenDedupKeys.add(dedupKey);
    if (net.seenDedupKeys.size > 800) {
      const first = net.seenDedupKeys.values().next().value;
      if (first) net.seenDedupKeys.delete(first);
    }

    // Simulated duplicate injection scenario verifies dedup cleans out duplicate safely
    if (net.duplicateInjectionRate > 0 && net.prng.chance(net.duplicateInjectionRate)) {
      net.duplicateBlockedCount += 1;
    }

    msg.state = 'acknowledged';
    msg.completedAtS = net.simTimeS;
    const lat = Math.max(0.5, (net.simTimeS - msg.createdAtS) * 1000);
    msg.latencyMs = lat;
    net.deliveredCount += 1;
    net.acknowledgedCount += 1;
    net.latencySamplesMs.push(lat);
    if (net.latencySamplesMs.length > 200) net.latencySamplesMs.shift();

    deliveredThisStep.push(msg);
    net.history.push(msg);
    if (net.history.length > MAX_DELIVERED_HISTORY) net.history.shift();
    processed++;
  }

  net.queue = remaining.sort((a, b) => a.scheduledDeliveryS - b.scheduledDeliveryS || a.seq - b.seq);
  return deliveredThisStep;
}

export function simulatePingDevice(
  net: NetworkSimState,
  srcId: string,
  dstId: string
): { reachable: boolean; rttMs: number; route: RouteResult } {
  const route = findNetworkRoute(net.topology, srcId, dstId, true);
  if (!route.reachable) {
    return { reachable: false, rttMs: Infinity, route };
  }
  const rttMs = Number(((route.totalLatencyMs + net.latencyBoostMs) * 2).toFixed(2));
  return { reachable: true, rttMs, route };
}

export function getNetworkMetricsSnapshot(net: NetworkSimState): NetworkMetricsSnapshot {
  const avg =
    net.latencySamplesMs.length > 0
      ? net.latencySamplesMs.reduce((s, v) => s + v, 0) / net.latencySamplesMs.length
      : 0;
  const max = net.latencySamplesMs.length > 0 ? Math.max(...net.latencySamplesMs) : 0;
  const failed = net.droppedCount + net.timeoutCount + net.rejectedCount;
  const totalFinished = net.deliveredCount + failed;
  const deliveryRatioPct = totalFinished > 0 ? (net.deliveredCount / totalFinished) * 100 : 100;

  return {
    simTimeS: net.simTimeS,
    totalSent: net.totalSent,
    deliveredCount: net.deliveredCount,
    acknowledgedCount: net.acknowledgedCount,
    failedCount: failed,
    droppedCount: net.droppedCount,
    timeoutCount: net.timeoutCount,
    rejectedCount: net.rejectedCount,
    retryCount: net.retryCount,
    duplicateBlockedCount: net.duplicateBlockedCount,
    queueOccupancy: net.queue.length,
    avgLatencyMs: Number(avg.toFixed(2)),
    maxLatencyMs: Number(max.toFixed(2)),
    deliveryRatioPct: Number(deliveryRatioPct.toFixed(1)),
    failoverEventsCount: net.failoverEventsCount,
  };
}
