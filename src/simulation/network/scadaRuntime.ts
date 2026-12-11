/**
 * Integrated Distributed Automation, SCADA, Modbus, OPC UA & Historian Orchestrator
 * Strictly enforces network-mediated communication between Distributed PLCs (PLC-1/2/3),
 * Remote I/O, Vision/Robots, SCADA, and Historian on a SINGLE deterministic simulation clock.
 */

import {
  createModbusRegisterBank,
  executeModbusTcpRequest,
  ModbusRegisterBank,
  ModbusTcpRequest,
  ModbusTcpResponse,
} from '../../math/network/modbusTcp';
import {
  createDefaultOpcUaAddressSpace,
  createOpcUaSubscription,
  OpcUaNode,
  OpcUaSubscription,
  stepOpcUaSubscription,
} from '../../math/network/opcUa';
import {
  buildDefaultProcessSymbols,
  buildDefaultScadaTags,
  evaluateTagQuality,
  ProcessGraphicSymbol,
  ScadaTag,
} from '../../math/network/tagsAndQuality';
import { findNetworkRoute, NetworkTopologyKind } from '../../math/network/topology';
import { FactorySimulationState, injectFactoryFault, recoverAllFactoryFaults, stepFactorySimulation } from '../factorySimulation';
import { createVirtualPlc, executePlcScanCycle, VirtualPlcController } from '../plc/plcRuntime';
import { syncFactoryInputsToPlc } from '../plc/factoryAdapter';
import { createHistorianRuntime, HistorianRuntimeState, stepHistorianSampling } from './historian';
import {
  createNetworkSimulation,
  enqueueNetworkMessage,
  NetworkMessage,
  NetworkSimState,
  stepNetworkSimulation,
} from './networkEngine';

export interface DistributedPlcHandshakeState {
  plc1MaterialReadyReq: boolean;
  plc2SortAck: boolean;
  plc2Busy: boolean;
  plc2CompleteFlag: boolean;
  plc3QcDataValid: boolean;
  plc3ConsumedAck: boolean;
  plc1ToPlc2CommHealthy: boolean;
  plc2ToPlc3CommHealthy: boolean;
  commTimeoutHoldActive: boolean;
  lastHandshakeTimeS: number;
}

export interface ModbusTransactionLog {
  transactionId: number;
  timeS: number;
  sourceId: string;
  unitId: number;
  functionCode: number;
  registerRange: string;
  deliveryState: string;
  latencyMs: number | null;
  response: ModbusTcpResponse | null;
}

export interface DistributedScadaSystemState {
  net: NetworkSimState;
  plc1: VirtualPlcController; // Conveyor & Infeed
  plc2: VirtualPlcController; // Robot Sorting & Assembly
  plc3: VirtualPlcController; // Quality Inspection & Packaging
  modbusBanks: Record<number, ModbusRegisterBank>; // Unit 1, 2, 3, 4
  modbusLogs: ModbusTransactionLog[];
  nextModbusTxId: number;
  opcUaNodes: OpcUaNode[];
  opcUaSubscription: OpcUaSubscription;
  scadaTags: ScadaTag[];
  processSymbols: ProcessGraphicSymbol[];
  historian: HistorianRuntimeState;
  handshake: DistributedPlcHandshakeState;
  supervisoryRunning: boolean;
  lastCommTimeoutRecoveryTimeS: number | null;
}

export function createDistributedScadaSystem(params?: {
  topologyKind?: NetworkTopologyKind;
  seed?: number;
}): DistributedScadaSystemState {
  const net = createNetworkSimulation(params);
  const plc1 = createVirtualPlc({ id: 'plc-1', name: 'PLC-1: Conveyor & Material Infeed' });
  const plc2 = createVirtualPlc({ id: 'plc-2', name: 'PLC-2: Robot Sorting & Assembly' });
  const plc3 = createVirtualPlc({ id: 'plc-3', name: 'PLC-3: QC Inspection & Packaging' });

  const modbusBanks: Record<number, ModbusRegisterBank> = {
    1: createModbusRegisterBank('plc-1', 1, 32),
    2: createModbusRegisterBank('plc-2', 2, 32),
    3: createModbusRegisterBank('plc-3', 3, 32),
    4: createModbusRegisterBank('rio-1', 4, 32),
  };

  const opcUaNodes = createDefaultOpcUaAddressSpace();
  const opcUaSubscription = createOpcUaSubscription({
    id: 'sub-scada-main',
    publishingIntervalS: 0.4,
    lifetimeS: 8.0,
    nodeIds: ['ns=2;s=Conv.SpeedMps', 'ns=2;s=Line.ThroughputPerMin', 'ns=2;s=Line.OEE_Pct', 'ns=2;s=Inspect.AcceptedCount'],
    simTimeS: 0,
  });

  return {
    net,
    plc1,
    plc2,
    plc3,
    modbusBanks,
    modbusLogs: [],
    nextModbusTxId: 1,
    opcUaNodes,
    opcUaSubscription,
    scadaTags: buildDefaultScadaTags(),
    processSymbols: buildDefaultProcessSymbols(),
    historian: createHistorianRuntime(),
    handshake: {
      plc1MaterialReadyReq: false,
      plc2SortAck: false,
      plc2Busy: false,
      plc2CompleteFlag: false,
      plc3QcDataValid: false,
      plc3ConsumedAck: false,
      plc1ToPlc2CommHealthy: true,
      plc2ToPlc3CommHealthy: true,
      commTimeoutHoldActive: false,
      lastHandshakeTimeS: 0,
    },
    supervisoryRunning: false,
    lastCommTimeoutRecoveryTimeS: null,
  };
}

/** Sends an authenticated supervisory command from SCADA strictly through the simulated network. */
export function sendScadaSupervisoryCommand(
  sys: DistributedScadaSystemState,
  command: 'START_PRODUCTION' | 'STOP_PRODUCTION' | 'ACK_ALARMS' | 'RESUME_RECOVERY'
): NetworkMessage {
  const srcDev = sys.net.topology.devices.find((d) => d.id === 'scada-srv');
  return enqueueNetworkMessage(sys.net, {
    sourceDeviceId: 'scada-srv',
    destinationDeviceId: 'plc-1',
    protocol: 'SCADA_CMD',
    messageType: command,
    payload: { command },
    authToken: srcDev?.authToken,
    requiresWritePrivilege: true,
    priority: 1,
    timeoutS: 0.8,
  });
}

/** Executes a client-server Modbus TCP packet through the simulated network queue & register bank. */
export function sendNetworkModbusTcp(
  sys: DistributedScadaSystemState,
  params: {
    sourceDeviceId: string;
    destinationDeviceId: string;
    request: Omit<ModbusTcpRequest, 'transactionId' | 'protocolId' | 'length'>;
    authToken?: string;
  }
): { netMsg: NetworkMessage; response: ModbusTcpResponse | null } {
  const txId = sys.nextModbusTxId++;
  const fullReq: ModbusTcpRequest = {
    transactionId: txId,
    protocolId: 0,
    length: 6,
    ...params.request,
  };
  const isWrite = [5, 6, 15, 16].includes(fullReq.functionCode);
  const srcDev = sys.net.topology.devices.find((d) => d.id === params.sourceDeviceId);
  const netMsg = enqueueNetworkMessage(sys.net, {
    sourceDeviceId: params.sourceDeviceId,
    destinationDeviceId: params.destinationDeviceId,
    protocol: 'MODBUS_TCP',
    messageType: `FC${String(fullReq.functionCode).padStart(2, '0')}`,
    payload: { modbusReq: fullReq },
    authToken: params.authToken ?? srcDev?.authToken,
    requiresWritePrivilege: isWrite,
    priority: 2,
    timeoutS: 0.7,
  });

  if (netMsg.state === 'rejected' || netMsg.state === 'dropped') {
    const resp = executeModbusTcpRequest({ ...fullReq, authorizedWrite: false }, sys.modbusBanks[fullReq.unitId]);
    sys.modbusLogs.push({
      transactionId: txId,
      timeS: sys.net.simTimeS,
      sourceId: params.sourceDeviceId,
      unitId: fullReq.unitId,
      functionCode: fullReq.functionCode,
      registerRange: `${fullReq.startAddress}..${fullReq.startAddress + (fullReq.quantity ?? 1) - 1}`,
      deliveryState: netMsg.state,
      latencyMs: netMsg.latencyMs,
      response: resp,
    });
    if (sys.modbusLogs.length > 80) sys.modbusLogs.shift();
    return { netMsg, response: resp };
  }
  return { netMsg, response: null };
}

/** Runs one synchronized deterministic clock tick uniting Factory, Distributed PLCs 1/2/3, Network, OPC UA, SCADA & Historian. */
export function stepDistributedFactoryAndNetwork(
  factory: FactorySimulationState,
  sys: DistributedScadaSystemState,
  dt = 0.1
): void {
  // 1. Feed live factory telemetry into PLC-1 (Infeed), PLC-2 (Robots), PLC-3 (QC/Pkg) & Modbus Banks
  syncFactoryInputsToPlc(factory, sys.plc1);
  syncFactoryInputsToPlc(factory, sys.plc2);
  syncFactoryInputsToPlc(factory, sys.plc3);

  executePlcScanCycle(sys.plc1, dt, factory.simTimeS);
  executePlcScanCycle(sys.plc2, dt, factory.simTimeS);
  executePlcScanCycle(sys.plc3, dt, factory.simTimeS);

  const bank1 = sys.modbusBanks[1];
  const bank2 = sys.modbusBanks[2];
  const bank3 = sys.modbusBanks[3];
  const rioBank = sys.modbusBanks[4];
  const c0 = factory.conveyors[0];
  const scara = factory.workstations.find((w) => w.id === 'ws-sort');
  const puma = factory.workstations.find((w) => w.id === 'ws-asm');

  if (bank1) {
    bank1.coils[0] = sys.supervisoryRunning && !sys.handshake.commTimeoutHoldActive;
    bank1.holdingRegisters[0] = Math.round((c0?.speedMps ?? 0.55) * 100);
    bank1.holdingRegisters[1] = factory.materials.some((m) => m.status === 'moving') ? 1 : 0;
  }
  if (rioBank) {
    rioBank.discreteInputs[1] = factory.conveyors.some((c) => c.state === 'jammed');
    rioBank.discreteInputs[2] = Boolean(sys.plc1.inputSnapshot['%IX0.3']);
  }
  if (bank2) {
    bank2.holdingRegisters[2] = scara?.state === 'executing' || puma?.state === 'executing' ? 1 : 0;
    bank2.holdingRegisters[3] = Math.round(factory.kpis.avgWorkstationUtilPct);
  }
  if (bank3) {
    bank3.holdingRegisters[4] = factory.acceptedUnits;
    bank3.holdingRegisters[5] = factory.rejectedUnits;
  }

  // 2. Network-mediated Distributed PLC Handshake Packets (PLC-1 -> PLC-2 -> PLC-3 -> SCADA)
  if (sys.supervisoryRunning) {
    sys.handshake.plc1MaterialReadyReq = Boolean(bank1?.holdingRegisters[1]) || factory.materials.length > 0;
    enqueueNetworkMessage(sys.net, {
      sourceDeviceId: 'plc-1',
      destinationDeviceId: 'plc-2',
      protocol: 'PLC_HANDSHAKE',
      messageType: 'MATERIAL_READY',
      payload: { ready: sys.handshake.plc1MaterialReadyReq, beltSpeed: bank1?.holdingRegisters[0] ?? 55 },
      authToken: sys.net.topology.devices.find((d) => d.id === 'plc-1')?.authToken,
      timeoutS: 0.45,
      maxRetries: 1,
    });

    enqueueNetworkMessage(sys.net, {
      sourceDeviceId: 'plc-2',
      destinationDeviceId: 'plc-3',
      protocol: 'PLC_HANDSHAKE',
      messageType: 'SORT_ASM_STATUS',
      payload: { busy: Boolean(bank2?.holdingRegisters[2]), util: bank2?.holdingRegisters[3] ?? 0 },
      authToken: sys.net.topology.devices.find((d) => d.id === 'plc-2')?.authToken,
      timeoutS: 0.45,
      maxRetries: 1,
    });
  }

  // Periodic SCADA polling packets to distributed stations
  enqueueNetworkMessage(sys.net, {
    sourceDeviceId: 'scada-srv',
    destinationDeviceId: 'plc-3',
    protocol: 'OPC_UA',
    messageType: 'POLL_KPI_NODES',
    payload: { accepted: factory.acceptedUnits, oee: factory.kpis.oee.oeePct },
    authToken: sys.net.topology.devices.find((d) => d.id === 'scada-srv')?.authToken,
    timeoutS: 0.5,
    maxRetries: 1,
  });

  // 3. Step Network Simulation Queue deterministically
  const delivered = stepNetworkSimulation(sys.net, dt);
  for (const msg of delivered) {
    if (msg.protocol === 'SCADA_CMD') {
      const cmd = String(msg.payload.command);
      if (cmd === 'START_PRODUCTION') {
        sys.supervisoryRunning = true;
        sys.handshake.commTimeoutHoldActive = false;
      } else if (cmd === 'STOP_PRODUCTION') {
        sys.supervisoryRunning = false;
      } else if (cmd === 'ACK_ALARMS') {
        sys.plc1.alarms.acknowledgeAll(factory.simTimeS);
      } else if (cmd === 'RESUME_RECOVERY') {
        sys.handshake.commTimeoutHoldActive = false;
        recoverAllFactoryFaults(factory);
        sys.supervisoryRunning = true;
      }
    } else if (msg.protocol === 'MODBUS_TCP' && msg.payload.modbusReq) {
      const req = msg.payload.modbusReq as ModbusTcpRequest;
      const resp = executeModbusTcpRequest(req, sys.modbusBanks[req.unitId]);
      sys.modbusLogs.push({
        transactionId: req.transactionId,
        timeS: sys.net.simTimeS,
        sourceId: msg.sourceDeviceId,
        unitId: req.unitId,
        functionCode: req.functionCode,
        registerRange: `${req.startAddress}..${req.startAddress + (req.quantity ?? 1) - 1}`,
        deliveryState: 'delivered',
        latencyMs: msg.latencyMs,
        response: resp,
      });
      if (sys.modbusLogs.length > 80) sys.modbusLogs.shift();
    } else if (msg.protocol === 'PLC_HANDSHAKE') {
      sys.handshake.lastHandshakeTimeS = sys.net.simTimeS;
      if (msg.sourceDeviceId === 'plc-1' && msg.destinationDeviceId === 'plc-2') {
        sys.handshake.plc2SortAck = true;
        sys.handshake.plc1ToPlc2CommHealthy = true;
      }
      if (msg.sourceDeviceId === 'plc-2' && msg.destinationDeviceId === 'plc-3') {
        sys.handshake.plc3ConsumedAck = true;
        sys.handshake.plc2ToPlc3CommHealthy = true;
      }
    }
  }

  // 4. Detect live partitions / communication timeouts between PLC-1 & PLC-2 cleanly
  const rP1P2 = findNetworkRoute(sys.net.topology, 'plc-1', 'plc-2', true);
  sys.handshake.plc1ToPlc2CommHealthy = rP1P2.reachable;
  const rP2P3 = findNetworkRoute(sys.net.topology, 'plc-2', 'plc-3', true);
  sys.handshake.plc2ToPlc3CommHealthy = rP2P3.reachable;

  if (!rP1P2.reachable && sys.supervisoryRunning) {
    sys.handshake.commTimeoutHoldActive = true;
    factory.config.commInterrupted = true;
    sys.plc1.alarms.raiseAlarm({
      source: 'NET-PLC1-PLC2',
      severity: 'critical',
      description: 'Network partition between PLC-1 and PLC-2: Handshake timed out; downstream dispatch safely held.',
      timeS: factory.simTimeS,
    });
  } else {
    factory.config.commInterrupted = sys.handshake.commTimeoutHoldActive;
    if (rP1P2.reachable) {
      sys.plc1.alarms.clearAlarmsForSource('NET-PLC1-PLC2', factory.simTimeS);
    }
  }

  // 5. Advance Factory physics/jobs only when supervisory running and not held by comm timeout
  if (sys.supervisoryRunning && !sys.handshake.commTimeoutHoldActive) {
    stepFactorySimulation(factory, dt);
  } else {
    for (const c of factory.conveyors) c.direction = 'stopped';
  }

  // 6. Refresh OPC UA Nodes & Monitored Item Subscriptions
  const updNode = (id: string, val: boolean | number | string, qual: 'Good' | 'Uncertain' | 'Bad') => {
    const n = sys.opcUaNodes.find((nd) => nd.nodeId === id);
    if (n) {
      n.value = val;
      n.timestampS = sys.net.simTimeS;
      n.statusQuality = qual;
    }
  };
  const scadaReachP1 = findNetworkRoute(sys.net.topology, 'scada-srv', 'plc-1', true).reachable;
  const scadaReachP2 = findNetworkRoute(sys.net.topology, 'scada-srv', 'plc-2', true).reachable;
  const scadaReachP3 = findNetworkRoute(sys.net.topology, 'scada-srv', 'plc-3', true).reachable;
  const scadaReachRio = findNetworkRoute(sys.net.topology, 'scada-srv', 'rio-1', true).reachable;

  updNode('ns=2;s=PLC.ScanCount', sys.plc1.diagnostics.scanCount, scadaReachP1 ? 'Good' : 'Bad');
  updNode('ns=2;s=Conv.SpeedMps', Number((c0?.speedMps ?? 0.55).toFixed(2)), scadaReachP1 ? 'Good' : 'Bad');
  updNode('ns=2;s=Conv.Running', Boolean(c0 && c0.state === 'running' && c0.direction !== 'stopped'), scadaReachP1 ? 'Good' : 'Bad');
  updNode('ns=2;s=Conv.JamAlarm', Boolean(factory.conveyors.some((c) => c.state === 'jammed')), scadaReachRio ? 'Good' : 'Bad');
  updNode('ns=2;s=Robot.SCARA.State', scara?.state ?? 'ready', scadaReachP2 ? 'Good' : 'Bad');
  updNode('ns=2;s=Robot.PUMA.State', puma?.state ?? 'ready', scadaReachP2 ? 'Good' : 'Bad');
  updNode('ns=2;s=Inspect.AcceptedCount', factory.acceptedUnits, scadaReachP3 ? 'Good' : 'Bad');
  updNode('ns=2;s=Inspect.RejectedCount', factory.rejectedUnits, scadaReachP3 ? 'Good' : 'Bad');
  updNode('ns=2;s=Line.ThroughputPerMin', Number(factory.kpis.throughputUnitsPerMin.toFixed(2)), scadaReachP3 ? 'Good' : 'Bad');
  updNode('ns=2;s=Line.OEE_Pct', Number(factory.kpis.oee.oeePct.toFixed(1)), scadaReachP3 ? 'Good' : 'Bad');

  stepOpcUaSubscription(sys.opcUaSubscription, sys.opcUaNodes, sys.net.simTimeS);

  // 7. Update SCADA Tags cleanly deriving Stale/Bad quality from real network reachability
  const activeRatio =
    sys.net.totalSent > 0
      ? ((sys.net.deliveredCount / Math.max(1, sys.net.deliveredCount + sys.net.droppedCount + sys.net.timeoutCount)) * 100)
      : 100;
  const avgLat =
    sys.net.latencySamplesMs.length > 0
      ? sys.net.latencySamplesMs.reduce((a, b) => a + b, 0) / sys.net.latencySamplesMs.length
      : 0;

  const valMap: Record<string, boolean | number | string> = {
    'tag-belt-run': Boolean(c0 && c0.state === 'running' && c0.direction !== 'stopped'),
    'tag-belt-speed': Number((c0?.speedMps ?? 0.55).toFixed(2)),
    'tag-jam-fault': Boolean(factory.conveyors.some((c) => c.state === 'jammed')),
    'tag-entry-sens': Boolean(sys.plc1.inputSnapshot['%IX0.3']),
    'tag-plc1-p2-hs': sys.handshake.plc1ToPlc2CommHealthy,
    'tag-scara-state': scara?.state ?? 'ready',
    'tag-puma-state': puma?.state ?? 'ready',
    'tag-ws-util': Number(factory.kpis.avgWorkstationUtilPct.toFixed(1)),
    'tag-accepted': factory.acceptedUnits,
    'tag-rejected': factory.rejectedUnits,
    'tag-throughput': Number(factory.kpis.throughputUnitsPerMin.toFixed(2)),
    'tag-oee': Number(factory.kpis.oee.oeePct.toFixed(1)),
    'tag-motor-temp': Number((34.0 + (c0?.speedMps ?? 0.5) * 14 + (c0?.state === 'jammed' ? 22 : 0)).toFixed(1)),
    'tag-net-lat': Number(avgLat.toFixed(2)),
    'tag-comm-qual': Number(activeRatio.toFixed(1)),
  };

  for (const tag of sys.scadaTags) {
    const src = sys.net.topology.devices.find((d) => d.id === tag.sourceDeviceId);
    const routeOk = findNetworkRoute(sys.net.topology, 'scada-srv', tag.sourceDeviceId, true).reachable;
    if (src?.online && routeOk) {
      if (valMap[tag.id] !== undefined) tag.value = valMap[tag.id];
      tag.lastUpdatedSimTimeS = sys.net.simTimeS;
    }
    tag.quality = evaluateTagQuality({
      sourceOnline: Boolean(src?.online),
      networkReachable: routeOk,
      lastUpdatedSimTimeS: tag.lastUpdatedSimTimeS,
      currentSimTimeS: sys.net.simTimeS,
      staleThresholdS: tag.staleThresholdS,
      degradedJitter: sys.net.jitterSpikeMs > 15 || sys.net.forcedPacketLossProb > 0.15,
    });
  }

  // 8. Collect Historian Time-Series Samples deterministically
  stepHistorianSampling(sys.historian, sys.scadaTags, sys.net.simTimeS);
}

/** Isolates PLC-1 from PLC-2 (simulating cut link or switch failure cleanly across both hierarchical/ring paths). */
export function injectPlc1Plc2Partition(sys: DistributedScadaSystemState): void {
  for (const lnk of sys.net.topology.links) {
    if (
      (lnk.fromDeviceId === 'plc-1' || lnk.toDeviceId === 'plc-1') &&
      (lnk.fromDeviceId === 'sw-core' || lnk.toDeviceId === 'sw-core' || lnk.fromDeviceId === 'plc-2' || lnk.toDeviceId === 'plc-2' || lnk.fromDeviceId === 'plc-3' || lnk.toDeviceId === 'plc-3')
    ) {
      if (lnk.toDeviceId === 'plc-1' || lnk.fromDeviceId === 'plc-1') {
        lnk.available = false;
      }
    }
  }
}

export function restoreAllNetworkLinksAndDevices(sys: DistributedScadaSystemState): void {
  for (const d of sys.net.topology.devices) d.online = true;
  for (const lnk of sys.net.topology.links) lnk.available = true;
  sys.net.forcedPacketLossProb = 0;
  sys.net.latencyBoostMs = 0;
  sys.net.jitterSpikeMs = 0;
}

void injectFactoryFault;
