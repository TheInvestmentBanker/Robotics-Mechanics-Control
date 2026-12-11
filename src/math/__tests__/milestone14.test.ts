import { describe, expect, it } from 'vitest';
import {
  areSameSubnet,
  cidrToMask,
  computeSubnetInfo,
  getSubnetCidr,
  isValidGatewayForHost,
  isValidMacAddress,
  parseIpv4ToUint32,
  uint32ToIpv4,
} from '../network/ipAddressing';
import {
  createModbusRegisterBank,
  executeModbusTcpRequest,
  formatModbusRefNotation,
  parseModbusTcpAdu,
  serializeModbusTcpAdu,
} from '../network/modbusTcp';
import {
  buildModbusRtuFrame,
  computeModbusCrc16,
  estimateSerialTimingMs,
  executeModbusRtuFrame,
  verifyModbusRtuFrame,
} from '../network/modbusRtu';
import {
  browseOpcUaChildren,
  createDefaultOpcUaAddressSpace,
  createOpcUaSubscription,
  readOpcUaNode,
  stepOpcUaSubscription,
  writeOpcUaNodeValue,
} from '../network/opcUa';
import {
  buildDefaultProcessSymbols,
  buildDefaultScadaTags,
  evaluateTagQuality,
} from '../network/tagsAndQuality';
import {
  buildNetworkTopologyPreset,
  findNetworkRoute,
  parseNetworkTopology,
  serializeNetworkTopology,
  validateNetworkTopology,
} from '../network/topology';
import {
  createHistorianRuntime,
  exportHistorianCSV,
  exportHistorianJSON,
  queryHistorianStats,
  stepHistorianSampling,
} from '../../simulation/network/historian';
import {
  createNetworkSimulation,
  enqueueNetworkMessage,
  getNetworkMetricsSnapshot,
  simulatePingDevice,
  stepNetworkSimulation,
} from '../../simulation/network/networkEngine';
import {
  createDistributedScadaSystem,
  injectPlc1Plc2Partition,
  restoreAllNetworkLinksAndDevices,
  sendNetworkModbusTcp,
  sendScadaSupervisoryCommand,
  stepDistributedFactoryAndNetwork,
} from '../../simulation/network/scadaRuntime';
import { createFactorySimulation } from '../../simulation/factorySimulation';
import { useNetworkStore } from '../../store/useNetworkStore';
import { useLabStore } from '../../store/useLabStore';

describe('Milestone 14 — Industrial Communication Networks, SCADA & Distributed Automation', () => {
  it('1. IPv4 parsing, subnet CIDR calculation, broadcast address, and gateway checks', () => {
    const ipInt = parseIpv4ToUint32('192.168.10.21');
    expect(ipInt).not.toBeNull();
    expect(uint32ToIpv4(ipInt!)).toBe('192.168.10.21');
    expect(parseIpv4ToUint32('192.168.300.1')).toBeNull();
    expect(getSubnetCidr('255.255.255.0')).toBe(24);
    expect(cidrToMask(26)).toBe('255.255.255.192');
    expect(isValidMacAddress('02:00:00:10:00:21')).toBe(true);

    const sub = computeSubnetInfo('192.168.10.21', '255.255.255.0');
    expect(sub.valid).toBe(true);
    expect(sub.networkAddress).toBe('192.168.10.0');
    expect(sub.broadcastAddress).toBe('192.168.10.255');
    expect(sub.usableHostCount).toBe(254);

    const sub26 = computeSubnetInfo('192.168.10.70', '255.255.255.192');
    expect(sub26.usableHostCount).toBe(62);
    expect(areSameSubnet('192.168.10.21', '192.168.10.22', '255.255.255.0')).toBe(true);
    expect(areSameSubnet('192.168.10.21', '10.0.0.5', '255.255.255.0')).toBe(false);
    expect(isValidGatewayForHost('192.168.10.21', '255.255.255.0', '192.168.10.254')).toBe(true);
    expect(isValidGatewayForHost('192.168.10.21', '255.255.255.0', '10.0.0.1')).toBe(false);
  });

  it('2. Topology presets, link/conflict validation, partition detection, serialization & failover', () => {
    for (const kind of ['star', 'line', 'ring', 'bus', 'hierarchical'] as const) {
      const topo = buildNetworkTopologyPreset(kind);
      const val = validateNetworkTopology(topo);
      expect(val.valid).toBe(true);
      expect(val.partitions.length).toBe(1);
    }

    // Ring failover vs Line partition
    const ring = buildNetworkTopologyPreset('ring');
    const directRingLink = ring.links.find((l) => l.fromDeviceId === 'plc-1' && l.toDeviceId === 'plc-2');
    if (directRingLink) directRingLink.available = false;
    const ringRoute = findNetworkRoute(ring, 'plc-1', 'plc-2', true);
    expect(ringRoute.reachable).toBe(true);
    expect(ringRoute.usedBackupLink || ringRoute.pathDeviceIds.length > 2).toBe(true);

    // Duplicate IP conflict detection & JSON serialization round-trip
    const hier = buildNetworkTopologyPreset('hierarchical');
    hier.devices[2].ip = hier.devices[1].ip;
    const dupVal = validateNetworkTopology(hier);
    expect(dupVal.valid).toBe(false);
    expect(dupVal.errors.some((e) => e.toLowerCase().includes('duplicate ipv4'))).toBe(true);

    const parsed = parseNetworkTopology(serializeNetworkTopology(ring));
    expect(parsed.ok).toBe(true);
    if (parsed.ok) {
      expect(parsed.topology.topologyKind).toBe('ring');
    }
  });

  it('3. Bounded deterministic network simulation engine: queueing, loss, retries, dedup & determinism', () => {
    const netA = createNetworkSimulation({ topologyKind: 'hierarchical', seed: 1337 });
    const netB = createNetworkSimulation({ topologyKind: 'hierarchical', seed: 1337 });

    netA.forcedPacketLossProb = 0.25;
    netB.forcedPacketLossProb = 0.25;
    netA.duplicateInjectionRate = 0.5;
    netB.duplicateInjectionRate = 0.5;

    for (let i = 0; i < 10; i++) {
      enqueueNetworkMessage(netA, {
        sourceDeviceId: 'scada-srv',
        destinationDeviceId: 'plc-1',
        protocol: 'MODBUS_TCP',
        messageType: `POLL_${i}`,
        payload: { i },
      });
      enqueueNetworkMessage(netB, {
        sourceDeviceId: 'scada-srv',
        destinationDeviceId: 'plc-1',
        protocol: 'MODBUS_TCP',
        messageType: `POLL_${i}`,
        payload: { i },
      });
    }

    for (let t = 0; t < 15; t++) {
      stepNetworkSimulation(netA, 0.2);
      stepNetworkSimulation(netB, 0.2);
    }

    const snapA = getNetworkMetricsSnapshot(netA);
    const snapB = getNetworkMetricsSnapshot(netB);
    expect(snapA.deliveredCount).toBe(snapB.deliveredCount);
    expect(snapA.retryCount).toBe(snapB.retryCount);
    expect(snapA.duplicateBlockedCount).toBeGreaterThan(0);

    // Overflow guard at Q_max = 256
    const flood = createNetworkSimulation({ topologyKind: 'hierarchical', seed: 99 });
    for (let k = 0; k < 280; k++) {
      enqueueNetworkMessage(flood, {
        sourceDeviceId: 'scada-srv',
        destinationDeviceId: 'plc-1',
        protocol: 'MODBUS_TCP',
        messageType: 'FLOOD',
        payload: { k },
      });
    }
    expect(flood.queue.length).toBeLessThanOrEqual(256);
    expect(flood.droppedCount).toBeGreaterThanOrEqual(24);
  });

  it('4. Modbus TCP (FC01-FC06, FC15-16) MBAP serialization, execution & exception handling', () => {
    expect(formatModbusRefNotation('holdingRegisters', 0)).toBe('40001');
    expect(formatModbusRefNotation('coils', 4)).toBe('00005');

    const bank = createModbusRegisterBank('plc-1', 1, 32);
    bank.discreteInputs[0] = true;
    bank.inputRegisters[2] = 1234;

    // FC05 & FC01 Coils
    const fc05 = executeModbusTcpRequest(
      { transactionId: 1, protocolId: 0, length: 6, unitId: 1, functionCode: 5, startAddress: 2, singleValue: true, authorizedWrite: true },
      bank
    );
    expect(fc05.isException).toBe(false);
    const fc01 = executeModbusTcpRequest(
      { transactionId: 2, protocolId: 0, length: 6, unitId: 1, functionCode: 1, startAddress: 0, quantity: 4 },
      bank
    );
    expect(fc01.boolValues?.[2]).toBe(true);

    // FC02 & FC04
    const fc02 = executeModbusTcpRequest(
      { transactionId: 3, protocolId: 0, length: 6, unitId: 1, functionCode: 2, startAddress: 0, quantity: 2 },
      bank
    );
    expect(fc02.boolValues?.[0]).toBe(true);
    const fc04 = executeModbusTcpRequest(
      { transactionId: 4, protocolId: 0, length: 6, unitId: 1, functionCode: 4, startAddress: 2, quantity: 1 },
      bank
    );
    expect(fc04.registerValues?.[0]).toBe(1234);

    // FC06, FC16 & FC03 round-trip ADU
    const req6 = { transactionId: 10, protocolId: 0, length: 6, unitId: 1, functionCode: 6 as const, startAddress: 1, singleValue: 550, authorizedWrite: true };
    const adu = serializeModbusTcpAdu(req6);
    const parsedAdu = parseModbusTcpAdu(adu);
    expect(parsedAdu.ok).toBe(true);
    if (parsedAdu.ok) {
      expect(parsedAdu.req.singleValue).toBe(550);
    }

    executeModbusTcpRequest(req6, bank);
    executeModbusTcpRequest(
      { transactionId: 11, protocolId: 0, length: 11, unitId: 1, functionCode: 16, startAddress: 3, quantity: 2, values: [111, 222], authorizedWrite: true },
      bank
    );
    executeModbusTcpRequest(
      { transactionId: 12, protocolId: 0, length: 8, unitId: 1, functionCode: 15, startAddress: 0, quantity: 2, values: [true, true], authorizedWrite: true },
      bank
    );
    const fc03 = executeModbusTcpRequest(
      { transactionId: 13, protocolId: 0, length: 6, unitId: 1, functionCode: 3, startAddress: 1, quantity: 4 },
      bank
    );
    expect(fc03.registerValues).toEqual([550, 0, 111, 222]);

    // Exception 0x02 out of range & 0x01 unsupported FC
    const ex02 = executeModbusTcpRequest(
      { transactionId: 14, protocolId: 0, length: 6, unitId: 1, functionCode: 3, startAddress: 99, quantity: 2 },
      bank
    );
    expect(ex02.isException).toBe(true);
    expect(ex02.exceptionCode).toBe(0x02);

    const ex01 = executeModbusTcpRequest(
      { transactionId: 15, protocolId: 0, length: 6, unitId: 1, functionCode: 99, startAddress: 0, quantity: 1 },
      bank
    );
    expect(ex01.exceptionCode).toBe(0x01);
  });

  it('5. Modbus RTU standard CRC-16 (0xA001), T3.5 serial timing & corrupted CRC rejection', () => {
    // Classic Modbus RTU test vector [01 03 00 00 00 02] -> CRC 0x0BC4 -> Lo 0xC4, Hi 0x0B
    const crc = computeModbusCrc16([0x01, 0x03, 0x00, 0x00, 0x00, 0x02]);
    expect(crc).toBe(0x0bc4);

    const timing = estimateSerialTimingMs(8, { baudRate: 9600, dataBits: 8, parity: 'even', stopBits: 1, timeoutMs: 250 });
    expect(timing.interFrameSilenceMs).toBeCloseTo(4.01, 1);

    const frame = buildModbusRtuFrame({ slaveAddress: 1, functionCode: 3, startAddress: 0, quantityOrValue: 2 });
    expect(verifyModbusRtuFrame(frame.rawBytes).valid).toBe(true);

    const bank = createModbusRegisterBank('plc-1', 1, 32);
    bank.holdingRegisters[0] = 42;
    const goodExec = executeModbusRtuFrame(frame.rawBytes, bank, { baudRate: 19200, dataBits: 8, parity: 'even', stopBits: 1, timeoutMs: 250 }, false);
    expect(goodExec.frameCheck.valid).toBe(true);
    expect(goodExec.response?.registerValues?.[0]).toBe(42);

    const badExec = executeModbusRtuFrame(frame.rawBytes, bank, { baudRate: 19200, dataBits: 8, parity: 'even', stopBits: 1, timeoutMs: 250 }, true);
    expect(badExec.frameCheck.valid).toBe(false);
    expect(badExec.response).toBeNull();
  });

  it('6. OPC UA address space browse, RO vs RW guard, subscriptions & lifetime expiry', () => {
    const nodes = createDefaultOpcUaAddressSpace();
    const roots = browseOpcUaChildren(nodes, 'ns=0;s=Objects');
    expect(roots.length).toBeGreaterThanOrEqual(5);

    const oee = readOpcUaNode(nodes, 'ns=2;s=Line.OEE_Pct');
    expect(oee?.accessLevel).toBe('RO');
    const roWrite = writeOpcUaNodeValue(nodes, 'ns=2;s=Line.OEE_Pct', 99.9, 1.0);
    expect(roWrite.ok).toBe(false);
    expect(roWrite.error).toContain('Bad_NotWritable');

    const rwWrite = writeOpcUaNodeValue(nodes, 'ns=2;s=Conv.SpeedMps', 1.75, 1.0);
    expect(rwWrite.ok).toBe(true);
    expect(readOpcUaNode(nodes, 'ns=2;s=Conv.SpeedMps')?.value).toBe(1.75);

    const sub = createOpcUaSubscription({
      id: 'sub-test',
      publishingIntervalS: 0.5,
      lifetimeS: 2.0,
      nodeIds: ['ns=2;s=Conv.SpeedMps'],
      simTimeS: 0,
    });
    const updatedSub = stepOpcUaSubscription(sub, nodes, 0.5, true);
    expect(updatedSub.notifications.length).toBeGreaterThanOrEqual(1);
    stepOpcUaSubscription(updatedSub, nodes, 3.5, false);
    expect(updatedSub.expired).toBe(true);
  });

  it('7. SCADA quality (Good/Stale/Bad), Process Graphics & Historian Periodic vs COV export', () => {
    const tags = buildDefaultScadaTags();
    const convTag = tags.find((t) => t.id === 'tag-belt-speed')!;
    expect(convTag).toBeDefined();
    expect(
      evaluateTagQuality({
        sourceOnline: true,
        networkReachable: true,
        lastUpdatedSimTimeS: 0.8,
        currentSimTimeS: 1.0,
        staleThresholdS: convTag.staleThresholdS,
      })
    ).toBe('Good');
    expect(
      evaluateTagQuality({
        sourceOnline: true,
        networkReachable: true,
        lastUpdatedSimTimeS: 0,
        currentSimTimeS: 10.0,
        staleThresholdS: convTag.staleThresholdS,
      })
    ).toBe('Stale');
    expect(
      evaluateTagQuality({
        sourceOnline: true,
        networkReachable: false,
        lastUpdatedSimTimeS: 0.8,
        currentSimTimeS: 1.0,
        staleThresholdS: convTag.staleThresholdS,
      })
    ).toBe('Bad');

    const symbols = buildDefaultProcessSymbols();
    expect(symbols.length).toBeGreaterThanOrEqual(6);

    // Historian Periodic vs COV
    const histPer = createHistorianRuntime({ samplingMode: 'periodic', samplingIntervalS: 0.5, maxSamplesPerTag: 50 });
    const histCov = createHistorianRuntime({ samplingMode: 'cov', samplingIntervalS: 0.5, deadband: 0.5, maxSamplesPerTag: 50 });

    for (let step = 0; step < 6; step++) {
      convTag.value = 1.2 + step * 0.02; // small ripple < 0.5 deadband
      convTag.lastUpdatedSimTimeS = step * 0.5;
      stepHistorianSampling(histPer, [convTag], step * 0.5);
      stepHistorianSampling(histCov, [convTag], step * 0.5);
    }

    const statsPer = queryHistorianStats(histPer, 'tag-belt-speed');
    const statsCov = queryHistorianStats(histCov, 'tag-belt-speed');
    expect(statsPer.count).toBe(6);
    expect(statsCov.count).toBe(1); // Only initial sample stored under 0.5 deadband!

    const csv = exportHistorianCSV(histPer);
    const json = exportHistorianJSON(histPer);
    expect(csv).toContain('tag-belt-speed');
    expect(json).toContain('In-memory educational Historian export');
  });

  it('8. Distributed PLCs, Single Coupled Clock, Partition Timeout Hold, Recovery & Defensive Cybersecurity', () => {
    const factory = createFactorySimulation();
    const sys = createDistributedScadaSystem({ topologyKind: 'hierarchical', seed: 42 });

    // Start via SCADA network command
    sendScadaSupervisoryCommand(sys, 'START_PRODUCTION');
    for (let i = 0; i < 20; i++) {
      stepDistributedFactoryAndNetwork(factory, sys, 0.25);
    }
    expect(sys.supervisoryRunning).toBe(true);
    expect(factory.config.commInterrupted).toBe(false);
    expect(factory.simTimeS).toBeCloseTo(5.0, 2);

    // Ping check nominal
    const pingOk = simulatePingDevice(sys.net, 'scada-srv', 'plc-2');
    expect(pingOk.reachable).toBe(true);

    // Partition PLC-1 <-> PLC-2 -> watchdog timeout -> Bad/Stale quality -> Recovery
    injectPlc1Plc2Partition(sys);
    for (let i = 0; i < 16; i++) {
      stepDistributedFactoryAndNetwork(factory, sys, 0.25);
    }
    expect(sys.handshake.plc1ToPlc2CommHealthy).toBe(false);
    expect(sys.handshake.commTimeoutHoldActive).toBe(true);
    const plc1Tag = sys.scadaTags.find((t) => t.id === 'tag-belt-run')!;
    expect(plc1Tag.quality === 'Bad' || plc1Tag.quality === 'Stale').toBe(true);

    restoreAllNetworkLinksAndDevices(sys);
    sendScadaSupervisoryCommand(sys, 'RESUME_RECOVERY');
    for (let i = 0; i < 8; i++) {
      stepDistributedFactoryAndNetwork(factory, sys, 0.25);
    }
    expect(sys.handshake.plc1ToPlc2CommHealthy).toBe(true);
    expect(sys.handshake.commTimeoutHoldActive).toBe(false);
    expect(sys.scadaTags.find((t) => t.id === 'tag-belt-run')!.quality).toBe('Good');

    // Defensive Cybersecurity checks
    // 1. Unauthorized remote write to write-protected rio-1
    sendNetworkModbusTcp(sys, {
      sourceDeviceId: 'vis-sens',
      destinationDeviceId: 'rio-1',
      request: { unitId: 4, functionCode: 6, startAddress: 0, singleValue: 999 },
    });
    // 2. Spoofed token
    enqueueNetworkMessage(sys.net, {
      sourceDeviceId: 'scada-srv',
      destinationDeviceId: 'plc-1',
      protocol: 'SCADA_CMD',
      messageType: 'SPOOF',
      payload: {},
      authToken: 'bad-token',
      requiresWritePrivilege: true,
    });
    // 3. Cross-VLAN segmentation violation
    sys.net.securityConfig.enforceVlanSegmentation = true;
    enqueueNetworkMessage(sys.net, {
      sourceDeviceId: 'eng-ws',
      destinationDeviceId: 'plc-1',
      protocol: 'MODBUS_TCP',
      messageType: 'CROSS_VLAN',
      payload: {},
      authToken: 'eng-token-demo',
      requiresWritePrivilege: true,
    });
    expect(sys.net.securityLogs.some((e) => e.result === 'DENIED')).toBe(true);
    expect(sys.modbusBanks[4].holdingRegisters[0]).toBe(0);
  });

  it('9. Store integration & Guided Demo regression intact', () => {
    const netStore = useNetworkStore.getState();
    netStore.runSignatureDistributedDemo();
    expect(useNetworkStore.getState().sys.supervisoryRunning).toBe(true);
    netStore.injectPartitionDemo();
    for (let i = 0; i < 14; i++) {
      netStore.stepNetworkAndFactory(0.25);
    }
    expect(useNetworkStore.getState().sys.handshake.commTimeoutHoldActive).toBe(true);
    netStore.restoreAndRecoverNetwork();
    netStore.stepNetworkAndFactory(0.25);
    expect(useNetworkStore.getState().sys.handshake.commTimeoutHoldActive).toBe(false);

    // Guided Demo safety check
    const lab = useLabStore.getState();
    lab.enterGuidedDemo();
    expect(useLabStore.getState().guidedDemoActive).toBe(true);
    lab.exitGuidedDemo();
    expect(useLabStore.getState().guidedDemoActive).toBe(false);
  });
});
