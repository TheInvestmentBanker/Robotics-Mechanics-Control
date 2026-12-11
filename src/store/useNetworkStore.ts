/**
 * Dedicated Zustand Store for Industrial Communication Networks, SCADA, Historian & Distributed PLCs (Milestone 14)
 * Uses explicit simulated network queues and adapters on the single shared Factory simulation clock.
 */

import { create } from 'zustand';
import {
  ModbusFunctionCode,
} from '../math/network/modbusTcp';
import {
  buildModbusRtuFrame,
  executeModbusRtuFrame,
  SerialPortConfig,
} from '../math/network/modbusRtu';
import { OpcUaValue, writeOpcUaNodeValue } from '../math/network/opcUa';
import {
  NetworkDeviceKind,
  NetworkDeviceSpec,
  NetworkTopology,
  NetworkTopologyKind,
  parseNetworkTopology,
  serializeNetworkTopology,
} from '../math/network/topology';
import {
  exportHistorianCSV,
  exportHistorianJSON,
  HistorianSamplingMode,
} from '../simulation/network/historian';
import {
  enqueueNetworkMessage,
  simulatePingDevice,
} from '../simulation/network/networkEngine';
import {
  createDistributedScadaSystem,
  DistributedScadaSystemState,
  injectPlc1Plc2Partition,
  restoreAllNetworkLinksAndDevices,
  sendNetworkModbusTcp,
  sendScadaSupervisoryCommand,
  stepDistributedFactoryAndNetwork,
} from '../simulation/network/scadaRuntime';
import { useFactoryStore } from './useFactoryStore';

export type NetworkSubTab =
  | 'topology'
  | 'scada'
  | 'graphics'
  | 'distributed'
  | 'modbus'
  | 'opcua'
  | 'historian'
  | 'security'
  | 'trace';

interface NetworkStoreState {
  activeSubTab: NetworkSubTab;
  sys: DistributedScadaSystemState;
  netVersion: number;
  selectedDeviceId: string;
  playing: boolean;
  lastPingReport: string | null;
  lastRtuReport: string | null;
  statusBanner: string | null;

  setActiveSubTab: (tab: NetworkSubTab) => void;
  selectDevice: (id: string) => void;
  clearStatusBanner: () => void;

  // Coupled Clock Execution (single shared clock with Factory Simulation)
  setPlaying: (playing: boolean) => void;
  stepNetworkAndFactory: (dt?: number) => void;
  runSignatureDistributedDemo: () => void;
  injectPartitionDemo: () => void;
  restoreAndRecoverNetwork: () => void;

  // Feature A & F: Topology Designer & Addressing
  loadTopologyPreset: (kind: NetworkTopologyKind) => void;
  addNetworkDevice: (kind: NetworkDeviceKind, name: string, ip: string) => void;
  deleteNetworkDevice: (id: string) => void;
  updateDeviceConfig: (id: string, patch: Partial<NetworkDeviceSpec>) => void;
  connectDevices: (fromId: string, toId: string, isBackup?: boolean) => void;
  toggleLinkAvailable: (linkId: string) => void;
  toggleDeviceOnline: (devId: string) => void;
  exportTopologyJSON: () => string;
  importTopologyJSON: (raw: string) => { ok: boolean; error?: string };

  // Feature C & D: Modbus TCP & RTU
  sendModbusTcpClientReq: (params: {
    sourceId: string;
    targetDevId: string;
    unitId: number;
    fc: ModbusFunctionCode;
    startAddr: number;
    qtyOrVal: number;
    overrideAuthToken?: string;
  }) => void;
  testModbusRtuSerial: (params: {
    slaveAddr: number;
    fc: ModbusFunctionCode;
    startAddr: number;
    qtyOrVal: number;
    cfg: SerialPortConfig;
    corruptCrc: boolean;
  }) => void;

  // Feature E: OPC UA
  writeOpcUaVar: (nodeId: string, val: OpcUaValue) => { ok: boolean; error?: string };

  // Feature G & H: SCADA & Symbols
  issueScadaCommand: (cmd: 'START_PRODUCTION' | 'STOP_PRODUCTION' | 'ACK_ALARMS' | 'RESUME_RECOVERY') => void;
  updateProcessSymbol: (symId: string, patch: { label?: string; highThreshold?: number; visible?: boolean }) => void;

  // Feature I: Historian
  setHistorianConfig: (mode: HistorianSamplingMode, intervalS: number, deadband: number) => void;
  exportHistorianData: (fmt: 'csv' | 'json') => string;

  // Feature K & L: Diagnostics, Cybersecurity & Faults
  runPingDiagnostic: (srcId: string, dstId: string) => void;
  setNetworkFaultParams: (patch: { packetLoss?: number; latencyBoostMs?: number; jitterMs?: number; enforceVlan?: boolean }) => void;
  runSecurityExperiment: (kind: 'unauth-write' | 'invalid-token' | 'vlan-violation') => void;
}

const initialSys = createDistributedScadaSystem({ topologyKind: 'hierarchical', seed: 2026 });

export const useNetworkStore = create<NetworkStoreState>((set, get) => ({
  activeSubTab: 'topology',
  sys: initialSys,
  netVersion: 0,
  selectedDeviceId: 'plc-1',
  playing: false,
  lastPingReport: null,
  lastRtuReport: null,
  statusBanner: null,

  setActiveSubTab: (tab) => set({ activeSubTab: tab }),
  selectDevice: (id) => set({ selectedDeviceId: id }),
  clearStatusBanner: () => set({ statusBanner: null }),

  setPlaying: (playing) => set({ playing }),

  stepNetworkAndFactory: (dt = 0.2) =>
    set((s) => {
      const fState = useFactoryStore.getState();
      stepDistributedFactoryAndNetwork(fState.sim, s.sys, dt);
      useFactoryStore.setState({ simVersion: fState.simVersion + 1 });
      return { netVersion: s.netVersion + 1 };
    }),

  runSignatureDistributedDemo: () =>
    set((s) => {
      useFactoryStore.getState().loadTemplate('smart-factory-line');
      const fState = useFactoryStore.getState();
      restoreAllNetworkLinksAndDevices(s.sys);
      sendScadaSupervisoryCommand(s.sys, 'START_PRODUCTION');
      for (let i = 0; i < 4; i++) {
        stepDistributedFactoryAndNetwork(fState.sim, s.sys, 0.1);
      }
      useFactoryStore.setState({ simVersion: fState.simVersion + 1 });
      return {
        playing: true,
        netVersion: s.netVersion + 1,
        statusBanner: 'Distributed Smart Factory started via network-routed SCADA command -> PLC-1 -> PLC-2 -> PLC-3.',
      };
    }),

  injectPartitionDemo: () =>
    set((s) => {
      injectPlc1Plc2Partition(s.sys);
      const fState = useFactoryStore.getState();
      for (let i = 0; i < 6; i++) {
        stepDistributedFactoryAndNetwork(fState.sim, s.sys, 0.12);
      }
      useFactoryStore.setState({ simVersion: fState.simVersion + 1 });
      return {
        netVersion: s.netVersion + 1,
        statusBanner: 'Network Partition active between PLC-1 & PLC-2: Handshakes timed out; SCADA tags flagged Bad/Stale.',
      };
    }),

  restoreAndRecoverNetwork: () =>
    set((s) => {
      restoreAllNetworkLinksAndDevices(s.sys);
      sendScadaSupervisoryCommand(s.sys, 'RESUME_RECOVERY');
      const fState = useFactoryStore.getState();
      for (let i = 0; i < 4; i++) {
        stepDistributedFactoryAndNetwork(fState.sim, s.sys, 0.1);
      }
      useFactoryStore.setState({ simVersion: fState.simVersion + 1 });
      return {
        netVersion: s.netVersion + 1,
        statusBanner: 'Network links restored and production safely resumed via SCADA recovery command.',
      };
    }),

  loadTopologyPreset: (kind) =>
    set((s) => {
      const next = createDistributedScadaSystem({ topologyKind: kind, seed: s.sys.net.seed });
      return {
        sys: next,
        selectedDeviceId: next.net.topology.devices[0]?.id ?? '',
        netVersion: s.netVersion + 1,
        playing: false,
        statusBanner: `Loaded ${kind.toUpperCase()} industrial network topology.`,
      };
    }),

  addNetworkDevice: (kind, name, ip) =>
    set((s) => {
      const n = s.sys.net.topology.devices.length + 1;
      const newDev: NetworkDeviceSpec = {
        id: `dev-${kind}-${n}`,
        name: name || `${kind}-${n}`,
        kind,
        ip: ip || `192.168.10.${60 + n}`,
        subnetMask: '255.255.255.0',
        gateway: '192.168.10.254',
        mac: `02:00:00:10:00:${(60 + n).toString(16).padStart(2, '0').toUpperCase()}`,
        vlanSegment: 'OT-CELL',
        online: true,
        x: 120 + ((n * 75) % 460),
        y: 260,
        authToken: `${kind}-demo`,
        allowRemoteWrite: kind === 'plc' || kind === 'robot-controller',
      };
      s.sys.net.topology = {
        ...s.sys.net.topology,
        devices: [...s.sys.net.topology.devices, newDev],
      };
      return {
        selectedDeviceId: newDev.id,
        netVersion: s.netVersion + 1,
        statusBanner: `Added network device "${newDev.name}" (${newDev.ip}).`,
      };
    }),

  deleteNetworkDevice: (id) =>
    set((s) => {
      const top = s.sys.net.topology;
      s.sys.net.topology = {
        ...top,
        devices: top.devices.filter((d) => d.id !== id),
        links: top.links.filter((l) => l.fromDeviceId !== id && l.toDeviceId !== id),
      };
      return {
        selectedDeviceId: s.sys.net.topology.devices[0]?.id ?? '',
        netVersion: s.netVersion + 1,
      };
    }),

  updateDeviceConfig: (id, patch) =>
    set((s) => {
      s.sys.net.topology = {
        ...s.sys.net.topology,
        devices: s.sys.net.topology.devices.map((d) => (d.id === id ? { ...d, ...patch } : d)),
      };
      return { netVersion: s.netVersion + 1 };
    }),

  connectDevices: (fromId, toId, isBackup = false) =>
    set((s) => {
      if (fromId === toId) return s;
      const top = s.sys.net.topology;
      const newLnk = {
        id: `lnk-${top.links.length + 1}-${Date.now().toString(36).slice(-3)}`,
        fromDeviceId: fromId,
        toDeviceId: toId,
        bandwidthMbps: 100,
        latencyMs: isBackup ? 10 : 4,
        jitterMs: 1,
        queueCapacity: 32,
        packetLossProb: 0,
        available: true,
        duplex: 'full' as const,
        isBackupLink: isBackup,
      };
      s.sys.net.topology = { ...top, links: [...top.links, newLnk] };
      return { netVersion: s.netVersion + 1, statusBanner: `Connected ${fromId} ↔ ${toId}.` };
    }),

  toggleLinkAvailable: (linkId) =>
    set((s) => {
      s.sys.net.topology = {
        ...s.sys.net.topology,
        links: s.sys.net.topology.links.map((l) => (l.id === linkId ? { ...l, available: !l.available } : l)),
      };
      return { netVersion: s.netVersion + 1 };
    }),

  toggleDeviceOnline: (devId) =>
    set((s) => {
      s.sys.net.topology = {
        ...s.sys.net.topology,
        devices: s.sys.net.topology.devices.map((d) => (d.id === devId ? { ...d, online: !d.online } : d)),
      };
      return { netVersion: s.netVersion + 1 };
    }),

  exportTopologyJSON: () => serializeNetworkTopology(get().sys.net.topology),

  importTopologyJSON: (raw) => {
    const parsed = parseNetworkTopology(raw);
    if (!parsed.ok) return { ok: false, error: parsed.error };
    set((s) => {
      s.sys.net.topology = parsed.topology as NetworkTopology;
      return {
        selectedDeviceId: parsed.topology.devices[0]?.id ?? '',
        netVersion: s.netVersion + 1,
        statusBanner: `Imported network topology "${parsed.topology.name}".`,
      };
    });
    return { ok: true };
  },

  sendModbusTcpClientReq: (params) =>
    set((s) => {
      const isWrite = [5, 6, 15, 16].includes(params.fc);
      const { netMsg, response } = sendNetworkModbusTcp(s.sys, {
        sourceDeviceId: params.sourceId,
        destinationDeviceId: params.targetDevId,
        authToken: params.overrideAuthToken,
        request: {
          unitId: params.unitId,
          functionCode: params.fc,
          startAddress: params.startAddr,
          quantity: params.fc === 5 || params.fc === 6 ? 1 : params.qtyOrVal,
          singleValue: params.fc === 5 ? Boolean(params.qtyOrVal) : params.fc === 6 ? params.qtyOrVal : undefined,
          values:
            params.fc === 15
              ? new Array(Math.max(1, params.qtyOrVal)).fill(true)
              : params.fc === 16
              ? new Array(Math.max(1, params.qtyOrVal)).fill(123)
              : undefined,
          authorizedWrite: !isWrite || !params.overrideAuthToken ? true : undefined,
        },
      });
      // Advance queue enough so user sees immediate client transaction feedback cleanly
      const fState = useFactoryStore.getState();
      stepDistributedFactoryAndNetwork(fState.sim, s.sys, 0.05);
      useFactoryStore.setState({ simVersion: fState.simVersion + 1 });

      const statusTxt =
        netMsg.state === 'rejected'
          ? `Security Rejected Modbus FC${params.fc}: ${netMsg.failureReason}`
          : response?.isException
          ? `Modbus Exception 0x${response.exceptionCode?.toString(16)}: ${response.exceptionMessage}`
          : `Sent Modbus FC${String(params.fc).padStart(2, '0')} to Unit ${params.unitId}.`;
      return { netVersion: s.netVersion + 1, statusBanner: statusTxt };
    }),

  testModbusRtuSerial: (params) =>
    set((s) => {
      const frame = buildModbusRtuFrame({
        slaveAddress: params.slaveAddr,
        functionCode: params.fc,
        startAddress: params.startAddr,
        quantityOrValue: params.qtyOrVal,
        serialConfig: params.cfg,
      });
      const res = executeModbusRtuFrame(
        frame.rawBytes,
        s.sys.modbusBanks[params.slaveAddr],
        params.cfg,
        params.corruptCrc
      );
      enqueueNetworkMessage(s.sys.net, {
        sourceDeviceId: 'plc-1',
        destinationDeviceId: 'rio-1',
        protocol: 'MODBUS_RTU',
        messageType: `RTU_FC${String(params.fc).padStart(2, '0')}`,
        payload: { hex: frame.hexString, crcValid: res.frameCheck.valid },
        authToken: s.sys.net.topology.devices.find((d) => d.id === 'plc-1')?.authToken,
      });
      const msg = res.frameCheck.valid && !res.timedOut
        ? `RTU Valid (${frame.hexString}) · CRC OK 0x${frame.crc16.toString(16).toUpperCase()} · T3.5=${frame.interFrameSilenceMs.toFixed(2)}ms`
        : `RTU Fault: ${res.frameCheck.error}`;
      return { netVersion: s.netVersion + 1, lastRtuReport: msg };
    }),

  writeOpcUaVar: (nodeId, val) => {
    const s = get();
    const res = writeOpcUaNodeValue(s.sys.opcUaNodes, nodeId, val, s.sys.net.simTimeS);
    set({
      netVersion: s.netVersion + 1,
      statusBanner: res.ok ? `OPC UA Updated ${nodeId} = ${String(val)}` : res.error ?? 'Write error',
    });
    return res;
  },

  issueScadaCommand: (cmd) =>
    set((s) => {
      const msg = sendScadaSupervisoryCommand(s.sys, cmd);
      const fState = useFactoryStore.getState();
      stepDistributedFactoryAndNetwork(fState.sim, s.sys, 0.06);
      useFactoryStore.setState({ simVersion: fState.simVersion + 1 });
      return {
        netVersion: s.netVersion + 1,
        statusBanner:
          msg.state === 'rejected'
            ? `SCADA Command Rejected: ${msg.failureReason}`
            : `SCADA dispatched ${cmd} via network (${msg.id}).`,
      };
    }),

  updateProcessSymbol: (symId, patch) =>
    set((s) => {
      s.sys.processSymbols = s.sys.processSymbols.map((sym) =>
        sym.id === symId ? { ...sym, ...patch } : sym
      );
      return { netVersion: s.netVersion + 1 };
    }),

  setHistorianConfig: (mode, intervalS, deadband) =>
    set((s) => {
      s.sys.historian.config.samplingMode = mode;
      s.sys.historian.config.samplingIntervalS = Math.max(0.1, intervalS);
      s.sys.historian.config.deadband = Math.max(0, deadband);
      return { netVersion: s.netVersion + 1 };
    }),

  exportHistorianData: (fmt) =>
    fmt === 'csv'
      ? exportHistorianCSV(get().sys.historian)
      : exportHistorianJSON(get().sys.historian),

  runPingDiagnostic: (srcId, dstId) =>
    set((s) => {
      const res = simulatePingDevice(s.sys.net, srcId, dstId);
      const txt = res.reachable
        ? `PING OK ${srcId} -> ${dstId}: RTT=${res.rttMs}ms via [${res.route.pathDeviceIds.join(' -> ')}]${res.route.usedBackupLink ? ' (BACKUP PATH)' : ''}`
        : `PING FAIL ${srcId} -> ${dstId}: ${res.route.reason}`;
      return { netVersion: s.netVersion + 1, lastPingReport: txt };
    }),

  setNetworkFaultParams: (patch) =>
    set((s) => {
      if (patch.packetLoss !== undefined) s.sys.net.forcedPacketLossProb = patch.packetLoss;
      if (patch.latencyBoostMs !== undefined) s.sys.net.latencyBoostMs = patch.latencyBoostMs;
      if (patch.jitterMs !== undefined) s.sys.net.jitterSpikeMs = patch.jitterMs;
      if (patch.enforceVlan !== undefined) s.sys.net.securityConfig.enforceVlanSegmentation = patch.enforceVlan;
      return { netVersion: s.netVersion + 1 };
    }),

  runSecurityExperiment: (kind) =>
    set((s) => {
      if (kind === 'unauth-write') {
        // Remote I/O Rack has allowRemoteWrite: false
        sendNetworkModbusTcp(s.sys, {
          sourceDeviceId: 'vis-sens',
          destinationDeviceId: 'rio-1',
          request: { unitId: 4, functionCode: 6, startAddress: 0, singleValue: 999 },
        });
        return { netVersion: s.netVersion + 1, statusBanner: 'Security Demo: Unauthorized remote write logged & DENIED.' };
      }
      if (kind === 'invalid-token') {
        enqueueNetworkMessage(s.sys.net, {
          sourceDeviceId: 'scada-srv',
          destinationDeviceId: 'plc-1',
          protocol: 'SCADA_CMD',
          messageType: 'SPOOFED_START',
          payload: {},
          authToken: 'invalid-rogue-token',
          requiresWritePrivilege: true,
        });
        return { netVersion: s.netVersion + 1, statusBanner: 'Security Demo: Spoofed device token REJECTED & audited.' };
      }
      // VLAN segmentation demo
      s.sys.net.securityConfig.enforceVlanSegmentation = true;
      enqueueNetworkMessage(s.sys.net, {
        sourceDeviceId: 'eng-ws',
        destinationDeviceId: 'plc-1',
        protocol: 'MODBUS_TCP',
        messageType: 'CROSS_VLAN_WRITE',
        payload: {},
        authToken: 'eng-token-demo',
        requiresWritePrivilege: true,
      });
      return { netVersion: s.netVersion + 1, statusBanner: 'Security Demo: Unrouted OT-SUPERVISORY -> OT-CELL cross-VLAN blocked.' };
    }),
}));
