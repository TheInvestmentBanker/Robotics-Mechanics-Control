/**
 * Educational Modbus TCP Protocol Engine (Curated 8-Function Subset)
 * Pure TypeScript — MBAP Header, PDU Serialization, Exceptions & Zero-Based vs 1-Based Addressing.
 * Note: Educational simulation only — NOT full Modbus Organization conformance test compliance.
 */

export type ModbusFunctionCode = 1 | 2 | 3 | 4 | 5 | 6 | 15 | 16;

export type ModbusExceptionCode =
  | 0x01 // Illegal Function
  | 0x02 // Illegal Data Address
  | 0x03 // Illegal Data Value
  | 0x04 // Server Device Failure
  | 0x0a // Gateway Path Unavailable / Unauthorized
  | 0x0b; // Target Device Failed to Respond

export interface ModbusRegisterBank {
  unitId: number;
  deviceId: string;
  size: number; // default 64 registers/coils per table
  coils: boolean[]; // Internal 0-based [0..size-1] <-> Reference 00001..00064 (RW)
  discreteInputs: boolean[]; // Internal 0-based [0..size-1] <-> Reference 10001..10064 (RO)
  inputRegisters: number[]; // Internal 0-based 16-bit uint [0..size-1] <-> Reference 30001..30064 (RO)
  holdingRegisters: number[]; // Internal 0-based 16-bit uint [0..size-1] <-> Reference 40001..40064 (RW)
  protectedHoldingOffsets?: number[]; // Offsets blocked from unauthorized remote writes
}

export interface ModbusTcpRequest {
  transactionId: number;
  protocolId: number; // Always 0 for Modbus TCP
  length: number;
  unitId: number;
  functionCode: ModbusFunctionCode | number;
  startAddress: number; // 0-based offset [0..size-1]
  quantity?: number;
  singleValue?: number | boolean;
  values?: Array<number | boolean>;
  authorizedWrite?: boolean;
}

export interface ModbusTcpResponse {
  transactionId: number;
  protocolId: number;
  unitId: number;
  functionCode: number;
  isException: boolean;
  exceptionCode?: ModbusExceptionCode;
  exceptionMessage?: string;
  boolValues?: boolean[];
  registerValues?: number[];
  byteCount?: number;
  rawAduHex: string;
}

export function createModbusRegisterBank(
  deviceId: string,
  unitId: number,
  size = 32
): ModbusRegisterBank {
  return {
    unitId,
    deviceId,
    size,
    coils: new Array<boolean>(size).fill(false),
    discreteInputs: new Array<boolean>(size).fill(false),
    inputRegisters: new Array<number>(size).fill(0),
    holdingRegisters: new Array<number>(size).fill(0),
    protectedHoldingOffsets: [15], // e.g. 40016 protected safety/system word
  };
}

/** Converts 0-based internal offset into standard 1-based reference notation (0xxxx / 1xxxx / 3xxxx / 4xxxx). */
export function formatModbusRefNotation(
  table: 'coils' | 'discreteInputs' | 'inputRegisters' | 'holdingRegisters',
  offset: number
): string {
  const base =
    table === 'coils' ? 1 : table === 'discreteInputs' ? 10001 : table === 'inputRegisters' ? 30001 : 40001;
  return String(base + offset).padStart(5, '0');
}

function bytesToHex(bytes: number[]): string {
  return bytes.map((b) => (b & 0xff).toString(16).padStart(2, '0').toUpperCase()).join(' ');
}

export function serializeModbusTcpAdu(req: ModbusTcpRequest): Uint8Array {
  const pdu: number[] = [req.functionCode & 0xff];
  pdu.push((req.startAddress >> 8) & 0xff, req.startAddress & 0xff);

  if (req.functionCode === 5) {
    const val = req.singleValue ? 0xff00 : 0x0000;
    pdu.push((val >> 8) & 0xff, val & 0xff);
  } else if (req.functionCode === 6) {
    const val = Math.round(Number(req.singleValue ?? 0)) & 0xffff;
    pdu.push((val >> 8) & 0xff, val & 0xff);
  } else {
    const qty = Math.max(1, req.quantity ?? (req.values?.length || 1));
    pdu.push((qty >> 8) & 0xff, qty & 0xff);
    if (req.functionCode === 15) {
      const byteCnt = Math.ceil(qty / 8);
      pdu.push(byteCnt);
      for (let b = 0; b < byteCnt; b++) {
        let octet = 0;
        for (let bit = 0; bit < 8; bit++) {
          const idx = b * 8 + bit;
          if (idx < qty && req.values?.[idx]) octet |= 1 << bit;
        }
        pdu.push(octet);
      }
    } else if (req.functionCode === 16) {
      pdu.push((qty * 2) & 0xff);
      for (let i = 0; i < qty; i++) {
        const w = Math.round(Number(req.values?.[i] ?? 0)) & 0xffff;
        pdu.push((w >> 8) & 0xff, w & 0xff);
      }
    }
  }

  const mbapLen = 1 + pdu.length;
  const adu = [
    (req.transactionId >> 8) & 0xff,
    req.transactionId & 0xff,
    (req.protocolId >> 8) & 0xff,
    req.protocolId & 0xff,
    (mbapLen >> 8) & 0xff,
    mbapLen & 0xff,
    req.unitId & 0xff,
    ...pdu,
  ];
  return new Uint8Array(adu);
}

export function parseModbusTcpAdu(bytes: Uint8Array): { ok: true; req: ModbusTcpRequest } | { ok: false; error: string } {
  if (bytes.length < 12) return { ok: false, error: `Modbus TCP ADU too short (${bytes.length} < 12 bytes).` };
  const transactionId = (bytes[0] << 8) | bytes[1];
  const protocolId = (bytes[2] << 8) | bytes[3];
  const length = (bytes[4] << 8) | bytes[5];
  const unitId = bytes[6];
  const fc = bytes[7];
  if (protocolId !== 0) return { ok: false, error: `Invalid MBAP protocol ID ${protocolId} (expected 0).` };
  if (bytes.length !== 6 + length) return { ok: false, error: `MBAP length mismatch (${bytes.length} vs ${6 + length}).` };
  const startAddress = (bytes[8] << 8) | bytes[9];
  const arg = (bytes[10] << 8) | bytes[11];

  return {
    ok: true,
    req: {
      transactionId,
      protocolId,
      length,
      unitId,
      functionCode: fc,
      startAddress,
      quantity: fc === 5 || fc === 6 ? 1 : arg,
      singleValue: fc === 5 ? arg === 0xff00 : fc === 6 ? arg : undefined,
    },
  };
}

/** Processes a typed Modbus TCP request against a bank, enforcing unit IDs, address ranges, and write ACLs. */
export function executeModbusTcpRequest(
  req: ModbusTcpRequest,
  bank: ModbusRegisterBank | undefined
): ModbusTcpResponse {
  const errResp = (code: ModbusExceptionCode, message: string): ModbusTcpResponse => {
    const excFc = (req.functionCode & 0x7f) | 0x80;
    const bytes = [
      (req.transactionId >> 8) & 0xff,
      req.transactionId & 0xff,
      0,
      0,
      0,
      3,
      req.unitId & 0xff,
      excFc,
      code,
    ];
    return {
      transactionId: req.transactionId,
      protocolId: 0,
      unitId: req.unitId,
      functionCode: excFc,
      isException: true,
      exceptionCode: code,
      exceptionMessage: message,
      rawAduHex: bytesToHex(bytes),
    };
  };

  if (req.protocolId !== 0) return errResp(0x04, 'Unsupported MBAP Protocol ID != 0.');
  if (!bank || req.unitId !== bank.unitId) {
    return errResp(0x0b, `No active Modbus slave responding at Unit ID ${req.unitId}.`);
  }

  const fc = req.functionCode;
  if (![1, 2, 3, 4, 5, 6, 15, 16].includes(fc)) {
    return errResp(0x01, `Unsupported Modbus Function Code FC${String(fc).padStart(2, '0')}.`);
  }

  const addr = req.startAddress;
  const qty = fc === 5 || fc === 6 ? 1 : Math.round(req.quantity ?? 0);

  if (!Number.isInteger(addr) || addr < 0 || !Number.isInteger(qty) || qty < 1 || qty > 125) {
    return errResp(0x03, `Invalid register quantity or address (${addr}, qty=${qty}).`);
  }
  if (addr + qty > bank.size) {
    return errResp(0x02, `Register range [${addr}..${addr + qty - 1}] exceeds bank size ${bank.size}.`);
  }

  // Write permission checks for FC05, FC06, FC15, FC16
  if ([5, 6, 15, 16].includes(fc)) {
    if (req.authorizedWrite === false) {
      return errResp(0x0a, `Unauthorized remote write rejected by device "${bank.deviceId}" security policy.`);
    }
    if ((fc === 6 || fc === 16) && bank.protectedHoldingOffsets) {
      for (let off = addr; off < addr + qty; off++) {
        if (bank.protectedHoldingOffsets.includes(off)) {
          return errResp(0x02, `Holding register ${formatModbusRefNotation('holdingRegisters', off)} is read-protected.`);
        }
      }
    }
  }

  if (fc === 1) {
    const slice = bank.coils.slice(addr, addr + qty);
    return {
      transactionId: req.transactionId,
      protocolId: 0,
      unitId: req.unitId,
      functionCode: 1,
      isException: false,
      boolValues: slice,
      byteCount: Math.ceil(qty / 8),
      rawAduHex: bytesToHex(Array.from(serializeModbusTcpAdu(req))),
    };
  }
  if (fc === 2) {
    const slice = bank.discreteInputs.slice(addr, addr + qty);
    return {
      transactionId: req.transactionId,
      protocolId: 0,
      unitId: req.unitId,
      functionCode: 2,
      isException: false,
      boolValues: slice,
      byteCount: Math.ceil(qty / 8),
      rawAduHex: bytesToHex(Array.from(serializeModbusTcpAdu(req))),
    };
  }
  if (fc === 3) {
    const slice = bank.holdingRegisters.slice(addr, addr + qty);
    return {
      transactionId: req.transactionId,
      protocolId: 0,
      unitId: req.unitId,
      functionCode: 3,
      isException: false,
      registerValues: slice,
      byteCount: qty * 2,
      rawAduHex: bytesToHex(Array.from(serializeModbusTcpAdu(req))),
    };
  }
  if (fc === 4) {
    const slice = bank.inputRegisters.slice(addr, addr + qty);
    return {
      transactionId: req.transactionId,
      protocolId: 0,
      unitId: req.unitId,
      functionCode: 4,
      isException: false,
      registerValues: slice,
      byteCount: qty * 2,
      rawAduHex: bytesToHex(Array.from(serializeModbusTcpAdu(req))),
    };
  }
  if (fc === 5) {
    const b = Boolean(req.singleValue);
    bank.coils[addr] = b;
    return {
      transactionId: req.transactionId,
      protocolId: 0,
      unitId: req.unitId,
      functionCode: 5,
      isException: false,
      boolValues: [b],
      rawAduHex: bytesToHex(Array.from(serializeModbusTcpAdu(req))),
    };
  }
  if (fc === 6) {
    const v = Math.round(Number(req.singleValue ?? 0)) & 0xffff;
    bank.holdingRegisters[addr] = v;
    return {
      transactionId: req.transactionId,
      protocolId: 0,
      unitId: req.unitId,
      functionCode: 6,
      isException: false,
      registerValues: [v],
      rawAduHex: bytesToHex(Array.from(serializeModbusTcpAdu(req))),
    };
  }
  if (fc === 15) {
    const vals = req.values ?? [];
    if (vals.length < qty) return errResp(0x03, 'FC15 coil array shorter than quantity.');
    for (let i = 0; i < qty; i++) bank.coils[addr + i] = Boolean(vals[i]);
    return {
      transactionId: req.transactionId,
      protocolId: 0,
      unitId: req.unitId,
      functionCode: 15,
      isException: false,
      boolValues: bank.coils.slice(addr, addr + qty),
      rawAduHex: bytesToHex(Array.from(serializeModbusTcpAdu(req))),
    };
  }
  // FC16 Write Multiple Holding Registers
  const vals = req.values ?? [];
  if (vals.length < qty) return errResp(0x03, 'FC16 register array shorter than quantity.');
  for (let i = 0; i < qty; i++) {
    bank.holdingRegisters[addr + i] = Math.round(Number(vals[i])) & 0xffff;
  }
  return {
    transactionId: req.transactionId,
    protocolId: 0,
    unitId: req.unitId,
    functionCode: 16,
    isException: false,
    registerValues: bank.holdingRegisters.slice(addr, addr + qty),
    rawAduHex: bytesToHex(Array.from(serializeModbusTcpAdu(req))),
  };
}
