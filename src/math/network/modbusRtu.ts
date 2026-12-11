/**
 * Educational Modbus RTU Serial Frame Simulator & Standard CRC-16 (0xA001)
 * Pure TypeScript — reuses Modbus register bank with explicit serial framing approximations.
 * Note: Simulated serial link — NO physical COM/RS-485 UART connectivity.
 */

import {
  executeModbusTcpRequest,
  ModbusFunctionCode,
  ModbusRegisterBank,
  ModbusTcpResponse,
} from './modbusTcp';

export interface SerialPortConfig {
  baudRate: 9600 | 19200 | 38400 | 57600 | 115200;
  dataBits: 8;
  parity: 'none' | 'even' | 'odd';
  stopBits: 1 | 2;
  timeoutMs: number;
}

export interface ModbusRtuFrame {
  slaveAddress: number; // 1..247
  functionCode: number;
  pduData: number[];
  crc16: number; // Little-endian Lo, Hi at end of frame
  rawBytes: number[];
  hexString: string;
  interFrameSilenceMs: number; // T3.5 approximation
  txTimeMs: number;
}

export interface ModbusRtuVerification {
  valid: boolean;
  crcExpected: number;
  crcReceived: number;
  error?: string;
}

/** Standard Modbus RTU CRC-16/MODBUS (poly 0x8005 reflected 0xA001, init 0xFFFF). */
export function computeModbusCrc16(bytes: number[] | Uint8Array): number {
  let crc = 0xffff;
  for (let i = 0; i < bytes.length; i++) {
    crc ^= bytes[i] & 0xff;
    for (let bit = 0; bit < 8; bit++) {
      if ((crc & 0x0001) !== 0) {
        crc = ((crc >> 1) ^ 0xa001) & 0xffff;
      } else {
        crc = (crc >> 1) & 0xffff;
      }
    }
  }
  return crc & 0xffff;
}

export function estimateSerialTimingMs(
  frameBytesLen: number,
  cfg: SerialPortConfig
): { interFrameSilenceMs: number; txTimeMs: number } {
  const parityBits = cfg.parity === 'none' ? 0 : 1;
  const bitsPerChar = 1 + cfg.dataBits + parityBits + cfg.stopBits; // start + data + parity + stop
  const charTimeMs = (bitsPerChar / cfg.baudRate) * 1000;
  // Standard Modbus RTU T3.5 specification: 3.5 char times (capped minimum 1.75ms above 19200 baud)
  const t35 = cfg.baudRate > 19200 ? 1.75 : 3.5 * charTimeMs;
  const txTimeMs = frameBytesLen * charTimeMs;
  return { interFrameSilenceMs: t35, txTimeMs };
}

export function buildModbusRtuFrame(params: {
  slaveAddress: number;
  functionCode: ModbusFunctionCode | number;
  startAddress: number;
  quantityOrValue: number;
  serialConfig?: SerialPortConfig;
}): ModbusRtuFrame {
  const cfg: SerialPortConfig = params.serialConfig ?? {
    baudRate: 19200,
    dataBits: 8,
    parity: 'even',
    stopBits: 1,
    timeoutMs: 250,
  };
  const payload = [
    params.slaveAddress & 0xff,
    params.functionCode & 0xff,
    (params.startAddress >> 8) & 0xff,
    params.startAddress & 0xff,
    (params.quantityOrValue >> 8) & 0xff,
    params.quantityOrValue & 0xff,
  ];
  const crc16 = computeModbusCrc16(payload);
  const crcLo = crc16 & 0xff;
  const crcHi = (crc16 >> 8) & 0xff;
  const rawBytes = [...payload, crcLo, crcHi];
  const timing = estimateSerialTimingMs(rawBytes.length, cfg);

  return {
    slaveAddress: params.slaveAddress,
    functionCode: params.functionCode,
    pduData: payload.slice(2),
    crc16,
    rawBytes,
    hexString: rawBytes.map((b) => b.toString(16).padStart(2, '0').toUpperCase()).join(' '),
    interFrameSilenceMs: timing.interFrameSilenceMs,
    txTimeMs: timing.txTimeMs,
  };
}

export function verifyModbusRtuFrame(rawBytes: number[]): ModbusRtuVerification {
  if (rawBytes.length < 4) {
    return { valid: false, crcExpected: 0, crcReceived: 0, error: 'RTU frame shorter than minimum 4 bytes.' };
  }
  const slave = rawBytes[0];
  if (slave < 1 || slave > 247) {
    return { valid: false, crcExpected: 0, crcReceived: 0, error: `Invalid unicast slave address ${slave} (expected 1..247).` };
  }
  const body = rawBytes.slice(0, rawBytes.length - 2);
  const crcExpected = computeModbusCrc16(body);
  const crcReceived = (rawBytes[rawBytes.length - 2] & 0xff) | ((rawBytes[rawBytes.length - 1] & 0xff) << 8);
  if (crcExpected !== crcReceived) {
    return {
      valid: false,
      crcExpected,
      crcReceived,
      error: `CRC-16 mismatch: expected 0x${crcExpected.toString(16).toUpperCase()}, got 0x${crcReceived.toString(16).toUpperCase()}.`,
    };
  }
  return { valid: true, crcExpected, crcReceived };
}

export function executeModbusRtuFrame(
  rawBytes: number[],
  bank: ModbusRegisterBank | undefined,
  cfg: SerialPortConfig,
  corruptCrcTest = false
): {
  frameCheck: ModbusRtuVerification;
  timedOut: boolean;
  response: ModbusTcpResponse | null;
  timingMs: { interFrameSilenceMs: number; txTimeMs: number };
} {
  const bytes = [...rawBytes];
  if (corruptCrcTest && bytes.length >= 4) {
    bytes[bytes.length - 1] ^= 0xff;
  }
  const timingMs = estimateSerialTimingMs(bytes.length, cfg);
  const frameCheck = verifyModbusRtuFrame(bytes);
  if (!frameCheck.valid) {
    return { frameCheck, timedOut: false, response: null, timingMs };
  }
  if (!bank || bytes[0] !== bank.unitId) {
    return {
      frameCheck: { ...frameCheck, valid: false, error: `Slave ${bytes[0]} failed to respond within ${cfg.timeoutMs} ms timeout.` },
      timedOut: true,
      response: null,
      timingMs,
    };
  }
  const fc = bytes[1];
  const startAddress = (bytes[2] << 8) | bytes[3];
  const arg = (bytes[4] << 8) | bytes[5];
  const response = executeModbusTcpRequest(
    {
      transactionId: 1,
      protocolId: 0,
      length: 6,
      unitId: bytes[0],
      functionCode: fc,
      startAddress,
      quantity: fc === 5 || fc === 6 ? 1 : arg,
      singleValue: fc === 5 ? arg === 0xff00 : fc === 6 ? arg : undefined,
      authorizedWrite: true,
    },
    bank
  );
  return { frameCheck, timedOut: false, response, timingMs };
}
