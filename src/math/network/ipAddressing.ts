/**
 * Industrial Network IPv4 Addressing, Subnetting & MAC Metadata Calculator
 * Pure TypeScript — zero React, Zustand, Three.js, or DOM imports.
 */

export interface SubnetInfo {
  valid: boolean;
  ip: string;
  mask: string;
  cidr: number;
  networkAddress: string;
  broadcastAddress: string;
  firstHost: string;
  lastHost: string;
  totalAddresses: number;
  usableHostCount: number;
  error?: string;
}

const IPV4_PART_RE = /^(\d{1,3})\.(\d{1,3})\.(\d{1,3})\.(\d{1,3})$/;
const MAC_RE = /^([0-9A-Fa-f]{2}[:-]){5}[0-9A-Fa-f]{2}$/;

export function parseIpv4ToUint32(ip: string): number | null {
  const m = IPV4_PART_RE.exec(ip.trim());
  if (!m) return null;
  let acc = 0;
  for (let i = 1; i <= 4; i++) {
    const oct = Number(m[i]);
    if (!Number.isInteger(oct) || oct < 0 || oct > 255) return null;
    acc = (acc * 256 + oct) >>> 0;
  }
  return acc;
}

export function uint32ToIpv4(val: number): string {
  const u = val >>> 0;
  return `${(u >>> 24) & 0xff}.${(u >>> 16) & 0xff}.${(u >>> 8) & 0xff}.${u & 0xff}`;
}

export function isValidMacAddress(mac: string): boolean {
  return MAC_RE.test(mac.trim());
}

/** Validates contiguous MSB-first IPv4 subnet mask and returns prefix length [0..32]. */
export function getSubnetCidr(mask: string): number | null {
  const u = parseIpv4ToUint32(mask);
  if (u === null) return null;
  // Valid mask inverted plus 1 must be a power of two (all 1s followed by all 0s)
  const inv = (~u) >>> 0;
  if (((inv + 1) & inv) !== 0) return null;
  let cidr = 0;
  let cur = u;
  while ((cur & 0x80000000) !== 0 && cidr < 32) {
    cidr++;
    cur = (cur << 1) >>> 0;
  }
  return cidr;
}

export function cidrToMask(cidr: number): string {
  const c = Math.max(0, Math.min(32, Math.round(cidr)));
  if (c === 0) return '0.0.0.0';
  const mask = (0xffffffff << (32 - c)) >>> 0;
  return uint32ToIpv4(mask);
}

export function computeSubnetInfo(ip: string, mask: string): SubnetInfo {
  const ipNum = parseIpv4ToUint32(ip);
  const cidr = getSubnetCidr(mask);
  const maskNum = parseIpv4ToUint32(mask);
  if (ipNum === null) {
    return {
      valid: false,
      ip,
      mask,
      cidr: 0,
      networkAddress: '',
      broadcastAddress: '',
      firstHost: '',
      lastHost: '',
      totalAddresses: 0,
      usableHostCount: 0,
      error: `Invalid IPv4 address "${ip}".`,
    };
  }
  if (cidr === null || maskNum === null) {
    return {
      valid: false,
      ip,
      mask,
      cidr: 0,
      networkAddress: '',
      broadcastAddress: '',
      firstHost: '',
      lastHost: '',
      totalAddresses: 0,
      usableHostCount: 0,
      error: `Invalid non-contiguous subnet mask "${mask}".`,
    };
  }

  const net = (ipNum & maskNum) >>> 0;
  const bcast = (net | (~maskNum >>> 0)) >>> 0;
  const total = Math.pow(2, 32 - cidr);
  const usable = cidr >= 31 ? 0 : Math.max(0, total - 2);
  const firstHost = cidr >= 31 ? net : (net + 1) >>> 0;
  const lastHost = cidr >= 31 ? bcast : (bcast - 1) >>> 0;

  return {
    valid: true,
    ip: uint32ToIpv4(ipNum),
    mask: uint32ToIpv4(maskNum),
    cidr,
    networkAddress: uint32ToIpv4(net),
    broadcastAddress: uint32ToIpv4(bcast),
    firstHost: uint32ToIpv4(firstHost),
    lastHost: uint32ToIpv4(lastHost),
    totalAddresses: total,
    usableHostCount: usable,
  };
}

export function areSameSubnet(ipA: string, ipB: string, mask: string): boolean {
  const a = parseIpv4ToUint32(ipA);
  const b = parseIpv4ToUint32(ipB);
  const m = parseIpv4ToUint32(mask);
  if (a === null || b === null || m === null || getSubnetCidr(mask) === null) return false;
  return ((a & m) >>> 0) === ((b & m) >>> 0);
}

export function isValidGatewayForHost(hostIp: string, mask: string, gatewayIp: string): boolean {
  if (!gatewayIp.trim()) return true; // Local isolated segment without gateway allowed
  if (gatewayIp.trim() === hostIp.trim()) return false;
  return areSameSubnet(hostIp, gatewayIp, mask);
}
