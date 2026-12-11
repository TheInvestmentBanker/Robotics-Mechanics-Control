/**
 * Deterministic Seeded PRNG (Mulberry32)
 * Zero dependencies — guarantees reproducible factory simulation runs from identical seeds.
 */

export interface SeededPrng {
  next: () => number;
  nextRange: (min: number, max: number) => number;
  chance: (probability: number) => boolean;
}

export function createSeededPrng(seed: number): SeededPrng {
  let a = (seed >>> 0) || 1;
  const next = () => {
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  return {
    next,
    nextRange: (min: number, max: number) => min + next() * (max - min),
    chance: (probability: number) => next() < Math.max(0, Math.min(1, probability)),
  };
}
