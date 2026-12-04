/**
 * Classical Local Computer Vision Image Processing Engine
 * Pure TypeScript, typed-array buffers only (zero DOM/HTMLCanvasElement/React/Three.js imports).
 *
 * Includes:
 * - Grayscale conversion, channel extraction, brightness/contrast adjustment
 * - 3x3 Gaussian blur & 3x3 median filtering
 * - Binary thresholding & O(W*H) integral-image adaptive thresholding
 * - Sobel edge magnitude & Canny-style gradient NMS + double threshold
 * - Exact RGB <-> HSV conversion & hue-wraparound segmentation masks
 * - Pure-TS deterministic synthetic pinhole rasterizer (for headless tests & depth Z-buffer truth)
 */

import { CameraIntrinsics, projectWorldPointToImage } from './camera';
import { Mat4, Vec3 } from './matrix';

export interface ImageBufferRGBA {
  width: number;
  height: number;
  data: Uint8ClampedArray; // length = width * height * 4 (RGBA)
}

export interface GrayImage {
  width: number;
  height: number;
  data: Uint8Array; // length = width * height
}

export interface BinaryMask {
  width: number;
  height: number;
  data: Uint8Array; // 0 or 255, length = width * height
}

export interface HsvSegmentationParams {
  hueMinDeg: number; // [0, 360] (supports wraparound when hueMinDeg > hueMaxDeg!)
  hueMaxDeg: number; // [0, 360]
  satMin: number; // [0, 1]
  valMin: number; // [0, 1]
}

export interface SyntheticSceneShape {
  id: string;
  label: string;
  kind: 'sphere' | 'box' | 'cylinder';
  center: Vec3;
  size: Vec3; // radius for sphere; [hx, hy, hz] for box; [r, r, h/2] for cylinder
  rgb: [number, number, number];
}

export function createImageBuffer(width: number, height: number, fillRgba?: [number, number, number, number]): ImageBufferRGBA {
  const w = Math.max(1, Math.round(width));
  const h = Math.max(1, Math.round(height));
  const data = new Uint8ClampedArray(w * h * 4);
  if (fillRgba) {
    for (let i = 0; i < w * h; i++) {
      data[i * 4] = fillRgba[0];
      data[i * 4 + 1] = fillRgba[1];
      data[i * 4 + 2] = fillRgba[2];
      data[i * 4 + 3] = fillRgba[3];
    }
  }
  return { width: w, height: h, data };
}

export function toGrayscale(img: ImageBufferRGBA): GrayImage {
  const out = new Uint8Array(img.width * img.height);
  const d = img.data;
  for (let i = 0, p = 0; i < out.length; i++, p += 4) {
    out[i] = Math.round(0.299 * d[p] + 0.587 * d[p + 1] + 0.114 * d[p + 2]);
  }
  return { width: img.width, height: img.height, data: out };
}

export function grayToRgba(gray: GrayImage): ImageBufferRGBA {
  const out = new Uint8ClampedArray(gray.width * gray.height * 4);
  for (let i = 0, p = 0; i < gray.data.length; i++, p += 4) {
    const v = gray.data[i];
    out[p] = v;
    out[p + 1] = v;
    out[p + 2] = v;
    out[p + 3] = 255;
  }
  return { width: gray.width, height: gray.height, data: out };
}

export function extractRgbChannel(img: ImageBufferRGBA, channel: 'r' | 'g' | 'b'): GrayImage {
  const offset = channel === 'r' ? 0 : channel === 'g' ? 1 : 2;
  const out = new Uint8Array(img.width * img.height);
  for (let i = 0; i < out.length; i++) {
    out[i] = img.data[i * 4 + offset];
  }
  return { width: img.width, height: img.height, data: out };
}

export function adjustBrightnessContrast(
  img: ImageBufferRGBA,
  brightnessDelta: number,
  contrastScale: number
): ImageBufferRGBA {
  const out = new Uint8ClampedArray(img.data.length);
  const c = Math.max(0.1, Math.min(4.0, contrastScale));
  const b = Math.max(-200, Math.min(200, brightnessDelta));
  for (let i = 0; i < img.data.length; i += 4) {
    out[i] = Math.max(0, Math.min(255, Math.round((img.data[i] - 128) * c + 128 + b)));
    out[i + 1] = Math.max(0, Math.min(255, Math.round((img.data[i + 1] - 128) * c + 128 + b)));
    out[i + 2] = Math.max(0, Math.min(255, Math.round((img.data[i + 2] - 128) * c + 128 + b)));
    out[i + 3] = 255;
  }
  return { width: img.width, height: img.height, data: out };
}

/** Separable 3x3 Gaussian smoothing ([1, 2, 1] / 4 kernel). */
export function gaussianBlurGray(gray: GrayImage): GrayImage {
  const { width: w, height: h, data: src } = gray;
  const tmp = new Float32Array(w * h);
  const dst = new Uint8Array(w * h);

  for (let y = 0; y < h; y++) {
    const row = y * w;
    for (let x = 0; x < w; x++) {
      const xm = x > 0 ? x - 1 : 0;
      const xp = x < w - 1 ? x + 1 : w - 1;
      tmp[row + x] = 0.25 * src[row + xm] + 0.5 * src[row + x] + 0.25 * src[row + xp];
    }
  }
  for (let y = 0; y < h; y++) {
    const ym = (y > 0 ? y - 1 : 0) * w;
    const y0 = y * w;
    const yp = (y < h - 1 ? y + 1 : h - 1) * w;
    for (let x = 0; x < w; x++) {
      dst[y0 + x] = Math.round(0.25 * tmp[ym + x] + 0.5 * tmp[y0 + x] + 0.25 * tmp[yp + x]);
    }
  }
  return { width: w, height: h, data: dst };
}

/** 3x3 Median filter suppressing salt-and-pepper pixel impulses. */
export function medianFilterGray(gray: GrayImage): GrayImage {
  const { width: w, height: h, data: src } = gray;
  const dst = new Uint8Array(w * h);
  const win = new Uint8Array(9);

  for (let y = 0; y < h; y++) {
    for (let x = 0; x < w; x++) {
      let k = 0;
      for (let dy = -1; dy <= 1; dy++) {
        const yy = Math.max(0, Math.min(h - 1, y + dy));
        for (let dx = -1; dx <= 1; dx++) {
          const xx = Math.max(0, Math.min(w - 1, x + dx));
          win[k++] = src[yy * w + xx];
        }
      }
      win.sort();
      dst[y * w + x] = win[4];
    }
  }
  return { width: w, height: h, data: dst };
}

export function binaryThresholdGray(gray: GrayImage, threshold: number): BinaryMask {
  const t = Math.max(0, Math.min(255, threshold));
  const out = new Uint8Array(gray.data.length);
  for (let i = 0; i < gray.data.length; i++) {
    out[i] = gray.data[i] >= t ? 255 : 0;
  }
  return { width: gray.width, height: gray.height, data: out };
}

/** Adaptive local-mean thresholding using an integral summed-area table in O(W*H). */
export function adaptiveThresholdGray(gray: GrayImage, radius = 4, offsetC = 8): BinaryMask {
  const { width: w, height: h, data: src } = gray;
  const r = Math.max(1, Math.min(16, Math.round(radius)));
  const stride = w + 1;
  const sat = new Float64Array((w + 1) * (h + 1));

  for (let y = 1; y <= h; y++) {
    let rowSum = 0;
    for (let x = 1; x <= w; x++) {
      rowSum += src[(y - 1) * w + (x - 1)];
      sat[y * stride + x] = sat[(y - 1) * stride + x] + rowSum;
    }
  }

  const out = new Uint8Array(w * h);
  for (let y = 0; y < h; y++) {
    const y1 = Math.max(0, y - r);
    const y2 = Math.min(h - 1, y + r);
    for (let x = 0; x < w; x++) {
      const x1 = Math.max(0, x - r);
      const x2 = Math.min(w - 1, x + r);
      const area = (x2 - x1 + 1) * (y2 - y1 + 1);
      const sum =
        sat[(y2 + 1) * stride + (x2 + 1)] -
        sat[y1 * stride + (x2 + 1)] -
        sat[(y2 + 1) * stride + x1] +
        sat[y1 * stride + x1];
      const localMean = sum / area;
      out[y * w + x] = src[y * w + x] >= localMean - offsetC ? 255 : 0;
    }
  }
  return { width: w, height: h, data: out };
}

/** Computes Sobel gradient magnitude (0..255) and directional gradients. */
export function sobelEdgesGray(gray: GrayImage): {
  magnitude: GrayImage;
  gx: Float32Array;
  gy: Float32Array;
} {
  const { width: w, height: h, data: s } = gray;
  const mag = new Uint8Array(w * h);
  const gx = new Float32Array(w * h);
  const gy = new Float32Array(w * h);

  for (let y = 1; y < h - 1; y++) {
    for (let x = 1; x < w - 1; x++) {
      const i = y * w + x;
      const sx =
        -s[(y - 1) * w + (x - 1)] + s[(y - 1) * w + (x + 1)] -
        2 * s[y * w + (x - 1)] + 2 * s[y * w + (x + 1)] -
        s[(y + 1) * w + (x - 1)] + s[(y + 1) * w + (x + 1)];
      const sy =
        -s[(y - 1) * w + (x - 1)] - 2 * s[(y - 1) * w + x] - s[(y - 1) * w + (x + 1)] +
        s[(y + 1) * w + (x - 1)] + 2 * s[(y + 1) * w + x] + s[(y + 1) * w + (x + 1)];
      gx[i] = sx;
      gy[i] = sy;
      mag[i] = Math.min(255, Math.round(Math.hypot(sx, sy) * 0.25));
    }
  }
  return { magnitude: { width: w, height: h, data: mag }, gx, gy };
}

/** Canny-style pipeline: Gaussian smooth -> Sobel -> Non-Maximum Suppression -> hysteresis edges. */
export function cannyStyleEdges(gray: GrayImage, lowThresh = 24, highThresh = 64): BinaryMask {
  const smooth = gaussianBlurGray(gray);
  const { magnitude, gx, gy } = sobelEdgesGray(smooth);
  const { width: w, height: h, data: m } = magnitude;
  const nms = new Uint8Array(w * h);

  for (let y = 1; y < h - 1; y++) {
    for (let x = 1; x < w - 1; x++) {
      const i = y * w + x;
      const v = m[i];
      if (v < lowThresh) continue;
      let ang = (Math.atan2(gy[i], gx[i]) * 180) / Math.PI;
      if (ang < 0) ang += 180;
      let q = 0;
      let r = 0;
      if (ang < 22.5 || ang >= 157.5) {
        q = m[i + 1];
        r = m[i - 1];
      } else if (ang < 67.5) {
        q = m[(y + 1) * w + (x - 1)];
        r = m[(y - 1) * w + (x + 1)];
      } else if (ang < 112.5) {
        q = m[(y + 1) * w + x];
        r = m[(y - 1) * w + x];
      } else {
        q = m[(y - 1) * w + (x - 1)];
        r = m[(y + 1) * w + (x + 1)];
      }
      if (v >= q && v >= r) {
        nms[i] = v >= highThresh ? 255 : 128;
      }
    }
  }

  // Hysteresis pass: promote weak (128) adjacent to strong (255)
  const out = new Uint8Array(w * h);
  for (let y = 1; y < h - 1; y++) {
    for (let x = 1; x < w - 1; x++) {
      const i = y * w + x;
      if (nms[i] === 255) {
        out[i] = 255;
      } else if (nms[i] === 128) {
        let hasStrong = false;
        for (let dy = -1; dy <= 1 && !hasStrong; dy++) {
          for (let dx = -1; dx <= 1; dx++) {
            if (nms[(y + dy) * w + (x + dx)] === 255) {
              hasStrong = true;
              break;
            }
          }
        }
        if (hasStrong) out[i] = 255;
      }
    }
  }
  return { width: w, height: h, data: out };
}

/** Converts RGB [0..255] to HSV: h in [0, 360), s in [0, 1], v in [0, 1]. */
export function rgbToHsv(r: number, g: number, b: number): { h: number; s: number; v: number } {
  const rn = r / 255;
  const gn = g / 255;
  const bn = b / 255;
  const cMax = Math.max(rn, gn, bn);
  const cMin = Math.min(rn, gn, bn);
  const delta = cMax - cMin;

  let h = 0;
  if (delta > 1e-6) {
    if (cMax === rn) h = 60 * (((gn - bn) / delta) % 6);
    else if (cMax === gn) h = 60 * ((bn - rn) / delta + 2);
    else h = 60 * ((rn - gn) / delta + 4);
  }
  if (h < 0) h += 360;

  const s = cMax > 1e-6 ? delta / cMax : 0;
  return { h, s, v: cMax };
}

/** Segments RGBA pixels inside HSV bounds (handling red hue wraparound when hueMinDeg > hueMaxDeg). */
export function segmentHsvColor(img: ImageBufferRGBA, params: HsvSegmentationParams): BinaryMask {
  const hMin = ((params.hueMinDeg % 360) + 360) % 360;
  const hMax = ((params.hueMaxDeg % 360) + 360) % 360;
  const wraps = hMin > hMax;
  const out = new Uint8Array(img.width * img.height);
  const d = img.data;

  for (let i = 0, p = 0; i < out.length; i++, p += 4) {
    const { h, s, v } = rgbToHsv(d[p], d[p + 1], d[p + 2]);
    if (s < params.satMin || v < params.valMin) continue;
    const hueMatch = wraps ? h >= hMin || h <= hMax : h >= hMin && h <= hMax;
    if (hueMatch) out[i] = 255;
  }
  return { width: img.width, height: img.height, data: out };
}

/**
 * Pure-TS deterministic synthetic pinhole rasterizer for known 3D scene shapes.
 * Renders colored objects cleanly onto an RGBA image + exact optical depth map (m).
 */
export function renderSyntheticCameraScene(
  intrinsics: CameraIntrinsics,
  T_W_C: Mat4,
  shapes: SyntheticSceneShape[]
): { rgba: ImageBufferRGBA; depthBuffer: Float32Array } {
  const w = Math.max(16, Math.round(intrinsics.width));
  const h = Math.max(16, Math.round(intrinsics.height));
  const rgba = createImageBuffer(w, h, [14, 20, 30, 255]);
  const depthBuffer = new Float32Array(w * h).fill(Infinity);

  // Subtle floor horizon gradient
  for (let y = 0; y < h; y++) {
    const shade = Math.round(14 + (y / h) * 14);
    for (let x = 0; x < w; x++) {
      const p = (y * w + x) * 4;
      rgba.data[p] = shade;
      rgba.data[p + 1] = shade + 6;
      rgba.data[p + 2] = shade + 14;
      rgba.data[p + 3] = 255;
    }
  }

  for (const sh of shapes) {
    const proj = projectWorldPointToImage(sh.center, intrinsics, T_W_C);
    if (!proj.valid || proj.depthZ <= intrinsics.near) continue;
    const halfW = (Math.max(sh.size[0], sh.size[1]) / proj.depthZ) * intrinsics.fx;
    const halfH = (Math.max(sh.size[1], sh.size[2]) / proj.depthZ) * intrinsics.fy;

    const minX = Math.max(0, Math.floor(proj.u - halfW));
    const maxX = Math.min(w - 1, Math.ceil(proj.u + halfW));
    const minY = Math.max(0, Math.floor(proj.v - halfH));
    const maxY = Math.min(h - 1, Math.ceil(proj.v + halfH));

    for (let py = minY; py <= maxY; py++) {
      for (let px = minX; px <= maxX; px++) {
        if (sh.kind === 'sphere' || sh.kind === 'cylinder') {
          const rx = (px - proj.u) / Math.max(1e-3, halfW);
          const ry = (py - proj.v) / Math.max(1e-3, halfH);
          if (sh.kind === 'sphere' && rx * rx + ry * ry > 1.0) continue;
        }
        const idx = py * w + px;
        if (proj.depthZ < depthBuffer[idx]) {
          depthBuffer[idx] = proj.depthZ;
          const o = idx * 4;
          rgba.data[o] = sh.rgb[0];
          rgba.data[o + 1] = sh.rgb[1];
          rgba.data[o + 2] = sh.rgb[2];
          rgba.data[o + 3] = 255;
        }
      }
    }
  }

  return { rgba, depthBuffer };
}
