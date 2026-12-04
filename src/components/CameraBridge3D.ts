import * as THREE from 'three';
import {
  DEFAULT_ASSEMBLY_COMPONENTS,
  DEFAULT_ASSEMBLY_REGIONS,
} from '../math/assembly';
import { CameraIntrinsics } from '../math/camera';
import type { ImageBufferRGBA, BinaryMask } from '../math/imageProcessing';
import { Mat4, RAD2DEG, Vec3 } from '../math/matrix';

export interface AssemblyVisionViewportController {
  captureCameraFrame: (T_W_C: Mat4, intrinsics: CameraIntrinsics) => ImageBufferRGBA | null;
  updateFrame: (params: {
    showAssemblyWorkstation: boolean;
    showCameraFrustum: boolean;
    cameraWorldPose: Mat4;
    cameraIntrinsics: CameraIntrinsics;
    partPositions: Record<string, Vec3>;
    mobileSceneVisible: boolean;
    camAttachedToEE: boolean;
    eeWorldMat4?: Mat4;
  }) => void;
  dispose: () => void;
}

const _camPosW = new THREE.Vector3();
const _camTargetW = new THREE.Vector3();
const _camUpW = new THREE.Vector3();
const _frustMat = new THREE.Matrix4();
const _frustScale = new THREE.Vector3();

/** Helper to paint an ImageBufferRGBA cleanly onto an HTMLCanvasElement. */
export function drawImageBufferToCanvas(canvas: HTMLCanvasElement | null, buf: ImageBufferRGBA | null) {
  if (!canvas || !buf) return;
  if (canvas.width !== buf.width || canvas.height !== buf.height) {
    canvas.width = buf.width;
    canvas.height = buf.height;
  }
  const ctx = canvas.getContext('2d');
  if (!ctx) return;
  const imgData = ctx.createImageData(buf.width, buf.height);
  imgData.data.set(buf.data);
  ctx.putImageData(imgData, 0, 0);
}

/** Paints a grayscale or binary Uint8Array onto an HTMLCanvasElement. */
export function drawMaskToCanvas(
  canvas: HTMLCanvasElement | null,
  mask: BinaryMask | { width: number; height: number; data: Uint8Array },
  tintRgb: [number, number, number] = [34, 211, 238]
) {
  if (!canvas) return;
  if (canvas.width !== mask.width || canvas.height !== mask.height) {
    canvas.width = mask.width;
    canvas.height = mask.height;
  }
  const ctx = canvas.getContext('2d');
  if (!ctx) return;
  const imgData = ctx.createImageData(mask.width, mask.height);
  const out = imgData.data;
  for (let i = 0; i < mask.data.length; i++) {
    const v = mask.data[i];
    const p = i * 4;
    if (tintRgb[0] === 255 && tintRgb[1] === 255 && tintRgb[2] === 255) {
      out[p] = v;
      out[p + 1] = v;
      out[p + 2] = v;
    } else {
      out[p] = Math.round((v / 255) * tintRgb[0]);
      out[p + 1] = Math.round((v / 255) * tintRgb[1]);
      out[p + 2] = Math.round((v / 255) * tintRgb[2]);
    }
    out[p + 3] = 255;
  }
  ctx.putImageData(imgData, 0, 0);
}

export function createAssemblyVisionController(
  scene: THREE.Scene,
  renderer: THREE.WebGLRenderer
): AssemblyVisionViewportController {
  // Floor-referenced World {W} group (Z_W up -> RotX(-pi/2))
  const worldRoot = new THREE.Group();
  worldRoot.rotation.x = -Math.PI / 2;
  scene.add(worldRoot);

  const stationGroup = new THREE.Group();
  stationGroup.visible = false;
  worldRoot.add(stationGroup);

  const matsToDispose: THREE.Material[] = [];

  // Target bin pads
  for (const reg of DEFAULT_ASSEMBLY_REGIONS) {
    const geo = new THREE.BoxGeometry(reg.halfExtents[0] * 2, reg.halfExtents[1] * 2, 0.02);
    const mat = new THREE.MeshStandardMaterial({
      color: reg.expectedColor === 'red' ? 0x991b1b : 0x0e7490,
      roughness: 0.65,
      metalness: 0.2,
    });
    matsToDispose.push(mat);
    const mesh = new THREE.Mesh(geo, mat);
    mesh.position.set(reg.center[0], reg.center[1], 0.01);
    stationGroup.add(mesh);
  }

  // Colored assembly blocks
  const partMeshes: Record<string, THREE.Mesh> = {};
  for (const part of DEFAULT_ASSEMBLY_COMPONENTS) {
    const geo = new THREE.BoxGeometry(part.size[0] * 2, part.size[1] * 2, part.size[2] * 2);
    const mat = new THREE.MeshStandardMaterial({
      color: new THREE.Color(part.rgb[0] / 255, part.rgb[1] / 255, part.rgb[2] / 255),
      roughness: 0.35,
      metalness: 0.15,
    });
    matsToDispose.push(mat);
    const mesh = new THREE.Mesh(geo, mat);
    mesh.position.set(part.initialPos[0], part.initialPos[1], part.initialPos[2]);
    stationGroup.add(mesh);
    partMeshes[part.id] = mesh;
  }

  // Virtual camera frustum wireframe indicator in World {W}
  const frustumGroup = new THREE.Group();
  frustumGroup.visible = false;
  worldRoot.add(frustumGroup);

  const camBodyMat = new THREE.MeshStandardMaterial({ color: 0x0ea5e9, roughness: 0.35, metalness: 0.6 });
  const camBodyMesh = new THREE.Mesh(new THREE.BoxGeometry(0.09, 0.07, 0.12), camBodyMat);
  const frustumVerts = new Float32Array([
    0, 0, 0, -0.18, -0.13, 0.42,
    0, 0, 0,  0.18, -0.13, 0.42,
    0, 0, 0,  0.18,  0.13, 0.42,
    0, 0, 0, -0.18,  0.13, 0.42,
    -0.18, -0.13, 0.42, 0.18, -0.13, 0.42,
    0.18, -0.13, 0.42, 0.18, 0.13, 0.42,
    0.18, 0.13, 0.42, -0.18, 0.13, 0.42,
    -0.18, 0.13, 0.42, -0.18, -0.13, 0.42,
  ]);
  const frustGeo = new THREE.BufferGeometry();
  frustGeo.setAttribute('position', new THREE.BufferAttribute(frustumVerts, 3));
  const frustMat = new THREE.LineBasicMaterial({ color: 0x38bdf8 });
  const frustLines = new THREE.LineSegments(frustGeo, frustMat);
  frustumGroup.add(camBodyMesh, frustLines);
  matsToDispose.push(camBodyMat, frustMat);

  // Offscreen WebGL render target & synthetic perspective camera
  let rtWidth = 160;
  let rtHeight = 120;
  let renderTarget = new THREE.WebGLRenderTarget(rtWidth, rtHeight);
  let readBuf = new Uint8Array(rtWidth * rtHeight * 4);
  const virtualCam = new THREE.PerspectiveCamera(58, rtWidth / rtHeight, 0.05, 16);

  function ensureTargetSize(w: number, h: number) {
    if (w === rtWidth && h === rtHeight) return;
    rtWidth = w;
    rtHeight = h;
    renderTarget.dispose();
    renderTarget = new THREE.WebGLRenderTarget(w, h);
    readBuf = new Uint8Array(w * h * 4);
  }

  function captureCameraFrame(T_W_C: Mat4, intrinsics: CameraIntrinsics): ImageBufferRGBA | null {
    const w = Math.max(32, Math.min(320, Math.round(intrinsics.width)));
    const h = Math.max(24, Math.min(240, Math.round(intrinsics.height)));
    ensureTargetSize(w, h);

    const fovY = 2 * Math.atan(0.5 * h / Math.max(1, intrinsics.fy)) * RAD2DEG;
    virtualCam.fov = Math.max(15, Math.min(130, fovY));
    virtualCam.aspect = w / h;
    virtualCam.near = Math.max(0.02, intrinsics.near);
    virtualCam.far = Math.max(virtualCam.near + 0.5, intrinsics.far);
    virtualCam.updateProjectionMatrix();

    // Map optical frame {C} (+Z_c forward, -Y_c up) inside Z-up World into Three.js Y-up space
    // worldRoot has rotation.x = -pi/2: (x_W, y_W, z_W) -> (x_W, z_W, -y_W)
    const cxW = T_W_C[0][3];
    const cyW = T_W_C[1][3];
    const czW = T_W_C[2][3];
    const zxW = T_W_C[0][2];
    const zyW = T_W_C[1][2];
    const zzW = T_W_C[2][2];
    const yxW = -T_W_C[0][1]; // image UP is -Y_c
    const yyW = -T_W_C[1][1];
    const yzW = -T_W_C[2][1];

    _camPosW.set(cxW, czW, -cyW);
    _camTargetW.set(cxW + zxW, czW + zzW, -(cyW + zyW));
    _camUpW.set(yxW, yzW, -yyW).normalize();

    virtualCam.position.copy(_camPosW);
    virtualCam.up.copy(_camUpW);
    virtualCam.lookAt(_camTargetW);
    virtualCam.updateMatrixWorld(true);

    const wasVisible = frustumGroup.visible;
    frustumGroup.visible = false; // Don't capture camera's own wireframe inside its image

    const prevTarget = renderer.getRenderTarget();
    try {
      renderer.setRenderTarget(renderTarget);
      renderer.clear();
      renderer.render(scene, virtualCam);
      renderer.readRenderTargetPixels(renderTarget, 0, 0, w, h, readBuf);
    } catch {
      renderer.setRenderTarget(prevTarget);
      frustumGroup.visible = wasVisible;
      return null;
    }
    renderer.setRenderTarget(prevTarget);
    frustumGroup.visible = wasVisible;

    // Flip WebGL bottom-up rows into optical top-down RGBA buffer
    const flipped = new Uint8ClampedArray(w * h * 4);
    for (let y = 0; y < h; y++) {
      const srcRow = (h - 1 - y) * w * 4;
      const dstRow = y * w * 4;
      for (let x = 0; x < w * 4; x++) {
        flipped[dstRow + x] = readBuf[srcRow + x];
      }
    }

    return { width: w, height: h, data: flipped };
  }

  function updateFrame(params: Parameters<AssemblyVisionViewportController['updateFrame']>[0]) {
    stationGroup.visible = params.showAssemblyWorkstation;
    if (params.showAssemblyWorkstation) {
      for (const part of DEFAULT_ASSEMBLY_COMPONENTS) {
        const m = partMeshes[part.id];
        const p = params.partPositions[part.id] ?? part.initialPos;
        if (m) m.position.set(p[0], p[1], p[2]);
      }
    }

    frustumGroup.visible = params.showCameraFrustum;
    if (params.showCameraFrustum) {
      const M = params.cameraWorldPose;
      _frustMat.set(
        M[0][0], M[0][1], M[0][2], M[0][3],
        M[1][0], M[1][1], M[1][2], M[1][3],
        M[2][0], M[2][1], M[2][2], M[2][3],
        M[3][0], M[3][1], M[3][2], M[3][3]
      );
      _frustMat.decompose(frustumGroup.position, frustumGroup.quaternion, _frustScale);
    }
  }

  function dispose() {
    worldRoot.traverse((n) => {
      const m = n as THREE.Mesh | THREE.LineSegments;
      m.geometry?.dispose?.();
    });
    for (const m of matsToDispose) m.dispose();
    renderTarget.dispose();
    scene.remove(worldRoot);
  }

  return { captureCameraFrame, updateFrame, dispose };
}
