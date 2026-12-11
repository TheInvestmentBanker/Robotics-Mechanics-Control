import { useEffect, useRef } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { computeForwardKinematics } from '../../math/dh';
import { ROBOT_PRESETS } from '../../math/robots';
import { FactoryCameraPreset, useFactoryStore } from '../../store/useFactoryStore';

const STATE_COLOR_HEX: Record<string, number> = {
  ready: 0x10b981,
  idle: 0x64748b,
  executing: 0x22d3ee,
  waiting: 0xf59e0b,
  blocked: 0xf97316,
  fault: 0xef4444,
  maintenance: 0xa855f7,
};

function applyCameraPreset(
  preset: FactoryCameraPreset,
  camera: THREE.PerspectiveCamera,
  controls: OrbitControls
): void {
  if (preset === 'top') {
    camera.position.set(0.2, -0.05, 11.5);
    controls.target.set(0.2, 0, 0.2);
  } else if (preset === 'line') {
    camera.position.set(-5.8, -4.6, 3.8);
    controls.target.set(0.5, 0, 0.45);
  } else if (preset === 'inspect') {
    camera.position.set(-2.1, -3.2, 2.8);
    controls.target.set(-1.5, 0, 0.5);
  } else {
    camera.position.set(5.4, -6.2, 5.2);
    controls.target.set(0.2, 0, 0.4);
  }
  controls.update();
}

export function FactoryViewport3D() {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const cameraPreset = useFactoryStore((s) => s.cameraPreset);
  const cameraResetNonce = useFactoryStore((s) => s.cameraResetNonce);

  const cameraRef = useRef<THREE.PerspectiveCamera | null>(null);
  const controlsRef = useRef<OrbitControls | null>(null);

  useEffect(() => {
    if (cameraRef.current && controlsRef.current) {
      applyCameraPreset(cameraPreset, cameraRef.current, controlsRef.current);
    }
  }, [cameraPreset, cameraResetNonce]);

  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    const width = Math.max(container.clientWidth, 320);
    const height = Math.max(container.clientHeight, 240);

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x141e2b);

    const camera = new THREE.PerspectiveCamera(46, width / height, 0.1, 80);
    camera.up.set(0, 0, 1);
    cameraRef.current = camera;

    const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    renderer.setSize(width, height);
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.05;
    container.innerHTML = '';
    container.appendChild(renderer.domElement);

    const pmrem = new THREE.PMREMGenerator(renderer);
    const envRT = pmrem.fromScene(new RoomEnvironment(), 0.04);
    scene.environment = envRT.texture;
    pmrem.dispose();

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.07;
    controls.minDistance = 2.0;
    controls.maxDistance = 24.0;
    controls.maxPolarAngle = Math.PI * 0.485;
    controlsRef.current = controls;
    applyCameraPreset(useFactoryStore.getState().cameraPreset, camera, controls);

    // Engineering lighting
    scene.add(new THREE.HemisphereLight(0xdce8f7, 0x161b26, 0.9));
    const dirLight = new THREE.DirectionalLight(0xffffff, 1.35);
    dirLight.position.set(6, -5, 9);
    scene.add(dirLight);

    // Floor & Engineering Grid (+Z vertical up)
    const floorGeo = new THREE.PlaneGeometry(16, 12);
    const floorMat = new THREE.MeshStandardMaterial({ color: 0x0b1019, roughness: 0.92, metalness: 0.08 });
    const floor = new THREE.Mesh(floorGeo, floorMat);
    floor.position.z = -0.004;
    scene.add(floor);

    const grid = new THREE.GridHelper(14, 28, 0x243044, 0x151d2b);
    grid.rotation.x = Math.PI / 2;
    scene.add(grid);

    const axes = new THREE.AxesHelper(0.75);
    axes.position.set(-5.6, -3.6, 0.02);
    scene.add(axes);

    // Dynamic factory groups rebuilt cleanly on layout mutations and updated per tick
    const entitiesGroup = new THREE.Group();
    const materialsGroup = new THREE.Group();
    const robotsGroup = new THREE.Group();
    const agvGroup = new THREE.Group();
    const sensorGroup = new THREE.Group();
    scene.add(entitiesGroup, materialsGroup, robotsGroup, agvGroup, sensorGroup);

    // Selection marker ring
    const selectGeo = new THREE.RingGeometry(0.36, 0.42, 32);
    const selectMat = new THREE.MeshBasicMaterial({ color: 0xf59e0b, side: THREE.DoubleSide });
    const selectRing = new THREE.Mesh(selectGeo, selectMat);
    selectRing.visible = false;
    scene.add(selectRing);

    // Click-to-select entity via raycasting
    const raycaster = new THREE.Raycaster();
    const pointer = new THREE.Vector2();
    const onPointerDown = (e: PointerEvent) => {
      if (e.button !== 0) return;
      const rect = renderer.domElement.getBoundingClientRect();
      pointer.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
      pointer.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;
      raycaster.setFromCamera(pointer, camera);
      const hits = raycaster.intersectObjects(entitiesGroup.children, true);
      for (const h of hits) {
        let cur: THREE.Object3D | null = h.object;
        while (cur) {
          if (cur.userData?.entityId) {
            useFactoryStore.getState().selectEntity(String(cur.userData.entityId));
            return;
          }
          cur = cur.parent;
        }
      }
    };
    renderer.domElement.addEventListener('pointerdown', onPointerDown);

    // Shared geometries/materials for dynamic items so zero GPU churn during simulation
    const unitBoxGeo = new THREE.BoxGeometry(1, 1, 1);
    const unitCylGeo = new THREE.CylinderGeometry(0.5, 0.5, 1, 16);
    const sphGeo = new THREE.SphereGeometry(0.05, 12, 12);

    const disposeGroupChildren = (g: THREE.Group) => {
      for (const child of [...g.children]) {
        child.traverse((o) => {
          const mesh = o as THREE.Mesh;
          if (mesh.geometry && mesh.geometry !== unitBoxGeo && mesh.geometry !== unitCylGeo && mesh.geometry !== sphGeo) {
            mesh.geometry.dispose();
          }
          if (mesh.material) {
            const mats = Array.isArray(mesh.material) ? mesh.material : [mesh.material];
            for (const m of mats) m.dispose();
          }
        });
        g.remove(child);
      }
    };

    const rebuildStaticEntities = () => {
      disposeGroupChildren(entitiesGroup);
      const st = useFactoryStore.getState();

      for (const ent of st.layout.entities) {
        if (!ent.visible) continue;
        const g = new THREE.Group();
        g.position.set(ent.position[0], ent.position[1], ent.position[2]);
        g.rotation.z = ent.yawRad;
        g.userData.entityId = ent.id;

        const [lx, wy, hz] = ent.dimensions;

        if (ent.kind === 'safety-zone') {
          const pts = [
            new THREE.Vector3(-lx / 2, -wy / 2, 0.015),
            new THREE.Vector3(lx / 2, -wy / 2, 0.015),
            new THREE.Vector3(lx / 2, wy / 2, 0.015),
            new THREE.Vector3(-lx / 2, wy / 2, 0.015),
          ];
          const lGeo = new THREE.BufferGeometry().setFromPoints(pts);
          const lMat = new THREE.LineBasicMaterial({ color: 0xf59e0b });
          g.add(new THREE.LineLoop(lGeo, lMat));
        } else if (ent.kind === 'conveyor') {
          const frame = new THREE.Mesh(
            unitBoxGeo,
            new THREE.MeshStandardMaterial({ color: 0x1e293b, metalness: 0.45, roughness: 0.55 })
          );
          frame.scale.set(lx, wy, hz);
          frame.position.z = hz / 2;
          g.add(frame);

          const belt = new THREE.Mesh(
            unitBoxGeo,
            new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.85, metalness: 0.1 })
          );
          belt.scale.set(lx * 0.96, wy * 0.84, 0.035);
          belt.position.z = hz + 0.01;
          g.add(belt);

          // Side safety rails
          for (const sgn of [-1, 1]) {
            const rail = new THREE.Mesh(
              unitBoxGeo,
              new THREE.MeshStandardMaterial({ color: 0x38bdf8, roughness: 0.4, metalness: 0.5 })
            );
            rail.scale.set(lx * 0.98, 0.025, 0.06);
            rail.position.set(0, sgn * wy * 0.46, hz + 0.03);
            g.add(rail);
          }
        } else if (ent.kind === 'inspection') {
          // Camera arch portal straddling belt cleanly
          for (const sgn of [-1, 1]) {
            const leg = new THREE.Mesh(
              unitBoxGeo,
              new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.5, roughness: 0.4 })
            );
            leg.scale.set(0.08, 0.08, hz);
            leg.position.set(0, sgn * (wy * 0.55), hz / 2);
            g.add(leg);
          }
          const bar = new THREE.Mesh(
            unitBoxGeo,
            new THREE.MeshStandardMaterial({ color: 0xa855f7, emissive: 0x581c87, emissiveIntensity: 0.4 })
          );
          bar.scale.set(0.24, wy * 1.18, 0.09);
          bar.position.z = hz;
          g.add(bar);

          const lens = new THREE.Mesh(
            unitCylGeo,
            new THREE.MeshStandardMaterial({ color: 0x22d3ee, metalness: 0.7, roughness: 0.2 })
          );
          lens.rotation.x = Math.PI / 2;
          lens.scale.set(0.11, 0.12, 0.11);
          lens.position.z = hz - 0.1;
          g.add(lens);
        } else if (ent.kind === 'workstation') {
          const ped = new THREE.Mesh(
            unitCylGeo,
            new THREE.MeshStandardMaterial({ color: 0x1e293b, metalness: 0.55, roughness: 0.4 })
          );
          ped.rotation.x = Math.PI / 2;
          ped.scale.set(0.32, hz, 0.32);
          ped.position.z = hz / 2;
          g.add(ped);
        } else if (ent.kind !== 'mobile-robot') {
          const hex = ent.colorHex ? parseInt(ent.colorHex.replace('#', ''), 16) : 0x334155;
          const box = new THREE.Mesh(
            unitBoxGeo,
            new THREE.MeshStandardMaterial({ color: hex, roughness: 0.6, metalness: 0.25 })
          );
          box.scale.set(lx, wy, hz);
          box.position.z = hz / 2;
          g.add(box);
        }

        entitiesGroup.add(g);
      }
    };

    let lastLayoutSig = '';
    let lastSelectedId: string | null = null;
    let rafId = 0;
    let prevNow = performance.now();

    const animate = (now: number) => {
      const dt = Math.min(0.08, (now - prevNow) / 1000);
      prevNow = now;
      const store = useFactoryStore.getState();

      if (store.playing) {
        store.tickFrame(dt);
      }

      const st = useFactoryStore.getState();
      const layoutSig = `${st.layout.entities.map((e) => `${e.id}:${e.position.join(',')}:${e.yawRad}:${e.visible}:${e.robotModel}`).join('|')}`;
      if (layoutSig !== lastLayoutSig || st.selectedEntityId !== lastSelectedId) {
        lastLayoutSig = layoutSig;
        lastSelectedId = st.selectedEntityId;
        rebuildStaticEntities();
      }

      // Highlight selected entity cleanly
      const selEnt = st.layout.entities.find((e) => e.id === st.selectedEntityId);
      if (selEnt && selEnt.visible) {
        selectRing.visible = true;
        selectRing.position.set(selEnt.position[0], selEnt.position[1], 0.025);
      } else {
        selectRing.visible = false;
      }

      // Render live articulated industrial robot workstations from actual FK & trajectories
      disposeGroupChildren(robotsGroup);
      for (const ws of st.sim.workstations) {
        const preset = ROBOT_PRESETS[ws.robotId];
        const fk = computeForwardKinematics(ws.dhRows, ws.q);
        const rGroup = new THREE.Group();
        rGroup.position.set(ws.worldPos[0], ws.worldPos[1], ws.worldPos[2] + preset.visualMountHeight);
        rGroup.rotation.z = ws.yawRad;

        const beaconColor = STATE_COLOR_HEX[ws.state] ?? 0x22d3ee;
        const linkMat = new THREE.MeshStandardMaterial({ color: 0xcbd5e1, metalness: 0.45, roughness: 0.35 });
        const jointMat = new THREE.MeshStandardMaterial({ color: beaconColor, emissive: beaconColor, emissiveIntensity: 0.35 });

        for (let i = 0; i < fk.origins.length - 1; i++) {
          const p0 = fk.origins[i];
          const p1 = fk.origins[i + 1];
          const v0 = new THREE.Vector3(p0[0], p0[1], p0[2]);
          const v1 = new THREE.Vector3(p1[0], p1[1], p1[2]);
          const dist = v0.distanceTo(v1);

          const jMesh = new THREE.Mesh(sphGeo, jointMat);
          jMesh.position.copy(v0);
          rGroup.add(jMesh);

          if (dist > 0.015) {
            const linkMesh = new THREE.Mesh(unitCylGeo, linkMat);
            const mid = v0.clone().add(v1).multiplyScalar(0.5);
            linkMesh.position.copy(mid);
            linkMesh.scale.set(0.06, dist, 0.06);
            const dir = v1.clone().sub(v0).normalize();
            linkMesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
            rGroup.add(linkMesh);
          }
        }
        const ee = fk.origins[fk.origins.length - 1];
        const eeMesh = new THREE.Mesh(sphGeo, jointMat);
        eeMesh.position.set(ee[0], ee[1], ee[2]);
        eeMesh.scale.setScalar(1.25);
        rGroup.add(eeMesh);
        robotsGroup.add(rGroup);
      }

      // Render conveyor photo-eye sensors cleanly (bright glow when triggered)
      disposeGroupChildren(sensorGroup);
      for (const conv of st.sim.conveyors) {
        for (const sens of conv.sensors) {
          const ux = Math.cos(conv.yawRad);
          const uy = Math.sin(conv.yawRad);
          const sx = conv.startPos[0] + ux * sens.positionAlongM;
          const sy = conv.startPos[1] + uy * sens.positionAlongM;
          const sz = conv.startPos[2] + conv.heightM + 0.06;
          const color = sens.triggered
            ? sens.kind === 'jam'
              ? 0xef4444
              : 0xf59e0b
            : 0x10b981;
          const dot = new THREE.Mesh(
            sphGeo,
            new THREE.MeshBasicMaterial({ color })
          );
          dot.position.set(sx, sy + conv.widthM * 0.45, sz);
          dot.scale.setScalar(sens.triggered ? 0.9 : 0.55);
          sensorGroup.add(dot);
        }
      }

      // Render moving product units in world frame
      disposeGroupChildren(materialsGroup);
      for (const matItem of st.sim.materials) {
        const col =
          matItem.status === 'rejected' || matItem.defective
            ? 0xef4444
            : matItem.colorName === 'cyan'
            ? 0x22d3ee
            : matItem.colorName === 'amber'
            ? 0xf59e0b
            : 0xf43f5e;
        const mesh = new THREE.Mesh(
          matItem.shapeName === 'cylinder' ? unitCylGeo : unitBoxGeo,
          new THREE.MeshStandardMaterial({ color: col, roughness: 0.4, metalness: 0.2 })
        );
        if (matItem.shapeName === 'cylinder') {
          mesh.rotation.x = Math.PI / 2;
        }
        mesh.scale.set(0.14, 0.14, 0.11);
        mesh.position.set(matItem.worldPos[0], matItem.worldPos[1], matItem.worldPos[2]);
        materialsGroup.add(mesh);
      }

      // Render active Mobile AGV Unit
      disposeGroupChildren(agvGroup);
      if (st.layout.entities.some((e) => e.kind === 'mobile-robot' && e.visible)) {
        const agv = new THREE.Group();
        agv.position.set(st.sim.mobileAgvPos[0], st.sim.mobileAgvPos[1], 0.14);
        agv.rotation.z = st.sim.mobileAgvYaw;
        const body = new THREE.Mesh(
          unitBoxGeo,
          new THREE.MeshStandardMaterial({ color: 0x0ea5e9, metalness: 0.4, roughness: 0.4 })
        );
        body.scale.set(0.55, 0.42, 0.2);
        agv.add(body);
        const puck = new THREE.Mesh(
          unitCylGeo,
          new THREE.MeshStandardMaterial({ color: 0xf59e0b, emissive: 0x78350f, emissiveIntensity: 0.4 })
        );
        puck.rotation.x = Math.PI / 2;
        puck.scale.set(0.14, 0.08, 0.14);
        puck.position.z = 0.14;
        agv.add(puck);
        agvGroup.add(agv);
      }

      controls.update();
      renderer.render(scene, camera);
      rafId = requestAnimationFrame(animate);
    };

    rafId = requestAnimationFrame(animate);

    const onResize = () => {
      if (!container) return;
      const w = Math.max(container.clientWidth, 320);
      const h = Math.max(container.clientHeight, 240);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    };
    const ro = new ResizeObserver(onResize);
    ro.observe(container);

    return () => {
      cancelAnimationFrame(rafId);
      ro.disconnect();
      renderer.domElement.removeEventListener('pointerdown', onPointerDown);
      disposeGroupChildren(entitiesGroup);
      disposeGroupChildren(materialsGroup);
      disposeGroupChildren(robotsGroup);
      disposeGroupChildren(agvGroup);
      disposeGroupChildren(sensorGroup);
      floorGeo.dispose();
      floorMat.dispose();
      selectGeo.dispose();
      selectMat.dispose();
      unitBoxGeo.dispose();
      unitCylGeo.dispose();
      sphGeo.dispose();
      envRT.dispose();
      controls.dispose();
      renderer.dispose();
    };
  }, []);

  return <div ref={containerRef} className="w-full h-full relative select-none" />;
}
