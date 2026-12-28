import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { DRACOLoader } from 'three/examples/jsm/loaders/DRACOLoader.js';
import { CarShaderLibrary, type PaintPreset } from './CarShaders.ts';
import type { CarManifest, VehicleConfig, WheelId } from './VehicleConfig.ts';
import type { VehicleTelemetry } from './VehicleDynamics.ts';
import { assetUrl } from '../utils/assets.ts';

interface WheelRig {
  pivot: THREE.Group; // translates Y for suspension, rotates Y for steering
  mount: THREE.Group; // holds static camber/toe quaternion from Blender empty
  spin: THREE.Object3D; // rotates cleanly around local +X spin axis
  basePos: THREE.Vector3;
}

const WHEEL_IDS: WheelId[] = ['FL', 'FR', 'RL', 'RR'];
const TRANSPARENT_GLASS_NAMES = new Set(['New Tinted Glass', 'Tinted Glass', 'Clear Plastic']);

export type GraphicsPreset = 'low' | 'medium' | 'high' | 'ultra';
export type EngineAnimMode = 'realtime' | 'slow10' | 'slow60' | 'off';

export interface RenderLayerVisibility {
  interior: boolean;
  interiorDetail: boolean;
  exhaust: boolean;
  engine: boolean;
  underbody: boolean;
}

const GRAPHICS_LAYER_PRESETS: Record<GraphicsPreset, RenderLayerVisibility> = {
  low: { interior: false, interiorDetail: false, exhaust: false, engine: false, underbody: false },
  medium: { interior: true, interiorDetail: false, exhaust: true, engine: false, underbody: false },
  high: { interior: true, interiorDetail: true, exhaust: true, engine: true, underbody: false },
  ultra: { interior: true, interiorDetail: true, exhaust: true, engine: true, underbody: true },
};

const ENGINE_ANIM_SCALE: Record<EngineAnimMode, number> = {
  realtime: 1.0,
  slow10: 0.1,
  slow60: 1 / 60,
  off: 0.0,
};

export class CarModel {
  public readonly root = new THREE.Group();
  public readonly chassisGroup = new THREE.Group();
  public readonly shaders = new CarShaderLibrary();

  private readonly wheels = {} as Record<WheelId, WheelRig>;
  private readonly headlights: THREE.SpotLight[] = [];
  private lightsOn = true;

  private steeringWheelSpin: THREE.Object3D | null = null;
  private clusterRpmNeedleSpin: THREE.Object3D | null = null;
  private clusterSpeedNeedleSpin: THREE.Object3D | null = null;
  private hoodPivot: THREE.Object3D | null = null;
  private hoodBasePos = new THREE.Vector3();
  private hoodOpenOffset = new THREE.Vector3(0, 0.18375, -0.05197);
  private hoodOpen = false;
  private hoodProgress = 0; // 0 = closed, 1 = open
  private hoodOpenTargetRad = THREE.MathUtils.degToRad(-53.13);

  // Render groups for Graphics Quality Mode
  private layerGroups: Partial<Record<keyof RenderLayerVisibility, THREE.Object3D>> = {};
  private layerVisibility: RenderLayerVisibility = { ...GRAPHICS_LAYER_PRESETS.high };
  private graphicsPreset: GraphicsPreset = 'high';

  // Live front suspension articulation rigs (visible in Ultra / Underbody mode)
  private suspRigs: Array<{
    obj: THREE.Object3D;
    side: 'FL' | 'FR';
    kind: 'knuckle' | 'rotorBearing' | 'controlArm' | 'cvAxle' | 'tieRod' | 'shockLower';
    basePos: THREE.Vector3;
  }> = [];

  // Animated 2.0T FSI engine internals
  private engineCrankPulley: THREE.Object3D | null = null;
  private engineCamGear: THREE.Object3D | null = null;
  private enginePistons14: THREE.Object3D | null = null;
  private enginePistons23: THREE.Object3D | null = null;
  private engineConrod: THREE.Object3D | null = null;
  private pistons14BaseY = 0;
  private pistons23BaseY = 0;
  private conrodBaseY = 0;
  private crankRadiusM = 0.045;
  private conrodLengthM = 0.144;
  private camGearRatio = 0.5;
  private crankAngleRad = 0;
  private engineAnimMode: EngineAnimMode = 'realtime';

  constructor() {
    this.root.add(this.chassisGroup);
  }

  public setPaintPreset(presetId: string): PaintPreset {
    return this.shaders.applyPreset(presetId);
  }

  public setCustomPaintColor(hex: string): void {
    this.shaders.applyCustomColor(hex);
  }

  public async load(
    url: string,
    cfg: VehicleConfig,
    onProgress?: (pct: number, status: string) => void,
    manifest?: CarManifest | null,
  ): Promise<{ usedFallback: boolean }> {
    const loader = new GLTFLoader();
    const dracoLoader = new DRACOLoader();
    dracoLoader.setDecoderPath(assetUrl('draco/'));
    loader.setDRACOLoader(dracoLoader);
    // Preserve 4-bar open pose when the source .blend was saved with the hood already closed (openAngleDeg === 0)
    if (manifest?.hood?.openAngleDeg !== undefined && Math.abs(manifest.hood.openAngleDeg) > 1.0) {
      this.hoodOpenTargetRad = THREE.MathUtils.degToRad(manifest.hood.openAngleDeg);
      if (manifest.hood.openOffset) {
        this.hoodOpenOffset.set(...manifest.hood.openOffset);
      }
    }
    if (manifest?.engineAnimation) {
      this.crankRadiusM = manifest.engineAnimation.crankRadiusMeters;
      this.conrodLengthM = manifest.engineAnimation.conrodLengthMeters;
      this.camGearRatio = manifest.engineAnimation.camGearRatio;
    }

    try {
      onProgress?.(10, 'Loading custom GLI model…');
      const gltf = await new Promise<THREE.Object3D>((resolve, reject) => {
        loader.load(
          url,
          (g) => resolve(g.scene),
          (evt) => {
            if (evt.total > 0) {
              const pct = 10 + Math.round((evt.loaded / evt.total) * 75);
              onProgress?.(pct, `Downloading model (${Math.round((evt.loaded / evt.total) * 100)}%)…`);
            }
          },
          (err) => reject(err),
        );
      });

      onProgress?.(90, 'Building metallic paint & glass shaders…');
      this.setupFromGltf(gltf, cfg);
      this.setupHeadlights(cfg);
      onProgress?.(100, 'Ready');
      return { usedFallback: false };
    } catch (err) {
      console.warn('Could not load GLB model, using procedural fallback car.', err);
      onProgress?.(95, 'Model unavailable — using procedural fallback');
      this.buildFallbackCar(cfg);
      this.setupHeadlights(cfg);
      onProgress?.(100, 'Ready');
      return { usedFallback: true };
    } finally {
      dracoLoader.dispose();
    }
  }

  private upgradeObjectMaterials(obj: THREE.Object3D, allowShadowCast: boolean): void {
    obj.traverse((child) => {
      if ((child as THREE.Mesh).isMesh) {
        const mesh = child as THREE.Mesh;
        let hasGlass = false;

        if (Array.isArray(mesh.material)) {
          const upgraded = mesh.material.map((m) => this.shaders.upgradeMaterial(m));
          mesh.material = upgraded;
          hasGlass = upgraded.some((m) => TRANSPARENT_GLASS_NAMES.has(m.name));
        } else if (mesh.material) {
          const upgraded = this.shaders.upgradeMaterial(mesh.material);
          mesh.material = upgraded;
          hasGlass = TRANSPARENT_GLASS_NAMES.has(upgraded.name);
        }

        if (hasGlass) {
          mesh.renderOrder = 2;
        }
        // Only opaque exterior panels & wheels cast shadows (prevents DoubleSide acne/flicker)
        mesh.castShadow = allowShadowCast && !hasGlass;
        mesh.receiveShadow = true;
        mesh.frustumCulled = false; // prevent open shells or zoomed parts from culling
      }
    });
  }

  private setupFromGltf(gltfScene: THREE.Object3D, cfg: VehicleConfig): void {
    const chassisNode = gltfScene.getObjectByName('Chassis');
    if (chassisNode) {
      this.chassisGroup.add(chassisNode);
    } else {
      for (const child of [...gltfScene.children]) {
        if (!child.name.startsWith('Wheel_')) {
          this.chassisGroup.add(child);
        }
      }
    }

    // Upgrade materials first (non-shadow-casting default), then enable shadows on Grp_Exterior only
    this.upgradeObjectMaterials(this.chassisGroup, false);

    const extGroup = this.chassisGroup.getObjectByName('Grp_Exterior');
    if (extGroup) {
      extGroup.traverse((child) => {
        if ((child as THREE.Mesh).isMesh) {
          const mesh = child as THREE.Mesh;
          const mats = Array.isArray(mesh.material) ? mesh.material : [mesh.material];
          const isGlass = mats.some((m) => m && TRANSPARENT_GLASS_NAMES.has(m.name));
          mesh.castShadow = !isGlass;
        }
      });
    } else {
      // Legacy GLB fallback without Grp_* nodes
      this.upgradeObjectMaterials(this.chassisGroup, true);
    }

    // Capture Graphics Quality render groups
    this.layerGroups = {
      interior: this.chassisGroup.getObjectByName('Grp_Interior'),
      interiorDetail: this.chassisGroup.getObjectByName('Grp_InteriorDetail'),
      exhaust: this.chassisGroup.getObjectByName('Grp_Exhaust'),
      engine: this.chassisGroup.getObjectByName('Grp_Engine'),
      underbody: this.chassisGroup.getObjectByName('Grp_Underbody'),
    };
    this.applyLayerVisibility();

    // Wrap SteeringWheel with mount (Blender column axis) -> spin (local +X)
    const swNode = this.chassisGroup.getObjectByName('SteeringWheel');
    if (swNode && swNode.parent) {
      const parent = swNode.parent;
      const mount = new THREE.Group();
      mount.name = 'SteeringWheelMount';
      mount.position.copy(swNode.position);
      mount.quaternion.copy(swNode.quaternion);

      swNode.position.set(0, 0, 0);
      swNode.quaternion.identity();
      parent.add(mount);
      mount.add(swNode);
      this.steeringWheelSpin = swNode;
    }

    // Wrap live instrument cluster needles (RPM & Speed) around exact spindle axes
    const wrapNeedle = (nodeName: string, mountName: string): THREE.Object3D | null => {
      const node = this.chassisGroup.getObjectByName(nodeName);
      if (!node || !node.parent) return null;
      const parent = node.parent;
      const mount = new THREE.Group();
      mount.name = mountName;
      mount.position.copy(node.position);
      mount.quaternion.copy(node.quaternion);
      node.position.set(0, 0, 0);
      node.quaternion.identity();
      parent.add(mount);
      mount.add(node);
      return node;
    };
    this.clusterRpmNeedleSpin = wrapNeedle('ClusterRpmNeedle', 'ClusterRpmNeedleMount');
    this.clusterSpeedNeedleSpin = wrapNeedle('ClusterSpeedNeedle', 'ClusterSpeedNeedleMount');

    // Grab pivoted Hood node for interactive 4-bar open/close animation
    const hoodNode = this.chassisGroup.getObjectByName('HoodPivot');
    if (hoodNode) {
      this.hoodPivot = hoodNode;
      this.hoodBasePos.copy(hoodNode.position);
      this.hoodProgress = 0;
      this.hoodPivot.rotation.set(0, 0, 0);
    }

    // Capture live articulated front suspension nodes (Knuckle, RotorBearing, ControlArm, CVAxle, TieRod, ShockLower)
    this.suspRigs = [];
    const suspSpecs: Array<['FL' | 'FR', string, 'knuckle' | 'rotorBearing' | 'controlArm' | 'cvAxle' | 'tieRod' | 'shockLower']> = [
      ['FL', 'Susp_FL_Knuckle', 'knuckle'],
      ['FR', 'Susp_FR_Knuckle', 'knuckle'],
      ['FL', 'Susp_FL_RotorBearing', 'rotorBearing'],
      ['FR', 'Susp_FR_RotorBearing', 'rotorBearing'],
      ['FL', 'Susp_FL_ControlArm', 'controlArm'],
      ['FR', 'Susp_FR_ControlArm', 'controlArm'],
      ['FL', 'Susp_FL_CVAxle', 'cvAxle'],
      ['FR', 'Susp_FR_CVAxle', 'cvAxle'],
      ['FL', 'Susp_FL_TieRod', 'tieRod'],
      ['FR', 'Susp_FR_TieRod', 'tieRod'],
      ['FL', 'Susp_FL_ShockLower', 'shockLower'],
      ['FR', 'Susp_FR_ShockLower', 'shockLower'],
    ];
    for (const [side, name, kind] of suspSpecs) {
      const obj = this.chassisGroup.getObjectByName(name);
      if (obj) {
        this.suspRigs.push({ obj, side, kind, basePos: obj.position.clone() });
      }
    }

    // Grab animated 2.0T FSI engine nodes
    this.engineCrankPulley = this.chassisGroup.getObjectByName('EngineCrankPulley') ?? null;
    this.engineCamGear = this.chassisGroup.getObjectByName('EngineCamGear') ?? null;
    this.enginePistons14 = this.chassisGroup.getObjectByName('EnginePistons_14') ?? null;
    this.enginePistons23 = this.chassisGroup.getObjectByName('EnginePistons_23') ?? null;
    this.engineConrod = this.chassisGroup.getObjectByName('EngineConrod') ?? null;
    if (this.enginePistons14) this.pistons14BaseY = this.enginePistons14.position.y;
    if (this.enginePistons23) this.pistons23BaseY = this.enginePistons23.position.y;
    if (this.engineConrod) this.conrodBaseY = this.engineConrod.position.y;

    // 3-node wheel rig: pivot (suspension + steer) -> mount (empty camber/toe quat) -> spin (local +X)
    for (const id of WHEEL_IDS) {
      const wheelNode = gltfScene.getObjectByName(`Wheel_${id}`);
      const basePos = new THREE.Vector3(...cfg.wheels[id].hubPosition);

      const pivot = new THREE.Group();
      pivot.name = `WheelPivot_${id}`;
      const mount = new THREE.Group();
      mount.name = `WheelMount_${id}`;
      pivot.add(mount);

      if (wheelNode) {
        // Capture exact position & static camber/toe orientation from Blender empty matrix
        basePos.copy(wheelNode.position);
        mount.quaternion.copy(wheelNode.quaternion);

        wheelNode.position.set(0, 0, 0);
        wheelNode.quaternion.identity();
        this.upgradeObjectMaterials(wheelNode, true);

        mount.add(wheelNode);
        this.chassisGroup.add(pivot);
        this.wheels[id] = { pivot, mount, spin: wheelNode, basePos };
      } else {
        const fallback = this.createFallbackWheel(cfg.wheels[id].radius, cfg.wheels[id].width);
        mount.add(fallback);
        this.chassisGroup.add(pivot);
        this.wheels[id] = { pivot, mount, spin: fallback, basePos };
      }

      pivot.position.copy(basePos);
    }
  }

  private setupHeadlights(cfg: VehicleConfig): void {
    const halfTrack = cfg.frontTrackM * 0.42;
    const frontZ = cfg.wheelbaseM * 0.5 + 0.72;
    const sides = [halfTrack, -halfTrack];

    for (const sx of sides) {
      const spot = new THREE.SpotLight(0xdbeafe, 28, 65, Math.PI * 0.2, 0.55, 1.4);
      spot.position.set(sx, 0.68, frontZ);
      spot.target.position.set(sx * 0.85, 0.05, frontZ + 22);
      spot.castShadow = false;
      this.chassisGroup.add(spot);
      this.chassisGroup.add(spot.target);
      this.headlights.push(spot);
    }
  }

  public toggleHeadlights(): boolean {
    this.lightsOn = !this.lightsOn;
    for (const light of this.headlights) {
      light.visible = this.lightsOn;
    }
    for (const mat of this.shaders.headlightMaterials) {
      mat.emissiveIntensity = this.lightsOn ? 4.5 : 0.15;
    }
    for (const mat of this.shaders.clusterMaterials) {
      if (mat.name === 'Cluster Gauge Face') {
        mat.emissiveIntensity = this.lightsOn ? (mat.emissiveMap ? 0.65 : 0.15) : 0.12;
      } else if (mat.name === 'Cluster Glow') {
        mat.emissiveIntensity = this.lightsOn ? 2.2 : 0.4;
      }
    }
    return this.lightsOn;
  }

  public areHeadlightsOn(): boolean {
    return this.lightsOn;
  }

  public toggleHood(): boolean {
    this.hoodOpen = !this.hoodOpen;
    this.applyLayerVisibility();
    return this.hoodOpen;
  }

  public isHoodOpen(): boolean {
    return this.hoodOpen;
  }

  public applyGraphicsPreset(preset: GraphicsPreset): RenderLayerVisibility {
    this.graphicsPreset = preset;
    this.layerVisibility = { ...GRAPHICS_LAYER_PRESETS[preset] };
    this.shaders.setQualityTier(preset);
    this.applyLayerVisibility();
    return { ...this.layerVisibility };
  }

  public setLayerVisibility(partial: Partial<RenderLayerVisibility>): RenderLayerVisibility {
    this.layerVisibility = { ...this.layerVisibility, ...partial };
    this.applyLayerVisibility();
    return { ...this.layerVisibility };
  }

  public getLayerVisibility(): RenderLayerVisibility {
    return { ...this.layerVisibility };
  }

  public getGraphicsPreset(): GraphicsPreset {
    return this.graphicsPreset;
  }

  public setEngineAnimMode(mode: EngineAnimMode): void {
    this.engineAnimMode = mode;
  }

  private applyLayerVisibility(): void {
    const keys: Array<keyof RenderLayerVisibility> = [
      'interior',
      'interiorDetail',
      'exhaust',
      'engine',
      'underbody',
    ];
    for (const key of keys) {
      const grp = this.layerGroups[key];
      if (!grp) continue;
      // Auto-reveal engine bay when popping the hood in Medium mode
      if (key === 'engine' && this.hoodOpen && this.graphicsPreset === 'medium') {
        grp.visible = true;
      } else {
        grp.visible = this.layerVisibility[key];
      }
    }
  }

  private buildFallbackCar(cfg: VehicleConfig): void {
    const lower = new THREE.Mesh(
      new THREE.BoxGeometry(1.78, 0.58, 4.48),
      this.shaders.paintMaterial,
    );
    lower.position.set(0, 0.56, 0);
    lower.castShadow = true;
    lower.receiveShadow = true;
    this.chassisGroup.add(lower);

    const glassMat = this.shaders.upgradeMaterial(new THREE.MeshStandardMaterial({ name: 'New Tinted Glass' }));
    const cabin = new THREE.Mesh(new THREE.BoxGeometry(1.50, 0.50, 2.20), glassMat);
    cabin.position.set(0, 1.06, -0.18);
    cabin.castShadow = true;
    this.chassisGroup.add(cabin);

    const tailMat = this.shaders.upgradeMaterial(new THREE.MeshStandardMaterial({ name: 'Material.004' }));
    const tail = new THREE.Mesh(new THREE.BoxGeometry(1.50, 0.16, 0.08), tailMat);
    tail.position.set(0, 0.72, -2.24);
    this.chassisGroup.add(tail);

    for (const id of WHEEL_IDS) {
      const ws = cfg.wheels[id];
      const basePos = new THREE.Vector3(...ws.hubPosition);
      const pivot = new THREE.Group();
      const mount = new THREE.Group();
      const wheel = this.createFallbackWheel(ws.radius, ws.width);
      mount.add(wheel);
      pivot.add(mount);
      pivot.position.copy(basePos);
      this.chassisGroup.add(pivot);
      this.wheels[id] = { pivot, mount, spin: wheel, basePos };
    }
  }

  private createFallbackWheel(radius: number, width: number): THREE.Group {
    const g = new THREE.Group();
    const tireMat = this.shaders.upgradeMaterial(new THREE.MeshStandardMaterial({ name: 'Tire' }));
    const rimMat = this.shaders.upgradeMaterial(new THREE.MeshStandardMaterial({ name: 'Rim' }));

    const tireGeo = new THREE.CylinderGeometry(radius, radius, width, 24);
    tireGeo.rotateZ(Math.PI / 2);
    const tire = new THREE.Mesh(tireGeo, tireMat);
    tire.castShadow = true;
    g.add(tire);

    const rimGeo = new THREE.CylinderGeometry(radius * 0.66, radius * 0.66, width + 0.01, 16);
    rimGeo.rotateZ(Math.PI / 2);
    const rim = new THREE.Mesh(rimGeo, rimMat);
    g.add(rim);

    return g;
  }

  public sync(telemetry: VehicleTelemetry, dt = 0.016): void {
    this.root.position.set(telemetry.x, telemetry.y, telemetry.z);
    if (telemetry.bodyQuat) {
      // Full unconstrained 3D rigid-body quaternion (flips, multi-rolls, zero gimbal lock!)
      this.root.quaternion.set(
        telemetry.bodyQuat[0],
        telemetry.bodyQuat[1],
        telemetry.bodyQuat[2],
        telemetry.bodyQuat[3],
      );
      this.chassisGroup.position.set(0, telemetry.rideHeightOffsetM, 0);
      this.chassisGroup.rotation.set(0, 0, 0);
    } else {
      this.root.rotation.order = 'YXZ';
      this.root.rotation.set(telemetry.roadPitch, telemetry.yaw, telemetry.roadRoll);

      this.chassisGroup.position.set(0, telemetry.heave + telemetry.rideHeightOffsetM, 0);
      this.chassisGroup.rotation.order = 'XYZ';
      this.chassisGroup.rotation.set(telemetry.pitch, 0, telemetry.roll);
    }

    if (this.steeringWheelSpin) {
      // Positive steerAngleDeg = left turn => positive local +X CCW rotation
      this.steeringWheelSpin.rotation.set(
        THREE.MathUtils.degToRad(telemetry.steerAngleDeg) * 13.5,
        0,
        0,
      );
    }

    // Live dashboard instrument needles (clockwise sweep = negative rotation around driver-facing +X spindle)
    if (this.clusterRpmNeedleSpin) {
      const rpmFrac = Math.max(0, Math.min(1, telemetry.rpm / 8000));
      this.clusterRpmNeedleSpin.rotation.set(-rpmFrac * THREE.MathUtils.degToRad(240), 0, 0);
    }
    if (this.clusterSpeedNeedleSpin) {
      const spdFrac = Math.max(0, Math.min(1, telemetry.mph / 160));
      this.clusterSpeedNeedleSpin.rotation.set(-spdFrac * THREE.MathUtils.degToRad(240), 0, 0);
    }

    if (this.hoodPivot) {
      const target = this.hoodOpen ? 1 : 0;
      const alpha = 1 - Math.exp(-6.5 * dt);
      this.hoodProgress += (target - this.hoodProgress) * alpha;
      if (Math.abs(target - this.hoodProgress) < 0.001) {
        this.hoodProgress = target;
      }
      // 4-bar hood hinge interpolates BOTH lift offset and rotation angle
      this.hoodPivot.position.copy(this.hoodBasePos).addScaledVector(this.hoodOpenOffset, this.hoodProgress);
      this.hoodPivot.rotation.set(this.hoodOpenTargetRad * this.hoodProgress, 0, 0);
    }

    // Live 2.0T FSI engine animation (crank 1x, cam 0.5x, inline-4 slider-crank pistons & Cyl 1 conrod)
    const animScale = ENGINE_ANIM_SCALE[this.engineAnimMode];
    if (animScale > 0 && telemetry.rpm > 1) {
      const omegaRadS = (telemetry.rpm * (Math.PI * 2)) / 60;
      this.crankAngleRad = (this.crankAngleRad + omegaRadS * dt * animScale) % (Math.PI * 4);
      const theta = this.crankAngleRad;

      if (this.engineCrankPulley) {
        this.engineCrankPulley.rotation.set(theta, 0, 0);
      }
      if (this.engineCamGear) {
        this.engineCamGear.rotation.set(theta * this.camGearRatio, 0, 0);
      }

      const R = this.crankRadiusM;
      const L = this.conrodLengthM;
      const disp = (a: number) => {
        const s = Math.sin(a);
        return R * Math.cos(a) + Math.sqrt(Math.max(1e-6, L * L - R * R * s * s)) - L;
      };
      const y14 = disp(theta);
      const y23 = disp(theta + Math.PI);

      if (this.enginePistons14) {
        this.enginePistons14.position.y = this.pistons14BaseY + y14;
      }
      if (this.enginePistons23) {
        this.enginePistons23.position.y = this.pistons23BaseY + y23;
      }
      if (this.engineConrod) {
        this.engineConrod.position.y = this.conrodBaseY + y14;
        const rodSin = Math.max(-0.98, Math.min(0.98, (R * Math.sin(theta)) / L));
        this.engineConrod.rotation.set(Math.asin(rodSin), 0, 0);
      }
    }

    for (const id of WHEEL_IDS) {
      const rig = this.wheels[id];
      const st = telemetry.wheels[id];
      // Wheels are parented to chassisGroup so they stay bolted inside the fender arches
      // through air-time, speed bumps, body roll/pitch, and full 360° flips.
      const suspLocal = st.suspensionOffset - telemetry.rideHeightOffsetM;
      rig.pivot.position.set(rig.basePos.x, rig.basePos.y + suspLocal, rig.basePos.z);
      rig.pivot.rotation.set(0, st.steerAngle, 0);
      // Pure rotation around the balanced Blender empty local +X axis
      rig.spin.rotation.set(st.spinAngle, 0, 0);
    }

    // Live front suspension articulation (knuckles, bearings, control arms, CV axles, tie rods, lower struts)
    for (const s of this.suspRigs) {
      const ws = telemetry.wheels[s.side];
      const sign = s.side === 'FL' ? 1 : -1;
      const suspLocal = ws.suspensionOffset - telemetry.rideHeightOffsetM;
      if (s.kind === 'knuckle' || s.kind === 'rotorBearing') {
        s.obj.position.set(s.basePos.x, s.basePos.y + suspLocal, s.basePos.z);
        s.obj.rotation.set(0, ws.steerAngle, 0);
      } else if (s.kind === 'shockLower') {
        s.obj.position.set(s.basePos.x, s.basePos.y + suspLocal * 0.9, s.basePos.z);
      } else if (s.kind === 'controlArm') {
        s.obj.rotation.set(0, 0, sign * Math.atan2(suspLocal, 0.36));
      } else if (s.kind === 'cvAxle') {
        s.obj.rotation.set(0, 0, sign * Math.atan2(suspLocal, 0.42));
      } else if (s.kind === 'tieRod') {
        // Steering rack shifts laterally with steering angle + pitches with suspension travel
        const rackShiftX = -Math.sin(ws.steerAngle) * 0.055;
        s.obj.position.set(s.basePos.x + rackShiftX, s.basePos.y, s.basePos.z);
        s.obj.rotation.set(0, 0, sign * Math.atan2(suspLocal, 0.38));
      }
    }

    const brakeIntensity = telemetry.braking ? 4.8 : this.lightsOn ? 0.95 : 0.25;
    for (const m of this.shaders.brakeMaterials) {
      m.emissiveIntensity = brakeIntensity;
    }
  }
}
