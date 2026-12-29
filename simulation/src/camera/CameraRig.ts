import * as THREE from 'three';

export type CameraMode = 'chase' | 'cockpit' | 'hood' | 'orbit' | 'wheel';
export const CAMERA_MODES: CameraMode[] = ['chase', 'cockpit', 'hood', 'orbit', 'wheel'];

function clamp(v: number, min: number, max: number): number {
  return v < min ? min : v > max ? max : v;
}

/**
 * Interactive vehicle camera rig supporting:
 * - Middle mouse drag (any mode) or Left mouse drag (in orbit mode) to orbit / look around
 * - Shift + Middle mouse drag or Right mouse drag to pan the look target around the car
 * - Scroll wheel to zoom smoothly in and out (1.1 m .. 24.0 m)
 * - Double middle-click or 'V' key to reset user orbit/pan/zoom offsets
 */
export class CameraRig {
  public readonly camera: THREE.PerspectiveCamera;
  public mode: CameraMode = 'chase';

  private driverEyeLocal = new THREE.Vector3(0.35982, 1.12924, -0.11579);
  private driverEyeDefaultPitchRad = -0.1597;
  private readonly tmpQuat = new THREE.Quaternion();
  private readonly tmpEuler = new THREE.Euler(0, 0, 0, 'YXZ');
  private readonly tmpChassisEuler = new THREE.Euler(0, 0, 0, 'XYZ');
  private readonly tmpChassisQuat = new THREE.Quaternion();
  private readonly tmpVec = new THREE.Vector3();
  private readonly tmpFwd = new THREE.Vector3();
  private readonly tmpUp = new THREE.Vector3();

  private userYawOffset = 0;
  private userPitchOffset = 0;
  private userZoomDist = 6.4;
  private cockpitFovDeg = 68;
  private invertLookBoth = false;
  private panOffset = new THREE.Vector3();

  private draggingMode: 'none' | 'orbit' | 'pan' = 'none';
  private lastX = 0;
  private lastY = 0;
  private lastMidClickMs = 0;

  // Multi-touch orbit, pinch-zoom & double-tap reset
  private readonly activeTouches = new Map<number, { x: number; y: number }>();
  private lastPinchDist = 0;
  private lastTapMs = 0;
  private touchDownX = 0;
  private touchDownY = 0;
  private touchMoved = false;

  private readonly smoothPos = new THREE.Vector3(0, 2.4, -7.2);
  private readonly smoothLook = new THREE.Vector3(0, 0.9, 2.0);
  private readonly desiredPos = new THREE.Vector3();
  private readonly desiredLook = new THREE.Vector3();
  private readonly canvas: HTMLCanvasElement;

  constructor(camera: THREE.PerspectiveCamera, canvas: HTMLCanvasElement) {
    this.camera = camera;
    this.canvas = canvas;

    canvas.addEventListener('mousedown', this.onMouseDown);
    canvas.addEventListener('auxclick', this.onAuxClick);
    canvas.addEventListener('wheel', this.onWheel, { passive: false });
    canvas.addEventListener('contextmenu', this.onContextMenu);
    canvas.addEventListener('pointerdown', this.onPointerDown);
    canvas.addEventListener('pointermove', this.onPointerMove);
    canvas.addEventListener('pointerup', this.onPointerUp);
    canvas.addEventListener('pointercancel', this.onPointerUp);
    window.addEventListener('mousemove', this.onMouseMove);
    window.addEventListener('mouseup', this.onMouseUp);
  }

  public dispose(): void {
    this.canvas.removeEventListener('mousedown', this.onMouseDown);
    this.canvas.removeEventListener('auxclick', this.onAuxClick);
    this.canvas.removeEventListener('wheel', this.onWheel);
    this.canvas.removeEventListener('contextmenu', this.onContextMenu);
    this.canvas.removeEventListener('pointerdown', this.onPointerDown);
    this.canvas.removeEventListener('pointermove', this.onPointerMove);
    this.canvas.removeEventListener('pointerup', this.onPointerUp);
    this.canvas.removeEventListener('pointercancel', this.onPointerUp);
    window.removeEventListener('mousemove', this.onMouseMove);
    window.removeEventListener('mouseup', this.onMouseUp);
  }

  public setDriverEye(pos: [number, number, number], defaultPitchRad?: number): void {
    this.driverEyeLocal.set(pos[0], pos[1], pos[2]);
    if (defaultPitchRad !== undefined && Number.isFinite(defaultPitchRad)) {
      this.driverEyeDefaultPitchRad = clamp(defaultPitchRad, -0.6, 0.3);
    }
  }

  public setCockpitFov(deg: number): void {
    this.cockpitFovDeg = clamp(deg, 45, 110);
    if (this.mode === 'cockpit') {
      this.camera.fov = this.cockpitFovDeg;
      this.camera.updateProjectionMatrix();
    }
  }

  public getCockpitFov(): number {
    return this.cockpitFovDeg;
  }

  public setInvertLook(invertBoth: boolean): void {
    this.invertLookBoth = invertBoth;
  }

  public isInvertLook(): boolean {
    return this.invertLookBoth;
  }

  private applyLookDelta(dx: number, dy: number): void {
    const inv = this.invertLookBoth ? -1 : 1;
    // Cabin view uses inverted Y by default so dragging/pushing UP looks UP;
    // toggling invertLookBoth flips both X and Y axes together across all views.
    const yawSign = -1 * inv;
    const pitchSign = (this.mode === 'cockpit' ? -1 : 1) * inv;
    this.userYawOffset += yawSign * dx;
    this.userPitchOffset = clamp(this.userPitchOffset + pitchSign * dy, -1.52, 1.52);
  }

  public setMode(mode: CameraMode): void {
    this.mode = mode;
    if (mode === 'chase') {
      this.userZoomDist = 6.4;
      this.userPitchOffset = 0;
      this.panOffset.set(0, 0, 0);
    } else if (mode === 'cockpit') {
      this.userYawOffset = 0;
      this.userPitchOffset = this.driverEyeDefaultPitchRad;
      this.panOffset.set(0, 0, 0);
    } else if (mode === 'orbit') {
      this.userZoomDist = 7.2;
      this.userPitchOffset = 0.14;
      this.panOffset.set(0, 0, 0);
    } else if (mode === 'wheel') {
      this.userZoomDist = 2.6;
      this.userYawOffset = 0;
      this.userPitchOffset = 0;
      this.panOffset.set(0, 0, 0);
    }
  }

  public cycleMode(): CameraMode {
    const idx = (CAMERA_MODES.indexOf(this.mode) + 1) % CAMERA_MODES.length;
    this.setMode(CAMERA_MODES[idx]);
    return this.mode;
  }

  public resetOffsets(): void {
    this.userYawOffset = 0;
    this.userPitchOffset =
      this.mode === 'orbit' ? 0.14 : this.mode === 'cockpit' ? this.driverEyeDefaultPitchRad : 0;
    this.userZoomDist = this.mode === 'wheel' ? 2.6 : this.mode === 'orbit' ? 7.2 : 6.4;
    this.panOffset.set(0, 0, 0);
  }

  public applyGamepadOrbit(dt: number, orbitX: number, orbitY: number): void {
    const dx = Math.abs(orbitX) > 0.01 ? orbitX * dt * 2.2 : 0;
    const dy = Math.abs(orbitY) > 0.01 ? orbitY * dt * 1.4 : 0;
    if (dx !== 0 || dy !== 0) {
      this.applyLookDelta(dx, dy);
    }
  }

  public snapBehind(x: number, y: number, z: number, yaw: number): void {
    const sinY = Math.sin(yaw);
    const cosY = Math.cos(yaw);
    this.smoothPos.set(x - sinY * this.userZoomDist, y + 2.25, z - cosY * this.userZoomDist);
    this.smoothLook.set(x + sinY * 3.0, y + 0.9, z + cosY * 3.0);
  }

  private readonly onContextMenu = (e: MouseEvent): void => {
    e.preventDefault();
  };

  private readonly onAuxClick = (e: MouseEvent): void => {
    if (e.button === 1) e.preventDefault();
  };

  private readonly onMouseDown = (e: MouseEvent): void => {
    if (e.button === 1) {
      e.preventDefault();
      const now = performance.now();
      if (now - this.lastMidClickMs < 320) {
        this.resetOffsets();
        this.lastMidClickMs = 0;
        return;
      }
      this.lastMidClickMs = now;
      this.draggingMode = e.shiftKey ? 'pan' : 'orbit';
      this.lastX = e.clientX;
      this.lastY = e.clientY;
    } else if (e.button === 2) {
      this.draggingMode = 'pan';
      this.lastX = e.clientX;
      this.lastY = e.clientY;
    } else if (e.button === 0 && this.mode === 'orbit') {
      this.draggingMode = 'orbit';
      this.lastX = e.clientX;
      this.lastY = e.clientY;
    }
  };

  private readonly onMouseMove = (e: MouseEvent): void => {
    if (this.draggingMode === 'none') return;
    const dx = e.clientX - this.lastX;
    const dy = e.clientY - this.lastY;
    this.lastX = e.clientX;
    this.lastY = e.clientY;

    if (this.draggingMode === 'orbit') {
      this.applyLookDelta(dx * 0.0065, dy * 0.0055);
    } else if (this.draggingMode === 'pan') {
      const panScale = 0.0032 * this.userZoomDist;
      const right = new THREE.Vector3(1, 0, 0).applyQuaternion(this.camera.quaternion);
      const up = new THREE.Vector3(0, 1, 0).applyQuaternion(this.camera.quaternion);
      this.panOffset.addScaledVector(right, -dx * panScale);
      this.panOffset.addScaledVector(up, dy * panScale);
      this.panOffset.clampLength(0, 4.5);
    }
  };

  private readonly onMouseUp = (): void => {
    this.draggingMode = 'none';
  };

  private readonly onWheel = (e: WheelEvent): void => {
    e.preventDefault();
    const factor = 1 + Math.sign(e.deltaY) * 0.1;
    this.userZoomDist = clamp(this.userZoomDist * factor, 1.1, 24.0);
  };

  private readonly onPointerDown = (e: PointerEvent): void => {
    if (e.pointerType !== 'touch') return;
    e.preventDefault();
    this.canvas.setPointerCapture?.(e.pointerId);
    this.activeTouches.set(e.pointerId, { x: e.clientX, y: e.clientY });

    if (this.activeTouches.size === 1) {
      this.touchDownX = e.clientX;
      this.touchDownY = e.clientY;
      this.touchMoved = false;
      this.lastPinchDist = 0;
    } else if (this.activeTouches.size === 2) {
      const pts = Array.from(this.activeTouches.values());
      this.lastPinchDist = Math.hypot(pts[1].x - pts[0].x, pts[1].y - pts[0].y);
      this.touchMoved = true;
    }
  };

  private readonly onPointerMove = (e: PointerEvent): void => {
    if (e.pointerType !== 'touch') return;
    const prev = this.activeTouches.get(e.pointerId);
    if (!prev) return;
    e.preventDefault();

    const dx = e.clientX - prev.x;
    const dy = e.clientY - prev.y;
    prev.x = e.clientX;
    prev.y = e.clientY;

    if (this.activeTouches.size === 1) {
      if (Math.hypot(e.clientX - this.touchDownX, e.clientY - this.touchDownY) > 18) {
        this.touchMoved = true;
      }
      this.applyLookDelta(dx * 0.0075, dy * 0.006);
    } else if (this.activeTouches.size === 2) {
      const pts = Array.from(this.activeTouches.values());
      const dist = Math.hypot(pts[1].x - pts[0].x, pts[1].y - pts[0].y);
      if (this.lastPinchDist > 12 && dist > 12) {
        const scale = this.lastPinchDist / dist;
        this.userZoomDist = clamp(this.userZoomDist * scale, 1.1, 24.0);
      }
      this.lastPinchDist = dist;
    }
  };

  private readonly onPointerUp = (e: PointerEvent): void => {
    if (e.pointerType !== 'touch') return;
    const wasSingle = this.activeTouches.size === 1;
    this.activeTouches.delete(e.pointerId);
    if (this.activeTouches.size < 2) {
      this.lastPinchDist = 0;
    }
    if (wasSingle && !this.touchMoved && e.type === 'pointerup') {
      const now = performance.now();
      if (now - this.lastTapMs < 300) {
        this.resetOffsets();
        this.lastTapMs = 0;
      } else {
        this.lastTapMs = now;
      }
    }
  };

  public update(
    dt: number,
    x: number,
    y: number,
    z: number,
    yaw: number,
    roadPitch: number,
    pitch: number,
    heave: number,
    speedMs: number,
    roadRoll = 0,
    roll = 0,
    bodyQuat?: [number, number, number, number],
    rideHeightOffsetM = 0,
  ): void {
    const sinY = Math.sin(yaw);
    const cosY = Math.cos(yaw);
    const fwdX = sinY;
    const fwdZ = cosY;

    const desiredNear = this.mode === 'cockpit' ? 0.04 : this.mode === 'hood' ? 0.08 : 0.25;
    if (Math.abs(this.camera.near - desiredNear) > 0.005) {
      this.camera.near = desiredNear;
      this.camera.updateProjectionMatrix();
    }

    // Match CarModel.root.quaternion identically whenever 6-DOF bodyQuat is available
    const setBodyQuat = (scaleEuler = 1.0): void => {
      if (bodyQuat) {
        this.tmpQuat.set(bodyQuat[0], bodyQuat[1], bodyQuat[2], bodyQuat[3]).normalize();
      } else {
        this.tmpEuler.set(roadPitch, yaw, roadRoll);
        this.tmpQuat.setFromEuler(this.tmpEuler);
        this.tmpChassisEuler.set(pitch * scaleEuler, 0, roll * scaleEuler);
        this.tmpChassisQuat.setFromEuler(this.tmpChassisEuler);
        this.tmpQuat.multiply(this.tmpChassisQuat);
      }
    };

    if (this.mode === 'cockpit') {
      setBodyQuat(0.6);

      this.tmpVec.copy(this.driverEyeLocal);
      this.tmpVec.y += bodyQuat ? rideHeightOffsetM : heave * 0.6;
      this.tmpVec.applyQuaternion(this.tmpQuat);
      this.camera.position.set(x + this.tmpVec.x, y + this.tmpVec.y, z + this.tmpVec.z);

      const lookYaw = this.userYawOffset;
      const lookPitch = clamp(this.userPitchOffset, -1.52, 1.52);
      this.tmpFwd.set(
        Math.sin(lookYaw) * Math.cos(lookPitch),
        Math.sin(lookPitch),
        Math.cos(lookYaw) * Math.cos(lookPitch),
      );
      this.tmpFwd.applyQuaternion(this.tmpQuat);
      this.tmpUp.set(0, 1, 0).applyQuaternion(this.tmpQuat);
      this.camera.up.copy(this.tmpUp);
      this.desiredLook.copy(this.camera.position).addScaledVector(this.tmpFwd, 12);
      this.camera.lookAt(this.desiredLook);
      if (Math.abs(this.camera.fov - this.cockpitFovDeg) > 0.1) {
        this.camera.fov = this.cockpitFovDeg;
        this.camera.updateProjectionMatrix();
      }
      return;
    }

    if (this.mode === 'hood') {
      setBodyQuat(1.0);

      // Anchor in exact car-local coordinates (ahead of Windshield.001 z<=1.172, above Hood crest y<=0.947)
      this.tmpVec.set(0, 1.06 + (bodyQuat ? rideHeightOffsetM : heave), 1.35);
      this.tmpVec.applyQuaternion(this.tmpQuat);
      this.desiredPos.set(x + this.tmpVec.x, y + this.tmpVec.y, z + this.tmpVec.z);

      const lookYaw = this.userYawOffset;
      const lookPitch = clamp(-0.14 - this.userPitchOffset * 0.42, -1.35, 1.35);
      this.tmpFwd.set(
        Math.sin(lookYaw) * Math.cos(lookPitch),
        Math.sin(lookPitch),
        Math.cos(lookYaw) * Math.cos(lookPitch),
      );
      this.tmpFwd.applyQuaternion(this.tmpQuat);
      this.tmpUp.set(0, 1, 0).applyQuaternion(this.tmpQuat);
      this.camera.up.copy(this.tmpUp);
      this.camera.position.copy(this.desiredPos);
      this.desiredLook.copy(this.desiredPos).addScaledVector(this.tmpFwd, 14);
      this.camera.lookAt(this.desiredLook);
      if (Math.abs(this.camera.fov - 66) > 0.1) {
        this.camera.fov = 66;
        this.camera.updateProjectionMatrix();
      }
      return;
    }

    this.camera.up.set(0, 1, 0);

    if (this.mode === 'wheel') {
      const dist = clamp(this.userZoomDist, 1.8, 8.0);
      const ang = this.userYawOffset;
      setBodyQuat(1.0);

      // Anchor strictly to the front-left wheel hub in car-local space (matches flips & steep inclines)
      this.tmpVec.set(0.78, 0.34 + (bodyQuat ? rideHeightOffsetM : 0), 1.28);
      this.tmpVec.applyQuaternion(this.tmpQuat);
      const baseX = x + this.tmpVec.x;
      const baseY = y + this.tmpVec.y;
      const baseZ = z + this.tmpVec.z;

      this.tmpFwd.set(Math.cos(ang), Math.sin(this.userPitchOffset), Math.sin(ang)).normalize();
      this.tmpFwd.applyQuaternion(this.tmpQuat);
      this.desiredPos.set(
        baseX + this.tmpFwd.x * dist + this.panOffset.x,
        baseY + this.tmpFwd.y * dist + this.panOffset.y,
        baseZ + this.tmpFwd.z * dist + this.panOffset.z,
      );
      this.desiredLook.set(baseX + this.panOffset.x, baseY + this.panOffset.y, baseZ + this.panOffset.z);
      const wheelLerp = 1 - Math.exp(-14 * dt);
      this.smoothPos.lerp(this.desiredPos, wheelLerp);
      this.smoothLook.lerp(this.desiredLook, wheelLerp);
      this.camera.position.copy(this.smoothPos);
      this.camera.lookAt(this.smoothLook);
      if (Math.abs(this.camera.fov - 48) > 0.1) {
        this.camera.fov = 48;
        this.camera.updateProjectionMatrix();
      }
      return;
    }

    // Chase & Orbit modes both support full MMB orbit, right-drag/Shift-MMB pan, and scroll zoom
    const isOrbit = this.mode === 'orbit';
    const dynamicDist = isOrbit ? this.userZoomDist : this.userZoomDist + Math.min(1.6, speedMs * 0.04);
    const orbitYaw = (isOrbit ? 0 : yaw) + Math.PI + this.userYawOffset;
    const baseElev = isOrbit ? 0.22 : 0.26;
    const elev = clamp(baseElev + this.userPitchOffset, -1.48, 1.52);

    const horiz = Math.cos(elev) * dynamicDist;
    const vert = Math.sin(elev) * dynamicDist;

    let targetX = x + (isOrbit ? 0 : fwdX * 1.2) + this.panOffset.x;
    let targetY = y + 0.92 + this.panOffset.y;
    let targetZ = z + (isOrbit ? 0 : fwdZ * 1.2) + this.panOffset.z;
    if (bodyQuat) {
      setBodyQuat(1.0);
      this.tmpVec.set(0, 0.92 + rideHeightOffsetM, isOrbit ? 0 : 1.2).applyQuaternion(this.tmpQuat);
      targetX = x + this.tmpVec.x + this.panOffset.x;
      targetY = y + this.tmpVec.y + this.panOffset.y;
      targetZ = z + this.tmpVec.z + this.panOffset.z;
    }

    this.desiredPos.set(
      targetX + Math.sin(orbitYaw) * horiz,
      isOrbit ? targetY + vert : Math.max(y + 0.12, targetY + vert),
      targetZ + Math.cos(orbitYaw) * horiz,
    );
    this.desiredLook.set(targetX, targetY, targetZ);

    const posRate = this.draggingMode !== 'none' ? 20 : 11;
    const posLerp = 1 - Math.exp(-posRate * dt);
    const lookLerp = 1 - Math.exp(-16 * dt);
    this.smoothPos.lerp(this.desiredPos, posLerp);
    this.smoothLook.lerp(this.desiredLook, lookLerp);
    this.camera.position.copy(this.smoothPos);
    this.camera.lookAt(this.smoothLook);

    const targetFov = isOrbit ? 52 : 55 + Math.min(14, speedMs * 0.32);
    if (Math.abs(this.camera.fov - targetFov) > 0.08) {
      this.camera.fov += (targetFov - this.camera.fov) * (1 - Math.exp(-5 * dt));
      this.camera.updateProjectionMatrix();
    }
  }
}
