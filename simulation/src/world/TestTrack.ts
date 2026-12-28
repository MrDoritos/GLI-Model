import * as THREE from 'three';
import type { SurfaceQuery, SurfaceSample } from '../vehicle/VehicleDynamics.ts';

interface SpeedBump {
  x: number;
  z: number;
  halfWidth: number;
  halfLength: number;
  height: number;
}

interface TestRamp {
  x: number;
  zStart: number;
  zEnd: number;
  halfWidth: number;
  height: number;
}

export class TestTrack {
  public readonly envGroup = new THREE.Group(); // always visible: sky & lighting
  public readonly group = new THREE.Group(); // proving ground track geometry only
  public readonly sunLight: THREE.DirectionalLight;
  private readonly skyDome: THREE.Mesh;
  private readonly shadowHalfExtent = 20;
  private shadowMapSize = 2048;

  private readonly bumps: SpeedBump[] = [
    { x: 18, z: 32, halfWidth: 6.5, halfLength: 0.75, height: 0.085 },
    { x: 18, z: 42, halfWidth: 6.5, halfLength: 0.75, height: 0.105 },
    { x: 18, z: 52, halfWidth: 6.5, halfLength: 0.9, height: 0.095 },
    // Offset left/right articulation bumps
    { x: 15.8, z: 68, halfWidth: 2.0, halfLength: 0.9, height: 0.11 },
    { x: 20.2, z: 75, halfWidth: 2.0, halfLength: 0.9, height: 0.11 },
    { x: 15.8, z: 82, halfWidth: 2.0, halfLength: 0.9, height: 0.11 },
  ];

  private readonly ramp: TestRamp = {
    x: 18,
    zStart: 100,
    zEnd: 122,
    halfWidth: 4.5,
    height: 1.15,
  };

  constructor(scene: THREE.Scene, renderer: THREE.WebGLRenderer) {
    // Sky background & fog
    scene.background = new THREE.Color(0x8db2d6);
    scene.fog = new THREE.FogExp2(0xb8cde0, 0.0018);

    // Procedural PMREM environment map for crisp metallic paint & glass reflections
    scene.environment = this.createProceduralEnvironment(renderer);

    // Sky dome gradient (permanent env group, follows car to avoid horizon/clip flicker)
    this.skyDome = this.createSkyDome();
    this.envGroup.add(this.skyDome);

    // Lighting (permanent env group)
    const hemi = new THREE.HemisphereLight(0xcfe4ff, 0x3b4048, 0.85);
    this.envGroup.add(hemi);

    this.sunLight = new THREE.DirectionalLight(0xfff5e4, 2.35);
    this.sunLight.position.set(45, 75, 35);
    this.sunLight.castShadow = true;
    this.sunLight.shadow.mapSize.set(this.shadowMapSize, this.shadowMapSize);
    this.sunLight.shadow.camera.near = 5;
    this.sunLight.shadow.camera.far = 200;
    const d = this.shadowHalfExtent;
    this.sunLight.shadow.camera.left = -d;
    this.sunLight.shadow.camera.right = d;
    this.sunLight.shadow.camera.top = d;
    this.sunLight.shadow.camera.bottom = -d;
    this.sunLight.shadow.bias = -0.00025;
    this.sunLight.shadow.normalBias = 0.04;
    this.envGroup.add(this.sunLight);
    this.envGroup.add(this.sunLight.target);

    // Ground asphalt proving pad (800m x 800m)
    const groundTex = this.createAsphaltTexture();
    const groundGeo = new THREE.PlaneGeometry(800, 800);
    groundGeo.rotateX(-Math.PI / 2);
    const groundMat = new THREE.MeshStandardMaterial({
      map: groundTex,
      roughness: 0.88,
      metalness: 0.04,
    });
    const ground = new THREE.Mesh(groundGeo, groundMat);
    ground.receiveShadow = true;
    this.group.add(ground);

    // Quarter-mile acceleration strip (402m along +Z from x = 0)
    this.buildDragStrip();

    // Skidpad circles centered at (-58, 70)
    this.buildSkidpad(-58, 70);

    // Slalom cones along x = -18, z = 25..155
    this.buildSlalom(-18, 25, 155, 16);

    // Suspension test bumps & smooth test ramp along x = 18
    this.buildSuspensionZone();

    // Horizon reference pylons around perimeter
    this.buildPerimeterMarkers();

    scene.add(this.envGroup);
    scene.add(this.group);
  }

  public setShadowQuality(enabled: boolean, mapSize: number): void {
    this.sunLight.castShadow = enabled;
    if (mapSize !== this.shadowMapSize && mapSize > 0) {
      this.shadowMapSize = mapSize;
      this.sunLight.shadow.mapSize.set(mapSize, mapSize);
      if (this.sunLight.shadow.map) {
        this.sunLight.shadow.map.dispose();
        this.sunLight.shadow.map = null;
      }
      this.sunLight.shadow.needsUpdate = true;
    }
  }

  public updateSunTarget(carX: number, carZ: number, carY = 0): void {
    // Keep sky dome centered on camera/car so high-speed driving never clips the horizon
    this.skyDome.position.set(carX, carY, carZ);

    // Texel-snap shadow frustum in world XZ to eliminate shadow-edge swimming/flicker at speed
    const texelStep = (2 * this.shadowHalfExtent) / Math.max(256, this.shadowMapSize);
    const snapX = Math.round(carX / texelStep) * texelStep;
    const snapZ = Math.round(carZ / texelStep) * texelStep;
    const snapY = Math.round(carY / texelStep) * texelStep;

    this.sunLight.position.set(snapX + 45, snapY + 75, snapZ + 35);
    this.sunLight.target.position.set(snapX, snapY, snapZ);
    this.sunLight.updateMatrixWorld();
    this.sunLight.target.updateMatrixWorld();
  }

  public readonly getSurface: SurfaceQuery = (wx: number, wz: number): SurfaceSample => {
    let height = 0;

    // Speed bumps (smooth cosine profile)
    for (const b of this.bumps) {
      const dx = Math.abs(wx - b.x);
      const dz = Math.abs(wz - b.z);
      if (dx <= b.halfWidth && dz <= b.halfLength) {
        const u = dz / b.halfLength;
        const h = b.height * 0.5 * (1 + Math.cos(Math.PI * u));
        if (h > height) height = h;
      }
    }

    // Smooth symmetric ramp (up 11m, down 11m)
    const r = this.ramp;
    if (Math.abs(wx - r.x) <= r.halfWidth && wz >= r.zStart && wz <= r.zEnd) {
      const t = (wz - r.zStart) / (r.zEnd - r.zStart); // 0..1
      const h = r.height * Math.pow(Math.sin(Math.PI * t), 1.4);
      if (h > height) height = h;
    }

    return { height, gripMultiplier: 1.0 };
  };

  private createProceduralEnvironment(renderer: THREE.WebGLRenderer): THREE.Texture {
    const envScene = new THREE.Scene();
    const skyGeo = new THREE.SphereGeometry(50, 48, 32);
    const skyCanvas = document.createElement('canvas');
    skyCanvas.width = 1024;
    skyCanvas.height = 512;
    const ctx = skyCanvas.getContext('2d')!;

    // Rich outdoor sky + horizon glow + warm asphalt ground bounce for metallic paint & glass
    const grad = ctx.createLinearGradient(0, 0, 0, 512);
    grad.addColorStop(0.0, '#103066');
    grad.addColorStop(0.28, '#3f7ec2');
    grad.addColorStop(0.45, '#b8d7f5');
    grad.addColorStop(0.495, '#f6f9ff');
    grad.addColorStop(0.515, '#5b5e66');
    grad.addColorStop(0.62, '#2f333a');
    grad.addColorStop(1.0, '#12151b');
    ctx.fillStyle = grad;
    ctx.fillRect(0, 0, 1024, 512);

    // Subtle crisp sky studio softbox strips for automotive clearcoat highlights
    ctx.fillStyle = 'rgba(255, 255, 255, 0.32)';
    ctx.fillRect(110, 90, 210, 22);
    ctx.fillRect(580, 110, 240, 18);

    // Soft bright cloud wisps near mid-sky
    for (let i = 0; i < 16; i++) {
      const cx = ((i * 173) % 980) + 20;
      const cy = 140 + ((i * 37) % 85);
      const rx = 55 + ((i * 29) % 70);
      const ry = 8 + (i % 5) * 3;
      const cg = ctx.createRadialGradient(cx, cy, 2, cx, cy, rx);
      cg.addColorStop(0, 'rgba(255,255,255,0.42)');
      cg.addColorStop(1, 'rgba(255,255,255,0)');
      ctx.save();
      ctx.translate(cx, cy);
      ctx.scale(1, ry / rx);
      ctx.fillStyle = cg;
      ctx.beginPath();
      ctx.arc(0, 0, rx, 0, Math.PI * 2);
      ctx.fill();
      ctx.restore();
    }

    // Crisp sun specular highlight
    const sunGrad = ctx.createRadialGradient(710, 130, 4, 710, 130, 90);
    sunGrad.addColorStop(0, '#ffffff');
    sunGrad.addColorStop(0.22, 'rgba(255,244,214,0.92)');
    sunGrad.addColorStop(1, 'rgba(255,244,214,0)');
    ctx.fillStyle = sunGrad;
    ctx.fillRect(600, 30, 220, 220);

    const tex = new THREE.CanvasTexture(skyCanvas);
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.mapping = THREE.EquirectangularReflectionMapping;
    const skyMat = new THREE.MeshBasicMaterial({ map: tex, side: THREE.BackSide });
    envScene.add(new THREE.Mesh(skyGeo, skyMat));

    const pmrem = new THREE.PMREMGenerator(renderer);
    pmrem.compileEquirectangularShader();
    const target = pmrem.fromScene(envScene, 0.02);
    pmrem.dispose();
    tex.dispose();
    return target.texture;
  }

  private createSkyDome(): THREE.Mesh {
    const canvas = document.createElement('canvas');
    canvas.width = 16;
    canvas.height = 256;
    const ctx = canvas.getContext('2d')!;
    const grad = ctx.createLinearGradient(0, 0, 0, 256);
    grad.addColorStop(0.0, '#1d4d8f');
    grad.addColorStop(0.42, '#6ca1d4');
    grad.addColorStop(0.52, '#dce8f5');
    grad.addColorStop(0.56, '#9cb0c4');
    grad.addColorStop(1.0, '#444b54');
    ctx.fillStyle = grad;
    ctx.fillRect(0, 0, 16, 256);

    const tex = new THREE.CanvasTexture(canvas);
    tex.colorSpace = THREE.SRGBColorSpace;
    const mat = new THREE.MeshBasicMaterial({ map: tex, side: THREE.BackSide, depthWrite: false, fog: false });
    return new THREE.Mesh(new THREE.SphereGeometry(520, 24, 16), mat);
  }

  private createAsphaltTexture(): THREE.CanvasTexture {
    const size = 512;
    const canvas = document.createElement('canvas');
    canvas.width = size;
    canvas.height = size;
    const ctx = canvas.getContext('2d')!;

    ctx.fillStyle = '#2d3138';
    ctx.fillRect(0, 0, size, size);

    // Subtle asphalt grain
    for (let i = 0; i < 6500; i++) {
      const x = Math.random() * size;
      const y = Math.random() * size;
      const shade = 38 + Math.floor(Math.random() * 24);
      ctx.fillStyle = `rgb(${shade},${shade + 2},${shade + 5})`;
      ctx.fillRect(x, y, 2, 2);
    }

    // Crisp 10m metric grid lines
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.08)';
    ctx.lineWidth = 2;
    ctx.strokeRect(1, 1, size - 2, size - 2);

    ctx.strokeStyle = 'rgba(255, 255, 255, 0.035)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(size / 2, 0);
    ctx.lineTo(size / 2, size);
    ctx.moveTo(0, size / 2);
    ctx.lineTo(size, size / 2);
    ctx.stroke();

    const tex = new THREE.CanvasTexture(canvas);
    tex.wrapS = THREE.RepeatWrapping;
    tex.wrapT = THREE.RepeatWrapping;
    tex.repeat.set(80, 80);
    tex.anisotropy = 8;
    tex.colorSpace = THREE.SRGBColorSpace;
    return tex;
  }

  private buildDragStrip(): void {
    const stripMat = new THREE.MeshStandardMaterial({ color: 0x25282e, roughness: 0.86 });
    const strip = new THREE.Mesh(new THREE.PlaneGeometry(10, 440), stripMat);
    strip.rotation.x = -Math.PI / 2;
    strip.position.set(0, 0.006, 200);
    strip.receiveShadow = true;
    this.group.add(strip);

    const whiteMat = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.7 });
    const redMat = new THREE.MeshStandardMaterial({ color: 0xef4444, roughness: 0.65 });

    // Side lines
    for (const sx of [-4.6, 4.6]) {
      const line = new THREE.Mesh(new THREE.PlaneGeometry(0.18, 430), whiteMat);
      line.rotation.x = -Math.PI / 2;
      line.position.set(sx, 0.012, 200);
      this.group.add(line);
    }

    // Start line & distance markers (50, 100, 200, 300, 402m quarter mile)
    const markers: Array<[number, string, number]> = [
      [0, 'START', 0x22c55e],
      [50, '50m', 0xffffff],
      [100, '100m', 0xffffff],
      [200, '200m', 0xffffff],
      [300, '300m', 0xffffff],
      [402.3, '1/4 MI', 0xef4444],
    ];

    for (const [mz, label, color] of markers) {
      const stripe = new THREE.Mesh(
        new THREE.PlaneGeometry(9.0, mz === 0 ? 0.45 : 0.25),
        mz === 402.3 ? redMat : whiteMat,
      );
      stripe.rotation.x = -Math.PI / 2;
      stripe.position.set(0, 0.014, mz);
      this.group.add(stripe);

      // Signboard on right side
      this.addSignPost(6.2, mz, label, `#${color.toString(16).padStart(6, '0')}`);
    }
  }

  private buildSkidpad(cx: number, cz: number): void {
    const ringMat = new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.75 });
    for (const radius of [15, 30, 45]) {
      const ring = new THREE.Mesh(new THREE.RingGeometry(radius - 0.14, radius + 0.14, 72), ringMat);
      ring.rotation.x = -Math.PI / 2;
      ring.position.set(cx, 0.013, cz);
      this.group.add(ring);
    }
  }

  private buildSlalom(x: number, zStart: number, zEnd: number, spacing: number): void {
    const coneGeo = new THREE.ConeGeometry(0.22, 0.68, 12);
    const coneMat = new THREE.MeshStandardMaterial({ color: 0xff5a1f, roughness: 0.55 });
    const baseGeo = new THREE.BoxGeometry(0.46, 0.05, 0.46);
    const baseMat = new THREE.MeshStandardMaterial({ color: 0x1e2024, roughness: 0.85 });

    for (let z = zStart; z <= zEnd; z += spacing) {
      const g = new THREE.Group();
      const base = new THREE.Mesh(baseGeo, baseMat);
      base.position.y = 0.025;
      const cone = new THREE.Mesh(coneGeo, coneMat);
      cone.position.y = 0.36;
      cone.castShadow = true;
      g.add(base, cone);
      g.position.set(x, 0, z);
      this.group.add(g);
    }
    this.addSignPost(x - 3.5, zStart - 4, 'SLALOM', '#ff5a1f');
  }

  private buildSuspensionZone(): void {
    const bumpMat = new THREE.MeshStandardMaterial({ color: 0xeab308, roughness: 0.7 });
    this.addSignPost(11.0, 26, 'SUSPENSION', '#eab308');

    for (const b of this.bumps) {
      const segs = 16;
      const geo = new THREE.PlaneGeometry(b.halfWidth * 2, b.halfLength * 2, 1, segs);
      geo.rotateX(-Math.PI / 2);
      const pos = geo.attributes.position as THREE.BufferAttribute;
      for (let i = 0; i < pos.count; i++) {
        const dz = pos.getZ(i);
        const u = Math.min(1, Math.abs(dz) / b.halfLength);
        const h = b.height * 0.5 * (1 + Math.cos(Math.PI * u));
        pos.setY(i, h + 0.008);
      }
      geo.computeVertexNormals();
      const mesh = new THREE.Mesh(geo, bumpMat);
      mesh.position.set(b.x, 0, b.z);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      this.group.add(mesh);
    }

    // Smooth test ramp
    const r = this.ramp;
    const len = r.zEnd - r.zStart;
    const rampGeo = new THREE.PlaneGeometry(r.halfWidth * 2, len, 4, 40);
    rampGeo.rotateX(-Math.PI / 2);
    const pos = rampGeo.attributes.position as THREE.BufferAttribute;
    for (let i = 0; i < pos.count; i++) {
      const localZ = pos.getZ(i) + len * 0.5;
      const t = Math.max(0, Math.min(1, localZ / len));
      const h = r.height * Math.pow(Math.sin(Math.PI * t), 1.4);
      pos.setY(i, h + 0.006);
    }
    rampGeo.computeVertexNormals();
    const rampMat = new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.78 });
    const rampMesh = new THREE.Mesh(rampGeo, rampMat);
    rampMesh.position.set(r.x, 0, (r.zStart + r.zEnd) * 0.5);
    rampMesh.castShadow = true;
    rampMesh.receiveShadow = true;
    this.group.add(rampMesh);
  }

  private buildPerimeterMarkers(): void {
    const pylonGeo = new THREE.BoxGeometry(1.5, 10, 1.5);
    const pylonMat = new THREE.MeshStandardMaterial({ color: 0x64748b, roughness: 0.65 });
    const stripeMat = new THREE.MeshStandardMaterial({ color: 0xef4444, roughness: 0.5 });

    for (let angle = 0; angle < Math.PI * 2; angle += Math.PI / 8) {
      const dist = 260;
      const px = Math.cos(angle) * dist;
      const pz = Math.sin(angle) * dist;
      const p = new THREE.Mesh(pylonGeo, pylonMat);
      p.position.set(px, 5, pz);
      const cap = new THREE.Mesh(new THREE.BoxGeometry(1.6, 1.2, 1.6), stripeMat);
      cap.position.set(px, 9.6, pz);
      this.group.add(p, cap);
    }
  }

  private addSignPost(x: number, z: number, text: string, accentHex: string): void {
    const pole = new THREE.Mesh(
      new THREE.CylinderGeometry(0.05, 0.05, 2.2, 8),
      new THREE.MeshStandardMaterial({ color: 0x64748b, metalness: 0.6, roughness: 0.4 }),
    );
    pole.position.set(x, 1.1, z);
    pole.castShadow = true;

    const canvas = document.createElement('canvas');
    canvas.width = 256;
    canvas.height = 96;
    const ctx = canvas.getContext('2d')!;
    ctx.fillStyle = '#0f172a';
    ctx.fillRect(0, 0, 256, 96);
    ctx.strokeStyle = accentHex;
    ctx.lineWidth = 8;
    ctx.strokeRect(4, 4, 248, 88);
    ctx.fillStyle = '#f8fafc';
    ctx.font = 'bold 42px sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(text, 128, 50);

    const tex = new THREE.CanvasTexture(canvas);
    tex.colorSpace = THREE.SRGBColorSpace;
    const sign = new THREE.Mesh(
      new THREE.BoxGeometry(1.8, 0.68, 0.06),
      new THREE.MeshStandardMaterial({ map: tex, roughness: 0.5 }),
    );
    sign.position.set(x, 2.25, z);
    sign.castShadow = true;
    this.group.add(pole, sign);
  }
}
