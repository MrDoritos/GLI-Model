import * as THREE from 'three';

export interface PaintPreset {
  id: string;
  name: string;
  swatchHex: string;
  baseHex: string;
  flopHex: string;
  flakeHex: string;
  metallic: number;
  roughness: number;
  flakeStrength: number;
  flopStrength: number;
  flakeScale: number;
  clearcoat: number;
  clearcoatRoughness: number;
}

/**
 * Authentic VW Mk5 GLI & OEM finishes.
 * - Default matches original Blender 'New Paint' / Platinum Gray Metallic (LD7X).
 * - Solid gloss colors (Fahrenheit Yellow LY1C, Fahrenheit Orange LD1B, Tornado Red LY3D,
 *   Candy White LB9A) are properly non-metallic (metallic=0, flakeStrength=0).
 */
export const PAINT_PRESETS: PaintPreset[] = [
  {
    id: 'platinum-gray',
    name: 'Platinum Gray Metallic (LD7X)',
    swatchHex: '#454b54',
    baseHex: '#454b54',
    flopHex: '#1d2128',
    flakeHex: '#a2b4cf',
    metallic: 0.82,
    roughness: 0.20,
    flakeStrength: 0.34,
    flopStrength: 0.72,
    flakeScale: 250.0,
    clearcoat: 1.0,
    clearcoatRoughness: 0.03,
  },
  {
    id: 'united-gray',
    name: 'United Gray Metallic (LA7T)',
    swatchHex: '#565d68',
    baseHex: '#4f5662',
    flopHex: '#252a33',
    flakeHex: '#a5b7d8',
    metallic: 0.78,
    roughness: 0.22,
    flakeStrength: 0.32,
    flopStrength: 0.68,
    flakeScale: 240.0,
    clearcoat: 1.0,
    clearcoatRoughness: 0.035,
  },
  {
    id: 'fahrenheit-yellow',
    name: 'Fahrenheit Yellow (LY1C)',
    swatchHex: '#f2c200',
    baseHex: '#f0be00',
    flopHex: '#c79600',
    flakeHex: '#fff3a0',
    metallic: 0.0,
    roughness: 0.14,
    flakeStrength: 0.0,
    flopStrength: 0.14,
    flakeScale: 260.0,
    clearcoat: 1.0,
    clearcoatRoughness: 0.025,
  },
  {
    id: 'fahrenheit-orange',
    name: 'Fahrenheit Orange (LD1B)',
    swatchHex: '#ea5e08',
    baseHex: '#e65806',
    flopHex: '#b83c02',
    flakeHex: '#ffcf96',
    metallic: 0.0,
    roughness: 0.14,
    flakeStrength: 0.0,
    flopStrength: 0.14,
    flakeScale: 260.0,
    clearcoat: 1.0,
    clearcoatRoughness: 0.025,
  },
  {
    id: 'tornado-red',
    name: 'Tornado Red (LY3D)',
    swatchHex: '#b8141c',
    baseHex: '#b6111a',
    flopHex: '#7d090f',
    flakeHex: '#ff6670',
    metallic: 0.0,
    roughness: 0.14,
    flakeStrength: 0.0,
    flopStrength: 0.14,
    flakeScale: 280.0,
    clearcoat: 1.0,
    clearcoatRoughness: 0.025,
  },
  {
    id: 'blue-graphite',
    name: 'Blue Graphite Pearl (LC5F)',
    swatchHex: '#253952',
    baseHex: '#203754',
    flopHex: '#0b1420',
    flakeHex: '#6eb2ff',
    metallic: 0.78,
    roughness: 0.20,
    flakeStrength: 0.38,
    flopStrength: 0.72,
    flakeScale: 260.0,
    clearcoat: 1.0,
    clearcoatRoughness: 0.03,
  },
  {
    id: 'reflex-silver',
    name: 'Reflex Silver Metallic (LA7W)',
    swatchHex: '#9fa7b0',
    baseHex: '#9da6b0',
    flopHex: '#565f6a',
    flakeHex: '#e8f1ff',
    metallic: 0.88,
    roughness: 0.20,
    flakeStrength: 0.36,
    flopStrength: 0.65,
    flakeScale: 230.0,
    clearcoat: 1.0,
    clearcoatRoughness: 0.03,
  },
  {
    id: 'black-magic',
    name: 'Black Magic Pearl (LC9Z)',
    swatchHex: '#17191e',
    baseHex: '#14171c',
    flopHex: '#07080a',
    flakeHex: '#6b7fa8',
    metallic: 0.74,
    roughness: 0.16,
    flakeStrength: 0.28,
    flopStrength: 0.68,
    flakeScale: 260.0,
    clearcoat: 1.0,
    clearcoatRoughness: 0.028,
  },
  {
    id: 'candy-white',
    name: 'Candy White (LB9A)',
    swatchHex: '#e8ecef',
    baseHex: '#e4e8ec',
    flopHex: '#cfd6de',
    flakeHex: '#ffffff',
    metallic: 0.0,
    roughness: 0.14,
    flakeStrength: 0.0,
    flopStrength: 0.10,
    flakeScale: 260.0,
    clearcoat: 1.0,
    clearcoatRoughness: 0.025,
  },
];

export interface PaintUniforms {
  uBaseColor: { value: THREE.Color };
  uFlopColor: { value: THREE.Color };
  uFlakeColor: { value: THREE.Color };
  uFlakeStrength: { value: number };
  uFlopStrength: { value: number };
  uFlakeScale: { value: number };
  uFlakeMap: { value: THREE.Texture | null };
}

type ManagedMaterialKind = 'paint' | 'glass' | 'gloss' | 'standard';

interface ManagedMaterialEntry {
  mat: THREE.MeshStandardMaterial | THREE.MeshPhysicalMaterial;
  kind: ManagedMaterialKind;
  baseEnvIntensity: number;
  baseClearcoat: number;
  baseSide: THREE.Side;
}

/**
 * Generates a tileable 256×256 metallic-flake normal/sparkle CanvasTexture
 * (R/G = tangent normal tilt, B = flake sparkle mask). Replaces the costly
 * per-fragment 3×3×3 Voronoi hash loops (54 hashes/px) with a single texture tap.
 */
function createFlakeTexture(size = 256): THREE.CanvasTexture | null {
  if (typeof document === 'undefined') return null;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d');
  if (!ctx) return null;

  const img = ctx.createImageData(size, size);
  const data = img.data;
  // Neutral tangent normal (128, 128) with 0 sparkle intensity
  for (let i = 0; i < data.length; i += 4) {
    data[i] = 128;
    data[i + 1] = 128;
    data[i + 2] = 0;
    data[i + 3] = 255;
  }

  // Deterministic mulberry32 PRNG for consistent metallic flake across devices
  let seed = 0x51a7f1a3;
  const rand = (): number => {
    seed = (seed + 0x6d2b79f5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };

  const flakeCount = 2600;
  for (let f = 0; f < flakeCount; f++) {
    const cx = rand() * size;
    const cy = rand() * size;
    const radius = 0.85 + rand() * 1.45;
    const rCeil = Math.ceil(radius);
    const angle = rand() * Math.PI * 2;
    const tiltMag = 0.35 + rand() * 0.65;
    const nx = Math.cos(angle) * tiltMag;
    const ny = Math.sin(angle) * tiltMag;
    const sparklePeak = 0.45 + rand() * 0.55;

    const rByte = Math.max(0, Math.min(255, Math.round(128 + nx * 127)));
    const gByte = Math.max(0, Math.min(255, Math.round(128 + ny * 127)));

    for (let dy = -rCeil; dy <= rCeil; dy++) {
      const py = (((Math.floor(cy) + dy) % size) + size) % size;
      for (let dx = -rCeil; dx <= rCeil; dx++) {
        const dist = Math.hypot(dx + 0.5 - (cx - Math.floor(cx)), dy + 0.5 - (cy - Math.floor(cy)));
        if (dist > radius) continue;
        const px = (((Math.floor(cx) + dx) % size) + size) % size;
        const edge = 1.0 - dist / radius;
        const mask = Math.min(1, edge * 1.65) * sparklePeak;
        const bByte = Math.round(mask * 255);
        const idx = (py * size + px) * 4;
        if (bByte >= data[idx + 2]) {
          data[idx] = rByte;
          data[idx + 1] = gByte;
          data[idx + 2] = bByte;
        }
      }
    }
  }

  ctx.putImageData(img, 0, 0);
  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.colorSpace = THREE.NoColorSpace;
  tex.generateMipmaps = true;
  tex.minFilter = THREE.LinearMipmapLinearFilter;
  tex.magFilter = THREE.LinearFilter;
  tex.anisotropy = 4;
  tex.needsUpdate = true;
  return tex;
}

export class CarShaderLibrary {
  public readonly paintMaterial: THREE.MeshPhysicalMaterial;
  public readonly brakeMaterials: Array<THREE.MeshStandardMaterial | THREE.MeshPhysicalMaterial> = [];
  public readonly headlightMaterials: Array<THREE.MeshStandardMaterial | THREE.MeshPhysicalMaterial> = [];
  public readonly glassMaterials: THREE.MeshPhysicalMaterial[] = [];
  public readonly clusterMaterials: Array<THREE.MeshStandardMaterial | THREE.MeshPhysicalMaterial> = [];

  private readonly flakeTexture: THREE.CanvasTexture | null;
  private readonly paintUniforms: PaintUniforms;
  private readonly cache = new Map<string, THREE.Material>();
  private readonly managedMaterials: ManagedMaterialEntry[] = [];
  private currentPreset: PaintPreset = PAINT_PRESETS[0];
  private currentTier: 'low' | 'medium' | 'high' | 'ultra' = 'high';

  constructor(initialPreset: PaintPreset = PAINT_PRESETS[0]) {
    this.currentPreset = initialPreset;
    this.flakeTexture = createFlakeTexture(256);
    this.paintUniforms = {
      uBaseColor: { value: new THREE.Color(initialPreset.baseHex) },
      uFlopColor: { value: new THREE.Color(initialPreset.flopHex) },
      uFlakeColor: { value: new THREE.Color(initialPreset.flakeHex) },
      uFlakeStrength: { value: initialPreset.flakeStrength },
      uFlopStrength: { value: initialPreset.flopStrength },
      uFlakeScale: { value: initialPreset.flakeScale },
      uFlakeMap: { value: this.flakeTexture },
    };

    this.paintMaterial = this.createCarPaintMaterial(initialPreset);
    this.managedMaterials.push({
      mat: this.paintMaterial,
      kind: 'paint',
      baseEnvIntensity: this.paintMaterial.envMapIntensity,
      baseClearcoat: this.paintMaterial.clearcoat,
      baseSide: this.paintMaterial.side,
    });
  }

  public getCurrentPreset(): PaintPreset {
    return this.currentPreset;
  }

  /**
   * Downgrades non-paint / non-glass materials on Low & Medium presets:
   * - Keeps metallic/gloss car paint and tinted glass looking full quality.
   * - Switches opaque non-paint/non-glass materials to FrontSide on Low/Medium.
   * - Disables clearcoat on non-paint/non-glass glossy parts (rims, mirror base, lamps).
   * - Reduces envMapIntensity on non-paint/non-glass materials.
   */
  public setQualityTier(preset: 'low' | 'medium' | 'high' | 'ultra'): void {
    this.currentTier = preset;
    const isLow = preset === 'low';
    const isMid = preset === 'medium';
    const isDowngraded = isLow || isMid;

    if (this.flakeTexture) {
      const targetAniso = isDowngraded ? 1 : 4;
      if (this.flakeTexture.anisotropy !== targetAniso) {
        this.flakeTexture.anisotropy = targetAniso;
        this.flakeTexture.needsUpdate = true;
      }
    }

    const envScale = isLow ? 0.65 : isMid ? 0.85 : 1.0;

    for (const entry of this.managedMaterials) {
      if (entry.kind === 'paint' || entry.kind === 'glass') continue;
      const mat = entry.mat;
      const targetSide = isDowngraded ? THREE.FrontSide : entry.baseSide;
      let dirty = false;

      if (mat.side !== targetSide) {
        mat.side = targetSide;
        dirty = true;
      }
      mat.envMapIntensity = entry.baseEnvIntensity * envScale;

      if (mat instanceof THREE.MeshPhysicalMaterial && entry.baseClearcoat > 0) {
        const targetCc = isDowngraded ? 0 : entry.baseClearcoat;
        if (mat.clearcoat !== targetCc) {
          mat.clearcoat = targetCc;
          dirty = true;
        }
      }
      if (dirty) mat.needsUpdate = true;
    }
  }

  private registerManaged(
    mat: THREE.MeshStandardMaterial | THREE.MeshPhysicalMaterial,
    kind: ManagedMaterialKind,
  ): void {
    const entry: ManagedMaterialEntry = {
      mat,
      kind,
      baseEnvIntensity: mat.envMapIntensity,
      baseClearcoat: mat instanceof THREE.MeshPhysicalMaterial ? mat.clearcoat : 0,
      baseSide: mat.side,
    };
    this.managedMaterials.push(entry);
    if (this.currentTier === 'low' || this.currentTier === 'medium') {
      if (kind !== 'paint' && kind !== 'glass') {
        const envScale = this.currentTier === 'low' ? 0.65 : 0.85;
        mat.side = THREE.FrontSide;
        mat.envMapIntensity = entry.baseEnvIntensity * envScale;
        if (mat instanceof THREE.MeshPhysicalMaterial && entry.baseClearcoat > 0) {
          mat.clearcoat = 0;
        }
      }
    }
  }

  public applyPreset(presetId: string): PaintPreset {
    const preset = PAINT_PRESETS.find((p) => p.id === presetId) ?? PAINT_PRESETS[0];
    this.currentPreset = preset;

    this.paintUniforms.uBaseColor.value.set(preset.baseHex);
    this.paintUniforms.uFlopColor.value.set(preset.flopHex);
    this.paintUniforms.uFlakeColor.value.set(preset.flakeHex);
    this.paintUniforms.uFlakeStrength.value = preset.flakeStrength;
    this.paintUniforms.uFlopStrength.value = preset.flopStrength;
    this.paintUniforms.uFlakeScale.value = preset.flakeScale;

    this.paintMaterial.color.set(preset.baseHex);
    this.paintMaterial.metalness = preset.metallic;
    this.paintMaterial.roughness = preset.roughness;
    this.paintMaterial.clearcoat = preset.clearcoat;
    this.paintMaterial.clearcoatRoughness = preset.clearcoatRoughness;
    return preset;
  }

  public applyCustomColor(hex: string): void {
    const base = new THREE.Color(hex);
    const flop = base.clone().multiplyScalar(0.36);
    const flake = base.clone().lerp(new THREE.Color(0xdbeafe), 0.58);

    this.paintUniforms.uBaseColor.value.copy(base);
    this.paintUniforms.uFlopColor.value.copy(flop);
    this.paintUniforms.uFlakeColor.value.copy(flake);
    this.paintUniforms.uFlakeStrength.value = 0.28;
    this.paintUniforms.uFlopStrength.value = 0.65;

    this.paintMaterial.color.copy(base);
    this.paintMaterial.metalness = 0.72;
    this.paintMaterial.roughness = 0.19;
    this.paintMaterial.clearcoat = 1.0;
    this.paintMaterial.clearcoatRoughness = 0.032;
  }

  /**
   * Recreates Blender's 'New Paint' metallic flake + Fresnel flop + clearcoat shader
   * using a single tap from a pre-baked 256×256 tileable flake normal/sparkle texture
   * (dominant-axis object projection — zero UV requirement, ~90% cheaper on mobile GPUs).
   */
  private createCarPaintMaterial(preset: PaintPreset): THREE.MeshPhysicalMaterial {
    const mat = new THREE.MeshPhysicalMaterial({
      name: 'GLIMetallicPaint',
      color: new THREE.Color(preset.baseHex),
      metalness: preset.metallic,
      roughness: preset.roughness,
      clearcoat: preset.clearcoat,
      clearcoatRoughness: preset.clearcoatRoughness,
      ior: 1.5,
      reflectivity: 0.96,
      envMapIntensity: 1.85,
      side: THREE.DoubleSide,
    });

    const uniforms = this.paintUniforms;
    mat.onBeforeCompile = (shader) => {
      shader.uniforms.uBaseColor = uniforms.uBaseColor;
      shader.uniforms.uFlopColor = uniforms.uFlopColor;
      shader.uniforms.uFlakeColor = uniforms.uFlakeColor;
      shader.uniforms.uFlakeStrength = uniforms.uFlakeStrength;
      shader.uniforms.uFlopStrength = uniforms.uFlopStrength;
      shader.uniforms.uFlakeScale = uniforms.uFlakeScale;
      shader.uniforms.uFlakeMap = uniforms.uFlakeMap;

      shader.vertexShader = shader.vertexShader
        .replace(
          '#include <common>',
          `#include <common>
varying vec3 vPaintObjPos;
varying vec3 vPaintObjNorm;`,
        )
        .replace(
          '#include <begin_vertex>',
          `#include <begin_vertex>
vPaintObjPos = position;
vPaintObjNorm = normal;`,
        );

      shader.fragmentShader = shader.fragmentShader
        .replace(
          '#include <common>',
          `#include <common>
varying vec3 vPaintObjPos;
varying vec3 vPaintObjNorm;
uniform vec3 uBaseColor;
uniform vec3 uFlopColor;
uniform vec3 uFlakeColor;
uniform float uFlakeStrength;
uniform float uFlopStrength;
uniform float uFlakeScale;
uniform sampler2D uFlakeMap;`,
        )
        .replace(
          '#include <color_fragment>',
          `#include <color_fragment>
// Two-tone Fresnel metallic flop (scaled down by uFlopStrength for solid non-metallic gloss paints)
float gliNdotV = clamp(abs(dot(normalize(vNormal), normalize(vViewPosition))), 0.0, 1.0);
float gliFresnel = pow(1.0 - gliNdotV, 2.35);
vec3 gliBodyCol = mix(uBaseColor, uFlopColor, gliFresnel * uFlopStrength);
vec2 gliFlkTilt = vec2(0.0);

// Single-tap pre-baked 256×256 tileable metallic flake (skipped cleanly for solid colors)
if (uFlakeStrength > 0.001) {
  float gliDistFade = clamp(1.0 - length(vViewPosition) * 0.025, 0.25, 1.0);
  vec3 gliNAbs = abs(vPaintObjNorm);
  vec2 gliFlkUv = gliNAbs.x > gliNAbs.y && gliNAbs.x > gliNAbs.z
    ? vPaintObjPos.yz
    : (gliNAbs.y > gliNAbs.z ? vPaintObjPos.xz : vPaintObjPos.xy);
  vec3 gliFlk = texture2D(uFlakeMap, gliFlkUv * (uFlakeScale * 0.014)).rgb;
  gliFlkTilt = gliFlk.rg * 2.0 - 1.0;
  float gliMask = gliFlk.b;
  vec3 gliViewPerturb = normalize(normalize(vViewPosition) + vec3(gliFlkTilt, 0.0) * 0.30);
  float gliGlint = pow(clamp(dot(normalize(vNormal), gliViewPerturb), 0.0, 1.0), 16.0);
  float gliSparkle = gliGlint * gliMask * uFlakeStrength * 1.35 * gliDistFade * (0.55 + 0.45 * (1.0 - gliFresnel));
  diffuseColor.rgb = gliBodyCol + uFlakeColor * gliSparkle;
} else {
  diffuseColor.rgb = gliBodyCol;
}`,
        )
        .replace(
          '#include <normal_fragment_maps>',
          `#include <normal_fragment_maps>
if (uFlakeStrength > 0.001) {
  normal = normalize(normal + vec3(gliFlkTilt, 0.0) * (0.04 * uFlakeStrength));
}`,
        );
    };

    mat.customProgramCacheKey = () => 'gli-metallic-flake-baked256-v1';
    return mat;
  }

  public upgradeMaterial(srcMat: THREE.Material): THREE.Material {
    const name = srcMat.name;
    if (name === 'New Paint' || name === 'Paint' || name === 'Material.012') {
      return this.paintMaterial;
    }

    const cached = this.cache.get(name);
    if (cached) return cached;

    let mat: THREE.MeshStandardMaterial | THREE.MeshPhysicalMaterial;
    let kind: ManagedMaterialKind = 'standard';

    // --- Dielectric (non-metallic) materials: glass, plastics, lamps, rubber, carpet ---
    if (name === 'New Tinted Glass' || name === 'Tinted Glass') {
      kind = 'glass';
      const isGreenTint = name === 'New Tinted Glass';
      mat = new THREE.MeshPhysicalMaterial({
        name,
        color: new THREE.Color(isGreenTint ? 0x7b9882 : 0x7d8a90),
        metalness: 0.0,
        roughness: 0.03,
        clearcoat: 1.0,
        clearcoatRoughness: 0.02,
        ior: 1.5,
        reflectivity: 0.75,
        transparent: true,
        opacity: 0.22,
        depthWrite: false,
        envMapIntensity: 1.45,
        side: THREE.DoubleSide,
      });
      mat.onBeforeCompile = (shader) => {
        shader.fragmentShader = shader.fragmentShader.replace(
          '#include <opaque_fragment>',
          `float gliGlassF = pow(1.0 - clamp(abs(dot(normalize(vNormal), normalize(vViewPosition))), 0.0, 1.0), 3.2);
diffuseColor.a = clamp(diffuseColor.a + gliGlassF * 0.28, 0.0, 0.62);
#include <opaque_fragment>`,
        );
      };
      mat.customProgramCacheKey = () => 'gli-fresnel-glass-v2';
      this.glassMaterials.push(mat as THREE.MeshPhysicalMaterial);
    } else if (name === 'Clear Plastic' || name === 'Xenon Lens') {
      kind = 'glass';
      mat = new THREE.MeshPhysicalMaterial({
        name,
        color: new THREE.Color(0xe6f0ff),
        metalness: 0.0,
        roughness: 0.03,
        clearcoat: 1.0,
        clearcoatRoughness: 0.02,
        ior: 1.58,
        reflectivity: 1.0,
        transparent: true,
        opacity: name === 'Clear Plastic' ? 0.10 : 0.22,
        depthWrite: false,
        envMapIntensity: 2.0,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Material.004') {
      kind = 'gloss';
      mat = new THREE.MeshPhysicalMaterial({
        name,
        color: new THREE.Color(0xa8090e),
        metalness: 0.0,
        roughness: 0.14,
        clearcoat: 1.0,
        clearcoatRoughness: 0.03,
        emissive: new THREE.Color(0xff1418),
        emissiveIntensity: 0.95,
        envMapIntensity: 1.5,
        side: THREE.DoubleSide,
      });
      this.brakeMaterials.push(mat);
    } else if (name === 'Xenon Bulb') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0xd2e4ff),
        metalness: 0.0,
        roughness: 0.1,
        emissive: new THREE.Color(0x9ec8ff),
        emissiveIntensity: 4.5,
        side: THREE.DoubleSide,
      });
      this.headlightMaterials.push(mat);
    } else if (name === 'Tire') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0x131417),
        metalness: 0.0,
        roughness: 0.84,
        envMapIntensity: 0.7,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Glossy Black (Mirror Body)') {
      kind = 'gloss';
      mat = new THREE.MeshPhysicalMaterial({
        name,
        color: new THREE.Color(0x0b0c0f),
        metalness: 0.0,
        roughness: 0.08,
        clearcoat: 1.0,
        clearcoatRoughness: 0.03,
        ior: 1.52,
        envMapIntensity: 1.9,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Indicator Orange/Frosted') {
      kind = 'gloss';
      mat = new THREE.MeshPhysicalMaterial({
        name,
        color: new THREE.Color(0xc2c6cc),
        metalness: 0.0,
        roughness: 0.48,
        clearcoat: 0.72,
        clearcoatRoughness: 0.22,
        envMapIntensity: 1.35,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Rear Facia') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0x111216),
        metalness: 0.0,
        roughness: 0.58,
        envMapIntensity: 0.85,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Matte Plastic') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0x15171b),
        metalness: 0.0,
        roughness: 0.74,
        envMapIntensity: 0.75,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Wheelwell Carpet') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0x101013),
        metalness: 0.0,
        roughness: 0.95,
        envMapIntensity: 0.4,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Old Tire' || name === 'Pedal Rubber') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(name === 'Pedal Rubber' ? 0x141518 : 0x151619),
        metalness: 0.0,
        roughness: 0.83,
        envMapIntensity: 0.55,
        side: THREE.DoubleSide,
      });
    } else if (name === 'hitch holder') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0x111216),
        metalness: 0.0,
        roughness: 0.55,
        envMapIntensity: 0.65,
        side: THREE.DoubleSide,
      });
    }
    // --- Interior dielectrics (strictly non-metallic) ---
    else if (name === 'Soft Touch Plastic Interior' || name === 'Soft Touch 2') {
      const isAirbag = name === 'Soft Touch 2';
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(isAirbag ? 0x16181d : 0x1b1d22),
        metalness: 0.0,
        roughness: isAirbag ? 0.52 : 0.62,
        envMapIntensity: 0.65,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Seat Material') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0x1f1d1c),
        metalness: 0.0,
        roughness: 0.78,
        envMapIntensity: 0.55,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Floorpan Carpet' || name === 'Lighter Carpet') {
      const isLight = name === 'Lighter Carpet';
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(isLight ? 0x3e424a : 0x121316),
        metalness: 0.0,
        roughness: isLight ? 0.90 : 0.95,
        envMapIntensity: isLight ? 0.45 : 0.35,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Steering Wheel Flat' || name === 'Steering Wheel Dots') {
      const isDots = name === 'Steering Wheel Dots';
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(isDots ? 0x16181d : 0x111216),
        metalness: 0.0,
        roughness: isDots ? 0.58 : 0.42,
        envMapIntensity: isDots ? 0.7 : 0.85,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Interior ABS Black' || name === 'Airbag Trim' || name === 'Matte Cluster Plastic') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0x131519),
        metalness: 0.0,
        roughness: 0.58,
        envMapIntensity: 0.65,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Shift Boot Leather') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0x15161a),
        metalness: 0.0,
        roughness: 0.56,
        envMapIntensity: 0.75,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Shiffter Gloss Top') {
      kind = 'gloss';
      mat = new THREE.MeshPhysicalMaterial({
        name,
        color: new THREE.Color(0x0d0e12),
        metalness: 0.0,
        roughness: 0.10,
        clearcoat: 1.0,
        clearcoatRoughness: 0.04,
        ior: 1.52,
        envMapIntensity: 1.7,
        side: THREE.DoubleSide,
      });
    } else if (
      name === 'Oil Safe Engine Plastic' ||
      name === 'Shift Tube Rubber' ||
      name === 'Shifter Rubber' ||
      name === 'Shifter Link Plastic' ||
      name === 'Intake Filter Cap' ||
      name === 'Intake Filter Trim' ||
      name === 'Cable Guide' ||
      name === 'Plastic Bushing' ||
      name === 'shifter nylon white'
    ) {
      let color = 0x16171a;
      let roughness = 0.58;
      let env = 0.62;
      if (name === 'Oil Safe Engine Plastic') {
        color = 0x141518;
        roughness = 0.68;
      } else if (name === 'Shift Tube Rubber' || name === 'Shifter Rubber') {
        color = 0x1a1b1f;
        roughness = 0.80;
        env = 0.45;
      } else if (name === 'Plastic Bushing') {
        color = 0xc7bf85;
        roughness = 0.57;
      } else if (name === 'shifter nylon white') {
        color = 0xd1d1cc;
        roughness = 0.32;
        env = 0.8;
      } else if (name === 'Intake Filter Cap') {
        color = 0x141518;
        roughness = 0.40;
      }
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(color),
        metalness: 0.0,
        roughness,
        envMapIntensity: env,
        side: THREE.DoubleSide,
      });
    }
    // --- Instrument cluster & intake filter (preserving GLB embedded textures) ---
    else if (name === 'Cluster Gauge Face') {
      const srcMap = srcMat instanceof THREE.MeshStandardMaterial ? srcMat.map : null;
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(srcMap ? 0xffffff : 0x16181c),
        map: srcMap,
        emissive: new THREE.Color(0x99ccff),
        emissiveMap: srcMap,
        emissiveIntensity: srcMap ? 0.65 : 0.15,
        metalness: 0.0,
        roughness: 0.35,
        envMapIntensity: 0.8,
        side: THREE.DoubleSide,
      });
      this.clusterMaterials.push(mat);
    } else if (name === 'Cluster Glow') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0xff1e24),
        metalness: 0.0,
        roughness: 0.2,
        emissive: new THREE.Color(0xff1a20),
        emissiveIntensity: 2.2,
        side: THREE.DoubleSide,
      });
      this.clusterMaterials.push(mat);
    } else if (name === 'Cluster Screen') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0x1a090c),
        metalness: 0.0,
        roughness: 0.22,
        emissive: new THREE.Color(0xb91c1c),
        emissiveIntensity: 0.45,
        side: THREE.DoubleSide,
      });
      this.clusterMaterials.push(mat);
    } else if (name === 'Intake Filter') {
      const srcMap = srcMat instanceof THREE.MeshStandardMaterial ? srcMat.map : null;
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(srcMap ? 0xffffff : 0x7c1d24),
        map: srcMap,
        metalness: 0.0,
        roughness: 0.85,
        envMapIntensity: 0.5,
        side: THREE.DoubleSide,
      });
    }
    // --- True metallic materials: alloy rims, mirror glass, exhaust, engine, rotors, hardware ---
    else if (name === 'Rim') {
      kind = 'gloss';
      mat = new THREE.MeshPhysicalMaterial({
        name,
        color: new THREE.Color(0xb2bac2),
        metalness: 0.90,
        roughness: 0.20,
        clearcoat: 0.75,
        clearcoatRoughness: 0.12,
        envMapIntensity: 1.95,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Mirror' || name === 'Mirror.001') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0xf0f4f8),
        metalness: 1.0,
        roughness: 0.03,
        envMapIntensity: 2.3,
        side: THREE.DoubleSide,
      });
    } else if (name === 'exhaust tips' || name === 'Material' || name === 'hitch ball') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(name === 'hitch ball' ? 0xa5a9b0 : 0xcbd0d6),
        metalness: 0.96,
        roughness: name === 'hitch ball' ? 0.22 : 0.16,
        envMapIntensity: 2.1,
        side: THREE.DoubleSide,
      });
    } else if (name === 'exhaust') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0x4c423a),
        metalness: 0.76,
        roughness: 0.44,
        envMapIntensity: 1.1,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Engine Aluminum Alloy') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0x9aa2ab),
        metalness: 0.84,
        roughness: 0.38,
        envMapIntensity: 1.5,
        side: THREE.DoubleSide,
      });
    } else if (name === 'cast allu') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0x7c838c),
        metalness: 0.78,
        roughness: 0.56,
        envMapIntensity: 1.3,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Pedal Metal') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0xbec5cd),
        metalness: 0.92,
        roughness: 0.26,
        envMapIntensity: 1.85,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Rotor Face') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0x8a9099),
        metalness: 0.88,
        roughness: 0.30,
        envMapIntensity: 1.7,
        side: THREE.DoubleSide,
      });
    } else if (
      name === 'Lug Bolt' ||
      name === 'Shifter Metallic' ||
      name === 'shifter shiny allu' ||
      name === 'Matte Cluster Chrome' ||
      name === 'Shift Pin' ||
      name === 'Shift Spring' ||
      name === 'Gas Piston Cyl'
    ) {
      const roughnessMap: Record<string, number> = {
        'Gas Piston Cyl': 0.18,
        'Matte Cluster Chrome': 0.20,
        'Lug Bolt': 0.22,
        'shifter shiny allu': 0.22,
        'Shift Spring': 0.22,
        'Shift Pin': 0.26,
        'Shifter Metallic': 0.28,
      };
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(name === 'Lug Bolt' ? 0xb4b9c2 : 0xc6cbd2),
        metalness: name === 'Shift Spring' ? 0.95 : 0.90,
        roughness: roughnessMap[name] ?? 0.24,
        envMapIntensity: 1.9,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Intake Pipe') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(0x5c646e),
        metalness: 0.85,
        roughness: 0.34,
        envMapIntensity: 1.6,
        side: THREE.DoubleSide,
      });
    } else if (name === 'stamped steel' || name === 'Gearbox Dark Metal' || name === 'Gas Piston' || name === 'Material.001') {
      const colorMap: Record<string, number> = {
        'stamped steel': 0x585b62,
        'Gearbox Dark Metal': 0x3d4047,
        'Gas Piston': 0x24262b,
        'Material.001': 0x3d3f44,
      };
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(colorMap[name] ?? 0x555860),
        metalness: 0.78,
        roughness: name === 'Material.001' ? 0.36 : 0.48,
        envMapIntensity: 1.25,
        side: THREE.DoubleSide,
      });
    } else if (name === 'Shift Metal' || name === 'Shift Bolt Bronze') {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: new THREE.Color(name === 'Shift Bolt Bronze' ? 0x8c5c38 : 0x9a7b4f),
        metalness: name === 'Shift Bolt Bronze' ? 0.82 : 0.76,
        roughness: 0.40,
        envMapIntensity: 1.35,
        side: THREE.DoubleSide,
      });
    } else if (srcMat instanceof THREE.MeshStandardMaterial) {
      mat = new THREE.MeshStandardMaterial({
        name,
        color: srcMat.color.clone(),
        map: srcMat.map,
        metalness: srcMat.metalness,
        roughness: srcMat.roughness,
        envMapIntensity: 1.1,
        side: THREE.DoubleSide,
      });
    } else {
      srcMat.side = THREE.DoubleSide;
      return srcMat;
    }

    this.registerManaged(mat, kind);
    this.cache.set(name, mat);
    return mat;
  }
}
