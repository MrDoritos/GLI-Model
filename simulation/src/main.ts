import './style.css';
import * as THREE from 'three';
import {
  DEFAULT_VEHICLE_CONFIG,
  applyCalibratedProfile,
  applyManifestToConfig,
  applyVehicleTruth,
  cloneVehicleConfig,
  loadCalibratedProfile,
  loadCarManifest,
  loadVehicleTruth,
} from './vehicle/VehicleConfig.ts';
import { VehicleDynamics } from './vehicle/VehicleDynamics.ts';
import { CarModel, type GraphicsPreset } from './vehicle/CarModel.ts';
import { PAINT_PRESETS } from './vehicle/CarShaders.ts';
import { TestTrack } from './world/TestTrack.ts';
import { BankedTrack } from './world/BankedTrack.ts';
import { MountainTrack } from './world/MountainTrack.ts';
import { InfiniteWorld } from './world/InfiniteWorld.ts';
import { CameraRig } from './camera/CameraRig.ts';
import { InputController, type GamepadPedalMode } from './input/InputController.ts';
import { ForceFeedbackController } from './input/ForceFeedback.ts';
import { SoundEngine } from './audio/SoundEngine.ts';
import { Hud } from './ui/Hud.ts';
import { TuningScreen } from './ui/TuningScreen.ts';
import { assetUrl } from './utils/assets.ts';
import {
  applySavedParams,
  clearStoredConfig,
  downloadConfigJson,
  extractParams,
  loadConfigFromStorage,
  saveConfigToStorage,
  type SavedSimConfig,
} from './utils/ConfigStore.ts';
import { isMobileDevice, isPortrait, isTouchCapable, requestLandscapeFullscreen } from './utils/mobile.ts';

type TrackId = 'proving' | 'banked' | 'mountain' | 'infinite';
const TRACK_ORDER: TrackId[] = ['proving', 'banked', 'mountain', 'infinite'];
const FIXED_DT = 1 / 120;

async function main(): Promise<void> {
  const canvas = document.getElementById('sim-canvas') as HTMLCanvasElement;
  const loadingOverlay = document.getElementById('loading-overlay')!;
  const loadingBar = document.getElementById('loading-bar')!;
  const loadingStatus = document.getElementById('loading-status')!;

  const setProgress = (pct: number, status: string) => {
    loadingBar.style.width = `${pct}%`;
    loadingStatus.textContent = status;
  };

  // Renderer
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.setSize(window.innerWidth, window.innerHeight);
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.08;

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(56, window.innerWidth / window.innerHeight, 0.25, 1000);
  const cameraRig = new CameraRig(camera, canvas);

  // Worlds
  setProgress(5, 'Building proving ground, banked speedway, mountain pass & open world…');
  const provingGround = new TestTrack(scene, renderer);
  const bankedTrack = new BankedTrack();
  const mountainTrack = new MountainTrack(2026);
  const infiniteWorld = new InfiniteWorld(2027);
  infiniteWorld.group.visible = false;
  scene.add(bankedTrack.group);
  scene.add(mountainTrack.group);
  scene.add(infiniteWorld.group);

  // Load manifest + calibrated Mk5 GLI profile + canonical ground truth in parallel
  const [manifest, profile, truth] = await Promise.all([
    loadCarManifest(assetUrl('models/car_manifest.json')),
    loadCalibratedProfile(assetUrl('data/bpy_calibrated_profile.json')),
    loadVehicleTruth(assetUrl('data/vehicle_truth.json')),
  ]);

  // Layering order: fallback defaults -> manifest hub anchors -> RPM curves -> canonical truth -> localStorage overrides
  let cfg = manifest
    ? applyManifestToConfig(DEFAULT_VEHICLE_CONFIG, manifest, truth !== null)
    : cloneVehicleConfig(DEFAULT_VEHICLE_CONFIG);
  if (profile) {
    cfg = applyCalibratedProfile(cfg, profile);
  }
  if (truth) {
    cfg = applyVehicleTruth(cfg, truth);
  }
  const baseCalibratedCfg = cloneVehicleConfig(cfg);
  const storedCfg = loadConfigFromStorage();
  if (storedCfg?.params) {
    applySavedParams(cfg, storedCfg.params);
  }

  const dynamics = new VehicleDynamics(cfg);
  dynamics.powertrain.syncTransmissionConfig();

  const carModel = new CarModel();
  const glbUrl = assetUrl(
    manifest?.exportedAt ? `models/gli_car.glb?v=${manifest.exportedAt}` : 'models/gli_car.glb',
  );
  await carModel.load(glbUrl, cfg, setProgress, manifest);
  scene.add(carModel.root);
  if (manifest?.interior?.driverEyePosition) {
    cameraRig.setDriverEye(manifest.interior.driverEyePosition, manifest.interior.driverEyePitchRad);
  }

  const hud = new Hud();
  const input = new InputController((id) => hud.setGamepadStatus(id));
  const sound = new SoundEngine((unlocked, muted) => hud.setSoundState(unlocked, muted));
  hud.setCalibrated(profile !== null);
  hud.setSoundState(sound.isUnlocked(), sound.isMuted());

  let activeTrack: TrackId = 'proving';

  hud.setCameraLabel(cameraRig.mode);
  hud.setLightsOn(carModel.areHeadlightsOn());
  hud.setTrackLabel(activeTrack, true);

  function resetCarOnActiveTrack(): void {
    if (activeTrack === 'banked') {
      const sp = bankedTrack.spawnPose;
      dynamics.reset(sp.x, sp.z, sp.yaw);
      bankedTrack.resetLapTimer();
      cameraRig.snapBehind(sp.x, 0, sp.z, sp.yaw);
    } else if (activeTrack === 'mountain') {
      const sp = mountainTrack.spawnPose;
      dynamics.reset(sp.x, sp.z, sp.yaw);
      dynamics.y = sp.y;
      cameraRig.snapBehind(sp.x, sp.y, sp.z, sp.yaw);
    } else if (activeTrack === 'infinite') {
      const sp = infiniteWorld.spawnPose;
      infiniteWorld.update(sp.x, sp.z, true);
      infiniteWorld.resetOdometer(sp.x, sp.z);
      dynamics.reset(sp.x, sp.z, sp.yaw);
      dynamics.y = sp.y;
      cameraRig.snapBehind(sp.x, sp.y, sp.z, sp.yaw);
    } else {
      dynamics.reset(0, 0, 0);
      cameraRig.snapBehind(0, 0, 0, 0);
    }
  }

  function applyTrackVisibility(): void {
    provingGround.group.visible = activeTrack === 'proving';
    bankedTrack.group.visible = activeTrack === 'banked';
    mountainTrack.group.visible = activeTrack === 'mountain';
    infiniteWorld.group.visible = activeTrack === 'infinite';

    // Extend camera clip & soften alpine haze on Mountain Pass & Infinite Open World
    const isOpenVista = activeTrack === 'mountain' || activeTrack === 'infinite';
    camera.far = isOpenVista ? 1900 : 1000;
    camera.updateProjectionMatrix();
    if (scene.fog instanceof THREE.FogExp2) {
      scene.fog.color.setHex(
        activeTrack === 'infinite' ? 0xb8d2ec : isOpenVista ? 0xa9c4de : 0xb8cde0,
      );
      scene.fog.density =
        activeTrack === 'infinite' ? 0.0009 : isOpenVista ? 0.00095 : 0.0018;
    }

    hud.setTrackLabel(activeTrack, true);
  }

  function toggleTrack(): void {
    const idx = TRACK_ORDER.indexOf(activeTrack);
    activeTrack = TRACK_ORDER[(idx + 1) % TRACK_ORDER.length];
    applyTrackVisibility();
    resetCarOnActiveTrack();
  }

  hud.wireTrackToggle(() => {
    toggleTrack();
  });

  hud.wireMountainRegen(() => {
    const nextSeed = Math.floor(1000 + Math.random() * 8999);
    mountainTrack.regenerate(nextSeed);
    if (activeTrack === 'mountain') {
      resetCarOnActiveTrack();
    }
  });

  hud.wireInfiniteRegen(() => {
    const nextSeed = Math.floor(1000 + Math.random() * 8999);
    infiniteWorld.regenerate(nextSeed);
    if (activeTrack === 'infinite') {
      resetCarOnActiveTrack();
    }
  });

  hud.wireSoundToggle(() => {
    sound.toggleMute();
  });

  hud.wireHoodToggle(() => {
    hud.setHoodOpen(carModel.toggleHood());
  });

  let activeGraphicsPreset: GraphicsPreset = 'high';
  let activeEngineAnimMode: 'realtime' | 'slow10' | 'slow60' | 'off' = 'realtime';
  let activePadMode: GamepadPedalMode = 'auto';
  let activeTouchSteerMode: 'wheel' | 'buttons' = storedCfg?.touchSteerMode === 'buttons' ? 'buttons' : 'wheel';
  let activeCockpitFovDeg =
    typeof storedCfg?.cockpitFovDeg === 'number' && Number.isFinite(storedCfg.cockpitFovDeg)
      ? Math.max(45, Math.min(110, Math.round(storedCfg.cockpitFovDeg)))
      : 68;
  cameraRig.setCockpitFov(activeCockpitFovDeg);
  let activeInvertCameraLook = Boolean(storedCfg?.invertCameraLook);
  cameraRig.setInvertLook(activeInvertCameraLook);
  let activeAdvancedOpen = Boolean(storedCfg?.advancedOpen);
  let saveTimer: number | null = null;

  const buildSnapshot = (): SavedSimConfig => ({
    version: 1,
    savedAt: new Date().toISOString(),
    paintPresetId: carModel.shaders.getCurrentPreset().id,
    graphicsPreset: activeGraphicsPreset,
    engineAnimMode: activeEngineAnimMode,
    gamepadPedalMode: activePadMode,
    wheelCalibration: input.getWheelCalibration(),
    ffbSettings: ffb.getSettings(),
    touchSteerMode: activeTouchSteerMode,
    cockpitFovDeg: activeCockpitFovDeg,
    invertCameraLook: activeInvertCameraLook,
    advancedOpen: activeAdvancedOpen,
    params: extractParams(cfg),
  });

  const persistNow = (): boolean => saveConfigToStorage(buildSnapshot());
  const scheduleSave = () => {
    if (saveTimer !== null) window.clearTimeout(saveTimer);
    saveTimer = window.setTimeout(() => {
      saveTimer = null;
      const ok = persistNow();
      advUi.setStatus(ok ? `Auto-saved ${new Date().toLocaleTimeString()}` : 'Auto-save unavailable');
    }, 250);
  };

  hud.wirePaintControls(
    PAINT_PRESETS,
    storedCfg?.paintPresetId ?? carModel.shaders.getCurrentPreset().id,
    (id) => {
      const p = carModel.setPaintPreset(id);
      scheduleSave();
      return p;
    },
    (hex) => carModel.setCustomPaintColor(hex),
  );
  if (storedCfg?.paintPresetId) {
    carModel.setPaintPreset(storedCfg.paintPresetId);
  }

  let tuningScreen: TuningScreen | null = null;
  hud.wireTuningControls(cfg, baseCalibratedCfg, () => {
    input.setSteeringLinearity(cfg.steeringLinearity);
    tuningScreen?.syncFromConfig();
    scheduleSave();
  });
  input.setSteeringLinearity(cfg.steeringLinearity);

  const advUi = hud.wireAdvancedAndHelp(cfg, {
    onTransmissionChange: () => {
      dynamics.powertrain.syncTransmissionConfig();
      tuningScreen?.syncFromConfig();
    },
    onAnyParamChange: () => {
      input.setSteeringLinearity(cfg.steeringLinearity);
      tuningScreen?.syncFromConfig();
      scheduleSave();
    },
    onManualSave: persistNow,
    onExport: () => downloadConfigJson(buildSnapshot()),
    onImport: (snapshot) => {
      applySavedParams(cfg, snapshot.params);
      dynamics.powertrain.syncTransmissionConfig();
      if (snapshot.paintPresetId) carModel.setPaintPreset(snapshot.paintPresetId);
      if (snapshot.gamepadPedalMode) {
        activePadMode = snapshot.gamepadPedalMode;
        input.setGamepadPedalMode(snapshot.gamepadPedalMode);
      }
      if (typeof snapshot.cockpitFovDeg === 'number' && Number.isFinite(snapshot.cockpitFovDeg)) {
        activeCockpitFovDeg = Math.max(45, Math.min(110, Math.round(snapshot.cockpitFovDeg)));
        cameraRig.setCockpitFov(activeCockpitFovDeg);
        gfxUi.setCabinFovUi(activeCockpitFovDeg);
      }
      if (typeof snapshot.invertCameraLook === 'boolean') {
        activeInvertCameraLook = snapshot.invertCameraLook;
        cameraRig.setInvertLook(activeInvertCameraLook);
        gfxUi.setInvertLookUi(activeInvertCameraLook);
      }
      if (snapshot.advancedOpen !== undefined) {
        activeAdvancedOpen = snapshot.advancedOpen;
        advUi.setAdvancedOpen(activeAdvancedOpen);
      }
      hud.syncAllTuningUi();
      tuningScreen?.syncFromConfig();
      persistNow();
    },
    onResetStored: () => {
      if (saveTimer !== null) {
        window.clearTimeout(saveTimer);
        saveTimer = null;
      }
      clearStoredConfig();
      dynamics.powertrain.syncTransmissionConfig();
      input.setSteeringLinearity(cfg.steeringLinearity);
      tuningScreen?.syncFromConfig();
      advUi.setStatus(truth ? `Reset to truth (${truth.active_tire_profile})` : 'Reset to fallback defaults');
    },
    onAdvancedToggle: (open) => {
      activeAdvancedOpen = open;
      scheduleSave();
    },
  }, truth);

  const tuningModalEl = document.getElementById('tuning-screen-modal');
  if (tuningModalEl) {
    tuningScreen = new TuningScreen(tuningModalEl, cfg, baseCalibratedCfg, truth, {
      onAnyParamChange: () => {
        input.setSteeringLinearity(cfg.steeringLinearity);
        scheduleSave();
      },
      onTransmissionChange: () => {
        dynamics.powertrain.syncTransmissionConfig();
      },
      onManualSave: persistNow,
      onExport: () => downloadConfigJson(buildSnapshot()),
      onImportClick: () => {
        (document.getElementById('cfg-import-input') as HTMLInputElement | null)?.click();
      },
      onReset: () => {
        (document.getElementById('btn-reset-tune') as HTMLButtonElement | null)?.click();
      },
      onSyncHud: () => {
        hud.syncAllTuningUi();
      },
    });
    document.getElementById('btn-open-tuning-screen')?.addEventListener('click', () => {
      tuningScreen?.open();
    });
  }
  if (storedCfg?.advancedOpen) {
    advUi.setAdvancedOpen(true);
  }
  if (storedCfg) {
    advUi.setStatus(`Restored saved setup (${new Date(storedCfg.savedAt).toLocaleDateString()})`);
  }

  hud.wireGamepadPedalModes((mode) => {
    activePadMode = mode;
    input.setGamepadPedalMode(mode);
    scheduleSave();
  });
  if (storedCfg?.gamepadPedalMode) {
    activePadMode = storedCfg.gamepadPedalMode;
    input.setGamepadPedalMode(activePadMode);
    for (const b of Array.from(document.querySelectorAll('#pad-pedal-modes .chip-btn')) as HTMLButtonElement[]) {
      b.classList.toggle('active', b.dataset.padmode === activePadMode);
    }
  }
  input.setWheelCalChangeListener(() => {
    scheduleSave();
  });
  const wheelCalUi = hud.wireWheelCalibration({
    onAdvance: () => input.advanceWheelCalibration(),
    onReset: () => {
      input.setWheelCalibration(null);
      wheelCalUi.setValues(input.getWheelDeadzone(), input.getBrakeCurve());
      scheduleSave();
    },
    onDeadzone: (dz) => input.setWheelDeadzone(dz),
    onBrakeCurve: (curve) => input.setBrakeCurve(curve),
  });
  if (storedCfg?.wheelCalibration) {
    input.setWheelCalibration(storedCfg.wheelCalibration);
    wheelCalUi.setStatus(input.getWheelCalStatus());
  }
  wheelCalUi.setValues(input.getWheelDeadzone(), input.getBrakeCurve());

  let ffbUi: ReturnType<typeof hud.wireForceFeedback> | null = null;
  const ffb = new ForceFeedbackController((msg, connected) => {
    ffbUi?.setStatus(msg, connected);
  });
  if (storedCfg?.ffbSettings) {
    ffb.setSettings(storedCfg.ffbSettings);
  }
  ffbUi = hud.wireForceFeedback({
    onToggle: () => {
      if (ffb.isConnected()) void ffb.disconnect();
      else void ffb.connect();
    },
    onSpring: (val01) => {
      ffb.setSettings({ centerSpring: val01 });
      scheduleSave();
    },
    onStrength: (val01) => {
      ffb.setSettings({ strength: val01 });
      scheduleSave();
    },
    onInvert: (invert) => {
      ffb.setSettings({ invert });
      scheduleSave();
    },
  });
  const initFfb = ffb.getSettings();
  ffbUi.setValues(initFfb.centerSpring, initFfb.strength, initFfb.invert);
  if (!ffb.isSupported()) {
    ffbUi.setStatus('WebHID unavailable — use Chrome or Edge for G29 FFB', false);
  }

  const applyShadowQuality = (preset: GraphicsPreset) => {
    const mapSize = preset === 'ultra' ? 2048 : preset === 'high' ? 2048 : preset === 'medium' ? 512 : 512;
    const enabled = preset !== 'low';
    renderer.shadowMap.enabled = enabled;
    provingGround.setShadowQuality(enabled, mapSize);
    infiniteWorld.setShadowsEnabled(enabled && (preset === 'high' || preset === 'ultra'));
    const pr =
      preset === 'low' || preset === 'medium' ? 1 : Math.min(window.devicePixelRatio, 2);
    renderer.setPixelRatio(pr);
  };

  const gfxUi = hud.wireGraphicsControls({
    onPreset: (preset) => {
      activeGraphicsPreset = preset;
      applyShadowQuality(preset);
      scheduleSave();
      return carModel.applyGraphicsPreset(preset);
    },
    onLayerToggle: (partial) => {
      carModel.setLayerVisibility(partial);
    },
    onShadowsToggle: (enabled) => {
      renderer.shadowMap.enabled = enabled;
      provingGround.setShadowQuality(enabled, enabled ? 2048 : 512);
      infiniteWorld.setShadowsEnabled(enabled);
    },
    onEngineAnim: (mode) => {
      activeEngineAnimMode = mode;
      carModel.setEngineAnimMode(mode);
      scheduleSave();
    },
    onCabinFov: (deg) => {
      activeCockpitFovDeg = deg;
      cameraRig.setCockpitFov(deg);
      scheduleSave();
    },
    onInvertLook: (invertBoth) => {
      activeInvertCameraLook = invertBoth;
      cameraRig.setInvertLook(invertBoth);
      scheduleSave();
    },
  });
  gfxUi.setCabinFovUi(activeCockpitFovDeg);
  gfxUi.setInvertLookUi(activeInvertCameraLook);

  // Auto-detect mobile / touch devices for landscape layout & multi-touch driving controls
  const detectedMobile = isMobileDevice();
  const initialTouch = detectedMobile || isTouchCapable();
  document.body.classList.toggle('is-mobile', detectedMobile);
  document.body.classList.toggle('touch-controls-on', initialTouch);
  hud.setTouchControlsChecked(initialTouch);

  const syncOrientation = () => {
    const portrait = isPortrait();
    document.body.classList.toggle('is-portrait', portrait);
    document.body.classList.toggle('is-landscape', !portrait);
  };
  syncOrientation();
  window.addEventListener('orientationchange', syncOrientation);

  if (detectedMobile) {
    infiniteWorld.setViewRadius(2);
    applyShadowQuality('medium');
    const mobLayers = carModel.applyGraphicsPreset('medium');
    hud.setGraphicsPresetUi('medium', mobLayers, true);
  }

  // FPS & Renderer Stats Debug Overlay (hidden by default; toggle with P or Graphics & Engine)
  const perfOverlayEl = document.getElementById('perf-overlay')!;
  const perfChkEl = document.getElementById('chk-perf-overlay') as HTMLInputElement;
  const perfFpsEl = document.getElementById('perf-fps')!;
  const perfMsEl = document.getElementById('perf-ms')!;
  const perfCallsEl = document.getElementById('perf-calls')!;
  const perfTrisEl = document.getElementById('perf-tris')!;
  const perfMemEl = document.getElementById('perf-mem')!;
  const perfProgsEl = document.getElementById('perf-progs')!;
  const perfModeEl = document.getElementById('perf-mode')!;
  const perfWorldEl = document.getElementById('perf-world')!;
  const perfHeapRowEl = document.getElementById('perf-heap-row')!;
  const perfHeapEl = document.getElementById('perf-heap')!;

  let perfVisible = false;
  let perfFrameMsEma = 16.7;
  let perfLastUpdateMs = 0;

  const setPerfVisible = (next: boolean) => {
    perfVisible = next;
    perfOverlayEl.classList.toggle('hidden', !next);
    perfChkEl.checked = next;
  };
  perfChkEl.addEventListener('change', () => setPerfVisible(perfChkEl.checked));
  window.addEventListener('keydown', (e) => {
    if (e.repeat) return;
    const tag = (e.target as HTMLElement | null)?.tagName;
    if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return;
    if (e.key === 'p' || e.key === 'P') {
      setPerfVisible(!perfVisible);
    }
  });

  const fmtTris = (n: number): string => {
    if (n >= 1_000_000) return `${(n / 1_000_000).toFixed(2)}M`;
    if (n >= 1_000) return `${Math.round(n / 1_000)}k`;
    return String(n);
  };

  const touchUi = hud.wireMobileAndTouchControls({
    onTouchAxis: (control, value) => input.setTouchAxis(control, value),
    onTouchWheelSteer: (value, active) => input.setTouchWheelSteer(value, active),
    onTouchSteerModeChange: (mode) => {
      activeTouchSteerMode = mode;
      scheduleSave();
    },
    onAction: (action) => input.triggerAction(action),
    onToggleMenu: () => document.body.classList.toggle('mobile-menu-open'),
    onFullscreen: () => void requestLandscapeFullscreen(),
    onDismissRotate: () => {
      document.body.classList.add('rotate-dismissed');
      void requestLandscapeFullscreen();
    },
    onToggleTouchControls: (enabled) => {
      document.body.classList.toggle('touch-controls-on', enabled);
      if (!enabled) input.clearTouchInputs();
    },
  });
  touchUi.setSteerMode(activeTouchSteerMode);

  window.addEventListener('resize', () => {
    syncOrientation();
    camera.aspect = window.innerWidth / window.innerHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(window.innerWidth, window.innerHeight);
  });

  loadingOverlay.classList.add('hidden');

  let prevTime = performance.now();
  let accumulator = 0;
  let prevPose = {
    x: dynamics.x,
    y: dynamics.y,
    z: dynamics.z,
    yaw: dynamics.yaw,
    pitch: dynamics.pitch,
    roll: dynamics.roll,
    heave: dynamics.heave,
    roadPitch: dynamics.roadPitch,
    roadRoll: dynamics.roadRoll,
    bodyQuat: [...dynamics.bodyQuat] as [number, number, number, number],
  };
  const tmpPrevQuat = new THREE.Quaternion();
  const tmpCurrQuat = new THREE.Quaternion();
  const tmpInterpQuat = new THREE.Quaternion();

  function capturePose(): void {
    prevPose = {
      x: dynamics.x,
      y: dynamics.y,
      z: dynamics.z,
      yaw: dynamics.yaw,
      pitch: dynamics.pitch,
      roll: dynamics.roll,
      heave: dynamics.heave,
      roadPitch: dynamics.roadPitch,
      roadRoll: dynamics.roadRoll,
      bodyQuat: [...dynamics.bodyQuat] as [number, number, number, number],
    };
  }

  function lerpAngle(a: number, b: number, t: number): number {
    let diff = (b - a) % (Math.PI * 2);
    if (diff > Math.PI) diff -= Math.PI * 2;
    if (diff < -Math.PI) diff += Math.PI * 2;
    return a + diff * t;
  }

  function frame(now: number): void {
    requestAnimationFrame(frame);
    const rawDt = Math.min(0.05, Math.max(0.0001, (now - prevTime) / 1000));
    prevTime = now;

    // Always poll gamepad/joystick so edge buttons and right-stick orbit work in both modes
    const ctrl = input.sample(rawDt);
    hud.updateGamepadDebug(input.getGamepadDebug());
    const actions = input.consumeActions();
    if (
      !sound.isUnlocked() &&
      ctrl.gamepadActive &&
      (ctrl.throttle > 0.05 ||
        ctrl.brake > 0.05 ||
        Math.abs(ctrl.steer) > 0.15 ||
        actions.shiftUp ||
        actions.shiftDown ||
        actions.cycleCamera)
    ) {
      sound.resumeOnGesture();
    }
    if (actions.cycleTrack) toggleTrack();
    if (actions.toggleLights) hud.setLightsOn(carModel.toggleHeadlights());
    if (actions.cycleCamera) hud.setCameraLabel(cameraRig.cycleMode());
    if (actions.resetCamera) cameraRig.resetOffsets();
    if (actions.toggleMute) sound.toggleMute();
    if (actions.triggerStartup) sound.triggerStartup();
    if (actions.toggleHood) hud.setHoodOpen(carModel.toggleHood());
    cameraRig.applyGamepadOrbit(rawDt, ctrl.cameraOrbitX, ctrl.cameraOrbitY);

    if (actions.shiftUp) dynamics.powertrain.shiftUp();
    if (actions.shiftDown) dynamics.powertrain.shiftDown();
    if (actions.toggleAuto) {
      dynamics.powertrain.toggleAutoMode();
      hud.syncAllTuningUi();
      scheduleSave();
    }
    if (actions.resetCar) {
      resetCarOnActiveTrack();
      capturePose();
    }

    const surf =
      activeTrack === 'banked'
        ? bankedTrack.getSurface
        : activeTrack === 'mountain'
          ? mountainTrack.getSurface
          : activeTrack === 'infinite'
            ? infiniteWorld.getSurface
            : provingGround.getSurface;
    const wall =
      activeTrack === 'banked'
        ? bankedTrack.wallConstraint
        : activeTrack === 'mountain'
          ? mountainTrack.wallConstraint
          : undefined;

    accumulator += rawDt;
    let steps = 0;
    while (accumulator >= FIXED_DT && steps < 8) {
      capturePose();
      dynamics.step(FIXED_DT, ctrl, surf, wall);
      accumulator -= FIXED_DT;
      steps++;
    }

    // Smooth alpha interpolation between last two 120 Hz physics steps (eliminates high-speed stutter)
    const alpha = Math.max(0, Math.min(1, accumulator / FIXED_DT));
    const baseTelemetry = dynamics.getTelemetry();
    let interpBodyQuat = baseTelemetry.bodyQuat;
    if (baseTelemetry.bodyQuat) {
      tmpPrevQuat.set(...prevPose.bodyQuat);
      tmpCurrQuat.set(...baseTelemetry.bodyQuat);
      tmpInterpQuat.slerpQuaternions(tmpPrevQuat, tmpCurrQuat, alpha);
      interpBodyQuat = [tmpInterpQuat.x, tmpInterpQuat.y, tmpInterpQuat.z, tmpInterpQuat.w];
    }
    const telemetry = {
      ...baseTelemetry,
      x: prevPose.x + (baseTelemetry.x - prevPose.x) * alpha,
      y: prevPose.y + (baseTelemetry.y - prevPose.y) * alpha,
      z: prevPose.z + (baseTelemetry.z - prevPose.z) * alpha,
      yaw: lerpAngle(prevPose.yaw, baseTelemetry.yaw, alpha),
      pitch: prevPose.pitch + (baseTelemetry.pitch - prevPose.pitch) * alpha,
      roll: prevPose.roll + (baseTelemetry.roll - prevPose.roll) * alpha,
      heave: prevPose.heave + (baseTelemetry.heave - prevPose.heave) * alpha,
      roadPitch: prevPose.roadPitch + (baseTelemetry.roadPitch - prevPose.roadPitch) * alpha,
      roadRoll: prevPose.roadRoll + (baseTelemetry.roadRoll - prevPose.roadRoll) * alpha,
      bodyQuat: interpBodyQuat,
    };
    carModel.sync(telemetry, rawDt);
    provingGround.updateSunTarget(telemetry.x, telemetry.z, telemetry.y);
    cameraRig.update(
      rawDt,
      telemetry.x,
      telemetry.y,
      telemetry.z,
      telemetry.yaw,
      telemetry.roadPitch,
      telemetry.pitch,
      telemetry.heave,
      telemetry.speedMs,
      telemetry.roadRoll,
      telemetry.roll,
      telemetry.bodyQuat,
      telemetry.rideHeightOffsetM,
    );
    hud.update(baseTelemetry);
    sound.update(rawDt, baseTelemetry);
    const frontGrounded = Boolean(baseTelemetry.wheels.FL.grounded || baseTelemetry.wheels.FR.grounded);
    ffb.update(rawDt, ctrl.steer, baseTelemetry.speedMs, baseTelemetry.latG, frontGrounded);

    if (activeTrack === 'banked') {
      hud.updateLapTimer(bankedTrack.updateLapTimer(rawDt, baseTelemetry.x, baseTelemetry.z));
    } else if (activeTrack === 'mountain') {
      const mInfo = mountainTrack.getLiveInfo(baseTelemetry.x, baseTelemetry.y, baseTelemetry.z);
      hud.updateMountainInfo(mInfo);
      if (mInfo.fellOffCliff) {
        const rec = mountainTrack.getNearestRecoveryPose(baseTelemetry.x, baseTelemetry.z);
        dynamics.reset(rec.x, rec.z, rec.yaw);
        dynamics.y = rec.y;
        cameraRig.snapBehind(rec.x, rec.y, rec.z, rec.yaw);
        capturePose();
      }
    } else if (activeTrack === 'infinite') {
      infiniteWorld.update(telemetry.x, telemetry.z);
      hud.updateInfiniteInfo(
        infiniteWorld.getLiveInfo(baseTelemetry.x, baseTelemetry.y, baseTelemetry.z, baseTelemetry.yaw),
      );
    }

    renderer.render(scene, camera);

    if (perfVisible) {
      const frameMs = rawDt * 1000;
      perfFrameMsEma = perfFrameMsEma * 0.9 + frameMs * 0.1;
      if (now - perfLastUpdateMs >= 250) {
        perfLastUpdateMs = now;
        const fps = perfFrameMsEma > 0.01 ? 1000 / perfFrameMsEma : 0;
        perfFpsEl.textContent = `${Math.round(fps)} FPS`;
        perfFpsEl.className = fps >= 50 ? 'perf-fps-good' : fps >= 30 ? 'perf-fps-mid' : 'perf-fps-low';
        perfMsEl.textContent = `${perfFrameMsEma.toFixed(1)} ms`;
        perfCallsEl.textContent = String(renderer.info.render.calls);
        perfTrisEl.textContent = fmtTris(renderer.info.render.triangles);
        perfMemEl.textContent = `${renderer.info.memory.geometries} / ${renderer.info.memory.textures}`;
        perfProgsEl.textContent = String(renderer.info.programs?.length ?? 0);
        perfModeEl.textContent = `${activeGraphicsPreset.toUpperCase()} @ ${renderer.getPixelRatio().toFixed(1)}×`;
        perfWorldEl.textContent =
          activeTrack === 'infinite'
            ? `INFINITE (${infiniteWorld.getChunkCount()}c)`
            : activeTrack.toUpperCase();
        const memInfo = (performance as Performance & { memory?: { usedJSHeapSize: number } }).memory;
        if (memInfo?.usedJSHeapSize) {
          perfHeapRowEl.classList.remove('hidden');
          perfHeapEl.textContent = `${(memInfo.usedJSHeapSize / (1024 * 1024)).toFixed(0)} MB`;
        }
      }
    }
  }

  requestAnimationFrame(frame);
}

main().catch((err) => {
  console.error('Failed to start simulation:', err);
});
