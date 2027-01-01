import type { VehicleTelemetry } from '../vehicle/VehicleDynamics.ts';
import type { PaintPreset } from '../vehicle/CarShaders.ts';
import type { EngineAnimMode, GraphicsPreset, RenderLayerVisibility } from '../vehicle/CarModel.ts';
import type { GamepadAnalogDebug, GamepadPedalMode } from '../input/InputController.ts';
import {
  getTruthParamMap,
  summarizeVehicleTruth,
  type DsgMode,
  type TransmissionType,
  type VehicleConfig,
  type VehicleTruth,
  type WheelId,
} from '../vehicle/VehicleConfig.ts';
import { PARAMETER_HELP } from './ParameterHelp.ts';
import type { SavedSimConfig } from '../utils/ConfigStore.ts';
import type { LapTimerState } from '../world/BankedTrack.ts';
import type { MountainLiveInfo } from '../world/MountainTrack.ts';
import type { InfiniteLiveInfo } from '../world/InfiniteWorldMath.ts';

const START_DEG = 135;
const SWEEP_DEG = 270;
const MAX_RPM = 8000;
const REDLINE_RPM = 6500;
const WHEEL_IDS: WheelId[] = ['FL', 'FR', 'RL', 'RR'];

function polarToCartesian(cx: number, cy: number, r: number, angleDeg: number): [number, number] {
  const rad = ((angleDeg - 90) * Math.PI) / 180;
  return [cx + r * Math.cos(rad), cy + r * Math.sin(rad)];
}

function describeArc(cx: number, cy: number, r: number, startAngle: number, endAngle: number): string {
  const [sx, sy] = polarToCartesian(cx, cy, r, startAngle);
  const [ex, ey] = polarToCartesian(cx, cy, r, endAngle);
  const large = endAngle - startAngle <= 180 ? 0 : 1;
  return `M ${sx.toFixed(2)} ${sy.toFixed(2)} A ${r} ${r} 0 ${large} 1 ${ex.toFixed(2)} ${ey.toFixed(2)}`;
}

export class Hud {
  private readonly mphEl = document.getElementById('hud-mph')!;
  private readonly kmhEl = document.getElementById('hud-kmh')!;
  private readonly rpmEl = document.getElementById('hud-rpm')!;
  private readonly gearEl = document.getElementById('hud-gear')!;
  private readonly boostEl = document.getElementById('hud-boost')!;
  private readonly mafEl = document.getElementById('hud-maf')!;
  private readonly boostBarValEl = document.getElementById('hud-boost-bar-val')!;
  private readonly boostMaxLblEl = document.getElementById('hud-boost-max-lbl')!;
  private readonly boostBarEl = document.getElementById('hud-boost-bar')!;
  private readonly thrBarEl = document.getElementById('hud-thr-bar')!;
  private readonly brkBarEl = document.getElementById('hud-brk-bar')!;
  private readonly gforceEl = document.getElementById('hud-gforce')!;
  private readonly steerEl = document.getElementById('hud-steer')!;
  private readonly transModeEl = document.getElementById('hud-trans-mode')!;
  private readonly camModeEl = document.getElementById('hud-cam-mode')!;
  private readonly lightsEl = document.getElementById('hud-lights')!;
  private readonly gamepadEl = document.getElementById('hud-gamepad')!;
  private readonly calibratedEl = document.getElementById('hud-calibrated')!;
  private readonly trackToggleBtn = document.getElementById('btn-track-toggle') as HTMLButtonElement;
  private readonly hoodToggleBtn = document.getElementById('btn-hood-toggle') as HTMLButtonElement;
  private readonly soundToggleBtn = document.getElementById('btn-sound-toggle') as HTMLButtonElement;
  private readonly lapBannerEl = document.getElementById('hud-lap-banner')!;
  private readonly lapNumEl = document.getElementById('hud-lap-num')!;
  private readonly lapTimeEl = document.getElementById('hud-lap-time')!;
  private readonly lapBestEl = document.getElementById('hud-lap-best')!;
  private readonly mountainBannerEl = document.getElementById('hud-mountain-banner')!;
  private readonly mtnAltEl = document.getElementById('hud-mtn-alt')!;
  private readonly mtnGradeEl = document.getElementById('hud-mtn-grade')!;
  private readonly mtnStatusEl = document.getElementById('hud-mtn-status')!;
  private readonly mtnSeedBtn = document.getElementById('btn-mtn-seed') as HTMLButtonElement;
  private readonly infiniteBannerEl = document.getElementById('hud-infinite-banner')!;
  private readonly infOdoEl = document.getElementById('hud-inf-odo')!;
  private readonly infAltEl = document.getElementById('hud-inf-alt')!;
  private readonly infGradeEl = document.getElementById('hud-inf-grade')!;
  private readonly infBiomeEl = document.getElementById('hud-inf-biome')!;
  private readonly infHdgEl = document.getElementById('hud-inf-hdg')!;
  private readonly infSeedBtn = document.getElementById('btn-inf-seed') as HTMLButtonElement;
  private boostScaleMaxPsi = 22;
  private readonly needleEl = document.getElementById('tach-needle')!;
  private readonly activeArcEl = document.getElementById('tach-arc-active')!;

  // Paint picker elements
  private readonly paintNameEl = document.getElementById('hud-paint-name')!;
  private readonly paintSwatchesEl = document.getElementById('paint-swatches')!;
  private readonly paintCustomInput = document.getElementById('paint-custom-input') as HTMLInputElement;

  private readonly wheelSuspEls = {} as Record<WheelId, HTMLElement>;
  private readonly wheelSlipEls = {} as Record<WheelId, HTMLElement>;

  // Mobile landscape & touch control elements
  private readonly mobMphEl = document.getElementById('mob-mph')!;
  private readonly mobGearEl = document.getElementById('mob-gear')!;
  private readonly mobRpmEl = document.getElementById('mob-rpm')!;
  private readonly mobBoostEl = document.getElementById('mob-boost')!;
  private readonly mobBtnCam = document.getElementById('mob-btn-cam') as HTMLButtonElement;
  private readonly mobBtnHood = document.getElementById('mob-btn-hood') as HTMLButtonElement;
  private readonly mobBtnTrack = document.getElementById('mob-btn-track') as HTMLButtonElement;
  private readonly mobBtnAudio = document.getElementById('mob-btn-audio') as HTMLButtonElement;
  private readonly mobBtnMenu = document.getElementById('mob-btn-menu') as HTMLButtonElement;
  private readonly mobBtnFs = document.getElementById('mob-btn-fullscreen') as HTMLButtonElement;
  private readonly touchBtnAuto = document.getElementById('touch-btn-auto') as HTMLButtonElement;
  private readonly touchBtnLights = document.getElementById('touch-btn-lights') as HTMLButtonElement;
  private readonly chkTouchControls = document.getElementById('chk-touch-controls') as HTMLInputElement;
  private readonly padLiveReadoutEl = document.getElementById('pad-live-readout')!;
  private syncGraphicsUiFn: ((preset: GraphicsPreset, layers: RenderLayerVisibility, shadows: boolean) => void) | null = null;

  constructor() {
    for (const id of WHEEL_IDS) {
      const cell = document.getElementById(`wheel-${id}`)!;
      this.wheelSuspEls[id] = cell.querySelector('.wheel-bar.susp') as HTMLElement;
      this.wheelSlipEls[id] = cell.querySelector('.wheel-bar.slip') as HTMLElement;
    }

    this.initTachometer();
  }

  public wireTrackToggle(handler: () => void): void {
    this.trackToggleBtn.addEventListener('click', handler);
  }

  public wireSoundToggle(handler: () => void): void {
    this.soundToggleBtn.addEventListener('click', handler);
  }

  public wireHoodToggle(handler: () => void): void {
    this.hoodToggleBtn.addEventListener('click', handler);
  }

  public setHoodOpen(open: boolean): void {
    this.hoodToggleBtn.textContent = open ? 'HOOD OPEN' : 'HOOD CLOSED';
    this.hoodToggleBtn.classList.toggle('active', open);
    this.mobBtnHood.textContent = open ? 'OPEN' : 'HOOD';
    this.mobBtnHood.classList.toggle('active', open);
  }

  public setSoundState(unlocked: boolean, muted: boolean): void {
    this.soundToggleBtn.classList.remove('active', 'muted');
    if (muted) {
      this.soundToggleBtn.textContent = 'MUTED';
      this.soundToggleBtn.classList.add('muted');
      this.mobBtnAudio.textContent = 'MUTE';
      this.mobBtnAudio.classList.remove('active');
    } else if (!unlocked) {
      this.soundToggleBtn.textContent = 'TAP FOR SOUND';
      this.mobBtnAudio.textContent = 'SND';
      this.mobBtnAudio.classList.remove('active');
    } else {
      this.soundToggleBtn.textContent = 'SOUND ON';
      this.soundToggleBtn.classList.add('active');
      this.mobBtnAudio.textContent = 'SND ON';
      this.mobBtnAudio.classList.add('active');
    }
  }

  public wireMountainRegen(handler: () => void): void {
    this.mtnSeedBtn.addEventListener('click', handler);
  }

  public wireInfiniteRegen(handler: () => void): void {
    this.infSeedBtn.addEventListener('click', handler);
  }

  public setTrackLabel(trackId: 'proving' | 'banked' | 'mountain' | 'infinite', visible: boolean): void {
    this.trackToggleBtn.classList.toggle('hidden', !visible);
    if (trackId === 'banked') {
      this.trackToggleBtn.textContent = 'BANKED LOOP';
      this.mobBtnTrack.textContent = 'LOOP';
      this.mobBtnTrack.classList.add('active');
    } else if (trackId === 'mountain') {
      this.trackToggleBtn.textContent = 'MOUNTAIN PASS';
      this.mobBtnTrack.textContent = 'MTN';
      this.mobBtnTrack.classList.add('active');
    } else if (trackId === 'infinite') {
      this.trackToggleBtn.textContent = 'OPEN WORLD';
      this.mobBtnTrack.textContent = 'INF';
      this.mobBtnTrack.classList.add('active');
    } else {
      this.trackToggleBtn.textContent = 'PROVING GROUND';
      this.mobBtnTrack.textContent = 'PAD';
      this.mobBtnTrack.classList.remove('active');
    }
    this.lapBannerEl.classList.toggle('hidden', !visible || trackId !== 'banked');
    this.mountainBannerEl.classList.toggle('hidden', !visible || trackId !== 'mountain');
    this.infiniteBannerEl.classList.toggle('hidden', !visible || trackId !== 'infinite');
  }

  public updateInfiniteInfo(info: InfiniteLiveInfo): void {
    this.infOdoEl.textContent = `${info.distanceMiles.toFixed(1)} MI`;
    this.infAltEl.textContent = `ALT ${Math.round(info.altitudeM)}m`;
    const g = info.gradePct;
    this.infGradeEl.textContent = `${g >= 0 ? '+' : ''}${g.toFixed(1)}%`;
    const onPavement = info.surface === 'ASPHALT';
    this.infBiomeEl.textContent = onPavement ? info.biome : `${info.surface}`;
    this.infBiomeEl.classList.toggle('offroad', !onPavement);
    this.infHdgEl.textContent = info.compass;
  }

  public updateMountainInfo(info: MountainLiveInfo): void {
    this.mtnAltEl.textContent = `ALT ${Math.round(info.altitudeM)}m`;
    const g = info.gradePct;
    this.mtnGradeEl.textContent = `${g >= 0 ? '+' : ''}${g.toFixed(1)}%`;
    this.mtnStatusEl.classList.remove('warn', 'tunnel');
    if (info.inTunnel && info.tunnelName) {
      this.mtnStatusEl.textContent = info.tunnelName.replace(' TUNNEL', '');
      this.mtnStatusEl.classList.add('tunnel');
    } else if (info.nearGapWarning) {
      this.mtnStatusEl.textContent = 'NO GUARDRAIL';
      this.mtnStatusEl.classList.add('warn');
    } else {
      this.mtnStatusEl.textContent = `${Math.round(info.progressPct)}% PASS`;
    }
  }

  public updateLapTimer(lap: LapTimerState): void {
    const fmt = (s: number) => {
      const m = Math.floor(s / 60);
      const rem = s % 60;
      return `${String(m).padStart(2, '0')}:${rem.toFixed(1).padStart(4, '0')}`;
    };
    this.lapNumEl.textContent = `LAP ${lap.lapCount + 1}`;
    this.lapTimeEl.textContent = fmt(lap.currentLapSec);
    this.lapBestEl.textContent = lap.bestLapSec !== null ? `BEST ${fmt(lap.bestLapSec)}` : 'BEST --:--.-';
  }

  public wireTuningControls(
    cfg: VehicleConfig,
    baseCfg: VehicleConfig,
    onChange: () => void,
  ): void {
    const elGrip = document.getElementById('tune-track-grip') as HTMLInputElement;
    const elMu = document.getElementById('tune-tire-mu') as HTMLInputElement;
    const elRear = document.getElementById('tune-rear-bal') as HTMLInputElement;
    const elRideHeight = document.getElementById('tune-ride-height') as HTMLInputElement;
    const elSpringF = document.getElementById('tune-spring-f') as HTMLInputElement;
    const elSpringR = document.getElementById('tune-spring-r') as HTMLInputElement;
    const elDampBump = document.getElementById('tune-damp-bump') as HTMLInputElement;
    const elDampReb = document.getElementById('tune-damp-reb') as HTMLInputElement;
    const elSwayF = document.getElementById('tune-sway-f') as HTMLInputElement;
    const elSwayR = document.getElementById('tune-sway-r') as HTMLInputElement;
    const elBoost = document.getElementById('tune-boost') as HTMLInputElement;
    const elPower = document.getElementById('tune-power') as HTMLInputElement;
    const elSpool = document.getElementById('tune-spool') as HTMLInputElement;
    const elRedline = document.getElementById('tune-redline') as HTMLInputElement;
    const elShift = document.getElementById('tune-shift') as HTMLInputElement;
    const elFinal = document.getElementById('tune-final') as HTMLInputElement;

    const vGrip = document.getElementById('val-track-grip')!;
    const vMu = document.getElementById('val-tire-mu')!;
    const vRear = document.getElementById('val-rear-bal')!;
    const vRideHeight = document.getElementById('val-ride-height')!;
    const vSpringF = document.getElementById('val-spring-f')!;
    const vSpringR = document.getElementById('val-spring-r')!;
    const vDampBump = document.getElementById('val-damp-bump')!;
    const vDampReb = document.getElementById('val-damp-reb')!;
    const vSwayF = document.getElementById('val-sway-f')!;
    const vSwayR = document.getElementById('val-sway-r')!;
    const vBoost = document.getElementById('val-boost')!;
    const vPower = document.getElementById('val-power')!;
    const vSpool = document.getElementById('val-spool')!;
    const vRedline = document.getElementById('val-redline')!;
    const vShift = document.getElementById('val-shift')!;
    const vFinal = document.getElementById('val-final')!;

    const syncUi = () => {
      elGrip.value = cfg.trackGripMultiplier.toFixed(2);
      vGrip.textContent = `${cfg.trackGripMultiplier.toFixed(2)}×`;
      elMu.value = cfg.tireMuPeak.toFixed(2);
      vMu.textContent = cfg.tireMuPeak.toFixed(2);
      elRear.value = cfg.rearGripBalance.toFixed(2);
      vRear.textContent = `${cfg.rearGripBalance.toFixed(2)}×`;

      const rhMm = Math.round(cfg.rideHeightOffsetM * 1000);
      elRideHeight.value = String(rhMm);
      vRideHeight.textContent = `${rhMm > 0 ? '+' : ''}${rhMm} mm`;
      elSpringF.value = String(Math.round(cfg.frontSpringRate / 1000));
      vSpringF.textContent = `${Math.round(cfg.frontSpringRate / 1000)} kN/m`;
      elSpringR.value = String(Math.round(cfg.rearSpringRate / 1000));
      vSpringR.textContent = `${Math.round(cfg.rearSpringRate / 1000)} kN/m`;
      elDampBump.value = cfg.bumpDampingScale.toFixed(2);
      vDampBump.textContent = `${cfg.bumpDampingScale.toFixed(2)}×`;
      elDampReb.value = cfg.reboundDampingScale.toFixed(2);
      vDampReb.textContent = `${cfg.reboundDampingScale.toFixed(2)}×`;
      elSwayF.value = String(Math.round(cfg.frontAntiRollStiffness / 1000));
      vSwayF.textContent = `${Math.round(cfg.frontAntiRollStiffness / 1000)} kN/m`;
      elSwayR.value = String(Math.round(cfg.rearAntiRollStiffness / 1000));
      vSwayR.textContent = `${Math.round(cfg.rearAntiRollStiffness / 1000)} kN/m`;

      const peakPsi = baseCfg.maxBoostPsi * cfg.boostScale;
      elBoost.value = cfg.boostScale.toFixed(2);
      vBoost.textContent = `${peakPsi.toFixed(1)} PSI`;
      this.boostScaleMaxPsi = peakPsi > 21 ? Math.ceil(peakPsi / 4) * 4 + 2 : 22;
      this.boostMaxLblEl.textContent = `+${this.boostScaleMaxPsi}`;

      elPower.value = cfg.powerScale.toFixed(2);
      vPower.textContent = `${cfg.powerScale.toFixed(2)}×`;
      elSpool.value = cfg.boostSpoolRate.toFixed(1);
      vSpool.textContent = cfg.boostSpoolRate.toFixed(1);
      elRedline.value = String(cfg.redlineRpm);
      vRedline.textContent = String(cfg.redlineRpm);
      elShift.value = cfg.shiftDurationS.toFixed(2);
      vShift.textContent = `${cfg.shiftDurationS.toFixed(2)}s`;
      elFinal.value = cfg.finalDriveScale.toFixed(2);
      vFinal.textContent = `${cfg.finalDriveScale.toFixed(2)}×`;
    };

    const gripBtns = Array.from(document.querySelectorAll('#grip-presets .chip-btn')) as HTMLButtonElement[];
    for (const btn of gripBtns) {
      btn.addEventListener('click', () => {
        cfg.trackGripMultiplier = parseFloat(btn.dataset.grip ?? '1.0');
        for (const b of gripBtns) b.classList.remove('active');
        btn.classList.add('active');
        syncUi();
        onChange();
      });
    }

    const stages: Record<string, { boost: number; power: number; spool: number; redline: number; shift: number }> = {
      stock: { boost: 0.72, power: 0.90, spool: 2.6, redline: 6500, shift: 0.45 },
      logged: {
        boost: 1.0,
        power: 1.0,
        spool: baseCfg.boostSpoolRate,
        redline: baseCfg.redlineRpm,
        shift: baseCfg.shiftDurationS,
      },
      k04: { boost: 1.28, power: 1.14, spool: 3.3, redline: 7200, shift: 0.24 },
      stage3: { boost: 1.56, power: 1.26, spool: 4.0, redline: 7600, shift: 0.16 },
    };
    const stageBtns = Array.from(document.querySelectorAll('#engine-presets .chip-btn')) as HTMLButtonElement[];
    for (const btn of stageBtns) {
      btn.addEventListener('click', () => {
        const st = stages[btn.dataset.stage ?? 'logged'];
        if (!st) return;
        cfg.boostScale = st.boost;
        cfg.powerScale = st.power;
        cfg.boostSpoolRate = st.spool;
        cfg.redlineRpm = st.redline;
        cfg.shiftDurationS = st.shift;
        for (const b of stageBtns) b.classList.remove('active');
        btn.classList.add('active');
        syncUi();
        onChange();
      });
    }

    elGrip.addEventListener('input', () => {
      cfg.trackGripMultiplier = parseFloat(elGrip.value);
      for (const b of gripBtns) b.classList.remove('active');
      syncUi();
    });
    elMu.addEventListener('input', () => {
      cfg.tireMuPeak = parseFloat(elMu.value);
      syncUi();
    });
    elRear.addEventListener('input', () => {
      cfg.rearGripBalance = parseFloat(elRear.value);
      syncUi();
    });
    const suspPresets: Record<
      string,
      { rh: number; kf: number; kr: number; bump: number; reb: number; sf: number; sr: number }
    > = {
      oem: {
        rh: baseCfg.rideHeightOffsetM,
        kf: baseCfg.frontSpringRate,
        kr: baseCfg.rearSpringRate,
        bump: baseCfg.bumpDampingScale,
        reb: baseCfg.reboundDampingScale,
        sf: baseCfg.frontAntiRollStiffness,
        sr: baseCfg.rearAntiRollStiffness,
      },
      track: { rh: -0.032, kf: 58000, kr: 50000, bump: 1.45, reb: 1.55, sf: 28000, sr: 24000 },
      comfort: { rh: 0.015, kf: 26000, kr: 22000, bump: 0.72, reb: 0.78, sf: 10000, sr: 7000 },
      autox: { rh: -0.025, kf: 48000, kr: 44000, bump: 1.25, reb: 1.35, sf: 22000, sr: 28000 },
    };
    const suspBtns = Array.from(document.querySelectorAll('#susp-presets .chip-btn')) as HTMLButtonElement[];
    for (const btn of suspBtns) {
      btn.addEventListener('click', () => {
        const sp = suspPresets[btn.dataset.susp ?? 'oem'];
        if (!sp) return;
        cfg.rideHeightOffsetM = sp.rh;
        cfg.frontSpringRate = sp.kf;
        cfg.rearSpringRate = sp.kr;
        cfg.bumpDampingScale = sp.bump;
        cfg.reboundDampingScale = sp.reb;
        cfg.frontAntiRollStiffness = sp.sf;
        cfg.rearAntiRollStiffness = sp.sr;
        for (const b of suspBtns) b.classList.remove('active');
        btn.classList.add('active');
        syncUi();
        onChange();
      });
    }

    elRideHeight.addEventListener('input', () => {
      cfg.rideHeightOffsetM = parseFloat(elRideHeight.value) / 1000;
      for (const b of suspBtns) b.classList.remove('active');
      syncUi();
    });
    elSpringF.addEventListener('input', () => {
      cfg.frontSpringRate = parseFloat(elSpringF.value) * 1000;
      for (const b of suspBtns) b.classList.remove('active');
      syncUi();
    });
    elSpringR.addEventListener('input', () => {
      cfg.rearSpringRate = parseFloat(elSpringR.value) * 1000;
      for (const b of suspBtns) b.classList.remove('active');
      syncUi();
    });
    elDampBump.addEventListener('input', () => {
      cfg.bumpDampingScale = parseFloat(elDampBump.value);
      for (const b of suspBtns) b.classList.remove('active');
      syncUi();
    });
    elDampReb.addEventListener('input', () => {
      cfg.reboundDampingScale = parseFloat(elDampReb.value);
      for (const b of suspBtns) b.classList.remove('active');
      syncUi();
    });
    elSwayF.addEventListener('input', () => {
      cfg.frontAntiRollStiffness = parseFloat(elSwayF.value) * 1000;
      for (const b of suspBtns) b.classList.remove('active');
      syncUi();
    });
    elSwayR.addEventListener('input', () => {
      cfg.rearAntiRollStiffness = parseFloat(elSwayR.value) * 1000;
      for (const b of suspBtns) b.classList.remove('active');
      syncUi();
    });

    elBoost.addEventListener('input', () => {
      cfg.boostScale = parseFloat(elBoost.value);
      for (const b of stageBtns) b.classList.remove('active');
      syncUi();
    });
    elPower.addEventListener('input', () => {
      cfg.powerScale = parseFloat(elPower.value);
      for (const b of stageBtns) b.classList.remove('active');
      syncUi();
    });
    elSpool.addEventListener('input', () => {
      cfg.boostSpoolRate = parseFloat(elSpool.value);
      syncUi();
    });
    elRedline.addEventListener('input', () => {
      cfg.redlineRpm = parseInt(elRedline.value, 10);
      syncUi();
    });
    elShift.addEventListener('input', () => {
      cfg.shiftDurationS = parseFloat(elShift.value);
      syncUi();
    });
    elFinal.addEventListener('input', () => {
      cfg.finalDriveScale = parseFloat(elFinal.value);
      syncUi();
    });

    document.getElementById('btn-reset-tune')!.addEventListener('click', () => {
      cfg.transmissionType = baseCfg.transmissionType;
      cfg.dsgMode = baseCfg.dsgMode;
      cfg.useDsgRatios = baseCfg.useDsgRatios;
      cfg.dsgShiftDurationS = baseCfg.dsgShiftDurationS;
      cfg.dsgTorqueCutFrac = baseCfg.dsgTorqueCutFrac;
      cfg.dsgLaunchRpm = baseCfg.dsgLaunchRpm;
      cfg.trackGripMultiplier = baseCfg.trackGripMultiplier;
      cfg.tireMuPeak = baseCfg.tireMuPeak;
      cfg.rearGripBalance = baseCfg.rearGripBalance;
      cfg.rideHeightOffsetM = baseCfg.rideHeightOffsetM;
      cfg.frontSpringRate = baseCfg.frontSpringRate;
      cfg.rearSpringRate = baseCfg.rearSpringRate;
      cfg.bumpDampingScale = baseCfg.bumpDampingScale;
      cfg.reboundDampingScale = baseCfg.reboundDampingScale;
      cfg.frontAntiRollStiffness = baseCfg.frontAntiRollStiffness;
      cfg.rearAntiRollStiffness = baseCfg.rearAntiRollStiffness;
      cfg.boostScale = 1.0;
      cfg.powerScale = 1.0;
      cfg.boostSpoolRate = baseCfg.boostSpoolRate;
      cfg.redlineRpm = baseCfg.redlineRpm;
      cfg.shiftDurationS = baseCfg.shiftDurationS;
      cfg.finalDriveScale = 1.0;
      cfg.massKg = baseCfg.massKg;
      cfg.frontWeightBias = baseCfg.frontWeightBias;
      cfg.cgHeightM = baseCfg.cgHeightM;
      cfg.dragCoeff = baseCfg.dragCoeff;
      cfg.rollingResistanceCoeff = baseCfg.rollingResistanceCoeff;
      cfg.drivetrainEfficiency = baseCfg.drivetrainEfficiency;
      cfg.xdsDiffLock = baseCfg.xdsDiffLock;
      cfg.engineBrakeCoeff = baseCfg.engineBrakeCoeff;
      cfg.boostBleedRate = baseCfg.boostBleedRate;
      cfg.tireCorneringStiffnessFront = baseCfg.tireCorneringStiffnessFront;
      cfg.tireCorneringStiffnessRear = baseCfg.tireCorneringStiffnessRear;
      cfg.frontBrakeBias = baseCfg.frontBrakeBias;
      cfg.maxBrakeTorquePerWheel = baseCfg.maxBrakeTorquePerWheel;
      cfg.maxSteerDegLowSpeed = baseCfg.maxSteerDegLowSpeed;
      cfg.steeringSensitivity = baseCfg.steeringSensitivity;
      cfg.steeringLinearity = baseCfg.steeringLinearity;
      for (const b of gripBtns) b.classList.toggle('active', b.dataset.grip === '1.0');
      for (const b of suspBtns) b.classList.toggle('active', b.dataset.susp === 'oem');
      for (const b of stageBtns) b.classList.toggle('active', b.dataset.stage === 'logged');
      syncUi();
      this.syncAdvancedFn?.();
      this.onResetConfigFn?.();
    });

    this.syncBasicTuningFn = syncUi;
    syncUi();
  }

  private syncBasicTuningFn: (() => void) | null = null;
  private syncAdvancedFn: (() => void) | null = null;
  private onResetConfigFn: (() => void) | null = null;

  public syncAllTuningUi(): void {
    this.syncBasicTuningFn?.();
    this.syncAdvancedFn?.();
  }

  public wireAdvancedAndHelp(
    cfg: VehicleConfig,
    callbacks: {
      onTransmissionChange: () => void;
      onAnyParamChange: () => void;
      onManualSave: () => boolean;
      onExport: () => void;
      onImport: (snapshot: SavedSimConfig) => void;
      onResetStored: () => void;
      onAdvancedToggle: (open: boolean) => void;
    },
    truth: VehicleTruth | null = null,
  ): { setStatus: (msg: string) => void; setAdvancedOpen: (open: boolean) => void } {
    this.onResetConfigFn = callbacks.onResetStored;
    const statusEl = document.getElementById('cfg-save-status')!;
    const setStatus = (msg: string) => {
      statusEl.textContent = msg;
    };

    const truthLine = document.getElementById('truth-status-line');
    if (truthLine) {
      if (truth) {
        const s = summarizeVehicleTruth(truth);
        truthLine.textContent = `Truth: ${s.tireProfile} · ${s.frozen} frozen / ${s.calibrated} cal / ${s.prior} prior`;
      } else {
        truthLine.textContent = 'Truth: fallback defaults (vehicle_truth.json unavailable)';
      }
    }

    const advDetails = document.getElementById('advanced-tuning-details') as HTMLDetailsElement;
    advDetails.addEventListener('toggle', () => {
      callbacks.onAdvancedToggle(advDetails.open);
    });

    // Transmission & DSG buttons
    const transBtns = Array.from(document.querySelectorAll('#trans-type-btns .chip-btn')) as HTMLButtonElement[];
    const dsgBox = document.getElementById('dsg-controls')!;
    const dsgModeBtns = Array.from(document.querySelectorAll('#dsg-mode-btns .chip-btn')) as HTMLButtonElement[];
    const chkDsgRatios = document.getElementById('chk-dsg-ratios') as HTMLInputElement;

    const bindNum = (
      inputId: string,
      outId: string,
      read: () => number,
      write: (v: number) => void,
      fmt: (v: number) => string,
    ) => {
      const el = document.getElementById(inputId) as HTMLInputElement;
      const out = document.getElementById(outId)!;
      el.addEventListener('input', () => {
        const val = parseFloat(el.value);
        write(val);
        out.textContent = fmt(val);
        callbacks.onAnyParamChange();
      });
      return () => {
        const val = read();
        el.value = String(val);
        out.textContent = fmt(val);
      };
    };

    const syncers = [
      bindNum('tune-dsg-shift', 'val-dsg-shift', () => cfg.dsgShiftDurationS, (v) => (cfg.dsgShiftDurationS = v), (v) => `${v.toFixed(2)}s`),
      bindNum('tune-dsg-cut', 'val-dsg-cut', () => Math.round(cfg.dsgTorqueCutFrac * 100), (v) => (cfg.dsgTorqueCutFrac = v / 100), (v) => `${Math.round(v)}%`),
      bindNum('tune-dsg-launch', 'val-dsg-launch', () => cfg.dsgLaunchRpm, (v) => (cfg.dsgLaunchRpm = v), (v) => `${Math.round(v)}`),
      bindNum('tune-mass', 'val-mass', () => cfg.massKg, (v) => (cfg.massKg = v), (v) => `${Math.round(v)} kg`),
      bindNum('tune-wbias', 'val-wbias', () => cfg.frontWeightBias, (v) => (cfg.frontWeightBias = v), (v) => `${Math.round(v * 100)}%`),
      bindNum('tune-cg', 'val-cg', () => cfg.cgHeightM, (v) => (cfg.cgHeightM = v), (v) => `${v.toFixed(2)} m`),
      bindNum('tune-cd', 'val-cd', () => cfg.dragCoeff, (v) => (cfg.dragCoeff = v), (v) => v.toFixed(2)),
      bindNum('tune-crr', 'val-crr', () => cfg.rollingResistanceCoeff, (v) => (cfg.rollingResistanceCoeff = v), (v) => v.toFixed(3)),
      bindNum('tune-eff', 'val-eff', () => cfg.drivetrainEfficiency, (v) => (cfg.drivetrainEfficiency = v), (v) => v.toFixed(2)),
      bindNum('tune-xds', 'val-xds', () => cfg.xdsDiffLock, (v) => (cfg.xdsDiffLock = v), (v) => v.toFixed(2)),
      bindNum('tune-engbrk', 'val-engbrk', () => cfg.engineBrakeCoeff, (v) => (cfg.engineBrakeCoeff = v), (v) => v.toFixed(3)),
      bindNum('tune-bleed', 'val-bleed', () => cfg.boostBleedRate, (v) => (cfg.boostBleedRate = v), (v) => v.toFixed(1)),
      bindNum('tune-cf', 'val-cf', () => cfg.tireCorneringStiffnessFront, (v) => (cfg.tireCorneringStiffnessFront = v), (v) => v.toFixed(1)),
      bindNum('tune-cr', 'val-cr', () => cfg.tireCorneringStiffnessRear, (v) => (cfg.tireCorneringStiffnessRear = v), (v) => v.toFixed(1)),
      bindNum('tune-bbias', 'val-bbias', () => cfg.frontBrakeBias, (v) => (cfg.frontBrakeBias = v), (v) => `${Math.round(v * 100)}%`),
      bindNum('tune-btq', 'val-btq', () => cfg.maxBrakeTorquePerWheel, (v) => (cfg.maxBrakeTorquePerWheel = v), (v) => `${Math.round(v)} Nm`),
      bindNum('tune-steer', 'val-steer', () => cfg.maxSteerDegLowSpeed, (v) => (cfg.maxSteerDegLowSpeed = v), (v) => `${Math.round(v)}°`),
      bindNum('tune-steer-sens', 'val-steer-sens', () => cfg.steeringSensitivity, (v) => (cfg.steeringSensitivity = v), (v) => `${v.toFixed(2)}×`),
      bindNum('tune-steer-expo', 'val-steer-expo', () => cfg.steeringLinearity, (v) => (cfg.steeringLinearity = v), (v) => v.toFixed(2)),
    ];

    const syncAdv = () => {
      for (const b of transBtns) b.classList.toggle('active', b.dataset.trans === cfg.transmissionType);
      dsgBox.classList.toggle('hidden', cfg.transmissionType !== 'dsg');
      for (const b of dsgModeBtns) b.classList.toggle('active', b.dataset.dsg === cfg.dsgMode);
      chkDsgRatios.checked = cfg.useDsgRatios;
      for (const fn of syncers) fn();
    };
    this.syncAdvancedFn = syncAdv;

    for (const btn of transBtns) {
      btn.addEventListener('click', () => {
        cfg.transmissionType = (btn.dataset.trans ?? '02q') as TransmissionType;
        syncAdv();
        callbacks.onTransmissionChange();
        callbacks.onAnyParamChange();
      });
    }
    for (const btn of dsgModeBtns) {
      btn.addEventListener('click', () => {
        cfg.dsgMode = (btn.dataset.dsg ?? 'S') as DsgMode;
        syncAdv();
        callbacks.onTransmissionChange();
        callbacks.onAnyParamChange();
      });
    }
    chkDsgRatios.addEventListener('change', () => {
      cfg.useDsgRatios = chkDsgRatios.checked;
      callbacks.onTransmissionChange();
      callbacks.onAnyParamChange();
    });

    // Save / Export / Import
    document.getElementById('btn-cfg-save')!.addEventListener('click', () => {
      const ok = callbacks.onManualSave();
      setStatus(ok ? `Saved ${new Date().toLocaleTimeString()}` : 'Save unavailable (storage blocked)');
    });
    document.getElementById('btn-cfg-export')!.addEventListener('click', () => {
      callbacks.onExport();
      setStatus('Exported JSON setup');
    });
    const importInput = document.getElementById('cfg-import-input') as HTMLInputElement;
    document.getElementById('btn-cfg-import')!.addEventListener('click', () => {
      importInput.click();
    });
    importInput.addEventListener('change', () => {
      const file = importInput.files?.[0];
      if (!file) return;
      const reader = new FileReader();
      reader.onload = () => {
        try {
          const parsed = JSON.parse(String(reader.result)) as SavedSimConfig;
          if (parsed && parsed.version === 1 && typeof parsed.params === 'object') {
            callbacks.onImport(parsed);
            setStatus(`Imported ${file.name}`);
          } else {
            setStatus('Invalid setup JSON file');
          }
        } catch {
          setStatus('Could not parse JSON file');
        }
        importInput.value = '';
      };
      reader.readAsText(file);
    });

    // Auto-save whenever any basic tuning slider/chip is changed too
    const tuningBody = document.querySelector('.tuning-panel .tuning-body');
    if (tuningBody) {
      tuningBody.addEventListener('input', () => callbacks.onAnyParamChange());
      tuningBody.addEventListener('change', () => callbacks.onAnyParamChange());
    }

    // Parameter Help Modal
    const helpModal = document.getElementById('param-help-modal')!;
    const helpList = document.getElementById('param-help-list')!;
    const helpSearch = document.getElementById('param-help-search') as HTMLInputElement;
    const truthMap = truth ? getTruthParamMap(truth) : null;

    const renderHelp = (query: string) => {
      const q = query.trim().toLowerCase();
      const filtered = PARAMETER_HELP.filter(
        (item) =>
          !q ||
          item.name.toLowerCase().includes(q) ||
          item.category.toLowerCase().includes(q) ||
          item.desc.toLowerCase().includes(q) ||
          item.effect.toLowerCase().includes(q) ||
          (item.truthKeys?.some((tk) => tk.toLowerCase().includes(q)) ?? false),
      );
      const groups = new Map<string, typeof filtered>();
      for (const item of filtered) {
        const list = groups.get(item.category) ?? [];
        list.push(item);
        groups.set(item.category, list);
      }
      helpList.innerHTML = '';
      for (const [cat, items] of groups.entries()) {
        const h = document.createElement('div');
        h.className = 'help-cat-title';
        h.textContent = cat;
        helpList.appendChild(h);
        for (const it of items) {
          const card = document.createElement('div');
          card.className = 'help-item';
          const truthNodes = truthMap && it.truthKeys ? it.truthKeys.map((k) => truthMap[k]).filter(Boolean) : [];
          let displayTier: string = it.tier;
          if (truthNodes.length > 0) {
            if (truthNodes.some((n) => n.tier === 'frozen')) displayTier = 'Frozen';
            else if (truthNodes.some((n) => n.tier === 'calibrated')) displayTier = 'Calibrated';
            else displayTier = 'Prior est.';
          }
          const tierCls =
            displayTier === 'Frozen'
              ? 'frozen'
              : displayTier === 'Calibrated'
                ? 'calibrated'
                : displayTier === 'DSG Sim'
                  ? 'dsg'
                  : displayTier === 'Surface'
                    ? 'surface'
                    : 'prior';
          const provHtml = truthNodes.length > 0 ? `<div class="help-provenance"></div>` : '';
          card.innerHTML =
            `<div class="help-item-head">` +
            `<span class="help-item-name"></span>` +
            `<span class="help-meta"></span>` +
            `<span class="help-tier ${tierCls}"></span>` +
            `</div>` +
            `<div class="help-desc"></div>` +
            `<div class="help-effect"></div>` +
            provHtml;
          card.querySelector('.help-item-name')!.textContent = it.name;
          card.querySelector('.help-meta')!.textContent = `${it.defaultVal} · ${it.unit}`;
          card.querySelector('.help-tier')!.textContent = displayTier;
          card.querySelector('.help-desc')!.textContent = it.desc;
          card.querySelector('.help-effect')!.textContent = it.effect;
          if (truthNodes.length > 0) {
            const parts = truthNodes.map(
              (n) =>
                `${n.value}±${n.sigma} ${n.unit} (95% [${n.ci95[0]}, ${n.ci95[1]}]) · ${n.sources.join(', ')}`,
            );
            card.querySelector('.help-provenance')!.textContent = `Truth: ${parts.join(' | ')}`;
          }
          helpList.appendChild(card);
        }
      }
      if (filtered.length === 0) {
        const empty = document.createElement('div');
        empty.className = 'help-desc';
        empty.textContent = `No parameters match "${query}".`;
        helpList.appendChild(empty);
      }
    };

    const closeHelp = () => helpModal.classList.add('hidden');
    document.getElementById('btn-param-help')!.addEventListener('click', () => {
      renderHelp(helpSearch.value);
      helpModal.classList.remove('hidden');
    });
    document.getElementById('btn-help-close')!.addEventListener('click', closeHelp);
    helpModal.addEventListener('click', (e) => {
      if (e.target === helpModal) closeHelp();
    });
    helpSearch.addEventListener('input', () => renderHelp(helpSearch.value));
    window.addEventListener('keydown', (e) => {
      if (e.key === 'Escape' && !helpModal.classList.contains('hidden')) {
        closeHelp();
      }
    });

    renderHelp('');
    syncAdv();
    return {
      setStatus,
      setAdvancedOpen: (open: boolean) => {
        advDetails.open = open;
      },
    };
  }

  public wireGraphicsControls(callbacks: {
    onPreset: (preset: GraphicsPreset) => RenderLayerVisibility;
    onLayerToggle: (partial: Partial<RenderLayerVisibility>) => void;
    onShadowsToggle: (enabled: boolean) => void;
    onEngineAnim: (mode: EngineAnimMode) => void;
    onCabinFov?: (deg: number) => void;
    onInvertLook?: (invertBoth: boolean) => void;
  }): { setCabinFovUi: (deg: number) => void; setInvertLookUi: (invertBoth: boolean) => void } {
    const chkInterior = document.getElementById('chk-layer-interior') as HTMLInputElement;
    const chkDetail = document.getElementById('chk-layer-detail') as HTMLInputElement;
    const chkExhaust = document.getElementById('chk-layer-exhaust') as HTMLInputElement;
    const chkEngine = document.getElementById('chk-layer-engine') as HTMLInputElement;
    const chkUnderbody = document.getElementById('chk-layer-underbody') as HTMLInputElement;
    const chkShadows = document.getElementById('chk-layer-shadows') as HTMLInputElement;
    const elCabinFov = document.getElementById('tune-cabin-fov') as HTMLInputElement;
    const vCabinFov = document.getElementById('val-cabin-fov')!;
    const chkInvertLook = document.getElementById('chk-invert-look') as HTMLInputElement;

    const setCabinFovUi = (deg: number) => {
      const clamped = Math.max(45, Math.min(110, Math.round(deg)));
      elCabinFov.value = String(clamped);
      vCabinFov.textContent = `${clamped}°`;
    };
    const setInvertLookUi = (invertBoth: boolean) => {
      chkInvertLook.checked = invertBoth;
    };
    elCabinFov.addEventListener('input', () => {
      const deg = Math.max(45, Math.min(110, Math.round(parseFloat(elCabinFov.value))));
      vCabinFov.textContent = `${deg}°`;
      callbacks.onCabinFov?.(deg);
    });
    chkInvertLook.addEventListener('change', () => {
      callbacks.onInvertLook?.(chkInvertLook.checked);
    });

    const syncCheckboxes = (layers: RenderLayerVisibility, shadows?: boolean) => {
      chkInterior.checked = layers.interior;
      chkDetail.checked = layers.interiorDetail;
      chkExhaust.checked = layers.exhaust;
      chkEngine.checked = layers.engine;
      chkUnderbody.checked = layers.underbody;
      if (shadows !== undefined) chkShadows.checked = shadows;
    };

    const gfxBtns = Array.from(document.querySelectorAll('#graphics-presets .chip-btn')) as HTMLButtonElement[];
    this.syncGraphicsUiFn = (preset, layers, shadows) => {
      syncCheckboxes(layers, shadows);
      for (const b of gfxBtns) b.classList.toggle('active', b.dataset.gfx === preset);
    };
    for (const btn of gfxBtns) {
      btn.addEventListener('click', () => {
        const preset = (btn.dataset.gfx ?? 'high') as GraphicsPreset;
        const layers = callbacks.onPreset(preset);
        syncCheckboxes(layers, preset !== 'low');
        for (const b of gfxBtns) b.classList.remove('active');
        btn.classList.add('active');
      });
    }

    const bindLayer = (el: HTMLInputElement, key: keyof RenderLayerVisibility) => {
      el.addEventListener('change', () => {
        for (const b of gfxBtns) b.classList.remove('active');
        callbacks.onLayerToggle({ [key]: el.checked });
      });
    };
    bindLayer(chkInterior, 'interior');
    bindLayer(chkDetail, 'interiorDetail');
    bindLayer(chkExhaust, 'exhaust');
    bindLayer(chkEngine, 'engine');
    bindLayer(chkUnderbody, 'underbody');

    chkShadows.addEventListener('change', () => {
      callbacks.onShadowsToggle(chkShadows.checked);
    });

    const animBtns = Array.from(document.querySelectorAll('#engine-anim-modes .chip-btn')) as HTMLButtonElement[];
    for (const btn of animBtns) {
      btn.addEventListener('click', () => {
        const mode = (btn.dataset.anim ?? 'realtime') as EngineAnimMode;
        callbacks.onEngineAnim(mode);
        for (const b of animBtns) b.classList.remove('active');
        btn.classList.add('active');
      });
    }

    return { setCabinFovUi, setInvertLookUi };
  }

  public wirePaintControls(
    presets: PaintPreset[],
    activeId: string,
    onPreset: (presetId: string) => PaintPreset,
    onCustomColor: (hex: string) => void,
  ): void {
    this.paintSwatchesEl.innerHTML = '';
    const btns: HTMLButtonElement[] = [];

    for (const preset of presets) {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'paint-swatch' + (preset.id === activeId ? ' active' : '');
      btn.style.backgroundColor = preset.swatchHex;
      btn.title = preset.name;
      btn.setAttribute('aria-label', preset.name);
      btn.addEventListener('click', () => {
        const applied = onPreset(preset.id);
        this.paintNameEl.textContent = applied.name;
        this.paintCustomInput.value = applied.swatchHex;
        for (const b of btns) b.classList.remove('active');
        btn.classList.add('active');
      });
      btns.push(btn);
      this.paintSwatchesEl.appendChild(btn);
    }

    this.paintCustomInput.addEventListener('input', () => {
      const hex = this.paintCustomInput.value;
      onCustomColor(hex);
      this.paintNameEl.textContent = `Custom (${hex.toUpperCase()})`;
      for (const b of btns) b.classList.remove('active');
    });
  }

  public setCalibrated(active: boolean): void {
    this.calibratedEl.classList.toggle('hidden', !active);
  }

  public setGamepadStatus(id: string | null): void {
    this.gamepadEl.classList.toggle('hidden', !id);
    if (id) {
      this.gamepadEl.title = id;
    }
  }

  private initTachometer(): void {
    const cx = 110;
    const cy = 110;
    const r = 82;

    const bgArc = document.getElementById('tach-arc-bg')!;
    const rlArc = document.getElementById('tach-arc-redline')!;
    const rlStart = START_DEG + (REDLINE_RPM / MAX_RPM) * SWEEP_DEG;
    bgArc.setAttribute('d', describeArc(cx, cy, r, START_DEG, START_DEG + SWEEP_DEG));
    rlArc.setAttribute('d', describeArc(cx, cy, r, rlStart, START_DEG + SWEEP_DEG));

    const ticks = document.getElementById('tach-ticks')!;
    const ns = 'http://www.w3.org/2000/svg';
    for (let rpm = 0; rpm <= MAX_RPM; rpm += 1000) {
      const angle = START_DEG + (rpm / MAX_RPM) * SWEEP_DEG;
      const [x1, y1] = polarToCartesian(cx, cy, 70, angle);
      const [x2, y2] = polarToCartesian(cx, cy, 62, angle);
      const line = document.createElementNS(ns, 'line');
      line.setAttribute('x1', x1.toFixed(1));
      line.setAttribute('y1', y1.toFixed(1));
      line.setAttribute('x2', x2.toFixed(1));
      line.setAttribute('y2', y2.toFixed(1));
      line.setAttribute('stroke', rpm >= REDLINE_RPM ? '#ef4444' : 'rgba(255,255,255,0.55)');
      line.setAttribute('stroke-width', '2');
      ticks.appendChild(line);

      const [tx, ty] = polarToCartesian(cx, cy, 51, angle);
      const label = document.createElementNS(ns, 'text');
      label.setAttribute('x', tx.toFixed(1));
      label.setAttribute('y', (ty + 4).toFixed(1));
      label.setAttribute('text-anchor', 'middle');
      label.setAttribute('fill', rpm >= REDLINE_RPM ? '#ef4444' : '#cbd5e1');
      label.setAttribute('font-size', '11');
      label.setAttribute('font-weight', '700');
      label.textContent = `${rpm / 1000}`;
      ticks.appendChild(label);
    }
  }

  public wireGamepadPedalModes(onMode: (mode: GamepadPedalMode) => void): void {
    const btns = Array.from(document.querySelectorAll('#pad-pedal-modes .chip-btn')) as HTMLButtonElement[];
    for (const btn of btns) {
      btn.addEventListener('click', () => {
        const mode = (btn.dataset.padmode ?? 'auto') as GamepadPedalMode;
        onMode(mode);
        for (const b of btns) b.classList.remove('active');
        btn.classList.add('active');
      });
    }
  }

  public wireWheelCalibration(callbacks: {
    onAdvance: () => { step: string; status: string };
    onReset: () => void;
    onDeadzone: (dz: number) => void;
    onBrakeCurve: (curve: number) => void;
  }): { setStatus: (text: string) => void; setValues: (dz: number, curve: number) => void } {
    const btnCal = document.getElementById('btn-wheel-cal') as HTMLButtonElement | null;
    const btnRst = document.getElementById('btn-wheel-cal-reset') as HTMLButtonElement | null;
    const elDz = document.getElementById('tune-wheel-dz') as HTMLInputElement | null;
    const vDz = document.getElementById('val-wheel-dz');
    const elBrk = document.getElementById('tune-brake-curve') as HTMLInputElement | null;
    const vBrk = document.getElementById('val-brake-curve');
    const statusEl = document.getElementById('wheel-cal-status');

    const updateBtn = (step: string) => {
      if (!btnCal) return;
      if (step === 'rest' || step === 'throttle') {
        btnCal.textContent = 'Next';
        btnCal.classList.add('active');
      } else if (step === 'brake') {
        btnCal.textContent = 'Finish & Save';
        btnCal.classList.add('active');
      } else {
        btnCal.textContent = 'Calibrate Wheel & Pedals';
        btnCal.classList.remove('active');
      }
    };

    btnCal?.addEventListener('click', () => {
      const res = callbacks.onAdvance();
      updateBtn(res.step);
      if (statusEl) statusEl.textContent = res.status;
    });
    btnRst?.addEventListener('click', () => {
      callbacks.onReset();
      updateBtn('idle');
      if (statusEl) statusEl.textContent = 'Reset to auto-detect (Logitech G29/G920/G923, Thrustmaster, Fanatec)';
    });
    elDz?.addEventListener('input', () => {
      const dz = parseFloat(elDz.value);
      if (vDz) vDz.textContent = `${(dz * 100).toFixed(1)}%`;
      callbacks.onDeadzone(dz);
    });
    elBrk?.addEventListener('input', () => {
      const c = parseFloat(elBrk.value);
      if (vBrk) vBrk.textContent = c.toFixed(2);
      callbacks.onBrakeCurve(c);
    });

    return {
      setStatus: (text: string) => {
        if (statusEl) statusEl.textContent = text;
      },
      setValues: (dz: number, curve: number) => {
        if (elDz) elDz.value = dz.toFixed(3);
        if (vDz) vDz.textContent = `${(dz * 100).toFixed(1)}%`;
        if (elBrk) elBrk.value = curve.toFixed(2);
        if (vBrk) vBrk.textContent = curve.toFixed(2);
      },
    };
  }

  public wireForceFeedback(callbacks: {
    onToggle: () => void;
    onSpring: (val01: number) => void;
    onStrength: (val01: number) => void;
    onInvert: (invert: boolean) => void;
  }): {
    setStatus: (text: string, connected: boolean) => void;
    setValues: (spring01: number, strength01: number, invert: boolean) => void;
  } {
    const btn = document.getElementById('btn-ffb-toggle') as HTMLButtonElement | null;
    const chkInv = document.getElementById('chk-ffb-invert') as HTMLInputElement | null;
    const elSpr = document.getElementById('tune-ffb-spring') as HTMLInputElement | null;
    const vSpr = document.getElementById('val-ffb-spring');
    const elStr = document.getElementById('tune-ffb-strength') as HTMLInputElement | null;
    const vStr = document.getElementById('val-ffb-strength');
    const statusEl = document.getElementById('ffb-status');

    btn?.addEventListener('click', () => callbacks.onToggle());
    chkInv?.addEventListener('change', () => callbacks.onInvert(chkInv.checked));
    elSpr?.addEventListener('input', () => {
      const pct = parseFloat(elSpr.value);
      if (vSpr) vSpr.textContent = `${Math.round(pct)}%`;
      callbacks.onSpring(pct / 100);
    });
    elStr?.addEventListener('input', () => {
      const pct = parseFloat(elStr.value);
      if (vStr) vStr.textContent = `${Math.round(pct)}%`;
      callbacks.onStrength(pct / 100);
    });

    return {
      setStatus: (text: string, connected: boolean) => {
        if (statusEl) statusEl.textContent = text;
        if (btn) {
          btn.textContent = connected ? 'Disable FFB' : 'Enable FFB (G29)';
          btn.classList.toggle('active', connected);
        }
      },
      setValues: (spring01: number, strength01: number, invert: boolean) => {
        const spPct = Math.round(spring01 * 100);
        const stPct = Math.round(strength01 * 100);
        if (elSpr) elSpr.value = String(spPct);
        if (vSpr) vSpr.textContent = `${spPct}%`;
        if (elStr) elStr.value = String(stPct);
        if (vStr) vStr.textContent = `${stPct}%`;
        if (chkInv) chkInv.checked = invert;
      },
    };
  }

  public updateGamepadDebug(dbg: GamepadAnalogDebug): void {
    if (!dbg.connected) {
      this.padLiveReadoutEl.textContent = 'No gamepad connected';
      return;
    }
    const strPct = Math.round(dbg.steer * 100);
    const gasPct = Math.round(dbg.throttle * 100);
    const brkPct = Math.round(dbg.brake * 100);
    const axesStr =
      dbg.rawAxes.length > 0 ? ` · A[${dbg.rawAxes.map((v, i) => `${i}:${v.toFixed(2)}`).join(' ')}]` : '';
    const kind = dbg.isWheel ? 'WHEEL 1:1' : dbg.mapping;
    this.padLiveReadoutEl.textContent =
      `[${kind} · ${dbg.axesCount} axes] STR ${strPct >= 0 ? '+' : ''}${strPct}% · GAS ${gasPct}% · BRK ${brkPct}%${axesStr}`;
  }

  public setGraphicsPresetUi(preset: GraphicsPreset, layers: RenderLayerVisibility, shadows: boolean): void {
    this.syncGraphicsUiFn?.(preset, layers, shadows);
  }

  public setTouchControlsChecked(enabled: boolean): void {
    this.chkTouchControls.checked = enabled;
  }

  public wireMobileAndTouchControls(callbacks: {
    onTouchAxis: (control: 'throttle' | 'brake' | 'left' | 'right' | 'handbrake', value: number) => void;
    onTouchWheelSteer: (value: number, active: boolean) => void;
    onTouchSteerModeChange?: (mode: 'wheel' | 'buttons') => void;
    onAction: (
      action:
        | 'shiftUp'
        | 'shiftDown'
        | 'toggleAuto'
        | 'cycleCamera'
        | 'toggleHood'
        | 'cycleTrack'
        | 'resetCar'
        | 'toggleLights'
        | 'toggleMute',
    ) => void;
    onToggleMenu: () => void;
    onFullscreen: () => void;
    onDismissRotate: () => void;
    onToggleTouchControls: (enabled: boolean) => void;
  }): { setSteerMode: (mode: 'wheel' | 'buttons') => void } {
    const touchRoot = document.getElementById('touch-controls');
    const wheelEl = document.getElementById('touch-wheel');
    const wheelRotor = document.getElementById('touch-wheel-rotor');
    const wheelDegEl = document.getElementById('touch-wheel-deg');
    const steerBtnsEl = document.getElementById('touch-steer-btns');
    const steerModeBtns = Array.from(document.querySelectorAll('#touch-steer-mode .chip-btn')) as HTMLButtonElement[];

    let steerMode: 'wheel' | 'buttons' = 'wheel';
    const applySteerMode = (mode: 'wheel' | 'buttons') => {
      steerMode = mode;
      for (const b of steerModeBtns) b.classList.toggle('active', b.dataset.tsteer === mode);
      wheelEl?.classList.toggle('hidden', mode !== 'wheel');
      steerBtnsEl?.classList.toggle('hidden', mode !== 'buttons');
      if (mode !== 'wheel') {
        callbacks.onTouchWheelSteer(0, false);
        resetWheelVisual();
      }
    };
    for (const btn of steerModeBtns) {
      btn.addEventListener('click', () => {
        const m = btn.dataset.tsteer === 'buttons' ? 'buttons' : 'wheel';
        applySteerMode(m);
        callbacks.onTouchSteerModeChange?.(m);
      });
    }

    // Analog touchscreen steering wheel state (cumulative angle drag around hub, ±135° full lock)
    const FULL_LOCK_DEG = 135;
    let wheelTouchId: number | null = null;
    let wheelMouseId: number | null = null;
    let wheelCenterX = 0;
    let wheelCenterY = 0;
    let wheelLastAngle = 0;
    let wheelStartX = 0;
    let wheelCumDeg = 0;

    const updateWheelVisual = (deg: number, active: boolean) => {
      if (wheelRotor) {
        wheelRotor.classList.toggle('spring-back', !active);
        wheelRotor.style.transform = `rotate(${(-deg).toFixed(1)}deg)`;
      }
      if (wheelEl) {
        wheelEl.classList.toggle('active', active);
        wheelEl.setAttribute('aria-valuenow', String(Math.round((deg / FULL_LOCK_DEG) * 100)));
      }
      if (wheelDegEl) {
        wheelDegEl.textContent = `${Math.round(Math.abs(deg))}°`;
      }
    };

    const resetWheelVisual = () => {
      wheelCumDeg = 0;
      wheelTouchId = null;
      wheelMouseId = null;
      updateWheelVisual(0, false);
      callbacks.onTouchWheelSteer(0, false);
    };

    const beginWheelDrag = (clientX: number, clientY: number) => {
      if (!wheelEl) return;
      const rect = wheelEl.getBoundingClientRect();
      wheelCenterX = rect.left + rect.width * 0.5;
      wheelCenterY = rect.top + rect.height * 0.5;
      wheelLastAngle = Math.atan2(clientY - wheelCenterY, clientX - wheelCenterX);
      wheelStartX = clientX;
      wheelCumDeg = 0;
      updateWheelVisual(0, true);
      callbacks.onTouchWheelSteer(0, true);
    };

    const moveWheelDrag = (clientX: number, clientY: number) => {
      if (!wheelEl) return;
      const dx = clientX - wheelCenterX;
      const dy = clientY - wheelCenterY;
      const dist = Math.hypot(dx, dy);
      if (dist > 14) {
        const ang = Math.atan2(dy, dx);
        let dAng = ang - wheelLastAngle;
        while (dAng > Math.PI) dAng -= Math.PI * 2;
        while (dAng < -Math.PI) dAng += Math.PI * 2;
        wheelLastAngle = ang;
        // Negate screen clockwise delta so CCW (turning wheel left) => +steer left
        wheelCumDeg = Math.max(-FULL_LOCK_DEG, Math.min(FULL_LOCK_DEG, wheelCumDeg - (dAng * 180) / Math.PI));
      } else {
        // Gentle horizontal fallback when dragging straight through the center hub
        const horizDeg = -((clientX - wheelStartX) / 72) * FULL_LOCK_DEG;
        wheelCumDeg = Math.max(-FULL_LOCK_DEG, Math.min(FULL_LOCK_DEG, horizDeg));
      }
      const norm = wheelCumDeg / FULL_LOCK_DEG; // +1 left, -1 right
      updateWheelVisual(wheelCumDeg, true);
      callbacks.onTouchWheelSteer(norm, true);
    };

    const holdControls: Record<string, 'throttle' | 'brake' | 'left' | 'right' | 'handbrake'> = {
      'touch-btn-left': 'left',
      'touch-btn-right': 'right',
      'touch-btn-gas': 'throttle',
      'touch-btn-brake': 'brake',
      'touch-btn-hb': 'handbrake',
    };
    const tapActions: Record<string, () => void> = {
      'touch-btn-sdown': () => callbacks.onAction('shiftDown'),
      'touch-btn-sup': () => callbacks.onAction('shiftUp'),
      'touch-btn-auto': () => callbacks.onAction('toggleAuto'),
      'touch-btn-reset': () => callbacks.onAction('resetCar'),
      'touch-btn-lights': () => callbacks.onAction('toggleLights'),
    };

    const activeTouchMap = new Map<number, string>(); // touch.identifier -> btn id
    const activeMouseMap = new Map<number, string>(); // pointerId -> btn id
    const holdState: Record<'throttle' | 'brake' | 'left' | 'right' | 'handbrake', boolean> = {
      throttle: false,
      brake: false,
      left: false,
      right: false,
      handbrake: false,
    };

    const syncHoldState = () => {
      const pressedIds = new Set<string>();
      for (const id of activeTouchMap.values()) pressedIds.add(id);
      for (const id of activeMouseMap.values()) pressedIds.add(id);

      const next: Record<'throttle' | 'brake' | 'left' | 'right' | 'handbrake', boolean> = {
        throttle: false,
        brake: false,
        left: false,
        right: false,
        handbrake: false,
      };
      for (const [id, control] of Object.entries(holdControls)) {
        const isOn = pressedIds.has(id);
        if (isOn) next[control] = true;
        document.getElementById(id)?.classList.toggle('pressed', isOn);
      }
      for (const control of ['throttle', 'brake', 'left', 'right', 'handbrake'] as const) {
        if (next[control] !== holdState[control]) {
          holdState[control] = next[control];
          callbacks.onTouchAxis(control, next[control] ? 1 : 0);
        }
      }
    };

    const resolveTouchBtnId = (x: number, y: number): string | null => {
      const hit = document.elementFromPoint(x, y)?.closest?.('.touch-btn') as HTMLElement | null;
      return hit?.id ?? null;
    };

    // Suppress Chrome/Safari long-press context menu and text selection on all touch buttons
    const preventContext = (e: Event) => {
      e.preventDefault();
      e.stopPropagation();
    };
    if (touchRoot) {
      touchRoot.addEventListener('contextmenu', preventContext);
      touchRoot.addEventListener('selectstart', preventContext);

      // True multi-touch handler using Touch.identifier (supports simultaneous wheel + pedals!)
      touchRoot.addEventListener(
        'touchstart',
        (e: TouchEvent) => {
          let handled = false;
          for (let i = 0; i < e.changedTouches.length; i++) {
            const t = e.changedTouches[i];
            if (steerMode === 'wheel' && wheelEl && wheelTouchId === null) {
              const hitWheel = document.elementFromPoint(t.clientX, t.clientY)?.closest?.('#touch-wheel');
              if (hitWheel) {
                wheelTouchId = t.identifier;
                beginWheelDrag(t.clientX, t.clientY);
                handled = true;
                continue;
              }
            }
            const btnId = resolveTouchBtnId(t.clientX, t.clientY);
            if (!btnId) continue;
            handled = true;
            if (btnId in holdControls) {
              activeTouchMap.set(t.identifier, btnId);
            } else if (btnId in tapActions) {
              document.getElementById(btnId)?.classList.add('pressed');
              tapActions[btnId]();
            }
          }
          if (handled) {
            e.preventDefault();
            e.stopPropagation();
            syncHoldState();
          }
        },
        { passive: false },
      );

      touchRoot.addEventListener(
        'touchmove',
        (e: TouchEvent) => {
          let touchedAny = false;
          for (let i = 0; i < e.changedTouches.length; i++) {
            const t = e.changedTouches[i];
            if (wheelTouchId !== null && t.identifier === wheelTouchId) {
              moveWheelDrag(t.clientX, t.clientY);
              touchedAny = true;
              continue;
            }
            if (!activeTouchMap.has(t.identifier)) continue;
            touchedAny = true;
            const btnId = resolveTouchBtnId(t.clientX, t.clientY);
            if (btnId && btnId in holdControls) {
              activeTouchMap.set(t.identifier, btnId);
            } else {
              activeTouchMap.delete(t.identifier);
            }
          }
          if (touchedAny) {
            e.preventDefault();
            e.stopPropagation();
            syncHoldState();
          }
        },
        { passive: false },
      );

      const onTouchEnd = (e: TouchEvent) => {
        let changed = false;
        for (let i = 0; i < e.changedTouches.length; i++) {
          const t = e.changedTouches[i];
          if (wheelTouchId !== null && t.identifier === wheelTouchId) {
            resetWheelVisual();
            changed = true;
            continue;
          }
          if (activeTouchMap.delete(t.identifier)) {
            changed = true;
          }
          const btnId = resolveTouchBtnId(t.clientX, t.clientY);
          if (btnId && btnId in tapActions) {
            document.getElementById(btnId)?.classList.remove('pressed');
          }
        }
        if (changed) {
          e.preventDefault();
          syncHoldState();
        }
      };
      touchRoot.addEventListener('touchend', onTouchEnd, { passive: false });
      touchRoot.addEventListener('touchcancel', onTouchEnd, { passive: false });
    }

    // Desktop mouse fallback for testing the analog steering wheel
    if (wheelEl) {
      wheelEl.addEventListener('contextmenu', preventContext);
      wheelEl.addEventListener('selectstart', preventContext);
      wheelEl.addEventListener('pointerdown', (e) => {
        if (e.pointerType === 'touch' || steerMode !== 'wheel') return;
        e.preventDefault();
        e.stopPropagation();
        wheelEl.setPointerCapture?.(e.pointerId);
        wheelMouseId = e.pointerId;
        beginWheelDrag(e.clientX, e.clientY);
      });
      wheelEl.addEventListener('pointermove', (e) => {
        if (e.pointerType === 'touch' || wheelMouseId !== e.pointerId) return;
        moveWheelDrag(e.clientX, e.clientY);
      });
      const releaseWheel = (e: PointerEvent) => {
        if (e.pointerType === 'touch' || wheelMouseId !== e.pointerId) return;
        resetWheelVisual();
      };
      wheelEl.addEventListener('pointerup', releaseWheel);
      wheelEl.addEventListener('pointercancel', releaseWheel);
      wheelEl.addEventListener('lostpointercapture', releaseWheel);
    }

    // Mouse / stylus fallback for desktop testing (touch events handled exclusively above)
    for (const id of Object.keys(holdControls)) {
      const el = document.getElementById(id);
      if (!el) continue;
      el.addEventListener('contextmenu', preventContext);
      el.addEventListener('selectstart', preventContext);
      el.addEventListener('pointerdown', (e) => {
        if (e.pointerType === 'touch') return;
        e.preventDefault();
        e.stopPropagation();
        el.setPointerCapture?.(e.pointerId);
        activeMouseMap.set(e.pointerId, id);
        syncHoldState();
      });
      const release = (e: PointerEvent) => {
        if (e.pointerType === 'touch') return;
        if (activeMouseMap.delete(e.pointerId)) {
          syncHoldState();
        }
      };
      el.addEventListener('pointerup', release);
      el.addEventListener('pointercancel', release);
      el.addEventListener('lostpointercapture', release);
    }

    const bindTap = (id: string, fn: () => void) => {
      const el = document.getElementById(id);
      if (!el) return;
      el.addEventListener('contextmenu', preventContext);
      el.addEventListener('click', (e) => {
        e.preventDefault();
        fn();
      });
    };

    bindTap('mob-btn-cam', () => callbacks.onAction('cycleCamera'));
    bindTap('mob-btn-hood', () => callbacks.onAction('toggleHood'));
    bindTap('mob-btn-track', () => callbacks.onAction('cycleTrack'));
    bindTap('mob-btn-audio', () => callbacks.onAction('toggleMute'));
    bindTap('mob-btn-menu', () => callbacks.onToggleMenu());
    bindTap('mob-btn-fullscreen', () => callbacks.onFullscreen());
    bindTap('btn-dismiss-rotate', () => callbacks.onDismissRotate());

    // Tap handlers on touch aux buttons for non-touch mouse clicks only
    for (const [id, fn] of Object.entries(tapActions)) {
      const el = document.getElementById(id);
      if (!el) continue;
      el.addEventListener('contextmenu', preventContext);
      el.addEventListener('pointerdown', (e) => {
        if (e.pointerType === 'touch') return;
        e.preventDefault();
        e.stopPropagation();
        fn();
      });
    }

    this.chkTouchControls.addEventListener('change', () => {
      callbacks.onToggleTouchControls(this.chkTouchControls.checked);
    });

    this.mobBtnMenu.addEventListener('pointerdown', (e) => e.stopPropagation());
    this.mobBtnFs.addEventListener('pointerdown', (e) => e.stopPropagation());
    return { setSteerMode: applySteerMode };
  }

  public setCameraLabel(label: string): void {
    const up = label.toUpperCase();
    this.camModeEl.textContent = up;
    this.mobBtnCam.textContent = up === 'COCKPIT' ? 'CAB' : up === 'PROVING' ? 'CAM' : up.slice(0, 5);
  }

  public setLightsOn(on: boolean): void {
    this.lightsEl.textContent = on ? 'LIGHTS ON' : 'LIGHTS OFF';
    this.touchBtnLights.classList.toggle('active', on);
  }

  public update(t: VehicleTelemetry): void {
    const mphStr = `${Math.round(t.mph)}`;
    const rpmStr = `${Math.round(t.rpm)}`;
    const gearStr = t.gear === -1 ? 'R' : t.gear === 0 ? 'N' : `${t.gear}`;
    const boostStr = `${t.boostPsi >= 0 ? '+' : ''}${t.boostPsi.toFixed(1)} PSI`;

    this.mphEl.textContent = mphStr;
    this.kmhEl.textContent = `${Math.round(t.kmh)}`;
    this.rpmEl.textContent = rpmStr;
    this.gearEl.textContent = gearStr;
    this.mobMphEl.textContent = mphStr;
    this.mobRpmEl.textContent = rpmStr;
    this.mobGearEl.textContent = gearStr;
    this.mobBoostEl.textContent = boostStr;

    if (t.transmissionType === 'dsg') {
      const modeLbl = `DSG-${t.dsgMode ?? 'S'}`;
      this.transModeEl.textContent = t.launchControlActive ? `${modeLbl} · LAUNCH` : modeLbl;
      this.touchBtnAuto.textContent = modeLbl;
      this.touchBtnAuto.classList.toggle('active', t.dsgMode !== 'M');
    } else {
      this.transModeEl.textContent = t.autoMode ? 'AUTO' : 'MANUAL';
      this.touchBtnAuto.textContent = t.autoMode ? 'AUTO' : 'MAN';
      this.touchBtnAuto.classList.toggle('active', t.autoMode);
    }

    this.boostEl.textContent = boostStr;
    this.boostBarValEl.textContent = boostStr;
    // Dynamic boost scale (-10 .. +22 PSI default, expands automatically for K04 / Stage 3+)
    const span = this.boostScaleMaxPsi + 10;
    const boostPct = Math.max(0, Math.min(100, ((t.boostPsi + 10) / span) * 100));
    this.boostBarEl.style.width = `${boostPct.toFixed(1)}%`;

    this.mafEl.textContent = `${t.mafGs.toFixed(1)} g/s`;

    this.thrBarEl.style.width = `${(t.throttle * 100).toFixed(0)}%`;
    this.brkBarEl.style.width = `${(t.brake * 100).toFixed(0)}%`;

    this.gforceEl.textContent = `${t.latG.toFixed(2)} / ${t.longG.toFixed(2)}`;

    const flags: string[] = [];
    if (t.absActive) flags.push('ABS');
    if (t.limiterActive) flags.push('CUT');
    if (t.shifting) flags.push('SHIFT');
    this.steerEl.textContent = flags.length
      ? `${t.steerAngleDeg.toFixed(1)}° · ${flags.join(' ')}`
      : `${t.steerAngleDeg.toFixed(1)}°`;

    const rpmFrac = Math.max(0, Math.min(1, t.rpm / MAX_RPM));
    const endDeg = START_DEG + rpmFrac * SWEEP_DEG;
    const [nx, ny] = polarToCartesian(110, 110, 74, endDeg);
    this.needleEl.setAttribute('x2', nx.toFixed(1));
    this.needleEl.setAttribute('y2', ny.toFixed(1));
    this.activeArcEl.setAttribute(
      'd',
      rpmFrac > 0.01 ? describeArc(110, 110, 82, START_DEG, endDeg) : '',
    );

    for (const id of WHEEL_IDS) {
      const w = t.wheels[id];
      this.wheelSuspEls[id].style.width = `${(w.compressionRatio * 100).toFixed(0)}%`;
      this.wheelSlipEls[id].style.width = `${(Math.min(1, w.slipRatio) * 100).toFixed(0)}%`;
    }
  }
}
