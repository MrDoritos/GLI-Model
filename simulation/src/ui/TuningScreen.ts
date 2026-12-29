import {
  computeAllTuningMetrics,
  type TuningMetrics,
} from '../vehicle/PerformanceCalc.ts';
import {
  getTruthParamMap,
  summarizeVehicleTruth,
  type DsgMode,
  type TransmissionType,
  type TruthParamNode,
  type VehicleConfig,
  type VehicleTruth,
} from '../vehicle/VehicleConfig.ts';

type TierLabel = 'Frozen' | 'Calibrated' | 'Prior est.' | 'DSG Sim' | 'Surface';

interface ParamSliderSpec {
  id: string;
  label: string;
  min: number;
  max: number;
  step: number;
  unit: string;
  tier: TierLabel;
  truthKey?: string;
  tooltip: string;
  effect: string;
  read: (cfg: VehicleConfig) => number;
  write: (cfg: VehicleConfig, v: number) => void;
  format: (v: number, cfg: VehicleConfig, baseCfg: VehicleConfig) => string;
  onWriteHook?: 'transmission' | 'steering' | 'clearStage' | 'clearGrip' | 'clearSusp';
}

interface ParamSectionSpec {
  title: string;
  subtitle?: string;
  params: ParamSliderSpec[];
  extraTop?: 'transmission' | 'grip' | 'susp' | 'engine';
}

const GEAR_COLORS = ['#38bdf8', '#22d3ee', '#34d399', '#a3e635', '#facc15', '#fb923c'];

const SECTIONS: ParamSectionSpec[] = [
  {
    title: 'Transmission & Dual-Clutch DSG',
    extraTop: 'transmission',
    params: [
      {
        id: 'ts-final-drive',
        label: 'Final Drive Ratio Multiplier',
        min: 0.80, max: 1.25, step: 0.01, unit: '×',
        tier: 'Calibrated',
        tooltip: 'Scales all 6 forward and reverse total gear ratios together, simulating a shorter or taller ring-and-pinion final drive.',
        effect: 'Higher (>1.00×) multiplies wheel torque for quicker acceleration at the cost of higher highway RPM and lower gear-limited top speed.',
        read: (c) => c.finalDriveScale,
        write: (c, v) => { c.finalDriveScale = v; },
        format: (v) => `${v.toFixed(2)}×`,
      },
      {
        id: 'ts-02q-shift',
        label: '02Q Manual Shift Duration',
        min: 0.08, max: 0.60, step: 0.02, unit: 's',
        tier: 'Calibrated', truthKey: 'shiftDurationS',
        tooltip: 'Clutch-in to clutch-out interruption during a VW 02Q 6-speed manual gear change (calibrated from VCDS WOT shift gaps).',
        effect: 'Shorter durations reduce speed loss and diverter-valve boost drop between gears, cutting 0–60 and 1/4 mile times.',
        read: (c) => c.shiftDurationS,
        write: (c, v) => { c.shiftDurationS = v; },
        format: (v) => `${v.toFixed(2)} s`,
        onWriteHook: 'clearStage',
      },
      {
        id: 'ts-dsg-shift',
        label: 'DQ250 Dual-Clutch Shift Duration',
        min: 0.04, max: 0.25, step: 0.01, unit: 's',
        tier: 'DSG Sim',
        tooltip: 'Wet dual-clutch handoff duration when in simulated DQ250 DSG mode.',
        effect: 'Lower delivers faster pre-selected upshifts with minimal boost bleed between gears.',
        read: (c) => c.dsgShiftDurationS,
        write: (c, v) => { c.dsgShiftDurationS = v; },
        format: (v) => `${v.toFixed(2)} s`,
      },
      {
        id: 'ts-dsg-cut',
        label: 'DQ250 Upshift Torque Cut',
        min: 15, max: 95, step: 5, unit: '%',
        tier: 'DSG Sim',
        tooltip: 'Percentage of engine torque briefly pulled by the ECU/TCU during a DSG upshift clutch overlap.',
        effect: 'Lower keeps more continuous thrust during shifts (more aggressive kick); higher softens the shift feel.',
        read: (c) => Math.round(c.dsgTorqueCutFrac * 100),
        write: (c, v) => { c.dsgTorqueCutFrac = v / 100; },
        format: (v) => `${Math.round(v)}%`,
      },
      {
        id: 'ts-dsg-launch',
        label: 'DQ250 Launch Control Hold RPM',
        min: 2200, max: 4500, step: 100, unit: 'RPM',
        tier: 'DSG Sim',
        tooltip: 'Target engine speed held while stopped in S or M mode with both Brake and Gas pressed.',
        effect: 'Higher builds more pre-launch turbo boost, improving launch response up to the front-wheel traction limit.',
        read: (c) => c.dsgLaunchRpm,
        write: (c, v) => { c.dsgLaunchRpm = v; },
        format: (v) => `${Math.round(v)} RPM`,
      },
    ],
  },
  {
    title: 'Engine · 2.0T FSI (BPY)',
    extraTop: 'engine',
    params: [
      {
        id: 'ts-boost',
        label: 'Turbocharger Peak Boost Scale',
        min: 0.45, max: 1.75, step: 0.02, unit: 'PSI',
        tier: 'Calibrated', truthKey: 'peakBoostPsi',
        tooltip: 'Multiplies the VCDS-logged K03 wide-open-throttle boost curve (18.01 PSI logged baseline peak).',
        effect: 'Raises manifold pressure ratio across the RPM band, boosting midrange torque and top-end power.',
        read: (c) => c.boostScale,
        write: (c, v) => { c.boostScale = v; },
        format: (v, _c, b) => `${(b.maxBoostPsi * v).toFixed(1)} PSI (${v.toFixed(2)}×)`,
        onWriteHook: 'clearStage',
      },
      {
        id: 'ts-power',
        label: 'Engine Torque & MAF Output Scale',
        min: 0.60, max: 1.80, step: 0.02, unit: '×',
        tier: 'Calibrated', truthKey: 'peakTorqueNm',
        tooltip: 'Global multiplier on combustion torque and mass airflow (MAF), anchored to the logged BPY tune (~254 hp / 358 Nm).',
        effect: 'Simulates fueling/timing changes or larger turbo hardware without changing boost spool shape.',
        read: (c) => c.powerScale,
        write: (c, v) => { c.powerScale = v; },
        format: (v) => `${v.toFixed(2)}×`,
        onWriteHook: 'clearStage',
      },
      {
        id: 'ts-spool',
        label: 'Turbocharger Spool-Up Rate',
        min: 1.0, max: 8.0, step: 0.1, unit: '1/s',
        tier: 'Calibrated', truthKey: 'boostSpoolRate',
        tooltip: 'First-order rate at which manifold boost climbs toward the target curve when throttle is applied.',
        effect: 'Higher = snappier response (small turbo like K03); lower = more turbo lag (larger turbo).',
        read: (c) => c.boostSpoolRate,
        write: (c, v) => { c.boostSpoolRate = v; },
        format: (v) => `${v.toFixed(1)} /s`,
      },
      {
        id: 'ts-bleed',
        label: 'Diverter Valve Boost Bleed Rate',
        min: 1.5, max: 12.0, step: 0.1, unit: '1/s',
        tier: 'Prior est.', truthKey: 'boostBleedRate',
        tooltip: 'Rate at which manifold boost dumps back to vacuum on throttle lift or clutch-in manual shifts.',
        effect: 'Higher loses more boost between manual shifts; lower holds pressure longer on quick transitions.',
        read: (c) => c.boostBleedRate,
        write: (c, v) => { c.boostBleedRate = v; },
        format: (v) => `${v.toFixed(1)} /s`,
      },
      {
        id: 'ts-redline',
        label: 'Engine Fuel-Cut Redline RPM',
        min: 6000, max: 8000, step: 100, unit: 'RPM',
        tier: 'Calibrated',
        tooltip: 'Engine speed where fuel cut triggers; also adjusts auto/DSG upshift points and gearing top speeds.',
        effect: 'Higher extends each gear speed range and reduces shift drop into the next gear (helps stay in peak power).',
        read: (c) => c.redlineRpm,
        write: (c, v) => { c.redlineRpm = v; },
        format: (v) => `${Math.round(v)} RPM`,
      },
      {
        id: 'ts-engbrk',
        label: 'Engine Compression Braking Coefficient',
        min: 0.005, max: 0.045, step: 0.001, unit: 'coeff',
        tier: 'Prior est.',
        tooltip: 'Proportional negative torque generated by engine pumping/friction drag when coasting off-throttle.',
        effect: 'Higher slows the car more aggressively in lower gears when lifting off the throttle.',
        read: (c) => c.engineBrakeCoeff,
        write: (c, v) => { c.engineBrakeCoeff = v; },
        format: (v) => v.toFixed(3),
      },
    ],
  },
  {
    title: 'Tires, Track Surface & Steering',
    extraTop: 'grip',
    params: [
      {
        id: 'ts-track-grip',
        label: 'Track Surface Grip Multiplier',
        min: 0.20, max: 1.40, step: 0.02, unit: '×',
        tier: 'Surface',
        tooltip: 'Global friction multiplier for the road surface (Dry 1.00, Sticky 1.28, Damp 0.82, Wet 0.60, Ice 0.28).',
        effect: 'Scales launch traction, braking deceleration, and cornering grip together.',
        read: (c) => c.trackGripMultiplier,
        write: (c, v) => { c.trackGripMultiplier = v; },
        format: (v) => `${v.toFixed(2)}×`,
        onWriteHook: 'clearGrip',
      },
      {
        id: 'ts-tire-mu',
        label: 'Tire Peak Friction Coefficient (μ)',
        min: 0.40, max: 1.60, step: 0.02, unit: 'μ',
        tier: 'Prior est.', truthKey: 'tireMuPeak',
        tooltip: 'Peak dry longitudinal and lateral grip of the 225/45R17 Continental SportContact tire profile.',
        effect: 'Primary driver of 60–0 stopping distance, FWD launch traction, and maximum cornering G.',
        read: (c) => c.tireMuPeak,
        write: (c, v) => { c.tireMuPeak = v; },
        format: (v) => `${v.toFixed(2)} μ`,
      },
      {
        id: 'ts-rear-bal',
        label: 'Rear Axle Grip Balance',
        min: 0.60, max: 1.30, step: 0.02, unit: '×',
        tier: 'Prior est.',
        tooltip: 'Scales rear lateral grip relative to the front axle (1.00× = neutral matched compound).',
        effect: 'Lower encourages tail rotation/oversteer; higher stabilizes the rear toward safe understeer.',
        read: (c) => c.rearGripBalance,
        write: (c, v) => { c.rearGripBalance = v; },
        format: (v) => `${v.toFixed(2)}×`,
      },
      {
        id: 'ts-cf',
        label: 'Front Tire Cornering Stiffness Index',
        min: 8.0, max: 26.0, step: 0.5, unit: 'index',
        tier: 'Prior est.',
        tooltip: 'Controls how quickly front lateral tire force builds with slip angle prior to peak grip.',
        effect: 'Higher sharpens initial turn-in response; lower feels softer and more progressive.',
        read: (c) => c.tireCorneringStiffnessFront,
        write: (c, v) => { c.tireCorneringStiffnessFront = v; },
        format: (v) => v.toFixed(1),
      },
      {
        id: 'ts-cr',
        label: 'Rear Tire Cornering Stiffness Index',
        min: 8.0, max: 26.0, step: 0.5, unit: 'index',
        tier: 'Prior est.',
        tooltip: 'Controls how quickly rear lateral tire force builds with slip angle prior to peak grip.',
        effect: 'Higher makes the rear feel planted and quick to settle after lane changes.',
        read: (c) => c.tireCorneringStiffnessRear,
        write: (c, v) => { c.tireCorneringStiffnessRear = v; },
        format: (v) => v.toFixed(1),
      },
      {
        id: 'ts-steer-sens',
        label: 'Speed-Sensitive Steering Multiplier',
        min: 0.35, max: 1.80, step: 0.05, unit: '×',
        tier: 'Calibrated',
        tooltip: 'Scales the grip-aware speed-sensitive steering lock envelope across highway and mountain speeds.',
        effect: 'Lower calms switchbacks and prevents plowing past peak front slip; higher quickens turn-in.',
        read: (c) => c.steeringSensitivity,
        write: (c, v) => { c.steeringSensitivity = v; },
        format: (v) => `${v.toFixed(2)}×`,
        onWriteHook: 'steering',
      },
      {
        id: 'ts-steer-expo',
        label: 'Analog Steering Linearity Exponent',
        min: 1.00, max: 2.50, step: 0.05, unit: 'exp',
        tier: 'Calibrated',
        tooltip: 'Response curve exponent for gamepad joysticks and the mobile touchscreen wheel (1.00 = strictly linear).',
        effect: 'Higher widens precision near dead-center while preserving full steering lock at the edges.',
        read: (c) => c.steeringLinearity,
        write: (c, v) => { c.steeringLinearity = v; },
        format: (v) => v.toFixed(2),
        onWriteHook: 'steering',
      },
      {
        id: 'ts-max-steer',
        label: 'Low-Speed Maximum Road-Wheel Angle',
        min: 24, max: 42, step: 1, unit: 'deg',
        tier: 'Prior est.',
        tooltip: 'Maximum front road-wheel angle at parking/hairpin speeds before high-speed reduction kicks in.',
        effect: 'Higher tightens the turning radius for slow hairpins and U-turns.',
        read: (c) => c.maxSteerDegLowSpeed,
        write: (c, v) => { c.maxSteerDegLowSpeed = v; },
        format: (v) => `${Math.round(v)}°`,
      },
    ],
  },
  {
    title: 'Suspension & Chassis',
    extraTop: 'susp',
    params: [
      {
        id: 'ts-ride-height',
        label: 'Chassis Ride Height Offset',
        min: -55, max: 45, step: 1, unit: 'mm',
        tier: 'Prior est.',
        tooltip: 'Vertical stance offset from baseline sport-lowered height (-55 mm slammed to +45 mm raised).',
        effect: 'Lowering reduces center-of-gravity height, cutting body roll and pitch transfer during hard cornering/braking.',
        read: (c) => Math.round(c.rideHeightOffsetM * 1000),
        write: (c, v) => { c.rideHeightOffsetM = v / 1000; },
        format: (v) => `${v > 0 ? '+' : ''}${Math.round(v)} mm`,
        onWriteHook: 'clearSusp',
      },
      {
        id: 'ts-spring-f',
        label: 'Front Suspension Spring Rate',
        min: 18, max: 75, step: 1, unit: 'kN/m',
        tier: 'Prior est.', truthKey: 'frontSpringRate',
        tooltip: 'Effective wheel rate per front corner controlling bounce frequency, dive, and roll stiffness.',
        effect: 'Stiffer reduces nose dive and front roll while sharpening steering response over smooth pavement.',
        read: (c) => Math.round(c.frontSpringRate / 1000),
        write: (c, v) => { c.frontSpringRate = v * 1000; },
        format: (v) => `${Math.round(v)} kN/m`,
        onWriteHook: 'clearSusp',
      },
      {
        id: 'ts-spring-r',
        label: 'Rear Suspension Spring Rate',
        min: 16, max: 68, step: 1, unit: 'kN/m',
        tier: 'Prior est.', truthKey: 'rearSpringRate',
        tooltip: 'Effective wheel rate per rear corner controlling rear bounce frequency, squat, and roll balance.',
        effect: 'Stiffer resists squat under launch and shifts roll resistance rearward for sharper rotation.',
        read: (c) => Math.round(c.rearSpringRate / 1000),
        write: (c, v) => { c.rearSpringRate = v * 1000; },
        format: (v) => `${Math.round(v)} kN/m`,
        onWriteHook: 'clearSusp',
      },
      {
        id: 'ts-damp-bump',
        label: 'Compression (Bump) Damping Multiplier',
        min: 0.35, max: 2.20, step: 0.05, unit: '×',
        tier: 'Prior est.', truthKey: 'bumpDampingScale',
        tooltip: 'Scales shock absorber resistance during suspension compression (hitting bumps or weight transfer into a corner).',
        effect: 'Higher slows initial roll/dive rate and keeps the chassis tight; lower absorbs harsh impacts.',
        read: (c) => c.bumpDampingScale,
        write: (c, v) => { c.bumpDampingScale = v; },
        format: (v) => `${v.toFixed(2)}×`,
        onWriteHook: 'clearSusp',
      },
      {
        id: 'ts-damp-reb',
        label: 'Extension (Rebound) Damping Multiplier',
        min: 0.35, max: 2.20, step: 0.05, unit: '×',
        tier: 'Prior est.', truthKey: 'reboundDampingScale',
        tooltip: 'Scales shock absorber resistance as the suspension extends back after a bump or load transfer.',
        effect: 'Higher eliminates float and oscillation after crests and quick S-transitions.',
        read: (c) => c.reboundDampingScale,
        write: (c, v) => { c.reboundDampingScale = v; },
        format: (v) => `${v.toFixed(2)}×`,
        onWriteHook: 'clearSusp',
      },
      {
        id: 'ts-sway-f',
        label: 'Front Anti-Roll (Sway) Bar Stiffness',
        min: 0, max: 45, step: 1, unit: 'kN/m',
        tier: 'Prior est.', truthKey: 'frontAntiRollStiffness',
        tooltip: 'Torsional spring coupling left and right front wheels during cornering (zero effect on symmetric bumps).',
        effect: 'Stiffer reduces total body roll and shifts roll stiffness forward (tends toward safer understeer).',
        read: (c) => Math.round(c.frontAntiRollStiffness / 1000),
        write: (c, v) => { c.frontAntiRollStiffness = v * 1000; },
        format: (v) => `${Math.round(v)} kN/m`,
        onWriteHook: 'clearSusp',
      },
      {
        id: 'ts-sway-r',
        label: 'Rear Anti-Roll (Sway) Bar Stiffness',
        min: 0, max: 45, step: 1, unit: 'kN/m',
        tier: 'Prior est.', truthKey: 'rearAntiRollStiffness',
        tooltip: 'Torsional spring coupling left and right rear wheels during cornering.',
        effect: 'Stiffer is a classic Mk5 FWD upgrade: reduces roll while rotating the tail eagerly on turn-in.',
        read: (c) => Math.round(c.rearAntiRollStiffness / 1000),
        write: (c, v) => { c.rearAntiRollStiffness = v * 1000; },
        format: (v) => `${Math.round(v)} kN/m`,
        onWriteHook: 'clearSusp',
      },
    ],
  },
  {
    title: 'Mass, Balance, Drivetrain & Aerodynamics',
    params: [
      {
        id: 'ts-mass',
        label: 'Total Vehicle Mass (Curb + Driver + Fuel)',
        min: 1200, max: 2000, step: 10, unit: 'kg',
        tier: 'Prior est.', truthKey: 'massKg',
        tooltip: 'Combined curb mass, driver, and fuel load used across all 6-DOF physics and theoretical acceleration equations.',
        effect: 'Every 50 kg removed noticeably improves acceleration, braking, cornering speed, and hill climbs.',
        read: (c) => c.massKg,
        write: (c, v) => { c.massKg = v; },
        format: (v) => `${Math.round(v)} kg`,
      },
      {
        id: 'ts-wbias',
        label: 'Front Static Weight Distribution',
        min: 0.50, max: 0.68, step: 0.01, unit: '%',
        tier: 'Prior est.', truthKey: 'frontWeightBias',
        tooltip: 'Fraction of static weight carried by the front axle (typical FWD Mk5 GLI is ~60% front / 40% rear).',
        effect: 'Higher helps FWD launch grip slightly; lower improves braking and cornering neutrality.',
        read: (c) => c.frontWeightBias,
        write: (c, v) => { c.frontWeightBias = v; },
        format: (v) => `${Math.round(v * 100)}% / ${Math.round((1 - v) * 100)}%`,
      },
      {
        id: 'ts-cg',
        label: 'Center of Gravity Height',
        min: 0.38, max: 0.65, step: 0.01, unit: 'm',
        tier: 'Prior est.', truthKey: 'cgHeightM',
        tooltip: 'Baseline vertical distance from the road plane to the chassis center of gravity (major driver of body roll).',
        effect: 'Higher amplifies body roll, braking nose dive, and longitudinal weight transfer off the front axle on launch.',
        read: (c) => c.cgHeightM,
        write: (c, v) => { c.cgHeightM = v; },
        format: (v) => `${v.toFixed(2)} m`,
      },
      {
        id: 'ts-cd',
        label: 'Aerodynamic Drag Coefficient (Cd)',
        min: 0.22, max: 0.45, step: 0.01, unit: 'Cd',
        tier: 'Prior est.', truthKey: 'dragCoeff',
        tooltip: 'Dimensionless aerodynamic drag factor combined with 2.22 m² frontal area and local air density.',
        effect: 'Dominates high-speed pull, 1/4 mile trap speed, top speed, and 70 mph cruising power requirement.',
        read: (c) => c.dragCoeff,
        write: (c, v) => { c.dragCoeff = v; },
        format: (v) => `${v.toFixed(2)} Cd`,
      },
      {
        id: 'ts-crr',
        label: 'Tire Rolling Resistance Coefficient (Crr)',
        min: 0.006, max: 0.025, step: 0.001, unit: 'Crr',
        tier: 'Prior est.', truthKey: 'rollingResistanceCoeff',
        tooltip: 'Fraction of vehicle weight lost to tire hysteresis/deformation drag while rolling.',
        effect: 'Lower trims coastdown losses and raises highway efficiency and top speed.',
        read: (c) => c.rollingResistanceCoeff,
        write: (c, v) => { c.rollingResistanceCoeff = v; },
        format: (v) => v.toFixed(3),
      },
      {
        id: 'ts-eff',
        label: 'Drivetrain Mechanical Efficiency',
        min: 0.78, max: 0.95, step: 0.01, unit: '%',
        tier: 'Prior est.', truthKey: 'drivetrainEfficiency',
        tooltip: 'Fraction of flywheel torque transmitted through the transaxle and CV axles to the front tires (FWD typically 0.85–0.91).',
        effect: 'Directly scales wheel horsepower, wheel torque, acceleration, and aero top speed.',
        read: (c) => c.drivetrainEfficiency,
        write: (c, v) => { c.drivetrainEfficiency = v; },
        format: (v) => `${Math.round(v * 100)}%`,
      },
      {
        id: 'ts-xds',
        label: 'Electronic Differential Lock (XDS)',
        min: 0.0, max: 1.0, step: 0.02, unit: '0..1',
        tier: 'Prior est.',
        tooltip: 'Simulated brake-based torque vectoring transferring load across the open FWD front differential.',
        effect: 'Higher curbs inside-wheel spin on corner exit and slightly improves real-world launch traction.',
        read: (c) => c.xdsDiffLock,
        write: (c, v) => { c.xdsDiffLock = v; },
        format: (v) => v.toFixed(2),
      },
    ],
  },
  {
    title: 'Brakes',
    params: [
      {
        id: 'ts-bbias',
        label: 'Front Brake Torque Distribution',
        min: 0.50, max: 0.85, step: 0.01, unit: '%',
        tier: 'Prior est.', truthKey: 'frontBrakeBias',
        tooltip: 'Proportion of mechanical braking torque sent to the front axle before electronic brake-force distribution (EBD).',
        effect: 'Around 68–72% gives shortest balanced 60–0 stopping; too high locks fronts early, too low destabilizes the rear.',
        read: (c) => c.frontBrakeBias,
        write: (c, v) => { c.frontBrakeBias = v; },
        format: (v) => `${Math.round(v * 100)}% Front`,
      },
      {
        id: 'ts-btq',
        label: 'Maximum Brake Torque per Wheel',
        min: 1500, max: 4200, step: 50, unit: 'N·m',
        tier: 'Prior est.', truthKey: 'maxBrakeTorquePerWheel',
        tooltip: 'Peak caliper clamping torque per wheel at 100% brake pedal input.',
        effect: 'Higher reaches tire traction/ABS threshold sooner with firmer initial bite.',
        read: (c) => c.maxBrakeTorquePerWheel,
        write: (c, v) => { c.maxBrakeTorquePerWheel = v; },
        format: (v) => `${Math.round(v)} N·m`,
      },
    ],
  },
];

function fmtTime(v: number | null): string {
  return v !== null && Number.isFinite(v) ? `${v.toFixed(2)} s` : '—';
}

function tierClass(tier: TierLabel): string {
  switch (tier) {
    case 'Frozen': return 'frozen';
    case 'Calibrated': return 'calibrated';
    case 'DSG Sim': return 'dsg';
    case 'Surface': return 'surface';
    default: return 'prior';
  }
}

export class TuningScreen {
  private readonly modalEl: HTMLElement;
  private readonly cfg: VehicleConfig;
  private readonly baseCfg: VehicleConfig;
  private readonly truth: VehicleTruth | null;
  private readonly truthMap: Record<string, TruthParamNode> | null;
  private readonly callbacks: {
    onAnyParamChange: () => void;
    onTransmissionChange: () => void;
    onManualSave: () => boolean;
    onExport: () => void;
    onImportClick: () => void;
    onReset: () => void;
    onSyncHud: () => void;
  };

  private metrics: TuningMetrics;
  private accelChartMode: 'thrust' | 'trace' = 'thrust';
  private dynoHoverRpm: number | null = null;
  private gearHoverMph: number | null = null;
  private accelHoverX: number | null = null;
  private statusEl!: HTMLElement;
  private activeTooltipEl: HTMLElement | null = null;

  private readonly syncFns: Array<() => void> = [];
  private readonly chipGroups: Record<string, HTMLButtonElement[]> = {};
  private dsgControlsEl: HTMLElement | null = null;
  private chkDsgRatiosEl: HTMLInputElement | null = null;

  // KPI elements
  private kpiHp!: HTMLElement;
  private kpiHpSub!: HTMLElement;
  private kpiTq!: HTMLElement;
  private kpiTqSub!: HTMLElement;
  private kpi060!: HTMLElement;
  private kpi060Sub!: HTMLElement;
  private kpi14!: HTMLElement;
  private kpi14Sub!: HTMLElement;
  private kpiTop!: HTMLElement;
  private kpiTopSub!: HTMLElement;
  private kpiBrk!: HTMLElement;
  private kpiBrkSub!: HTMLElement;
  private kpiG!: HTMLElement;
  private kpiGSub!: HTMLElement;

  // Chart canvases
  private dynoCanvas!: HTMLCanvasElement;
  private gearCanvas!: HTMLCanvasElement;
  private accelCanvas!: HTMLCanvasElement;
  private gearTableBody!: HTMLElement;
  private gearSubtitleEl!: HTMLElement;

  constructor(
    modalEl: HTMLElement,
    cfg: VehicleConfig,
    baseCfg: VehicleConfig,
    truth: VehicleTruth | null,
    callbacks: TuningScreen['callbacks'],
  ) {
    this.modalEl = modalEl;
    this.cfg = cfg;
    this.baseCfg = baseCfg;
    this.truth = truth;
    this.truthMap = truth ? getTruthParamMap(truth) : null;
    this.callbacks = callbacks;
    this.metrics = computeAllTuningMetrics(cfg);

    this.buildDom();
    this.refreshAll();
    window.addEventListener('resize', this.onResize);
    window.addEventListener('keydown', this.onKeyDown);
  }

  public isOpen(): boolean {
    return !this.modalEl.classList.contains('hidden');
  }

  public open(): void {
    this.modalEl.classList.remove('hidden');
    this.refreshAll();
    // Re-draw after layout settles so DPR canvas sizing is exact
    requestAnimationFrame(() => this.drawAllCharts());
  }

  public close(): void {
    this.modalEl.classList.add('hidden');
    this.hideTooltip();
  }

  public toggle(): void {
    if (this.isOpen()) this.close();
    else this.open();
  }

  public setStatus(msg: string): void {
    if (this.statusEl) this.statusEl.textContent = msg;
  }

  public syncFromConfig(): void {
    this.refreshAll();
  }

  private readonly onResize = (): void => {
    if (this.isOpen()) this.drawAllCharts();
  };

  private readonly onKeyDown = (e: KeyboardEvent): void => {
    const tag = (e.target as HTMLElement | null)?.tagName;
    if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return;
    if (e.code === 'KeyU' && !e.ctrlKey && !e.metaKey && !e.altKey) {
      e.preventDefault();
      this.toggle();
    } else if (e.key === 'Escape' && this.isOpen()) {
      this.close();
    }
  };

  private buildDom(): void {
    this.modalEl.innerHTML = '';
    this.modalEl.addEventListener('click', (e) => {
      if (e.target === this.modalEl) this.close();
      else if (!(e.target as HTMLElement).closest('.ts-info-btn')) this.hideTooltip();
    });

    const shell = document.createElement('div');
    shell.className = 'ts-shell';

    // Header
    const header = document.createElement('div');
    header.className = 'ts-header';
    const titleWrap = document.createElement('div');
    const title = document.createElement('div');
    title.className = 'ts-title';
    title.textContent = 'Mk5 GLI Tuning Studio · 2.0T FSI BPY';
    const sub = document.createElement('div');
    sub.className = 'ts-subtitle';
    if (this.truth) {
      const s = summarizeVehicleTruth(this.truth);
      sub.textContent = `Baseline: ${s.tireProfile} · ${s.frozen} frozen / ${s.calibrated} calibrated / ${s.prior} prior est. · Shortcut: U`;
    } else {
      sub.textContent = 'Baseline: fallback physics defaults · Live-synced with HUD & 6-DOF solver · Shortcut: U';
    }
    titleWrap.append(title, sub);

    const actions = document.createElement('div');
    actions.className = 'ts-header-actions';
    this.statusEl = document.createElement('span');
    this.statusEl.className = 'ts-status';
    this.statusEl.textContent = 'Auto-save on';
    const mkAction = (label: string, cls: string, onClick: () => void) => {
      const b = document.createElement('button');
      b.type = 'button';
      b.className = `chip-btn ${cls}`;
      b.textContent = label;
      b.addEventListener('click', onClick);
      return b;
    };
    const btnSave = mkAction('Save', '', () => {
      const ok = this.callbacks.onManualSave();
      this.setStatus(ok ? `Saved ${new Date().toLocaleTimeString()}` : 'Save unavailable');
    });
    const btnExport = mkAction('Export', '', () => {
      this.callbacks.onExport();
      this.setStatus('Exported JSON setup');
    });
    const btnImport = mkAction('Import', '', () => this.callbacks.onImportClick());
    const btnReset = mkAction('Reset to Truth', 'ts-reset-btn', () => {
      this.callbacks.onReset();
      this.refreshAll();
      this.setStatus('Reset to Truth baseline');
    });
    const btnClose = document.createElement('button');
    btnClose.type = 'button';
    btnClose.className = 'help-close-btn';
    btnClose.setAttribute('aria-label', 'Close tuning screen');
    btnClose.textContent = '×';
    btnClose.addEventListener('click', () => this.close());
    actions.append(this.statusEl, btnSave, btnExport, btnImport, btnReset, btnClose);
    header.append(titleWrap, actions);

    // KPI Summary Strip
    const kpiRow = document.createElement('div');
    kpiRow.className = 'ts-kpi-row';
    const mkKpi = (label: string, accent = '') => {
      const card = document.createElement('div');
      card.className = `ts-kpi-card ${accent}`;
      const lbl = document.createElement('div');
      lbl.className = 'ts-kpi-label';
      lbl.textContent = label;
      const val = document.createElement('div');
      val.className = 'ts-kpi-value';
      const subEl = document.createElement('div');
      subEl.className = 'ts-kpi-sub';
      card.append(lbl, val, subEl);
      kpiRow.appendChild(card);
      return [val, subEl] as const;
    };
    [this.kpiHp, this.kpiHpSub] = mkKpi('Peak Power', 'cyan');
    [this.kpiTq, this.kpiTqSub] = mkKpi('Peak Torque', 'amber');
    [this.kpi060, this.kpi060Sub] = mkKpi('Theoretical 0–60 mph', 'green');
    [this.kpi14, this.kpi14Sub] = mkKpi('Theoretical 1/4 Mile', 'green');
    [this.kpiTop, this.kpiTopSub] = mkKpi('Top Speed', '');
    [this.kpiBrk, this.kpiBrkSub] = mkKpi('60–0 Braking', '');
    [this.kpiG, this.kpiGSub] = mkKpi('Peak Accel / Lat Grip', '');

    // Body (Charts left, Parameters right on desktop)
    const body = document.createElement('div');
    body.className = 'ts-body';

    const chartsCol = document.createElement('div');
    chartsCol.className = 'ts-charts-col';
    chartsCol.append(this.buildDynoCard(), this.buildGearingCard(), this.buildAccelCard());

    const paramsCol = document.createElement('div');
    paramsCol.className = 'ts-params-col';
    for (const sec of SECTIONS) {
      paramsCol.appendChild(this.buildSectionCard(sec));
    }

    body.append(chartsCol, paramsCol);
    shell.append(header, kpiRow, body);
    this.modalEl.appendChild(shell);
  }

  private buildDynoCard(): HTMLElement {
    const card = document.createElement('div');
    card.className = 'ts-card';
    card.innerHTML =
      `<div class="ts-card-head">` +
      `<div><div class="ts-card-title">Power, Torque &amp; Boost Curve</div>` +
      `<div class="ts-card-sub">Matches Powertrain.ts WOT model (Flywheel HP, Wheel HP, Torque, Boost PSI)</div></div>` +
      `<div class="ts-legend">` +
      `<span class="lg cyan">HP</span><span class="lg teal">WHP</span>` +
      `<span class="lg amber">Torque lb-ft</span><span class="lg magenta">Boost PSI</span>` +
      `</div></div>`;
    this.dynoCanvas = document.createElement('canvas');
    this.dynoCanvas.className = 'ts-canvas';
    this.dynoCanvas.height = 220;
    this.dynoCanvas.addEventListener('pointermove', (e) => {
      const rect = this.dynoCanvas.getBoundingClientRect();
      const padL = 44;
      const padR = 44;
      const x = e.clientX - rect.left;
      const frac = Math.max(0, Math.min(1, (x - padL) / Math.max(1, rect.width - padL - padR)));
      const pts = this.metrics.dyno.points;
      if (pts.length > 0) {
        this.dynoHoverRpm = pts[0].rpm + frac * (pts[pts.length - 1].rpm - pts[0].rpm);
        this.drawDynoChart();
      }
    });
    this.dynoCanvas.addEventListener('pointerleave', () => {
      this.dynoHoverRpm = null;
      this.drawDynoChart();
    });
    card.appendChild(this.dynoCanvas);
    return card;
  }

  private buildGearingCard(): HTMLElement {
    const card = document.createElement('div');
    card.className = 'ts-card';
    const head = document.createElement('div');
    head.className = 'ts-card-head';
    const left = document.createElement('div');
    const title = document.createElement('div');
    title.className = 'ts-card-title';
    title.textContent = 'Gearing Ratios (Speed vs. Engine RPM)';
    this.gearSubtitleEl = document.createElement('div');
    this.gearSubtitleEl.className = 'ts-card-sub';
    left.append(title, this.gearSubtitleEl);
    head.appendChild(left);
    card.appendChild(head);

    this.gearCanvas = document.createElement('canvas');
    this.gearCanvas.className = 'ts-canvas';
    this.gearCanvas.height = 210;
    this.gearCanvas.addEventListener('pointermove', (e) => {
      const rect = this.gearCanvas.getBoundingClientRect();
      const padL = 48;
      const padR = 20;
      const x = e.clientX - rect.left;
      const maxMph = Math.max(130, Math.ceil(this.metrics.gearing.topSpeedGearMph / 20) * 20);
      const frac = Math.max(0, Math.min(1, (x - padL) / Math.max(1, rect.width - padL - padR)));
      this.gearHoverMph = frac * maxMph;
      this.drawGearingChart();
    });
    this.gearCanvas.addEventListener('pointerleave', () => {
      this.gearHoverMph = null;
      this.drawGearingChart();
    });
    card.appendChild(this.gearCanvas);

    const tbl = document.createElement('table');
    tbl.className = 'ts-gear-table';
    tbl.innerHTML =
      `<thead><tr><th>Gear</th><th>Total Ratio</th><th>Top Speed</th><th>Shift Drop</th><th>Peak Wheel Force</th></tr></thead>`;
    this.gearTableBody = document.createElement('tbody');
    tbl.appendChild(this.gearTableBody);
    card.appendChild(tbl);
    return card;
  }

  private buildAccelCard(): HTMLElement {
    const card = document.createElement('div');
    card.className = 'ts-card';
    const head = document.createElement('div');
    head.className = 'ts-card-head';
    const left = document.createElement('div');
    const title = document.createElement('div');
    title.className = 'ts-card-title';
    title.textContent = 'Theoretical Acceleration & Quarter-Mile';
    const sub = document.createElement('div');
    sub.className = 'ts-card-sub';
    sub.textContent = '1D WOT simulation with turbo spool, shift cut, FWD weight transfer & aero drag';
    left.append(title, sub);

    const toggle = document.createElement('div');
    toggle.className = 'chip-row';
    const bThrust = document.createElement('button');
    bThrust.type = 'button';
    bThrust.className = 'chip-btn active';
    bThrust.textContent = 'Accel (G) vs Speed';
    const bTrace = document.createElement('button');
    bTrace.type = 'button';
    bTrace.className = 'chip-btn';
    bTrace.textContent = 'Speed vs Time';
    bThrust.addEventListener('click', () => {
      this.accelChartMode = 'thrust';
      this.accelHoverX = null;
      bThrust.classList.add('active');
      bTrace.classList.remove('active');
      this.drawAccelChart();
    });
    bTrace.addEventListener('click', () => {
      this.accelChartMode = 'trace';
      this.accelHoverX = null;
      bTrace.classList.add('active');
      bThrust.classList.remove('active');
      this.drawAccelChart();
    });
    toggle.append(bThrust, bTrace);
    head.append(left, toggle);
    card.appendChild(head);

    this.accelCanvas = document.createElement('canvas');
    this.accelCanvas.className = 'ts-canvas';
    this.accelCanvas.height = 220;
    this.accelCanvas.addEventListener('pointermove', (e) => {
      const rect = this.accelCanvas.getBoundingClientRect();
      const padL = 46;
      const padR = 20;
      const frac = Math.max(0, Math.min(1, (e.clientX - rect.left - padL) / Math.max(1, rect.width - padL - padR)));
      this.accelHoverX = frac;
      this.drawAccelChart();
    });
    this.accelCanvas.addEventListener('pointerleave', () => {
      this.accelHoverX = null;
      this.drawAccelChart();
    });
    card.appendChild(this.accelCanvas);
    return card;
  }

  private buildSectionCard(sec: ParamSectionSpec): HTMLElement {
    const card = document.createElement('div');
    card.className = 'ts-card ts-param-card';
    const title = document.createElement('div');
    title.className = 'ts-card-title';
    title.textContent = sec.title;
    card.appendChild(title);

    if (sec.extraTop === 'transmission') {
      const row = document.createElement('div');
      row.className = 'chip-row ts-preset-row';
      const mkTransBtn = (val: TransmissionType, lbl: string) => {
        const b = document.createElement('button');
        b.type = 'button';
        b.className = 'chip-btn';
        b.dataset.val = val;
        b.textContent = lbl;
        b.addEventListener('click', () => {
          this.cfg.transmissionType = val;
          this.callbacks.onTransmissionChange();
          this.onParamMutated();
        });
        return b;
      };
      const tBtns = [mkTransBtn('02q', 'VW 02Q 6-Speed Manual'), mkTransBtn('dsg', 'Simulated DQ250 6-Speed DSG')];
      this.chipGroups.trans = tBtns;
      tBtns.forEach((b) => row.appendChild(b));
      card.appendChild(row);

      this.dsgControlsEl = document.createElement('div');
      this.dsgControlsEl.className = 'ts-dsg-sub';
      const mRow = document.createElement('div');
      mRow.className = 'chip-row';
      const mBtns: HTMLButtonElement[] = (
        [
          ['D', 'D · Drive'],
          ['S', 'S · Sport'],
          ['M', 'M · Manual'],
        ] as Array<[DsgMode, string]>
      ).map(([m, lbl]) => {
        const b = document.createElement('button');
        b.type = 'button';
        b.className = 'chip-btn';
        b.dataset.val = m;
        b.textContent = lbl;
        b.addEventListener('click', () => {
          this.cfg.dsgMode = m;
          this.callbacks.onTransmissionChange();
          this.onParamMutated();
        });
        mRow.appendChild(b);
        return b;
      });
      this.chipGroups.dsgMode = mBtns;
      const chkWrap = document.createElement('label');
      chkWrap.className = 'toggle-check';
      this.chkDsgRatiosEl = document.createElement('input');
      this.chkDsgRatiosEl.type = 'checkbox';
      this.chkDsgRatiosEl.addEventListener('change', () => {
        this.cfg.useDsgRatios = this.chkDsgRatiosEl!.checked;
        this.callbacks.onTransmissionChange();
        this.onParamMutated();
      });
      chkWrap.append(this.chkDsgRatiosEl, document.createTextNode(' Use Factory DQ250 Dual Final Drive Ratios (4.059 1–4 / 3.136 5–6)'));
      this.dsgControlsEl.append(mRow, chkWrap);
      card.appendChild(this.dsgControlsEl);
    } else if (sec.extraTop === 'engine') {
      const row = document.createElement('div');
      row.className = 'chip-row ts-preset-row';
      const stages: Record<string, { label: string; boost: number; power: number; spool: number; redline: number; shift: number }> = {
        stock: { label: 'Stock K03', boost: 0.72, power: 0.90, spool: 2.6, redline: 6500, shift: 0.45 },
        logged: { label: 'Logged BPY Tune', boost: 1.0, power: 1.0, spool: this.baseCfg.boostSpoolRate, redline: this.baseCfg.redlineRpm, shift: this.baseCfg.shiftDurationS },
        k04: { label: 'K04 Upgrade', boost: 1.28, power: 1.14, spool: 3.3, redline: 7200, shift: 0.24 },
        stage3: { label: 'Stage 3+ Big Turbo', boost: 1.56, power: 1.26, spool: 4.0, redline: 7600, shift: 0.16 },
      };
      this.chipGroups.stage = Object.entries(stages).map(([key, st]) => {
        const b = document.createElement('button');
        b.type = 'button';
        b.className = 'chip-btn';
        b.dataset.val = key;
        b.textContent = st.label;
        b.addEventListener('click', () => {
          this.cfg.boostScale = st.boost;
          this.cfg.powerScale = st.power;
          this.cfg.boostSpoolRate = st.spool;
          this.cfg.redlineRpm = st.redline;
          this.cfg.shiftDurationS = st.shift;
          this.chipGroups.stage.forEach((x) => x.classList.toggle('active', x === b));
          this.onParamMutated();
        });
        row.appendChild(b);
        return b;
      });
      card.appendChild(row);
    } else if (sec.extraTop === 'grip') {
      const row = document.createElement('div');
      row.className = 'chip-row ts-preset-row';
      this.chipGroups.grip = [
        ['1.0', 'Dry Asphalt'],
        ['1.28', 'Sticky Track'],
        ['0.82', 'Damp'],
        ['0.60', 'Wet'],
        ['0.28', 'Ice'],
      ].map(([val, lbl]) => {
        const b = document.createElement('button');
        b.type = 'button';
        b.className = 'chip-btn';
        b.dataset.val = val;
        b.textContent = lbl;
        b.addEventListener('click', () => {
          this.cfg.trackGripMultiplier = parseFloat(val);
          this.chipGroups.grip.forEach((x) => x.classList.toggle('active', x === b));
          this.onParamMutated();
        });
        row.appendChild(b);
        return b;
      });
      card.appendChild(row);
    } else if (sec.extraTop === 'susp') {
      const row = document.createElement('div');
      row.className = 'chip-row ts-preset-row';
      const presets: Record<string, { label: string; rh: number; kf: number; kr: number; bump: number; reb: number; sf: number; sr: number }> = {
        oem: {
          label: 'OEM GLI',
          rh: this.baseCfg.rideHeightOffsetM,
          kf: this.baseCfg.frontSpringRate,
          kr: this.baseCfg.rearSpringRate,
          bump: this.baseCfg.bumpDampingScale,
          reb: this.baseCfg.reboundDampingScale,
          sf: this.baseCfg.frontAntiRollStiffness,
          sr: this.baseCfg.rearAntiRollStiffness,
        },
        track: { label: 'Track', rh: -0.032, kf: 58000, kr: 50000, bump: 1.45, reb: 1.55, sf: 28000, sr: 24000 },
        comfort: { label: 'Comfort', rh: 0.015, kf: 26000, kr: 22000, bump: 0.72, reb: 0.78, sf: 10000, sr: 7000 },
        autox: { label: 'Autocross', rh: -0.025, kf: 48000, kr: 44000, bump: 1.25, reb: 1.35, sf: 22000, sr: 28000 },
      };
      this.chipGroups.susp = Object.entries(presets).map(([key, sp]) => {
        const b = document.createElement('button');
        b.type = 'button';
        b.className = 'chip-btn';
        b.dataset.val = key;
        b.textContent = sp.label;
        b.addEventListener('click', () => {
          this.cfg.rideHeightOffsetM = sp.rh;
          this.cfg.frontSpringRate = sp.kf;
          this.cfg.rearSpringRate = sp.kr;
          this.cfg.bumpDampingScale = sp.bump;
          this.cfg.reboundDampingScale = sp.reb;
          this.cfg.frontAntiRollStiffness = sp.sf;
          this.cfg.rearAntiRollStiffness = sp.sr;
          this.chipGroups.susp.forEach((x) => x.classList.toggle('active', x === b));
          this.onParamMutated();
        });
        row.appendChild(b);
        return b;
      });
      card.appendChild(row);
    }

    for (const p of sec.params) {
      const truthNode = this.truthMap && p.truthKey ? this.truthMap[p.truthKey] : undefined;
      const effTier: TierLabel = truthNode
        ? truthNode.tier === 'frozen'
          ? 'Frozen'
          : truthNode.tier === 'calibrated'
            ? 'Calibrated'
            : 'Prior est.'
        : p.tier;

      const wrap = document.createElement('div');
      wrap.className = 'ts-param-row';

      const headRow = document.createElement('div');
      headRow.className = 'ts-param-head';
      const labelEl = document.createElement('label');
      labelEl.htmlFor = p.id;
      labelEl.className = 'ts-param-label';
      labelEl.textContent = p.label;

      const infoBtn = document.createElement('button');
      infoBtn.type = 'button';
      infoBtn.className = 'ts-info-btn';
      infoBtn.textContent = '?';
      infoBtn.setAttribute('aria-label', `About ${p.label}`);
      const showTip = () => this.showTooltip(infoBtn, p, effTier, truthNode);
      infoBtn.addEventListener('mouseenter', showTip);
      infoBtn.addEventListener('focus', showTip);
      infoBtn.addEventListener('mouseleave', () => this.hideTooltip());
      infoBtn.addEventListener('blur', () => this.hideTooltip());
      infoBtn.addEventListener('click', (e) => {
        e.stopPropagation();
        if (this.activeTooltipEl?.dataset.anchor === p.id) this.hideTooltip();
        else showTip();
      });

      const valEl = document.createElement('output');
      valEl.className = 'ts-param-value';

      headRow.append(labelEl, infoBtn, valEl);

      const input = document.createElement('input');
      input.type = 'range';
      input.id = p.id;
      input.className = 'ts-slider';
      input.min = String(p.min);
      input.max = String(p.max);
      input.step = String(p.step);
      input.addEventListener('input', () => {
        const val = parseFloat(input.value);
        p.write(this.cfg, val);
        if (p.onWriteHook === 'clearStage') this.chipGroups.stage?.forEach((b) => b.classList.remove('active'));
        if (p.onWriteHook === 'clearGrip') this.chipGroups.grip?.forEach((b) => b.classList.remove('active'));
        if (p.onWriteHook === 'clearSusp') this.chipGroups.susp?.forEach((b) => b.classList.remove('active'));
        if (p.onWriteHook === 'transmission') this.callbacks.onTransmissionChange();
        this.onParamMutated();
      });

      wrap.append(headRow, input);
      card.appendChild(wrap);

      this.syncFns.push(() => {
        const val = p.read(this.cfg);
        input.value = String(val);
        valEl.textContent = p.format(val, this.cfg, this.baseCfg);
      });
    }

    return card;
  }

  private showTooltip(
    anchor: HTMLElement,
    p: ParamSliderSpec,
    tier: TierLabel,
    truthNode?: TruthParamNode,
  ): void {
    this.hideTooltip();
    const tip = document.createElement('div');
    tip.className = 'ts-tooltip';
    tip.dataset.anchor = p.id;
    const head = document.createElement('div');
    head.className = 'ts-tooltip-head';
    const name = document.createElement('strong');
    name.textContent = p.label;
    const badge = document.createElement('span');
    badge.className = `help-tier ${tierClass(tier)}`;
    badge.textContent = tier;
    head.append(name, badge);

    const desc = document.createElement('div');
    desc.className = 'ts-tooltip-desc';
    desc.textContent = p.tooltip;
    const eff = document.createElement('div');
    eff.className = 'ts-tooltip-eff';
    eff.textContent = p.effect;
    tip.append(head, desc, eff);

    if (truthNode) {
      const prov = document.createElement('div');
      prov.className = 'ts-tooltip-prov';
      prov.textContent = `Truth: ${truthNode.value} ± ${truthNode.sigma} ${truthNode.unit} (95% CI [${truthNode.ci95[0]}, ${truthNode.ci95[1]}])`;
      tip.appendChild(prov);
    }

    document.body.appendChild(tip);
    const rect = anchor.getBoundingClientRect();
    const tw = tip.offsetWidth;
    const th = tip.offsetHeight;
    let left = rect.left - tw * 0.5 + rect.width * 0.5;
    left = Math.max(12, Math.min(window.innerWidth - tw - 12, left));
    let top = rect.bottom + 8;
    if (top + th > window.innerHeight - 12) {
      top = Math.max(12, rect.top - th - 8);
    }
    tip.style.left = `${left}px`;
    tip.style.top = `${top}px`;
    this.activeTooltipEl = tip;
  }

  private hideTooltip(): void {
    if (this.activeTooltipEl) {
      this.activeTooltipEl.remove();
      this.activeTooltipEl = null;
    }
  }

  private onParamMutated(): void {
    this.callbacks.onAnyParamChange();
    this.callbacks.onSyncHud();
    this.refreshAll();
  }

  private refreshAll(): void {
    for (const fn of this.syncFns) fn();
    if (this.chipGroups.trans) {
      this.chipGroups.trans.forEach((b) => b.classList.toggle('active', b.dataset.val === this.cfg.transmissionType));
    }
    if (this.dsgControlsEl) {
      this.dsgControlsEl.classList.toggle('hidden', this.cfg.transmissionType !== 'dsg');
    }
    if (this.chipGroups.dsgMode) {
      this.chipGroups.dsgMode.forEach((b) => b.classList.toggle('active', b.dataset.val === this.cfg.dsgMode));
    }
    if (this.chkDsgRatiosEl) {
      this.chkDsgRatiosEl.checked = this.cfg.useDsgRatios;
    }
    if (this.chipGroups.grip) {
      this.chipGroups.grip.forEach((b) =>
        b.classList.toggle('active', Math.abs(parseFloat(b.dataset.val ?? '0') - this.cfg.trackGripMultiplier) < 0.005),
      );
    }

    this.metrics = computeAllTuningMetrics(this.cfg);
    this.updateKpis();
    this.updateGearTable();
    if (this.isOpen()) {
      this.drawAllCharts();
    }
  }

  private updateKpis(): void {
    const { dyno, gearing, accel } = this.metrics;
    this.kpiHp.textContent = `${Math.round(dyno.peakHp)} hp`;
    this.kpiHpSub.textContent = `@ ${dyno.peakHpRpm} RPM · ${Math.round(dyno.peakWheelHp)} whp`;

    this.kpiTq.textContent = `${Math.round(dyno.peakTorqueLbFt)} lb-ft`;
    this.kpiTqSub.textContent = `${Math.round(dyno.peakTorqueNm)} Nm @ ${dyno.peakTorqueRpm} RPM · ${dyno.peakBoostPsi.toFixed(1)} PSI`;

    this.kpi060.textContent = fmtTime(accel.zeroToSixtyS);
    this.kpi060Sub.textContent =
      accel.tractionLimitedSec > 0.15
        ? `0–100: ${fmtTime(accel.zeroToHundredS)} · ${accel.tractionLimitedSec.toFixed(1)}s spin`
        : `0–100 mph: ${fmtTime(accel.zeroToHundredS)}`;

    this.kpi14.textContent = fmtTime(accel.quarterMileS);
    this.kpi14Sub.textContent =
      accel.quarterMileTrapMph !== null
        ? `@ ${accel.quarterMileTrapMph.toFixed(1)} mph trap`
        : 'Outside range';

    this.kpiTop.textContent = `${Math.round(gearing.topSpeedEffectiveMph)} mph`;
    const limiter = gearing.topSpeedGearMph < gearing.topSpeedAeroMph ? 'gear-limited' : 'aero-limited';
    this.kpiTopSub.textContent = `${limiter} (drag ${Math.round(gearing.topSpeedAeroMph)} / 6th ${Math.round(gearing.topSpeedGearMph)})`;

    this.kpiBrk.textContent = `${Math.round(accel.stopping60To0Ft)} ft`;
    this.kpiBrkSub.textContent = `${accel.stopping60To0M.toFixed(1)} m · ${Math.round(accel.powerToWeightHpPerTon)} hp/t`;

    this.kpiG.textContent = `${accel.peakAccelG.toFixed(2)} G`;
    this.kpiGSub.textContent = `Lat ${accel.peakLatG.toFixed(2)} G · 70 mph ${accel.cruise70MphHp.toFixed(1)} whp`;
  }

  private updateGearTable(): void {
    const g = this.metrics.gearing;
    this.gearSubtitleEl.textContent = `${g.transmissionLabel} · Loaded Tire Radius ${g.wheelRadiusM.toFixed(4)} m · Redline ${this.cfg.redlineRpm} RPM`;
    this.gearTableBody.innerHTML = '';
    for (const info of g.gears) {
      const tr = document.createElement('tr');
      const color = GEAR_COLORS[(info.gear - 1) % GEAR_COLORS.length];
      tr.innerHTML =
        `<td><span class="ts-gear-dot" style="background:${color}"></span>${info.gear}</td>` +
        `<td>${info.totalRatio.toFixed(3)}:1</td>` +
        `<td>${info.maxSpeedMph.toFixed(1)} mph <span class="ts-dim">(${info.maxSpeedKmh.toFixed(0)} km/h)</span></td>` +
        `<td>${info.shiftDropRpm !== null ? `${info.shiftDropRpm} RPM` : '—'}</td>` +
        `<td>${Math.round(info.peakWheelForceN).toLocaleString()} N</td>`;
      this.gearTableBody.appendChild(tr);
    }
  }

  private setupCanvas(canvas: HTMLCanvasElement, cssH: number): [CanvasRenderingContext2D, number, number] {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(260, Math.round(canvas.clientWidth || canvas.parentElement?.clientWidth || 540));
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(cssH * dpr);
    canvas.style.height = `${cssH}px`;
    const ctx = canvas.getContext('2d')!;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, cssH);
    return [ctx, w, cssH];
  }

  private drawAllCharts(): void {
    this.drawDynoChart();
    this.drawGearingChart();
    this.drawAccelChart();
  }

  private drawDynoChart(): void {
    const [ctx, w, h] = this.setupCanvas(this.dynoCanvas, 220);
    const { points, peakHp, peakHpRpm, peakTorqueLbFt, peakTorqueRpm, peakBoostPsi } = this.metrics.dyno;
    if (points.length < 2) return;

    const padL = 44;
    const padR = 44;
    const padT = 16;
    const padB = 26;
    const pw = w - padL - padR;
    const ph = h - padT - padB;

    const minRpm = points[0].rpm;
    const maxRpm = points[points.length - 1].rpm;
    const maxY = Math.max(300, Math.ceil(Math.max(peakHp, peakTorqueLbFt) * 1.16 / 50) * 50);
    const maxPsi = Math.max(20, Math.ceil(peakBoostPsi * 1.25 / 5) * 5);

    const xOf = (rpm: number) => padL + ((rpm - minRpm) / Math.max(1, maxRpm - minRpm)) * pw;
    const yOf = (val: number) => padT + ph - (val / maxY) * ph;
    const yPsi = (psi: number) => padT + ph - (Math.max(0, psi) / maxPsi) * ph;

    // Grid
    ctx.strokeStyle = 'rgba(148,163,184,0.16)';
    ctx.lineWidth = 1;
    ctx.font = '10px JetBrains Mono, ui-monospace, monospace';
    ctx.fillStyle = '#94a3b8';

    for (let i = 0; i <= 5; i++) {
      const val = (maxY * i) / 5;
      const y = yOf(val);
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(padL + pw, y);
      ctx.stroke();
      ctx.textAlign = 'right';
      ctx.fillText(String(Math.round(val)), padL - 6, y + 3);
      ctx.textAlign = 'left';
      ctx.fillStyle = '#e879f9';
      ctx.fillText(`${Math.round((maxPsi * i) / 5)}`, padL + pw + 6, y + 3);
      ctx.fillStyle = '#94a3b8';
    }

    const rpmStep = maxRpm - minRpm > 4500 ? 1000 : 500;
    for (let r = Math.ceil(minRpm / rpmStep) * rpmStep; r <= maxRpm; r += rpmStep) {
      const x = xOf(r);
      ctx.beginPath();
      ctx.moveTo(x, padT);
      ctx.lineTo(x, padT + ph);
      ctx.stroke();
      ctx.textAlign = 'center';
      ctx.fillText(`${(r / 1000).toFixed(r % 1000 === 0 ? 0 : 1)}k`, x, h - 8);
    }

    const strokeSeries = (getY: (p: typeof points[number]) => number, color: string, width = 2, dash: number[] = []) => {
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      ctx.setLineDash(dash);
      ctx.beginPath();
      points.forEach((p, i) => {
        const x = xOf(p.rpm);
        const y = getY(p);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();
      ctx.restore();
    };

    strokeSeries((p) => yPsi(p.boostPsi), 'rgba(232,121,249,0.8)', 1.6, [3, 3]);
    strokeSeries((p) => yOf(p.wheelHp), '#2dd4bf', 1.6, [5, 4]);
    strokeSeries((p) => yOf(p.torqueLbFt), '#fbbf24', 2.2);
    strokeSeries((p) => yOf(p.hp), '#38bdf8', 2.4);

    // Peak markers
    const drawDot = (x: number, y: number, col: string) => {
      ctx.fillStyle = col;
      ctx.beginPath();
      ctx.arc(x, y, 3.8, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = '#0f172a';
      ctx.lineWidth = 1.5;
      ctx.stroke();
    };
    drawDot(xOf(peakHpRpm), yOf(peakHp), '#38bdf8');
    drawDot(xOf(peakTorqueRpm), yOf(peakTorqueLbFt), '#fbbf24');

    // Hover crosshair
    if (this.dynoHoverRpm !== null) {
      const nearest = points.reduce((best, p) =>
        Math.abs(p.rpm - this.dynoHoverRpm!) < Math.abs(best.rpm - this.dynoHoverRpm!) ? p : best,
      );
      const hx = xOf(nearest.rpm);
      ctx.strokeStyle = 'rgba(226,232,240,0.45)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(hx, padT);
      ctx.lineTo(hx, padT + ph);
      ctx.stroke();

      const label = `${nearest.rpm} RPM · ${Math.round(nearest.hp)} hp (${Math.round(nearest.wheelHp)} whp) · ${Math.round(nearest.torqueLbFt)} lb-ft · ${nearest.boostPsi.toFixed(1)} PSI`;
      const tw = ctx.measureText(label).width + 12;
      const bx = Math.max(padL, Math.min(padL + pw - tw, hx - tw / 2));
      ctx.fillStyle = 'rgba(15,23,42,0.92)';
      ctx.fillRect(bx, padT + 2, tw, 18);
      ctx.strokeStyle = 'rgba(148,163,184,0.4)';
      ctx.strokeRect(bx, padT + 2, tw, 18);
      ctx.fillStyle = '#e2e8f0';
      ctx.textAlign = 'left';
      ctx.fillText(label, bx + 6, padT + 14);
    }
  }

  private drawGearingChart(): void {
    const [ctx, w, h] = this.setupCanvas(this.gearCanvas, 210);
    const { gears, topSpeedAeroMph } = this.metrics.gearing;
    const padL = 48;
    const padR = 20;
    const padT = 16;
    const padB = 26;
    const pw = w - padL - padR;
    const ph = h - padT - padB;

    const maxMph = Math.max(130, Math.ceil(Math.max(this.metrics.gearing.topSpeedGearMph, topSpeedAeroMph) / 20) * 20);
    const minRpm = 1000;
    const maxRpm = Math.max(7000, Math.ceil(this.cfg.redlineRpm / 500) * 500 + 300);

    const xOf = (mph: number) => padL + (mph / maxMph) * pw;
    const yOf = (rpm: number) => padT + ph - ((rpm - minRpm) / (maxRpm - minRpm)) * ph;

    ctx.strokeStyle = 'rgba(148,163,184,0.16)';
    ctx.lineWidth = 1;
    ctx.font = '10px JetBrains Mono, ui-monospace, monospace';
    ctx.fillStyle = '#94a3b8';

    for (let r = 1000; r <= maxRpm; r += 1000) {
      const y = yOf(r);
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(padL + pw, y);
      ctx.stroke();
      ctx.textAlign = 'right';
      ctx.fillText(`${r}`, padL - 6, y + 3);
    }

    for (let m = 0; m <= maxMph; m += 20) {
      const x = xOf(m);
      ctx.beginPath();
      ctx.moveTo(x, padT);
      ctx.lineTo(x, padT + ph);
      ctx.stroke();
      ctx.textAlign = 'center';
      ctx.fillText(`${m}`, x, h - 8);
    }

    // Redline horizontal dashed guide
    ctx.save();
    ctx.strokeStyle = 'rgba(239,68,68,0.65)';
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(padL, yOf(this.cfg.redlineRpm));
    ctx.lineTo(padL + pw, yOf(this.cfg.redlineRpm));
    ctx.stroke();
    ctx.restore();

    // Aero-limited top speed vertical line
    const aeroX = xOf(Math.min(maxMph, topSpeedAeroMph));
    ctx.save();
    ctx.strokeStyle = 'rgba(248,113,113,0.45)';
    ctx.setLineDash([3, 4]);
    ctx.beginPath();
    ctx.moveTo(aeroX, padT);
    ctx.lineTo(aeroX, padT + ph);
    ctx.stroke();
    ctx.fillStyle = '#fca5a5';
    ctx.textAlign = aeroX > padL + pw - 70 ? 'right' : 'left';
    ctx.fillText(`Aero ${Math.round(topSpeedAeroMph)} mph`, aeroX + (aeroX > padL + pw - 70 ? -4 : 4), padT + 11);
    ctx.restore();

    // Sawtooth gear lines (from launch/drop RPM up to redline)
    gears.forEach((info, i) => {
      const color = GEAR_COLORS[i % GEAR_COLORS.length];
      const startRpm = i === 0 ? this.cfg.idleRpm : (gears[i - 1].shiftDropRpm ?? 3000);
      const vStart = (startRpm / this.cfg.redlineRpm) * info.maxSpeedMph;
      const vEnd = info.maxSpeedMph;

      // Vertical shift drop connector
      if (i > 0) {
        ctx.save();
        ctx.strokeStyle = 'rgba(226,232,240,0.22)';
        ctx.setLineDash([2, 3]);
        ctx.beginPath();
        ctx.moveTo(xOf(vStart), yOf(this.cfg.redlineRpm));
        ctx.lineTo(xOf(vStart), yOf(startRpm));
        ctx.stroke();
        ctx.restore();
      }

      // Active gear curve
      ctx.strokeStyle = color;
      ctx.lineWidth = 2.4;
      ctx.beginPath();
      ctx.moveTo(xOf(vStart), yOf(Math.max(minRpm, startRpm)));
      ctx.lineTo(xOf(vEnd), yOf(this.cfg.redlineRpm));
      ctx.stroke();

      // Label gear number
      const lx = xOf(0.5 * (vStart + vEnd));
      const ly = yOf(0.5 * (Math.max(minRpm, startRpm) + this.cfg.redlineRpm)) - 6;
      ctx.fillStyle = color;
      ctx.textAlign = 'center';
      ctx.fillText(`G${info.gear}`, lx, Math.max(padT + 10, ly));
    });

    // Hover readout
    if (this.gearHoverMph !== null) {
      const hx = xOf(this.gearHoverMph);
      ctx.strokeStyle = 'rgba(226,232,240,0.45)';
      ctx.beginPath();
      ctx.moveTo(hx, padT);
      ctx.lineTo(hx, padT + ph);
      ctx.stroke();
      const activeGear = gears.find((g) => this.gearHoverMph! <= g.maxSpeedMph) ?? gears[gears.length - 1];
      const rpmAt = (this.gearHoverMph / Math.max(0.1, activeGear.maxSpeedMph)) * this.cfg.redlineRpm;
      const lbl = `${this.gearHoverMph.toFixed(0)} mph · Gear ${activeGear.gear}: ${Math.round(rpmAt)} RPM`;
      const tw = ctx.measureText(lbl).width + 12;
      const bx = Math.max(padL, Math.min(padL + pw - tw, hx - tw / 2));
      ctx.fillStyle = 'rgba(15,23,42,0.92)';
      ctx.fillRect(bx, padT + 2, tw, 18);
      ctx.fillStyle = '#e2e8f0';
      ctx.textAlign = 'left';
      ctx.fillText(lbl, bx + 6, padT + 14);
    }
  }

  private drawAccelChart(): void {
    const [ctx, w, h] = this.setupCanvas(this.accelCanvas, 220);
    const padL = 46;
    const padR = 20;
    const padT = 18;
    const padB = 26;
    const pw = w - padL - padR;
    const ph = h - padT - padB;
    ctx.font = '10px JetBrains Mono, ui-monospace, monospace';

    if (this.accelChartMode === 'thrust') {
      const { gears, topSpeedEffectiveMph } = this.metrics.gearing;
      const maxMph = Math.max(120, Math.ceil(Math.min(180, topSpeedEffectiveMph + 15) / 20) * 20);
      let maxG = 0.7;
      for (const g of gears) {
        for (const p of g.accelCurve) if (p.accelG > maxG) maxG = p.accelG;
      }
      maxG = Math.ceil(maxG * 1.15 * 10) / 10;

      const xOf = (mph: number) => padL + (mph / maxMph) * pw;
      const yOf = (gVal: number) => padT + ph - (Math.max(-0.05, gVal) / (maxG + 0.05)) * ph;

      ctx.strokeStyle = 'rgba(148,163,184,0.16)';
      ctx.lineWidth = 1;
      ctx.fillStyle = '#94a3b8';
      const gSteps = 5;
      for (let i = 0; i <= gSteps; i++) {
        const gv = (maxG * i) / gSteps;
        const y = yOf(gv);
        ctx.beginPath();
        ctx.moveTo(padL, y);
        ctx.lineTo(padL + pw, y);
        ctx.stroke();
        ctx.textAlign = 'right';
        ctx.fillText(`${gv.toFixed(2)}G`, padL - 6, y + 3);
      }
      for (let m = 0; m <= maxMph; m += 20) {
        const x = xOf(m);
        ctx.beginPath();
        ctx.moveTo(x, padT);
        ctx.lineTo(x, padT + ph);
        ctx.stroke();
        ctx.textAlign = 'center';
        ctx.fillText(`${m}`, x, h - 8);
      }

      gears.forEach((info, i) => {
        ctx.strokeStyle = GEAR_COLORS[i % GEAR_COLORS.length];
        ctx.lineWidth = 2.2;
        ctx.beginPath();
        let started = false;
        for (const pt of info.accelCurve) {
          if (pt.mph > maxMph) continue;
          const x = xOf(pt.mph);
          const y = yOf(pt.accelG);
          if (!started) {
            ctx.moveTo(x, y);
            started = true;
          } else ctx.lineTo(x, y);
        }
        ctx.stroke();
        const peakPt = info.accelCurve.reduce((a, b) => (b.accelG > a.accelG ? b : a), info.accelCurve[0]);
        if (peakPt && peakPt.mph <= maxMph) {
          ctx.fillStyle = GEAR_COLORS[i % GEAR_COLORS.length];
          ctx.textAlign = 'center';
          ctx.fillText(`G${info.gear}`, xOf(peakPt.mph), Math.max(padT + 10, yOf(peakPt.accelG) - 6));
        }
      });

      if (this.accelHoverX !== null) {
        const mph = this.accelHoverX * maxMph;
        const hx = xOf(mph);
        ctx.strokeStyle = 'rgba(226,232,240,0.45)';
        ctx.beginPath();
        ctx.moveTo(hx, padT);
        ctx.lineTo(hx, padT + ph);
        ctx.stroke();
        // Find best positive gear at this speed
        let bestG = 0;
        let bestGear = 0;
        for (const g of gears) {
          const pts = g.accelCurve;
          if (mph < pts[0].mph || mph > pts[pts.length - 1].mph) continue;
          const near = pts.reduce((a, b) => (Math.abs(b.mph - mph) < Math.abs(a.mph - mph) ? b : a));
          if (near.accelG > bestG) {
            bestG = near.accelG;
            bestGear = g.gear;
          }
        }
        const lbl = bestGear ? `${mph.toFixed(0)} mph · Best G${bestGear}: ${bestG.toFixed(2)} G` : `${mph.toFixed(0)} mph`;
        const tw = ctx.measureText(lbl).width + 12;
        const bx = Math.max(padL, Math.min(padL + pw - tw, hx - tw / 2));
        ctx.fillStyle = 'rgba(15,23,42,0.92)';
        ctx.fillRect(bx, padT + 2, tw, 18);
        ctx.fillStyle = '#e2e8f0';
        ctx.textAlign = 'left';
        ctx.fillText(lbl, bx + 6, padT + 14);
      }
      return;
    }

    // Speed vs Time Trace (0 -> 1/4 mile+)
    const { trace, zeroToSixtyS, quarterMileS, quarterMileTrapMph } = this.metrics.accel;
    if (trace.length < 2) return;
    const maxT = Math.max(10, Math.ceil(trace[trace.length - 1].tS));
    const maxMph = Math.max(100, Math.ceil(Math.max(...trace.map((p) => p.mph)) / 20) * 20);
    const xOf = (t: number) => padL + (t / maxT) * pw;
    const yOf = (mph: number) => padT + ph - (mph / maxMph) * ph;

    ctx.strokeStyle = 'rgba(148,163,184,0.16)';
    ctx.lineWidth = 1;
    ctx.fillStyle = '#94a3b8';
    for (let m = 0; m <= maxMph; m += 20) {
      const y = yOf(m);
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(padL + pw, y);
      ctx.stroke();
      ctx.textAlign = 'right';
      ctx.fillText(`${m}`, padL - 6, y + 3);
    }
    const tStep = maxT > 16 ? 4 : 2;
    for (let t = 0; t <= maxT; t += tStep) {
      const x = xOf(t);
      ctx.beginPath();
      ctx.moveTo(x, padT);
      ctx.lineTo(x, padT + ph);
      ctx.stroke();
      ctx.textAlign = 'center';
      ctx.fillText(`${t}s`, x, h - 8);
    }

    // Draw color-coded by gear
    for (let i = 1; i < trace.length; i++) {
      const a = trace[i - 1];
      const b = trace[i];
      ctx.strokeStyle = GEAR_COLORS[(b.gear - 1) % GEAR_COLORS.length];
      ctx.lineWidth = 2.4;
      ctx.beginPath();
      ctx.moveTo(xOf(a.tS), yOf(a.mph));
      ctx.lineTo(xOf(b.tS), yOf(b.mph));
      ctx.stroke();
    }

    // 0-60 & 1/4 mile markers
    const drawMarker = (tx: number, mph: number, text: string, col: string) => {
      const x = xOf(tx);
      const y = yOf(mph);
      ctx.fillStyle = col;
      ctx.beginPath();
      ctx.arc(x, y, 4.2, 0, Math.PI * 2);
      ctx.fill();
      ctx.textAlign = x > padL + pw - 90 ? 'right' : 'left';
      ctx.fillText(text, x + (x > padL + pw - 90 ? -7 : 7), Math.max(padT + 12, y - 6));
    };
    if (zeroToSixtyS !== null) drawMarker(zeroToSixtyS, 60, `0–60: ${zeroToSixtyS.toFixed(2)}s`, '#86efac');
    if (quarterMileS !== null && quarterMileTrapMph !== null) {
      drawMarker(quarterMileS, quarterMileTrapMph, `1/4 mi: ${quarterMileS.toFixed(2)}s @ ${quarterMileTrapMph.toFixed(1)}`, '#fbbf24');
    }

    if (this.accelHoverX !== null) {
      const ht = this.accelHoverX * maxT;
      const near = trace.reduce((a, b) => (Math.abs(b.tS - ht) < Math.abs(a.tS - ht) ? b : a));
      const hx = xOf(near.tS);
      ctx.strokeStyle = 'rgba(226,232,240,0.45)';
      ctx.beginPath();
      ctx.moveTo(hx, padT);
      ctx.lineTo(hx, padT + ph);
      ctx.stroke();
      const lbl = `t=${near.tS.toFixed(1)}s · ${near.mph.toFixed(1)} mph · G${near.gear} · ${near.accelG.toFixed(2)} G`;
      const tw = ctx.measureText(lbl).width + 12;
      const bx = Math.max(padL, Math.min(padL + pw - tw, hx - tw / 2));
      ctx.fillStyle = 'rgba(15,23,42,0.92)';
      ctx.fillRect(bx, padT + 2, tw, 18);
      ctx.fillStyle = '#e2e8f0';
      ctx.textAlign = 'left';
      ctx.fillText(lbl, bx + 6, padT + 14);
    }
  }
}
