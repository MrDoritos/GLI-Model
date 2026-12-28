import type { VehicleInput } from '../vehicle/VehicleDynamics.ts';

export type GamepadPedalMode = 'auto' | 'triggers' | 'stick' | 'pedals';

export interface GamepadAnalogDebug {
  connected: boolean;
  id: string;
  mapping: string;
  steer: number;
  throttle: number;
  brake: number;
  axesCount: number;
  rawAxes: number[];
}

export interface EdgeActions {
  shiftUp: boolean;
  shiftDown: boolean;
  toggleAuto: boolean;
  cycleCamera: boolean;
  resetCar: boolean;
  toggleLights: boolean;
  toggleMode: boolean;
  toggleReplayPlay: boolean;
  cycleTrack: boolean;
  resetCamera: boolean;
  toggleMute: boolean;
  triggerStartup: boolean;
  toggleHood: boolean;
}

export interface ExtendedInput extends VehicleInput {
  cameraOrbitX: number; // -1..1 from right stick
  cameraOrbitY: number; // -1..1 from right stick
  gamepadActive: boolean;
}

export interface AxisCalibrationState {
  calibrated: boolean[];
  rest: number[];
  brakeAxis: number;
  throttleAxis: number;
  brakeConfirmed: boolean;
  throttleConfirmed: boolean;
}

export function createAxisCalibration(): AxisCalibrationState {
  return {
    calibrated: [],
    rest: [],
    brakeAxis: -1,
    throttleAxis: -1,
    brakeConfirmed: false,
    throttleConfirmed: false,
  };
}

function applyDeadzone(val: number, deadzone: number): number {
  const abs = Math.abs(val);
  if (abs <= deadzone) return 0;
  return Math.sign(val) * ((abs - deadzone) / (1 - deadzone));
}

function shapePedal(raw: number, deadzone = 0.08, exp = 1.15): number {
  const v = clamp(raw, 0, 1);
  if (v <= deadzone) return 0;
  return Math.pow((v - deadzone) / (1 - deadzone), exp);
}

function clamp(v: number, min: number, max: number): number {
  return v < min ? min : v > max ? max : v;
}

export interface GamepadLike {
  axes: readonly number[];
  buttons: readonly { pressed: boolean; value: number }[];
  mapping: string;
}

/**
 * Pure helper decoding analog steer, throttle, brake, and right-stick camera across
 * standard gamepads, non-standard Linux evdev controllers, flight sticks, and wheel pedals.
 */
export function decodeGamepadInput(
  pad: GamepadLike,
  mode: GamepadPedalMode,
  cal: AxisCalibrationState,
  steeringLinearity = 1.45,
): { steer: number; throttle: number; brake: number; orbitX: number; orbitY: number; analogPedals: boolean } {
  // Steering (inverted: left = -1 in API => +1 left in sim), shaped by configurable expo/linearity
  const rawAxisX = applyDeadzone(pad.axes[0] ?? 0, 0.08);
  const exp = clamp(steeringLinearity, 1.0, 2.5);
  const steer = -Math.sign(rawAxisX) * Math.pow(Math.abs(rawAxisX), exp);

  const btnVal = (idx: number) => pad.buttons[idx]?.value ?? 0;
  const btnPressed = (idx: number) => Boolean(pad.buttons[idx]?.pressed);

  // Inverted wheel pedal axis (+1 released -> -1 pressed)
  const readInvertedPedalAxis = (axisIdx: number): number => {
    if (axisIdx < 0 || axisIdx >= pad.axes.length) return 0;
    const raw = pad.axes[axisIdx] ?? 0;
    if (!cal.calibrated[axisIdx]) {
      if (Math.abs(raw) > 0.15) {
        cal.calibrated[axisIdx] = true;
        cal.rest[axisIdx] = raw >= 0 ? 1.0 : -1.0;
      } else {
        return 0;
      }
    }
    const rest = cal.rest[axisIdx] ?? 1.0;
    const norm = rest >= 0 ? (rest - raw) * 0.5 : (raw - rest) * 0.5;
    return shapePedal(norm);
  };

  const isStandard = pad.mapping === 'standard';
  const hasSixPlusAxes = pad.axes.length >= 6;

  // Auto-detect raw analog trigger axes on 6+ axis controllers (even when mapping === 'standard'):
  // - Linux PS3 DualShock 3 Layout A: [LX, LY, L2, RX, RY, R2] -> brake=2, throttle=5
  // - Linux PS3/Xbox Layout B:        [LX, LY, RX, RY, L2, R2] -> brake=4, throttle=5
  if (hasSixPlusAxes) {
    const brakeCandidates = isStandard ? [4, 2] : [2, 4];
    const throttleCandidates = [5, 3];

    // On 'standard' pads, if an unconfirmed candidate returned to center (0.0) while unpressed,
    // it was likely a spring-centered stick (e.g. Right Stick X), not a -1.0 resting trigger.
    if (isStandard) {
      if (
        cal.brakeAxis >= 0 &&
        !cal.brakeConfirmed &&
        !btnPressed(6) &&
        Math.abs(pad.axes[cal.brakeAxis] ?? 0) < 0.2
      ) {
        cal.brakeAxis = -1;
      }
      if (
        cal.throttleAxis >= 0 &&
        !cal.throttleConfirmed &&
        !btnPressed(7) &&
        Math.abs(pad.axes[cal.throttleAxis] ?? 0) < 0.2
      ) {
        cal.throttleAxis = -1;
      }
    }

    const pickRestAxis = (candidates: number[], exclude: number): number => {
      for (const idx of candidates) {
        if (idx === exclude || idx >= pad.axes.length) continue;
        if ((pad.axes[idx] ?? 0) <= -0.75) return idx;
      }
      return -1;
    };

    if (cal.brakeAxis < 0) {
      cal.brakeAxis = pickRestAxis(brakeCandidates, cal.throttleAxis);
    }
    if (cal.throttleAxis < 0) {
      cal.throttleAxis = pickRestAxis(throttleCandidates, cal.brakeAxis);
    }

    // If a trigger button is pressed before rest detection completed, pick the active candidate.
    if (btnPressed(6)) {
      if (cal.brakeAxis < 0) {
        const moved = brakeCandidates.find(
          (idx) => idx !== cal.throttleAxis && idx < pad.axes.length && Math.abs(pad.axes[idx] ?? 0) > 0.05,
        );
        cal.brakeAxis = moved ?? (brakeCandidates.find((idx) => idx !== cal.throttleAxis) ?? -1);
      }
      if (cal.brakeAxis >= 0) cal.brakeConfirmed = true;
    }
    if (btnPressed(7)) {
      if (cal.throttleAxis < 0) {
        const moved = throttleCandidates.find(
          (idx) => idx !== cal.brakeAxis && idx < pad.axes.length && Math.abs(pad.axes[idx] ?? 0) > 0.05,
        );
        cal.throttleAxis = moved ?? (throttleCandidates.find((idx) => idx !== cal.brakeAxis) ?? -1);
      }
      if (cal.throttleAxis >= 0) cal.throttleConfirmed = true;
    }
  }

  const readAnalogTrigger = (axisIdx: number, btnIdx: number): number => {
    const rawBtn = btnVal(btnIdx);
    const isPressed = btnPressed(btnIdx);

    // 1. If the browser reports a genuinely fractional analog button value, trust it directly.
    if (rawBtn > 0.02 && rawBtn < 0.98) {
      return shapePedal(rawBtn, 0.08);
    }

    // 2. On < 6-axis pads (or if no trigger axis was detected), use button value strictly.
    if (!hasSixPlusAxes || axisIdx < 0 || axisIdx >= pad.axes.length) {
      return shapePedal(rawBtn, 0.08);
    }

    const raw = pad.axes[axisIdx] ?? 0;

    // 3. On 'standard' 6+ axis pads (e.g. PS3 DualShock 3 with digital buttons[6/7] + raw analog axes),
    //    apply the buttons[6/7].pressed anti-stick guard so untouched 0.0, Right Stick release to 0.0,
    //    or glitched axes can NEVER stick the brake or throttle.
    if (isStandard) {
      if (!isPressed) {
        if (raw > -0.55) return 0;
        // Allow gentle initial squeeze (-1.0..-0.55) while absorbing worn PS3 springs up to -0.80 as 0%.
        return shapePedal((raw + 1) * 0.5, 0.10);
      }
      // Button is pressed: read full smooth 0%..100% analog axis unless it stays pegged at rest.
      if (raw <= -0.95) return shapePedal(rawBtn, 0.08);
      return shapePedal((raw + 1) * 0.5, 0.08);
    }

    // 4. Non-standard Linux evdev 6+ axis pads may not mirror triggers onto buttons[6/7],
    //    so read the calibrated trigger axis directly (untouched 0.0 axes stay unassigned -> 0).
    return shapePedal((raw + 1) * 0.5, 0.08);
  };

  // Proportional stick Y (-1 up = gas, +1 down = brake) with wider drift deadzone
  const rawAxisY = applyDeadzone(pad.axes[1] ?? 0, 0.10);
  const stickThrottle = rawAxisY < 0 ? shapePedal(-rawAxisY, 0.0, 1.15) : 0;
  const stickBrake = rawAxisY > 0 ? shapePedal(rawAxisY, 0.0, 1.15) : 0;

  let throttle = 0;
  let brake = 0;
  let analogPedals = false;

  if (mode === 'triggers') {
    throttle = readAnalogTrigger(cal.throttleAxis, 7);
    brake = readAnalogTrigger(cal.brakeAxis, 6);
    analogPedals = true;
  } else if (mode === 'stick') {
    throttle = stickThrottle;
    brake = stickBrake;
    analogPedals = true;
  } else if (mode === 'pedals') {
    throttle = readInvertedPedalAxis(2);
    brake = pad.axes.length > 3 ? readInvertedPedalAxis(3) : readInvertedPedalAxis(1);
    analogPedals = true;
  } else {
    // 'auto':
    // - standard or 6+ axis or 8+ button dual-stick pads: triggers ONLY (never mix Stick Y!)
    // - simple single-stick joysticks (2-4 axes, < 8 buttons): fall back to Stick Y when triggers idle
    const trigThrottle = readAnalogTrigger(cal.throttleAxis, 7);
    const trigBrake = readAnalogTrigger(cal.brakeAxis, 6);
    const allowStickFallback = !isStandard && !hasSixPlusAxes && pad.buttons.length < 8;
    throttle = trigThrottle > 0.01 ? trigThrottle : allowStickFallback ? stickThrottle : 0;
    brake = trigBrake > 0.01 ? trigBrake : allowStickFallback ? stickBrake : 0;
    analogPedals = true;
  }

  let orbitX = 0;
  let orbitY = 0;
  if (hasSixPlusAxes && (cal.brakeAxis >= 0 || cal.throttleAxis >= 0)) {
    const orbitAxes = [2, 3, 4, 5].filter((idx) => idx !== cal.brakeAxis && idx !== cal.throttleAxis);
    if (orbitAxes.length >= 2) {
      orbitX = applyDeadzone(pad.axes[orbitAxes[0]] ?? 0, 0.12);
      orbitY = applyDeadzone(pad.axes[orbitAxes[1]] ?? 0, 0.12);
    }
  } else if (isStandard) {
    orbitX = applyDeadzone(pad.axes[2] ?? 0, 0.12);
    orbitY = applyDeadzone(pad.axes[3] ?? 0, 0.12);
  } else if (pad.axes.length >= 5) {
    orbitX = applyDeadzone(pad.axes[3] ?? 0, 0.12);
    orbitY = applyDeadzone(pad.axes[4] ?? 0, 0.12);
  }

  return { steer, throttle, brake, orbitX, orbitY, analogPedals };
}

export class InputController {
  private readonly keys = new Set<string>();
  private readonly pending: EdgeActions = {
    shiftUp: false,
    shiftDown: false,
    toggleAuto: false,
    cycleCamera: false,
    resetCar: false,
    toggleLights: false,
    toggleMode: false,
    toggleReplayPlay: false,
    cycleTrack: false,
    resetCamera: false,
    toggleMute: false,
    triggerStartup: false,
    toggleHood: false,
  };

  private smoothThrottle = 0;
  private smoothBrake = 0;
  private smoothSteer = 0;

  private touchThrottle = 0;
  private touchBrake = 0;
  private touchSteerLeft = 0;
  private touchSteerRight = 0;
  private touchWheelSteer = 0; // analog touchscreen wheel (-1 right .. +1 left)
  private touchWheelActive = false;
  private touchHandbrake = 0;
  private steeringLinearity = 1.45;

  private prevPadButtons: boolean[] = [];
  private activeGamepadId: string | null = null;
  private axisCal: AxisCalibrationState = createAxisCalibration();
  private pedalMode: GamepadPedalMode = 'auto';
  private lastPadDebug: GamepadAnalogDebug = {
    connected: false,
    id: '',
    mapping: '',
    steer: 0,
    throttle: 0,
    brake: 0,
    axesCount: 0,
    rawAxes: [],
  };
  private onGamepadChange?: (id: string | null) => void;

  private readonly onKeyDown = (e: KeyboardEvent): void => {
    const code = e.code;
    if (
      code === 'Space' ||
      code === 'ArrowUp' ||
      code === 'ArrowDown' ||
      code === 'ArrowLeft' ||
      code === 'ArrowRight'
    ) {
      e.preventDefault();
    }

    if (!this.keys.has(code)) {
      if (code === 'KeyE') this.pending.shiftUp = true;
      if (code === 'KeyQ') this.pending.shiftDown = true;
      if (code === 'KeyM') this.pending.toggleAuto = true;
      if (code === 'KeyC') this.pending.cycleCamera = true;
      if (code === 'KeyR') this.pending.resetCar = true;
      if (code === 'KeyH') this.pending.toggleLights = true;
      if (code === 'KeyT') this.pending.toggleMode = true;
      if (code === 'Space') this.pending.toggleReplayPlay = true;
      if (code === 'KeyL') this.pending.cycleTrack = true;
      if (code === 'KeyV') this.pending.resetCamera = true;
      if (code === 'KeyN') this.pending.toggleMute = true;
      if (code === 'KeyK') this.pending.triggerStartup = true;
      if (code === 'KeyO') this.pending.toggleHood = true;
    }

    this.keys.add(code);
  };

  private readonly onKeyUp = (e: KeyboardEvent): void => {
    this.keys.delete(e.code);
  };

  private readonly onBlur = (): void => {
    this.keys.clear();
    this.clearTouchInputs();
  };

  public setTouchAxis(
    control: 'throttle' | 'brake' | 'left' | 'right' | 'handbrake',
    value: number,
  ): void {
    const v = clamp(value, 0, 1);
    if (control === 'throttle') this.touchThrottle = v;
    else if (control === 'brake') this.touchBrake = v;
    else if (control === 'left') this.touchSteerLeft = v;
    else if (control === 'right') this.touchSteerRight = v;
    else if (control === 'handbrake') this.touchHandbrake = v;
  }

  public setTouchWheelSteer(value: number, active: boolean): void {
    this.touchWheelActive = active;
    this.touchWheelSteer = active ? clamp(value, -1, 1) : 0;
  }

  public setSteeringLinearity(exp: number): void {
    this.steeringLinearity = clamp(exp, 1.0, 2.5);
  }

  public clearTouchInputs(): void {
    this.touchThrottle = 0;
    this.touchBrake = 0;
    this.touchSteerLeft = 0;
    this.touchSteerRight = 0;
    this.touchWheelSteer = 0;
    this.touchWheelActive = false;
    this.touchHandbrake = 0;
  }

  public triggerAction(action: keyof EdgeActions): void {
    this.pending[action] = true;
  }

  public setGamepadPedalMode(mode: GamepadPedalMode): void {
    this.pedalMode = mode;
    this.axisCal = createAxisCalibration();
  }

  public getGamepadPedalMode(): GamepadPedalMode {
    return this.pedalMode;
  }

  public getGamepadDebug(): GamepadAnalogDebug {
    return this.lastPadDebug;
  }

  private readonly onPadConnected = (e: GamepadEvent): void => {
    this.activeGamepadId = e.gamepad.id;
    this.axisCal = createAxisCalibration();
    this.onGamepadChange?.(e.gamepad.id);
  };

  private readonly onPadDisconnected = (): void => {
    this.prevPadButtons = [];
    this.activeGamepadId = null;
    this.axisCal = createAxisCalibration();
    this.lastPadDebug = {
      connected: false,
      id: '',
      mapping: '',
      steer: 0,
      throttle: 0,
      brake: 0,
      axesCount: 0,
      rawAxes: [],
    };
    this.onGamepadChange?.(null);
  };

  constructor(onGamepadChange?: (id: string | null) => void) {
    this.onGamepadChange = onGamepadChange;
    window.addEventListener('keydown', this.onKeyDown);
    window.addEventListener('keyup', this.onKeyUp);
    window.addEventListener('blur', this.onBlur);
    window.addEventListener('gamepadconnected', this.onPadConnected);
    window.addEventListener('gamepaddisconnected', this.onPadDisconnected);
  }

  public dispose(): void {
    window.removeEventListener('keydown', this.onKeyDown);
    window.removeEventListener('keyup', this.onKeyUp);
    window.removeEventListener('blur', this.onBlur);
    window.removeEventListener('gamepadconnected', this.onPadConnected);
    window.removeEventListener('gamepaddisconnected', this.onPadDisconnected);
  }

  public consumeActions(): EdgeActions {
    const out = { ...this.pending };
    this.pending.shiftUp = false;
    this.pending.shiftDown = false;
    this.pending.toggleAuto = false;
    this.pending.cycleCamera = false;
    this.pending.resetCar = false;
    this.pending.toggleLights = false;
    this.pending.toggleMode = false;
    this.pending.toggleReplayPlay = false;
    this.pending.cycleTrack = false;
    this.pending.resetCamera = false;
    this.pending.toggleMute = false;
    this.pending.triggerStartup = false;
    this.pending.toggleHood = false;
    return out;
  }

  private getActiveGamepad(): Gamepad | null {
    if (typeof navigator === 'undefined' || typeof navigator.getGamepads !== 'function') {
      return null;
    }
    const pads = navigator.getGamepads();
    for (const p of pads) {
      if (p && p.connected) {
        if (this.activeGamepadId !== p.id) {
          this.activeGamepadId = p.id;
          this.axisCal = createAxisCalibration();
          this.onGamepadChange?.(p.id);
        }
        return p;
      }
    }
    if (this.activeGamepadId !== null) {
      this.activeGamepadId = null;
      this.axisCal = createAxisCalibration();
      this.onGamepadChange?.(null);
    }
    return null;
  }

  public sample(dt: number): ExtendedInput {
    // 1. Keyboard baseline
    const kbdThrottle = this.keys.has('KeyW') || this.keys.has('ArrowUp') ? 1 : 0;
    const kbdBrake = this.keys.has('KeyS') || this.keys.has('ArrowDown') ? 1 : 0;
    const left = this.keys.has('KeyA') || this.keys.has('ArrowLeft') ? 1 : 0;
    const right = this.keys.has('KeyD') || this.keys.has('ArrowRight') ? 1 : 0;
    const kbdSteer = left - right;
    const kbdHandbrake = this.keys.has('Space') ? 1 : 0;

    // 2. HTML5 Gamepad / Joystick polling (full analog triggers, stick Y, and pedals)
    let padThrottle = 0;
    let padBrake = 0;
    let padSteer = 0;
    let padHandbrake = 0;
    let cameraOrbitX = 0;
    let cameraOrbitY = 0;
    let gamepadActive = false;
    let useAnalogPedals = false;

    const pad = this.getActiveGamepad();
    if (pad) {
      gamepadActive = true;
      const isPressed = (idx: number) => Boolean(pad.buttons[idx]?.pressed);
      const justPressed = (idx: number) => isPressed(idx) && !this.prevPadButtons[idx];

      const decoded = decodeGamepadInput(pad, this.pedalMode, this.axisCal, this.steeringLinearity);
      padSteer = decoded.steer;
      padThrottle = decoded.throttle;
      padBrake = decoded.brake;
      cameraOrbitX = decoded.orbitX;
      cameraOrbitY = decoded.orbitY;
      useAnalogPedals = decoded.analogPedals && (padThrottle > 0.005 || padBrake > 0.005);

      if (pad.mapping === 'standard') {
        padHandbrake = isPressed(0) || isPressed(1) ? 1 : 0; // A / B
        if (justPressed(0)) this.pending.toggleReplayPlay = true;
        if (justPressed(4)) this.pending.shiftDown = true; // LB / L1
        if (justPressed(5)) this.pending.shiftUp = true; // RB / R1
        if (justPressed(2)) this.pending.toggleAuto = true; // X / Square
        if (justPressed(3)) this.pending.cycleCamera = true; // Y / Triangle
        if (justPressed(9)) this.pending.resetCar = true; // Start / Options
        if (justPressed(11)) this.pending.resetCamera = true; // R3
        if (justPressed(12)) this.pending.toggleLights = true; // D-pad Up
        if (justPressed(14)) this.pending.toggleMode = true; // D-pad Left
        if (justPressed(15)) this.pending.cycleTrack = true; // D-pad Right
      } else {
        padHandbrake = isPressed(0) ? 1 : 0;
        if (justPressed(2) || justPressed(4)) this.pending.shiftDown = true;
        if (justPressed(3) || justPressed(5)) this.pending.shiftUp = true;
        if (justPressed(1)) this.pending.cycleCamera = true;
        if (justPressed(6) || justPressed(8)) this.pending.resetCar = true;
      }

      this.lastPadDebug = {
        connected: true,
        id: pad.id,
        mapping: pad.mapping || 'generic',
        steer: padSteer,
        throttle: padThrottle,
        brake: padBrake,
        axesCount: pad.axes.length,
        rawAxes: pad.axes.map((v) => v ?? 0),
      };
      this.prevPadButtons = pad.buttons.map((b) => b.pressed);
    } else {
      this.lastPadDebug = {
        connected: false,
        id: '',
        mapping: '',
        steer: 0,
        throttle: 0,
        brake: 0,
        axesCount: 0,
        rawAxes: [],
      };
    }

    const touchBtnSteer = this.touchSteerLeft - this.touchSteerRight;
    const wheelExp = this.steeringLinearity;
    const shapedWheelSteer =
      Math.sign(this.touchWheelSteer) * Math.pow(Math.abs(this.touchWheelSteer), Math.max(1.0, wheelExp * 0.85));
    const touchSteer = this.touchWheelActive ? shapedWheelSteer : touchBtnSteer;
    const rawThrottle = Math.max(kbdThrottle, padThrottle, this.touchThrottle);
    const rawBrake = Math.max(kbdBrake, padBrake, this.touchBrake);
    const rawSteer =
      Math.abs(padSteer) > 0.01 ? padSteer : Math.abs(touchSteer) > 0.001 ? touchSteer : kbdSteer;
    const handbrake = Math.max(kbdHandbrake, padHandbrake, this.touchHandbrake);

    // Responsive tracking on analog joystick/touch-wheel, gentle ramp on digital keys/buttons
    const analogThr = useAnalogPedals && padThrottle >= kbdThrottle && padThrottle >= this.touchThrottle;
    const analogBrk = useAnalogPedals && padBrake >= kbdBrake && padBrake >= this.touchBrake;
    const thrRate = analogThr ? 30.0 : rawThrottle > this.smoothThrottle ? 9.0 : 12.0;
    const brkRate = analogBrk ? 30.0 : rawBrake > this.smoothBrake ? 10.0 : 14.0;
    const isAnalogSteer = (gamepadActive && Math.abs(padSteer) > 0.01) || this.touchWheelActive;
    const strRate = isAnalogSteer ? 14.5 : Math.abs(rawSteer) > 0.01 ? 5.5 : 10.0;

    this.smoothThrottle += (rawThrottle - this.smoothThrottle) * (1 - Math.exp(-thrRate * dt));
    this.smoothBrake += (rawBrake - this.smoothBrake) * (1 - Math.exp(-brkRate * dt));
    this.smoothSteer += (rawSteer - this.smoothSteer) * (1 - Math.exp(-strRate * dt));

    return {
      throttle: this.smoothThrottle,
      brake: this.smoothBrake,
      steer: this.smoothSteer,
      handbrake,
      cameraOrbitX,
      cameraOrbitY,
      gamepadActive,
    };
  }
}
