/**
 * Optional WebHID Force Feedback driver for Logitech G29 / G27 / G25 / DFGT / G920 / G923.
 *
 * Uses the classic 7-byte Logitech HID force-feedback output report protocol (Report ID 0x00):
 *  - 0xF5: disable default hardware autocenter spring
 *  - 0xF3: stop all active force slots
 *  - 0xFE 0x0D k1 k2 clip: configure hardware autocenter spring curve & saturation
 *  - 0x14: enable hardware autocenter spring
 *  - 0x11 0x00 mag 0x80: dynamic constant force (0x00 max left .. 0x80 zero .. 0xFF max right)
 *
 * Gracefully degrades on browsers without WebHID (Firefox/Safari) and keeps DOM optional
 * so computeFfbTorque() / encodeLogitech* helpers can be unit-tested headless in Node.
 */

export interface FfbSettings {
  strength: number; // 0..1 overall dynamic FFB strength
  centerSpring: number; // 0..1 return-to-center spring strength
  invert: boolean; // flip torque polarity if wheel pushes away from center
}

export interface FfbTelemetryInput {
  steerNorm: number; // -1 (right) .. +1 (left), matches VehicleInput.steer
  steerVelNorm: number; // d(steerNorm)/dt in units/s (for anti-oscillation damping)
  speedMs: number; // vehicle speed m/s
  latG: number; // lateral acceleration in g (+left)
  frontGrounded: boolean; // false when airborne -> unload steering rack
}

export const LOGITECH_VENDOR_ID = 0x046d;

export const LOGITECH_WHEEL_FILTERS: Array<{ vendorId: number; productId: number }> = [
  { vendorId: LOGITECH_VENDOR_ID, productId: 0xc24f }, // G29 (PS3/PC native)
  { vendorId: LOGITECH_VENDOR_ID, productId: 0xc260 }, // G29 (alt PID)
  { vendorId: LOGITECH_VENDOR_ID, productId: 0xc262 }, // G920
  { vendorId: LOGITECH_VENDOR_ID, productId: 0xc266 }, // G923 (PS)
  { vendorId: LOGITECH_VENDOR_ID, productId: 0xc26e }, // G923 (Xbox)
  { vendorId: LOGITECH_VENDOR_ID, productId: 0xc29b }, // G27
  { vendorId: LOGITECH_VENDOR_ID, productId: 0xc299 }, // G25
  { vendorId: LOGITECH_VENDOR_ID, productId: 0xc29a }, // DFGT
  { vendorId: LOGITECH_VENDOR_ID, productId: 0xc298 }, // Driving Force Pro
];

function clamp(v: number, min: number, max: number): number {
  return v < min ? min : v > max ? max : v;
}

/**
 * Pure helper computing normalized return-to-center + self-aligning + damped torque (-1..+1).
 * Positive torque pushes the wheel clockwise (right); negative pushes counter-clockwise (left).
 * Since steerNorm > 0 means turned LEFT, return-to-center produces POSITIVE torque to pull RIGHT.
 */
export function computeFfbTorque(input: FfbTelemetryInput, settings: FfbSettings): number {
  const strength = clamp(settings.strength, 0, 1);
  const spring = clamp(settings.centerSpring, 0, 1);
  if (strength <= 0.001 && spring <= 0.001) return 0;

  // Real caster self-aligning torque is 0 at a full stop (<= 0.5 m/s) and builds smoothly to ~36 mph (16 m/s)
  const moveRamp = clamp((input.speedMs - 0.5) / 15.5, 0, 1);
  const speedScale = input.frontGrounded ? moveRamp * moveRamp * (3 - 2 * moveRamp) : 0; // smoothstep 0..1

  // 1. Return-to-center spring (0 when parked so the wheel stays where you leave it!)
  const centerTorque = input.steerNorm * spring * speedScale;

  // 2. Viscous damping (subtle tire-scrub weight when stopped, stronger anti-oscillation while rolling)
  const dampGain = input.frontGrounded
    ? clamp(0.08 + (0.06 + 0.14 * spring) * speedScale, 0.08, 0.28)
    : 0.05;
  const dampTorque = clamp(input.steerVelNorm * dampGain, -0.35, 0.35);

  // 3. Speed-weighted self-aligning torque from lateral grip (smooth fade-in above 1 m/s to avoid low-speed chatter)
  const alignRamp = clamp((input.speedMs - 1.0) / 9.5, 0, 1);
  const alignScale = alignRamp * alignRamp * (3 - 2 * alignRamp);
  const alignTorque = input.frontGrounded
    ? clamp(input.latG * 0.18 * strength * alignScale, -0.35, 0.35)
    : 0;

  const raw = clamp(centerTorque + dampTorque + alignTorque, -1, 1);
  const scaled = clamp(raw * (0.35 + 0.65 * Math.max(strength, spring)), -1, 1);
  return settings.invert ? -scaled : scaled;
}

/** Encodes classic Logitech 7-byte constant-force report (0x11): 0x00=max left, 0x80=zero, 0xFF=max right. */
export function encodeLogitechConstantForce(torque: number): Uint8Array {
  const mag = clamp(Math.round(128 + clamp(torque, -1, 1) * 127), 0, 255);
  return new Uint8Array([0x11, 0x00, mag, 0x80, 0x00, 0x00, 0x00]);
}

/** Encodes Logitech 7-byte hardware autocenter spring config (0xFE 0x0D). */
export function encodeLogitechSpringConfig(strength01: number): Uint8Array {
  const s = clamp(strength01, 0, 1);
  const clip = Math.round(s * 255);
  // Moderate progressive curve (k1=0x03..0x07, k2=0x03..0x07) feels natural and avoids center notch
  const k = clamp(Math.round(s * 7), 1, 7);
  return new Uint8Array([0xfe, 0x0d, k, k, clip, 0x00, 0x00]);
}

// Minimal local WebHID types so tsc --noEmit passes without adding @types/w3c-web-hid
interface HidDeviceLike {
  opened: boolean;
  productName: string;
  vendorId: number;
  productId: number;
  open(): Promise<void>;
  close(): Promise<void>;
  sendReport(reportId: number, data: BufferSource): Promise<void>;
}

interface NavigatorHidLike {
  hid?: {
    requestDevice(options: {
      filters: Array<{ vendorId: number; productId?: number }>;
    }): Promise<HidDeviceLike[]>;
    addEventListener(type: 'disconnect', listener: (ev: { device: HidDeviceLike }) => void): void;
  };
}

export class ForceFeedbackController {
  private device: HidDeviceLike | null = null;
  private reportId = 0x00;
  private lastSendMs = 0;
  private lastMag = 128;
  private sending = false;
  private lastSteerNorm = 0;
  private steerVelFiltered = 0;
  private latGFiltered = 0;
  private speedFiltered = 0;
  private smoothTorque = 0;
  private status = 'Not connected — click Enable FFB (Chrome/Edge)';
  private onStatus?: (status: string, connected: boolean) => void;
  private settings: FfbSettings = {
    strength: 0.55,
    centerSpring: 0.50,
    invert: false,
  };

  private readonly onUnload = (): void => {
    void this.disconnect();
  };

  constructor(onStatus?: (status: string, connected: boolean) => void) {
    this.onStatus = onStatus;
    if (typeof window !== 'undefined') {
      window.addEventListener('beforeunload', this.onUnload);
      window.addEventListener('pagehide', this.onUnload);
    }
    const nav = (typeof navigator !== 'undefined' ? navigator : null) as NavigatorHidLike | null;
    nav?.hid?.addEventListener('disconnect', (ev) => {
      if (this.device && ev.device === this.device) {
        this.device = null;
        this.smoothTorque = 0;
        this.setStatus('Wheel disconnected', false);
      }
    });
  }

  public isSupported(): boolean {
    return typeof navigator !== 'undefined' && Boolean((navigator as NavigatorHidLike).hid);
  }

  public isConnected(): boolean {
    return Boolean(this.device && this.device.opened);
  }

  public getStatus(): string {
    return this.status;
  }

  public getSettings(): FfbSettings {
    return { ...this.settings };
  }

  public setSettings(partial: Partial<FfbSettings>): void {
    this.settings = {
      strength: partial.strength !== undefined ? clamp(partial.strength, 0, 1) : this.settings.strength,
      centerSpring:
        partial.centerSpring !== undefined ? clamp(partial.centerSpring, 0, 1) : this.settings.centerSpring,
      invert: partial.invert !== undefined ? Boolean(partial.invert) : this.settings.invert,
    };
  }

  private setStatus(msg: string, connected: boolean): void {
    this.status = msg;
    this.onStatus?.(msg, connected);
  }

  private async sendRaw(bytes: Uint8Array): Promise<void> {
    if (!this.device || !this.device.opened) return;
    await this.device.sendReport(this.reportId, bytes as BufferSource);
  }

  public async connect(): Promise<boolean> {
    const nav = (typeof navigator !== 'undefined' ? navigator : null) as NavigatorHidLike | null;
    if (!nav?.hid) {
      this.setStatus('WebHID unavailable — use Chrome or Edge for G29 FFB', false);
      return false;
    }

    try {
      const devices = await nav.hid.requestDevice({ filters: LOGITECH_WHEEL_FILTERS });
      if (!devices || devices.length === 0) {
        this.setStatus('No wheel selected', false);
        return false;
      }
      const dev = devices[0];
      if (!dev.opened) {
        await dev.open();
      }
      this.device = dev;
      this.lastMag = 128;
      this.smoothTorque = 0;
      this.latGFiltered = 0;
      this.speedFiltered = 0;

      // Keep hardware autocenter spring permanently OFF (0xF5) so we never toggle/click gears on decel;
      // the continuous 100 Hz 0x11 constant-force stream provides smooth 8-bit return-to-center down to 0.
      await this.sendRaw(new Uint8Array([0xf3, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]));
      await this.sendRaw(new Uint8Array([0xf5, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]));

      const label = dev.productName || `Logitech 0x${dev.productId.toString(16)}`;
      this.setStatus(`FFB active: ${label}`, true);
      return true;
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      if (/access|permission|security|open/i.test(msg)) {
        this.setStatus('Blocked opening G29 HID (Linux needs hidraw udev permission)', false);
      } else {
        this.setStatus(`FFB error: ${msg.slice(0, 60)}`, false);
      }
      return false;
    }
  }

  public async disconnect(): Promise<void> {
    if (!this.device) return;
    const dev = this.device;
    this.device = null;
    this.smoothTorque = 0;
    try {
      if (dev.opened) {
        await dev.sendReport(this.reportId, new Uint8Array([0xf3, 0, 0, 0, 0, 0, 0]));
        await dev.sendReport(this.reportId, new Uint8Array([0xf5, 0, 0, 0, 0, 0, 0]));
        await dev.close();
      }
    } catch {
      // Best-effort safe release
    }
    this.setStatus('FFB stopped — click Enable FFB to reconnect', false);
  }

  /**
   * Call once per animation frame with current wheel angle & vehicle state.
   * Uses continuous ~100 Hz 1-LSB constant-force updates (no 0xF5/0x14 hardware spring toggling)
   * with low-pass + slew-rate smoothing to eliminate gear-backlash clicking during braking/stops.
   */
  public update(
    dt: number,
    steerNorm: number,
    speedMs: number,
    latG: number,
    frontGrounded: boolean,
  ): void {
    const safeDt = Math.max(0.002, Math.min(0.1, dt));
    const rawVel = (steerNorm - this.lastSteerNorm) / safeDt;
    this.lastSteerNorm = steerNorm;
    this.steerVelFiltered += (rawVel - this.steerVelFiltered) * (1 - Math.exp(-14 * safeDt));
    this.latGFiltered += (latG - this.latGFiltered) * (1 - Math.exp(-12 * safeDt));
    this.speedFiltered += (speedMs - this.speedFiltered) * (1 - Math.exp(-10 * safeDt));

    const targetTorque = computeFfbTorque(
      {
        steerNorm,
        steerVelNorm: this.steerVelFiltered,
        speedMs: this.speedFiltered,
        latG: this.latGFiltered,
        frontGrounded,
      },
      this.settings,
    );

    // Smooth + slew-rate limit final torque so sudden changes never slap helical gear backlash
    const alpha = 1 - Math.exp(-26 * safeDt);
    const lpfTorque = this.smoothTorque + (targetTorque - this.smoothTorque) * alpha;
    const maxStep = 3.2 * safeDt;
    this.smoothTorque = clamp(lpfTorque, this.smoothTorque - maxStep, this.smoothTorque + maxStep);
    if (Math.abs(this.smoothTorque) < 0.004 && Math.abs(targetTorque) < 0.004) {
      this.smoothTorque = 0;
    }

    if (!this.isConnected() || this.sending) return;

    const now = typeof performance !== 'undefined' ? performance.now() : Date.now();
    if (now - this.lastSendMs < 10) return;

    const mag = clamp(Math.round(128 + this.smoothTorque * 127), 0, 255);
    if (mag === this.lastMag) return;

    this.lastSendMs = now;
    this.lastMag = mag;
    this.sending = true;
    this.sendRaw(encodeLogitechConstantForce(this.smoothTorque))
      .catch(() => {
        // Device may have unplugged or slept; disconnect listener handles UI
      })
      .finally(() => {
        this.sending = false;
      });
  }

  public dispose(): void {
    if (typeof window !== 'undefined') {
      window.removeEventListener('beforeunload', this.onUnload);
      window.removeEventListener('pagehide', this.onUnload);
    }
    void this.disconnect();
  }
}
