import type { VehicleTelemetry } from '../vehicle/VehicleDynamics.ts';
import { assetUrl } from '../utils/assets.ts';

interface AudioManifest {
  sampleRate: number;
  clips: {
    startup: { url: string };
    idle: { url: string; refRpm: number };
    mid: { url: string; refRpm: number };
    high: { url: string; refRpm: number };
  };
}

interface LoopLayer {
  src: AudioBufferSourceNode;
  gain: GainNode;
  refRpm: number;
}

function clamp(v: number, min: number, max: number): number {
  return v < min ? min : v > max ? max : v;
}

/**
 * Distortion-free WebAudio sound engine driven by clean RMS-normalized Mk5 GLI recordings
 * through a DynamicsCompressorNode soft limiter, layered with K03 spool whistle, BOV whoosh,
 * tire scrub, and highway wind rush.
 */
export class SoundEngine {
  private ctx: AudioContext | null = null;
  private masterGain: GainNode | null = null;
  private limiter: DynamicsCompressorNode | null = null;
  private exhaustFilter: BiquadFilterNode | null = null;
  private layers: { idle?: LoopLayer; mid?: LoopLayer; high?: LoopLayer } = {};
  private buffers: {
    startup?: AudioBuffer;
    idle?: AudioBuffer;
    mid?: AudioBuffer;
    high?: AudioBuffer;
  } = {};
  private manifest: AudioManifest | null = null;

  private noiseBuffer: AudioBuffer | null = null;
  private turboGain: GainNode | null = null;
  private turboFilter: BiquadFilterNode | null = null;
  private turboOsc: OscillatorNode | null = null;
  private turboOscGain: GainNode | null = null;
  private tireGain: GainNode | null = null;
  private tireFilter: BiquadFilterNode | null = null;
  private windGain: GainNode | null = null;
  private windFilter: BiquadFilterNode | null = null;

  private muted = false;
  private unlocked = false; // graph initialized
  private running = false;  // AudioContext state === 'running'
  private startupPlayed = false;
  private initializing = false;
  private prevBoostPsi = -9;
  private prevShifting = false;
  private lastBovMs = 0;
  private lastDsgPopMs = 0;
  private onStateChange?: (unlocked: boolean, muted: boolean) => void;

  constructor(onStateChange?: (unlocked: boolean, muted: boolean) => void) {
    this.onStateChange = onStateChange;
    window.addEventListener('pointerdown', this.unlockHandler);
    window.addEventListener('keydown', this.unlockHandler);
    window.addEventListener('touchstart', this.unlockHandler);
    // Sound ON by default: initialize immediately and play if browser autoplay allows
    void this.enable();
  }

  private removeGestureListeners(): void {
    window.removeEventListener('pointerdown', this.unlockHandler);
    window.removeEventListener('keydown', this.unlockHandler);
    window.removeEventListener('touchstart', this.unlockHandler);
  }

  private readonly unlockHandler = (): void => {
    void this.resumeOnGesture();
  };

  public isUnlocked(): boolean {
    return this.running;
  }

  public isMuted(): boolean {
    return this.muted;
  }

  public resumeOnGesture(): void {
    if (!this.unlocked && !this.initializing) {
      void this.enable();
      return;
    }
    if (this.ctx && this.ctx.state === 'suspended') {
      void this.ctx
        .resume()
        .then(() => {
          this.syncRunningState();
        })
        .catch(() => {
          // Browser may still require a direct click/key gesture
        });
    }
  }

  private syncRunningState(): void {
    if (!this.ctx) return;
    const isNowRunning = this.ctx.state === 'running';
    if (isNowRunning === this.running) return;
    this.running = isNowRunning;
    if (isNowRunning) {
      this.removeGestureListeners();
      if (!this.startupPlayed && this.unlocked && this.buffers.startup) {
        this.startupPlayed = true;
        this.triggerStartup();
      }
    }
    this.onStateChange?.(this.running, this.muted);
  }

  public async enable(): Promise<void> {
    if (this.unlocked || this.initializing) {
      if (this.ctx && this.ctx.state === 'suspended') {
        await this.ctx.resume().catch(() => {});
        this.syncRunningState();
      }
      return;
    }
    this.initializing = true;

    try {
      const AudioCtx = window.AudioContext || (window as unknown as { webkitAudioContext: typeof AudioContext }).webkitAudioContext;
      const ctx = new AudioCtx();
      this.ctx = ctx;
      ctx.onstatechange = () => this.syncRunningState();

      // Soft limiter prevents digital clipping across summed RPM layers + FX
      const limiter = ctx.createDynamicsCompressor();
      limiter.threshold.value = -10;
      limiter.knee.value = 14;
      limiter.ratio.value = 8;
      limiter.attack.value = 0.003;
      limiter.release.value = 0.08;
      this.limiter = limiter;

      const master = ctx.createGain();
      master.gain.value = this.muted ? 0.0 : 0.78;
      limiter.connect(master);
      master.connect(ctx.destination);
      this.masterGain = master;

      const exhFilter = ctx.createBiquadFilter();
      exhFilter.type = 'lowpass';
      exhFilter.frequency.value = 1100;
      exhFilter.Q.value = 0.7; // gentle roll-off, no harsh resonant peak
      exhFilter.connect(limiter);
      this.exhaustFilter = exhFilter;

      const len = ctx.sampleRate * 2;
      const nbuf = ctx.createBuffer(1, len, ctx.sampleRate);
      const nd = nbuf.getChannelData(0);
      for (let i = 0; i < len; i++) nd[i] = Math.random() * 2 - 1;
      this.noiseBuffer = nbuf;

      this.setupFxLayers(ctx, limiter);

      const loaded = await this.loadRealClips(ctx);
      if (loaded) {
        this.startLoopLayers(ctx, exhFilter);
      } else {
        this.startFallbackOscillator(ctx, exhFilter);
      }

      this.unlocked = true;
      await ctx.resume().catch(() => {});
      this.running = ctx.state === 'running';
      if (this.running) {
        this.removeGestureListeners();
        if (!this.startupPlayed && loaded) {
          this.startupPlayed = true;
          this.triggerStartup();
        }
      }
      this.onStateChange?.(this.running, this.muted);
    } catch (err) {
      console.warn('Audio initialization failed:', err);
    } finally {
      this.initializing = false;
    }
  }

  public toggleMute(): boolean {
    if (!this.running) {
      this.muted = false;
      this.resumeOnGesture();
      if (this.masterGain && this.ctx) {
        this.masterGain.gain.setTargetAtTime(0.78, this.ctx.currentTime, 0.05);
      }
      this.onStateChange?.(this.running, this.muted);
      return false;
    }
    this.muted = !this.muted;
    if (this.masterGain && this.ctx) {
      this.masterGain.gain.setTargetAtTime(this.muted ? 0.0 : 0.78, this.ctx.currentTime, 0.05);
    }
    this.onStateChange?.(this.running, this.muted);
    return this.muted;
  }

  public triggerStartup(): void {
    if (!this.ctx || !this.limiter || !this.buffers.startup || this.muted) return;
    const src = this.ctx.createBufferSource();
    src.buffer = this.buffers.startup;
    const g = this.ctx.createGain();
    g.gain.value = 0.55;
    src.connect(g);
    g.connect(this.limiter);
    src.start();
  }

  private async loadRealClips(ctx: AudioContext): Promise<boolean> {
    try {
      const res = await fetch(assetUrl('audio/audio_manifest.json'));
      if (!res.ok) return false;
      this.manifest = (await res.json()) as AudioManifest;

      const decode = async (url: string): Promise<AudioBuffer> => {
        const r = await fetch(assetUrl(url));
        const ab = await r.arrayBuffer();
        return ctx.decodeAudioData(ab);
      };

      const [startup, idle, mid, high] = await Promise.all([
        decode(this.manifest.clips.startup.url),
        decode(this.manifest.clips.idle.url),
        decode(this.manifest.clips.mid.url),
        decode(this.manifest.clips.high.url),
      ]);
      this.buffers = { startup, idle, mid, high };
      return true;
    } catch (err) {
      console.warn('Could not load recorded GLI audio clips, falling back to synth.', err);
      return false;
    }
  }

  private startLoopLayers(ctx: AudioContext, dest: AudioNode): void {
    if (!this.manifest) return;
    const makeLayer = (buf: AudioBuffer | undefined, refRpm: number): LoopLayer | undefined => {
      if (!buf) return undefined;
      const src = ctx.createBufferSource();
      src.buffer = buf;
      src.loop = true;
      const gain = ctx.createGain();
      gain.gain.value = 0.001;
      src.connect(gain);
      gain.connect(dest);
      src.start();
      return { src, gain, refRpm };
    };

    this.layers.idle = makeLayer(this.buffers.idle, this.manifest.clips.idle.refRpm || 800);
    this.layers.mid = makeLayer(this.buffers.mid, this.manifest.clips.mid.refRpm || 3200);
    this.layers.high = makeLayer(this.buffers.high, this.manifest.clips.high.refRpm || 5100);
  }

  private startFallbackOscillator(ctx: AudioContext, dest: AudioNode): void {
    const osc = ctx.createOscillator();
    osc.type = 'sawtooth';
    osc.frequency.value = 54;
    const g = ctx.createGain();
    g.gain.value = 0.12;
    osc.connect(g);
    g.connect(dest);
    osc.start();
    this.layers.idle = {
      src: osc as unknown as AudioBufferSourceNode,
      gain: g,
      refRpm: 800,
    };
  }

  private setupFxLayers(ctx: AudioContext, dest: AudioNode): void {
    if (!this.noiseBuffer) return;

    // 1. Subtle K03 turbo spool whistle
    const turboNoise = ctx.createBufferSource();
    turboNoise.buffer = this.noiseBuffer;
    turboNoise.loop = true;
    const turboFilter = ctx.createBiquadFilter();
    turboFilter.type = 'bandpass';
    turboFilter.frequency.value = 2600;
    turboFilter.Q.value = 9.0;
    const turboGain = ctx.createGain();
    turboGain.gain.value = 0;
    turboNoise.connect(turboFilter);
    turboFilter.connect(turboGain);
    turboGain.connect(dest);
    turboNoise.start();
    this.turboFilter = turboFilter;
    this.turboGain = turboGain;

    const turboOsc = ctx.createOscillator();
    turboOsc.type = 'sine';
    turboOsc.frequency.value = 2700;
    const turboOscGain = ctx.createGain();
    turboOscGain.gain.value = 0;
    turboOsc.connect(turboOscGain);
    turboOscGain.connect(dest);
    turboOsc.start();
    this.turboOsc = turboOsc;
    this.turboOscGain = turboOscGain;

    // 2. Tire scrub / screech
    const tireNoise = ctx.createBufferSource();
    tireNoise.buffer = this.noiseBuffer;
    tireNoise.loop = true;
    const tireFilter = ctx.createBiquadFilter();
    tireFilter.type = 'bandpass';
    tireFilter.frequency.value = 1120;
    tireFilter.Q.value = 4.5;
    const tireGain = ctx.createGain();
    tireGain.gain.value = 0;
    tireNoise.connect(tireFilter);
    tireFilter.connect(tireGain);
    tireGain.connect(dest);
    tireNoise.start();
    this.tireFilter = tireFilter;
    this.tireGain = tireGain;

    // 3. Highway wind / road rush
    const windNoise = ctx.createBufferSource();
    windNoise.buffer = this.noiseBuffer;
    windNoise.loop = true;
    const windFilter = ctx.createBiquadFilter();
    windFilter.type = 'bandpass';
    windFilter.frequency.value = 400;
    windFilter.Q.value = 0.65;
    const windGain = ctx.createGain();
    windGain.gain.value = 0;
    windNoise.connect(windFilter);
    windFilter.connect(windGain);
    windGain.connect(dest);
    windNoise.start();
    this.windFilter = windFilter;
    this.windGain = windGain;
  }

  private playBovWhoosh(strength: number): void {
    if (!this.ctx || !this.limiter || !this.noiseBuffer || this.muted) return;
    const now = performance.now();
    if (now - this.lastBovMs < 420) return;
    this.lastBovMs = now;

    const t0 = this.ctx.currentTime;
    const src = this.ctx.createBufferSource();
    src.buffer = this.noiseBuffer;

    const bp = this.ctx.createBiquadFilter();
    bp.type = 'bandpass';
    bp.frequency.setValueAtTime(3000 + strength * 900, t0);
    bp.frequency.exponentialRampToValueAtTime(880, t0 + 0.32);
    bp.Q.value = 2.6;

    const gain = this.ctx.createGain();
    const peak = clamp(0.06 + strength * 0.1, 0.06, 0.16);
    gain.gain.setValueAtTime(0.001, t0);
    gain.gain.linearRampToValueAtTime(peak, t0 + 0.03);
    gain.gain.exponentialRampToValueAtTime(0.001, t0 + 0.34);

    src.connect(bp);
    bp.connect(gain);
    gain.connect(this.limiter);
    src.start(t0);
    src.stop(t0 + 0.38);
  }

  private playDsgPop(strength: number): void {
    if (!this.ctx || !this.limiter || !this.noiseBuffer || this.muted) return;
    const now = performance.now();
    if (now - this.lastDsgPopMs < 180) return;
    this.lastDsgPopMs = now;

    const t0 = this.ctx.currentTime;
    const src = this.ctx.createBufferSource();
    src.buffer = this.noiseBuffer;

    const bp = this.ctx.createBiquadFilter();
    bp.type = 'bandpass';
    bp.frequency.setValueAtTime(240 + strength * 120, t0);
    bp.frequency.exponentialRampToValueAtTime(110, t0 + 0.09);
    bp.Q.value = 1.9;

    const gain = this.ctx.createGain();
    const peak = clamp(0.14 + strength * 0.14, 0.14, 0.28);
    gain.gain.setValueAtTime(0.001, t0);
    gain.gain.linearRampToValueAtTime(peak, t0 + 0.01);
    gain.gain.exponentialRampToValueAtTime(0.001, t0 + 0.105);

    src.connect(bp);
    bp.connect(gain);
    gain.connect(this.limiter);
    src.start(t0);
    src.stop(t0 + 0.12);
  }

  public update(_dt: number, t: VehicleTelemetry): void {
    if (!this.unlocked || !this.ctx || !this.exhaustFilter) return;
    const now = this.ctx.currentTime;
    const rpm = Math.max(600, t.rpm);
    const load = clamp(t.throttle, 0, 1);

    // Smooth lowpass filter avoids harsh top-end rasp at high RPM
    const cutoff = 650 + (rpm / 8000) * 1650 + load * 900;
    this.exhaustFilter.frequency.setTargetAtTime(clamp(cutoff, 550, 3200), now, 0.08);

    // Equal-power crossfade across idle (800-2400), mid (1800-4600), and high (3800-8000)
    const idleLin = clamp(1 - (rpm - 1100) / 1300, 0, 1);
    const midUp = clamp((rpm - 1700) / 900, 0, 1);
    const midDn = clamp(1 - (rpm - 3900) / 1400, 0, 1);
    const midLin = Math.min(midUp, midDn);
    const highLin = clamp((rpm - 3600) / 1600, 0, 1);

    const idleW = Math.sqrt(idleLin);
    const midW = Math.sqrt(midLin);
    const highW = Math.sqrt(highLin);
    const loadVol = 0.52 + load * 0.48;

    if (this.layers.idle) {
      if (this.layers.idle.src.playbackRate) {
        this.layers.idle.src.playbackRate.setTargetAtTime(
          clamp(rpm / this.layers.idle.refRpm, 0.72, 1.65),
          now,
          0.06,
        );
      }
      this.layers.idle.gain.gain.setTargetAtTime(idleW * (0.48 + load * 0.14), now, 0.07);
    }
    if (this.layers.mid) {
      this.layers.mid.src.playbackRate.setTargetAtTime(
        clamp(rpm / this.layers.mid.refRpm, 0.6, 1.6),
        now,
        0.06,
      );
      this.layers.mid.gain.gain.setTargetAtTime(midW * 0.58 * loadVol, now, 0.07);
    }
    if (this.layers.high) {
      this.layers.high.src.playbackRate.setTargetAtTime(
        clamp(rpm / this.layers.high.refRpm, 0.62, 1.62),
        now,
        0.06,
      );
      this.layers.high.gain.gain.setTargetAtTime(highW * 0.62 * loadVol, now, 0.07);
    }

    // Crisp but restrained K03 turbo spool whistle above +1.5 PSI
    const posBoost = Math.max(0, t.boostPsi);
    if (this.turboGain && this.turboFilter && this.turboOsc && this.turboOscGain) {
      const spool = clamp((posBoost - 1.5) / 18.0, 0, 1);
      const whistleFreq = 2200 + spool * 2600 + (rpm / 8000) * 450;
      this.turboFilter.frequency.setTargetAtTime(whistleFreq, now, 0.08);
      this.turboGain.gain.setTargetAtTime(spool * 0.045 * (0.35 + 0.65 * load), now, 0.06);
      this.turboOsc.frequency.setTargetAtTime(whistleFreq * 1.04, now, 0.08);
      this.turboOscGain.gain.setTargetAtTime(spool * 0.008 * load, now, 0.06);
    }

    const isDsg = t.transmissionType === 'dsg';
    if (isDsg && t.shifting && !this.prevShifting && t.throttle > 0.45 && t.gear >= 1) {
      this.playDsgPop(clamp(Math.max(0, t.boostPsi) / 16.0, 0.25, 1.0));
    }
    const boostDrop = this.prevBoostPsi - t.boostPsi;
    if (
      this.prevBoostPsi > 5.0 &&
      (boostDrop > 2.4 || (!isDsg && t.shifting && this.prevBoostPsi > 6.5))
    ) {
      this.playBovWhoosh(clamp(this.prevBoostPsi / 18.0, 0.25, 1.0));
    }
    this.prevBoostPsi = t.boostPsi;
    this.prevShifting = t.shifting;

    if (this.tireGain && this.tireFilter) {
      const maxSlip = Math.max(
        t.wheels.FL.slipRatio,
        t.wheels.FR.slipRatio,
        t.wheels.RL.slipRatio,
        t.wheels.RR.slipRatio,
      );
      const speedGate = clamp((t.speedMs - 3.0) / 8.0, 0, 1);
      const screech = clamp((maxSlip - 0.45) / 0.55, 0, 1) * speedGate;
      this.tireFilter.frequency.setTargetAtTime(980 + screech * 380 + Math.min(180, t.speedMs * 3.5), now, 0.05);
      this.tireGain.gain.setTargetAtTime(screech * 0.11, now, 0.05);
    }

    if (this.windGain && this.windFilter) {
      const windLevel = clamp((t.speedMs - 6.0) / 38.0, 0, 1);
      this.windFilter.frequency.setTargetAtTime(280 + windLevel * 520, now, 0.12);
      this.windGain.gain.setTargetAtTime(windLevel * windLevel * 0.09, now, 0.12);
    }
  }
}
