use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use rsbinder::{BinderResult, Strong};

use crate::effects::EffectLibrary;
use crate::gen::android::hardware::vibrator::Braking::Braking;
use crate::gen::android::hardware::vibrator::CompositeEffect::CompositeEffect;
use crate::gen::android::hardware::vibrator::CompositePrimitive::CompositePrimitive;
use crate::gen::android::hardware::vibrator::CompositePwleV2::CompositePwleV2;
use crate::gen::android::hardware::vibrator::Effect::Effect;
use crate::gen::android::hardware::vibrator::EffectStrength::EffectStrength;
use crate::gen::android::hardware::vibrator::FrequencyAccelerationMapEntry::FrequencyAccelerationMapEntry as FontMatrixEntry;
use crate::gen::android::hardware::vibrator::IVibrator::IVibrator;
use crate::gen::android::hardware::vibrator::IVibratorCallback::IVibratorCallback;
use crate::gen::android::hardware::vibrator::PrimitivePwle::PrimitivePwle;
use crate::gen::android::hardware::vibrator::VendorEffect::VendorEffect;
use crate::gen_oplus::vendor::aac::hardware::richtap::vibrator::IRichtapCallback::IRichtapCallback;
use crate::motor::Motor;
use crate::synth;
use crate::{alogd, aloge};

const CAP_ON_CALLBACK: i32 = 1 << 0;
const CAP_PERFORM_CALLBACK: i32 = 1 << 1;
const CAP_AMPLITUDE_CONTROL: i32 = 1 << 2;
const CAP_EXTERNAL_CONTROL: i32 = 1 << 3;
const CAP_COMPOSE_EFFECTS: i32 = 1 << 5;
const CAP_GET_RESONANT_FREQUENCY: i32 = 1 << 7;
const CAP_GET_Q_FACTOR: i32 = 1 << 8;

const MAX_DURATION_MS: u16 = 0xFFFF;
const DEFAULT_RING_PATTERN: &[u16] = &[60, 50, 60, 50, 60, 220];
const DEFAULT_RING_AMP: f32 = 0.85;
/// Idle grace period after the last RTP effect before sending `EV_FF(rtp_ff_id, 0)` so
/// `aw86927_rtp_work_routine` releases `pm_stay_awake("2-005a")` without ever racing active haptics.
const RTP_IDLE_RELAX_MS: u64 = 450;

pub(crate) enum CallbackTarget {
    Aidl(Strong<dyn IVibratorCallback>),
    Richtap(Strong<dyn IRichtapCallback>),
}

pub(crate) struct PendingCb {
    pub deadline: Instant,
    pub gen: u64,
    pub stop_constant: bool,
    pub target: Option<CallbackTarget>,
}

pub(crate) enum MotorCmd {
    Stop {
        expected_gen: Option<u64>,
    },
    SetGain {
        amp: f32,
        expected_gen: u64,
    },
    PlayConstant {
        len_ms: u16,
        amp: f32,
        expected_gen: u64,
    },
    PlayRam {
        ram_id: i16,
        amp: f32,
        expected_gen: u64,
    },
    PlayPcm {
        pcm: Arc<Vec<i8>>,
        amp: f32,
        expected_gen: u64,
    },
    Calibrate {
        reply: mpsc::SyncSender<(i32, i32, f32)>,
    },
}

pub struct Inner {
    pub(crate) motor_tx: mpsc::Sender<MotorCmd>,
    pub(crate) cb_tx: mpsc::Sender<PendingCb>,
    pub(crate) effects: EffectLibrary,
    /// Standard Android amplitude (0.0..=1.0) used for IVibrator::on() / FF_CONSTANT
    pub(crate) amplitude: f32,
    /// ColorOS per-effect amplitude set by IVibrator::setAmplitude(1.0..=2.0) -> linear (amp - 1.0)
    pub(crate) effect_amplitude: Option<f32>,
    /// Dynamic scale for RichTap HE (0.0..=1.0)
    pub(crate) dynamic_scale: f32,
    /// 0 = Crisp (def_style / 10000.0), 1 = Gentle (soft_style / 10001.0)
    pub(crate) touch_style: i32,
    pub(crate) f0_hz: f32,
    pub(crate) calib_results: (i32, i32),
    pub(crate) ext_gen: u64,
    pub(crate) ext_active: bool,
    pub(crate) ext_saved_amp: Option<f32>,
    /// Protects short one-shot SRAM/RTP effects from premature `IVibrator::off()`.
    pub(crate) short_rtp_until: Option<Instant>,
}

impl Inner {
    pub(crate) fn stop_effect(&mut self) {
        let _ = self.motor_tx.send(MotorCmd::Stop { expected_gen: None });
    }

    pub(crate) fn stop_if_gen(&self, expected_gen: u64) {
        let _ = self.motor_tx.send(MotorCmd::Stop {
            expected_gen: Some(expected_gen),
        });
    }

    pub(crate) fn schedule_cb(
        &self,
        after: Duration,
        gen: u64,
        stop_constant: bool,
        target: Option<CallbackTarget>,
    ) {
        if !stop_constant && target.is_none() {
            return;
        }
        let _ = self.cb_tx.send(PendingCb {
            deadline: Instant::now() + after,
            gen,
            stop_constant,
            target,
        });
    }

    pub(crate) fn play_constant(&mut self, len_ms: u16, amp: f32, expected_gen: u64) -> bool {
        let a = amp.clamp(0.0, 1.0);
        if a <= 0.001 || len_ms == 0 {
            self.stop_effect();
            return false;
        }
        self.motor_tx
            .send(MotorCmd::PlayConstant {
                len_ms,
                amp: a,
                expected_gen,
            })
            .is_ok()
    }

    pub(crate) fn play_ram(&self, ram_id: i16, amp: f32, expected_gen: u64) {
        let _ = self.motor_tx.send(MotorCmd::PlayRam {
            ram_id,
            amp,
            expected_gen,
        });
    }

    pub(crate) fn play_pcm(&self, pcm: Arc<Vec<i8>>, amp: f32, expected_gen: u64) {
        let _ = self.motor_tx.send(MotorCmd::PlayPcm {
            pcm,
            amp,
            expected_gen,
        });
    }

    pub(crate) fn update_live_gain(&mut self, expected_gen: u64) {
        if self.amplitude <= 0.001 {
            self.stop_effect();
            return;
        }
        let _ = self.motor_tx.send(MotorCmd::SetGain {
            amp: self.amplitude,
            expected_gen,
        });
    }
}

pub struct VibratorService {
    pub inner: Arc<Mutex<Inner>>,
    pub gen: Arc<AtomicU64>,
}

impl VibratorService {
    pub fn new() -> Self {
        let mut motor = match Motor::open() {
            Ok(m) => Some(m),
            Err(e) => {
                aloge!("motor open failed: {:?}", e);
                None
            }
        };
        let f0_hz = motor.as_ref().map(|m| m.f0_hz()).unwrap_or(170.0);
        let calib_results = motor
            .as_ref()
            .map(|m| (m.f0_raw(), m.lra_resistance()))
            .unwrap_or((1700, 0));
        let effects = EffectLibrary::load();
        let gen = Arc::new(AtomicU64::new(0));
        let gen_worker = Arc::clone(&gen);
        let gen_cb = Arc::clone(&gen);
        let (motor_tx, motor_rx) = mpsc::channel::<MotorCmd>();
        let motor_tx_cb = motor_tx.clone();
        let (cb_tx, cb_rx) = mpsc::channel::<PendingCb>();

        // Pre-warmed persistent motor I/O worker: executes all aw86927 evdev/sysfs/I2C writes
        // off the Binder caller thread (<5us Binder latency, zero pthread_create jitter, 1:1 waveforms),
        // and relaxes the RTP `2-005a` wakelock after `RTP_IDLE_RELAX_MS` of inactivity.
        let _ = thread::Builder::new()
            .name("vib-motor-io".into())
            .spawn(move || loop {
                let cmd = if motor.as_ref().is_some_and(|m| m.needs_rtp_idle_stop()) {
                    match motor_rx.recv_timeout(Duration::from_millis(RTP_IDLE_RELAX_MS)) {
                        Ok(c) => c,
                        Err(mpsc::RecvTimeoutError::Timeout) => {
                            if let Some(m) = motor.as_mut() {
                                m.idle_relax_rtp();
                            }
                            continue;
                        }
                        Err(mpsc::RecvTimeoutError::Disconnected) => break,
                    }
                } else {
                    match motor_rx.recv() {
                        Ok(c) => c,
                        Err(_) => break,
                    }
                };

                match cmd {
                    MotorCmd::Stop { expected_gen } => {
                        if expected_gen.is_none_or(|g| gen_worker.load(Ordering::SeqCst) == g) {
                            if let Some(m) = motor.as_mut() {
                                m.stop();
                            }
                        }
                    }
                    MotorCmd::SetGain { amp, expected_gen } => {
                        if gen_worker.load(Ordering::SeqCst) == expected_gen {
                            if let Some(m) = motor.as_mut() {
                                let _ = m.set_hw_gain(amp);
                            }
                        }
                    }
                    MotorCmd::PlayConstant {
                        len_ms,
                        amp,
                        expected_gen,
                    } => {
                        if gen_worker.load(Ordering::SeqCst) == expected_gen {
                            if let Some(m) = motor.as_mut() {
                                let _ = m.play_constant(len_ms, amp);
                            }
                        }
                    }
                    MotorCmd::PlayRam {
                        ram_id,
                        amp,
                        expected_gen,
                    } => {
                        if gen_worker.load(Ordering::SeqCst) == expected_gen {
                            if let Some(m) = motor.as_mut() {
                                let _ = m.play_ram(ram_id, amp);
                            }
                        }
                    }
                    MotorCmd::PlayPcm {
                        pcm,
                        amp,
                        expected_gen,
                    } => {
                        if gen_worker.load(Ordering::SeqCst) == expected_gen {
                            if let Some(m) = motor.as_mut() {
                                let _ = m.play_pcm_cancellable(
                                    &pcm,
                                    amp,
                                    &gen_worker,
                                    expected_gen,
                                );
                            }
                        }
                    }
                    MotorCmd::Calibrate { reply } => {
                        let res = if let Some(m) = motor.as_mut() {
                            m.calibrate();
                            (m.f0_raw(), m.lra_resistance(), m.f0_hz())
                        } else {
                            (1700, 0, 170.0)
                        };
                        let _ = reply.send(res);
                    }
                }
            });

        // Pre-warmed persistent callback/completion timer worker: eliminates per-keystroke
        // `thread::spawn` churn and wakes immediately when superseded by a newer vibration.
        let _ = thread::Builder::new()
            .name("vib-cb-timer".into())
            .spawn(move || {
                let mut current: Option<PendingCb> = None;
                loop {
                    let mut item = match current.take() {
                        Some(it) => it,
                        None => match cb_rx.recv() {
                            Ok(it) => it,
                            Err(_) => break,
                        },
                    };
                    while let Ok(newer) = cb_rx.try_recv() {
                        item = newer;
                    }
                    if gen_cb.load(Ordering::SeqCst) != item.gen {
                        continue;
                    }
                    let rem = item.deadline.saturating_duration_since(Instant::now());
                    if rem.is_zero() {
                        if item.stop_constant {
                            let _ = motor_tx_cb.send(MotorCmd::Stop {
                                expected_gen: Some(item.gen),
                            });
                        }
                        match item.target {
                            Some(CallbackTarget::Aidl(cb)) => {
                                let _ = cb.onComplete();
                            }
                            Some(CallbackTarget::Richtap(cb)) => {
                                let _ = cb.onCallback(0);
                            }
                            None => {}
                        }
                        continue;
                    }
                    match cb_rx.recv_timeout(rem) {
                        Ok(newer) => {
                            current = Some(newer);
                        }
                        Err(mpsc::RecvTimeoutError::Timeout) => {
                            current = Some(item);
                        }
                        Err(mpsc::RecvTimeoutError::Disconnected) => break,
                    }
                }
            });

        VibratorService {
            inner: Arc::new(Mutex::new(Inner {
                motor_tx,
                cb_tx,
                effects,
                amplitude: 1.0,
                effect_amplitude: None,
                dynamic_scale: 1.0,
                touch_style: 0,
                f0_hz,
                calib_results,
                ext_gen: 0,
                ext_active: false,
                ext_saved_amp: None,
                short_rtp_until: None,
            })),
            gen,
        }
    }

    pub fn next_gen(&self) -> u64 {
        self.gen.fetch_add(1, Ordering::SeqCst) + 1
    }

    pub fn stop_and_advance(&self) {
        self.next_gen();
        if let Ok(mut inner) = self.inner.lock() {
            inner.ext_active = false;
            inner.stop_effect();
        }
    }

    /// Queues `pcm` immediately onto `vib-motor-io` and schedules `cb` on `vib-cb-timer`.
    pub fn spawn_pcm_play(
        inner: Arc<Mutex<Inner>>,
        gen_arc: Arc<AtomicU64>,
        gen: u64,
        pcm: Arc<Vec<i8>>,
        amp: f32,
        cb: Option<Strong<dyn IVibratorCallback>>,
    ) {
        let dur_ms = EffectLibrary::duration_ms(&pcm).max(10) as u64;
        if let Ok(guard) = inner.lock() {
            if gen_arc.load(Ordering::SeqCst) != gen {
                return;
            }
            guard.play_pcm(pcm, amp, gen);
            if let Some(c) = cb {
                guard.schedule_cb(
                    Duration::from_millis(dur_ms + 15),
                    gen,
                    false,
                    Some(CallbackTarget::Aidl(c)),
                );
            }
        }
    }

    fn schedule_finish(
        &self,
        gen: u64,
        delay_ms: u32,
        cb: Option<&Strong<dyn IVibratorCallback>>,
        wait_for_off: bool,
    ) {
        let cb = cb.cloned();
        if !wait_for_off {
            if let Ok(guard) = self.inner.lock() {
                guard.schedule_cb(
                    Duration::from_millis(delay_ms as u64),
                    gen,
                    true,
                    cb.map(CallbackTarget::Aidl),
                );
            }
            return;
        }
        let Some(c) = cb else { return };
        let gen_arc = Arc::clone(&self.gen);
        thread::spawn(move || {
            while gen_arc.load(Ordering::SeqCst) == gen {
                thread::sleep(Duration::from_millis(25));
            }
            let _ = c.onComplete();
        });
    }

    fn set_external_control(&self, enabled: bool) {
        let gen = self.next_gen();
        let inner = Arc::clone(&self.inner);
        let gen_arc = Arc::clone(&self.gen);

        if !enabled {
            if let Ok(mut i) = inner.lock() {
                i.ext_active = false;
                i.ext_gen = gen;
                i.stop_effect();
                if let Some(saved) = i.ext_saved_amp.take() {
                    i.amplitude = saved;
                }
            }
            alogd!("setExternalControl(false)");
            return;
        }

        let amp = {
            let Ok(mut i) = inner.lock() else { return };
            if i.ext_active {
                return;
            }
            i.ext_active = true;
            i.ext_gen = gen;
            i.ext_saved_amp = Some(i.amplitude);
            (i.amplitude * DEFAULT_RING_AMP).clamp(0.1, 1.0)
        };

        alogd!("setExternalControl(true) amp={:.2}", amp);
        thread::spawn(move || {
            let mut idx = 0usize;
            while gen_arc.load(Ordering::SeqCst) == gen {
                let ms = DEFAULT_RING_PATTERN[idx % DEFAULT_RING_PATTERN.len()];
                idx += 1;
                let is_pulse = idx % 2 == 1;
                if is_pulse {
                    if let Ok(mut i) = inner.lock() {
                        if !i.ext_active || i.ext_gen != gen {
                            return;
                        }
                        i.play_constant(ms, amp, gen);
                    }
                }
                let mut left = ms as u64;
                while left > 0 {
                    if gen_arc.load(Ordering::SeqCst) != gen {
                        return;
                    }
                    let step = left.min(20);
                    thread::sleep(Duration::from_millis(step));
                    left -= step;
                }
                if is_pulse {
                    if let Ok(i) = inner.lock() {
                        if i.ext_active && i.ext_gen == gen {
                            i.stop_if_gen(gen);
                        }
                    }
                }
            }
        });
    }
}

impl IVibrator for VibratorService {
    fn r#getCapabilities(&self) -> BinderResult<i32> {
        Ok(CAP_ON_CALLBACK
            | CAP_PERFORM_CALLBACK
            | CAP_AMPLITUDE_CONTROL
            | CAP_EXTERNAL_CONTROL
            | CAP_COMPOSE_EFFECTS
            | CAP_GET_RESONANT_FREQUENCY
            | CAP_GET_Q_FACTOR)
    }

    fn r#off(&self) -> BinderResult<()> {
        if let Ok(mut inner) = self.inner.lock() {
            if let Some(until) = inner.short_rtp_until {
                if Instant::now() < until {
                    // Let short one-shot SRAM/RTP finish naturally; `vib-motor-io` relaxes
                    // the RTP `2-005a` wakelock automatically after `RTP_IDLE_RELAX_MS`.
                    alogd!("IVibrator::off() deferred (short effect protected)");
                    return Ok(());
                }
                inner.short_rtp_until = None;
            }
        }
        alogd!("IVibrator::off()");
        self.stop_and_advance();
        Ok(())
    }

    fn r#on(
        &self,
        timeout_ms: i32,
        callback: Option<&Strong<dyn IVibratorCallback>>,
    ) -> BinderResult<()> {
        let gen = self.next_gen();
        // Short pulses (<= 120ms, e.g. fingerprint unlock / touch feedback) should be a crisp
        // resonant LRA "duk" thud via custom_wave rather than a buzzy FF_CONSTANT jzzzz!
        if timeout_ms > 0 && timeout_ms <= 120 {
            let (dur_ms, amp) = {
                let Ok(mut inner) = self.inner.lock() else {
                    return Ok(());
                };
                let style = inner.touch_style;
                let amp = (inner.amplitude * 0.68).clamp(0.32, 0.72);
                let f0 = inner.f0_hz;
                // effect_4 (21ms @ 166.3Hz, peak=127) is a solid, crisp resonant "duk" on peridot's 169.3Hz LRA
                let pcm = inner
                    .effects
                    .get_pcm(4, style)
                    .unwrap_or_else(|| Arc::new(synth::synthesize_he(&[], 1, 0, 1.0, 0, f0)));
                let dur = EffectLibrary::duration_ms(&pcm);
                inner.short_rtp_until =
                    Some(Instant::now() + Duration::from_millis((dur as u64) + 50));
                inner.play_pcm(pcm, amp, gen);
                if let Some(cb) = callback.cloned() {
                    inner.schedule_cb(
                        Duration::from_millis((dur as u64) + 20),
                        gen,
                        false,
                        Some(CallbackTarget::Aidl(cb)),
                    );
                }
                (dur, amp)
            };
            alogd!("IVibrator::on({}ms) -> async-io crisp duk PCM amp={:.2} dur={}ms", timeout_ms, amp, dur_ms);
            return Ok(());
        }

        let len = if timeout_ms > 0 {
            (timeout_ms as u32).min(MAX_DURATION_MS as u32) as u16
        } else {
            MAX_DURATION_MS
        };
        if let Ok(mut inner) = self.inner.lock() {
            inner.short_rtp_until = None;
            let amp = inner.amplitude;
            inner.play_constant(len, amp, gen);
        }
        if timeout_ms <= 0 && callback.is_some() {
            self.schedule_finish(gen, 0, callback, true);
        } else if timeout_ms > 0 {
            self.schedule_finish(gen, len as u32, callback, false);
        }
        Ok(())
    }

    fn r#perform(
        &self,
        effect: Effect,
        strength: EffectStrength,
        callback: Option<&Strong<dyn IVibratorCallback>>,
    ) -> BinderResult<i32> {
        // Exact stock OPlus strength mapping (0x3FFF / 0x5FFF / 0x7FFF) used only when ColorOS
        // did not supply a per-effect magnitude via setAmplitude(1.0..=2.0).
        let strength_scale = match strength {
            EffectStrength::LIGHT => 0.50,
            EffectStrength::MEDIUM => 0.75,
            EffectStrength::STRONG => 1.0,
            _ => 0.75,
        };
        let oplus_id = map_android_effect_to_oplus_id(effect);
        let gen = self.next_gen();

        let (pcm, amp, dur_ms, played_sync) = {
            let Ok(mut inner) = self.inner.lock() else {
                return Ok(16);
            };
            let style = inner.touch_style;
            let raw_amp = match inner.effect_amplitude {
                Some(ea) => ea.clamp(0.0, 1.0),
                None => (inner.amplitude * strength_scale).clamp(0.0, 1.0),
            };
            // Per-effect acoustic tuning for peridot's 0809 LRA (f0=169.3Hz):
            // - 111 (Gboard key tap): play via aw86927 hardware SRAM pop/tick (~2.7ms latency,
            //   zero RTP startup stall, zero dropped keystrokes on rapid two-thumb typing).
            // - 105 (volume/brightness slider tick): consistent crisp tick across slider range.
            // - 4 / 315 (fingerprint unlock / lock "duk"): refined resonant 0.68 thud.
            // - 2 (back gesture crisp click): snappy 0.85 click, distinct from fingerprint "duk".
            // - 107 (slider top/bottom boundary stop): boosted 0.85..1.0 bump.
            let amp = if raw_amp <= 0.001 {
                0.0
            } else {
                match oplus_id {
                    105 => 0.72 + 0.16 * raw_amp,
                    4 | 315 => (raw_amp * 0.68).clamp(0.32, 0.72),
                    2 => (raw_amp * 0.85).clamp(0.45, 0.85),
                    111 => (raw_amp * 1.35).clamp(0.60, 1.0),
                    107 => (raw_amp * 2.2).clamp(0.85, 1.0),
                    _ => raw_amp,
                }
            };
            if oplus_id == 111 {
                // Hardware RAM mode in peridot's aw8697_haptic.bin (24kHz SRAM):
                // - eid=6 (12.5ms, 3-half-cycle [+1,-1,+brake] @ 250Hz, E_170Hz=1046): light, crisp single-impulse tap (Crisp)
                // - eid=4 (11.5ms, E_170Hz=585): softer micro-tick (Gentle/Soft)
                let ram_id = if style == 1 { 4 } else { 6 };
                inner.short_rtp_until = Some(Instant::now() + Duration::from_millis(80));
                inner.play_ram(ram_id, amp, gen);
                if let Some(cb) = callback.cloned() {
                    inner.schedule_cb(
                        Duration::from_millis(14),
                        gen,
                        false,
                        Some(CallbackTarget::Aidl(cb)),
                    );
                }
                (Arc::new(Vec::new()), amp, 12, true)
            } else {
                let f0 = inner.f0_hz;
                let pcm = inner.effects.get_pcm(oplus_id, style).unwrap_or_else(|| {
                    Arc::new(synth::synthesize_he(&[], 1, 0, 1.0, 0, f0))
                });
                let dur_ms = EffectLibrary::duration_ms(&pcm);
                if dur_ms <= 250 {
                    // aw86927 RTP startup takes ~35ms; protect FIFO with dur_ms + 75ms so
                    // IVibrator::off() never aborts a short RTP effect before RTP_GO! fires.
                    inner.short_rtp_until =
                        Some(Instant::now() + Duration::from_millis((dur_ms as u64) + 75));
                    inner.play_pcm(Arc::clone(&pcm), amp, gen);
                    if let Some(cb) = callback.cloned() {
                        inner.schedule_cb(
                            Duration::from_millis((dur_ms as u64) + 20),
                            gen,
                            false,
                            Some(CallbackTarget::Aidl(cb)),
                        );
                    }
                    (pcm, amp, dur_ms, true)
                } else {
                    inner.short_rtp_until = None;
                    (pcm, amp, dur_ms, false)
                }
            }
        };

        alogd!(
            "IVibrator::perform({:?}, {:?}) -> oplus_id={} amp={:.2} dur={}ms sync={}",
            effect,
            strength,
            oplus_id,
            amp,
            dur_ms,
            played_sync
        );
        if !played_sync {
            Self::spawn_pcm_play(
                Arc::clone(&self.inner),
                Arc::clone(&self.gen),
                gen,
                pcm,
                amp,
                callback.cloned(),
            );
        }
        // Tight +4ms margin (16ms total) for Gboard rapid typing (111), +45ms for RTP effects.
        let ret_margin = if oplus_id == 111 { 4 } else { 45 };
        Ok(dur_ms + ret_margin)
    }

    fn r#getSupportedEffects(&self) -> BinderResult<Vec<Effect>> {
        let ids = self
            .inner
            .lock()
            .map(|i| i.effects.supported_ids())
            .unwrap_or_else(|_| (0..=420).collect());
        Ok(ids.into_iter().map(Effect).collect())
    }

    fn r#setAmplitude(&self, amplitude: f32) -> BinderResult<()> {
        // Exact reverse-engineered stock OPlus IVibrator::setAmplitude protocol (0xe904..0xe9ec):
        // - 10000.0 => Crisp touch style (0)
        // - 10001.0 => Soft/Gentle touch style (1)
        // - (1.0, 2.0] => per-effect linear magnitude (amplitude - 1.0) for next perform(), no live FF_GAIN write
        // - (0.0, 1.0] => standard Android amplitude + live FF_GAIN update
        if (amplitude - 10001.0).abs() < 0.5 {
            if let Ok(mut inner) = self.inner.lock() {
                inner.touch_style = 1;
            }
            alogd!("IVibrator::setAmplitude(10001) -> touch_style=1 (soft)");
            return Ok(());
        }
        if (amplitude - 10000.0).abs() < 0.5 {
            if let Ok(mut inner) = self.inner.lock() {
                inner.touch_style = 0;
            }
            alogd!("IVibrator::setAmplitude(10000) -> touch_style=0 (crisp)");
            return Ok(());
        }
        if amplitude > 1.0 && amplitude <= 2.0 {
            let eff_amp = (amplitude - 1.0).clamp(0.0, 1.0);
            if let Ok(mut inner) = self.inner.lock() {
                inner.effect_amplitude = Some(eff_amp);
            }
            alogd!("IVibrator::setAmplitude({:.3}) -> effect_amp={:.3}", amplitude, eff_amp);
            return Ok(());
        }
        let amp = amplitude.clamp(0.0, 1.0);
        let cur_gen = self.gen.load(Ordering::SeqCst);
        if let Ok(mut inner) = self.inner.lock() {
            inner.amplitude = amp;
            inner.effect_amplitude = None;
            inner.update_live_gain(cur_gen);
        }
        alogd!("IVibrator::setAmplitude({:.3}) -> const_amp={:.3}", amplitude, amp);
        Ok(())
    }

    fn r#setExternalControl(&self, enabled: bool) -> BinderResult<()> {
        self.set_external_control(enabled);
        Ok(())
    }

    fn r#getCompositionDelayMax(&self) -> BinderResult<i32> {
        Ok(5000)
    }

    fn r#getCompositionSizeMax(&self) -> BinderResult<i32> {
        Ok(128)
    }

    fn r#getSupportedPrimitives(&self) -> BinderResult<Vec<CompositePrimitive>> {
        Ok(vec![
            CompositePrimitive::NOOP,
            CompositePrimitive::CLICK,
            CompositePrimitive::THUD,
            CompositePrimitive::SPIN,
            CompositePrimitive::QUICK_RISE,
            CompositePrimitive::SLOW_RISE,
            CompositePrimitive::QUICK_FALL,
            CompositePrimitive::LIGHT_TICK,
            CompositePrimitive::LOW_TICK,
        ])
    }

    fn r#getPrimitiveDuration(&self, primitive: CompositePrimitive) -> BinderResult<i32> {
        Ok(primitive_duration(primitive) as i32)
    }

    fn r#compose(
        &self,
        composite: &[CompositeEffect],
        callback: Option<&Strong<dyn IVibratorCallback>>,
    ) -> BinderResult<()> {
        if composite.is_empty() {
            if let Some(c) = callback {
                let _ = c.onComplete();
            }
            return Ok(());
        }
        let gen = self.next_gen();
        let (amp, f0_hz) = {
            let Ok(inner) = self.inner.lock() else {
                return Ok(());
            };
            (inner.amplitude, inner.f0_hz)
        };
        let pcm = Arc::new(synth::synthesize_compose(composite, 1.0, f0_hz));
        if pcm.is_empty() {
            if let Some(c) = callback {
                let _ = c.onComplete();
            }
            return Ok(());
        }
        let dur_ms = EffectLibrary::duration_ms(&pcm);
        alogd!(
            "IVibrator::compose(steps={}, dur={}ms, amp={:.2})",
            composite.len(),
            dur_ms,
            amp
        );
        if dur_ms <= 60 {
            // Short single/rapid compose (e.g. PlatLogo SPIN every ~58ms): dispatch to
            // persistent vib-motor-io channel (0 thread-spawn jitter, <5us Binder latency).
            if let Ok(mut inner) = self.inner.lock() {
                inner.short_rtp_until =
                    Some(Instant::now() + Duration::from_millis((dur_ms as u64) + 22));
                inner.play_pcm(pcm, amp, gen);
                if let Some(cb) = callback.cloned() {
                    inner.schedule_cb(
                        Duration::from_millis((dur_ms as u64) + 18),
                        gen,
                        false,
                        Some(CallbackTarget::Aidl(cb)),
                    );
                }
            }
            return Ok(());
        }
        Self::spawn_pcm_play(
            Arc::clone(&self.inner),
            Arc::clone(&self.gen),
            gen,
            pcm,
            amp,
            callback.cloned(),
        );
        Ok(())
    }

    fn r#getSupportedAlwaysOnEffects(&self) -> BinderResult<Vec<Effect>> {
        Ok(vec![])
    }

    fn r#alwaysOnEnable(
        &self,
        _id: i32,
        _effect: Effect,
        _strength: EffectStrength,
    ) -> BinderResult<()> {
        Ok(())
    }

    fn r#alwaysOnDisable(&self, _id: i32) -> BinderResult<()> {
        self.stop_and_advance();
        Ok(())
    }

    fn r#getResonantFrequency(&self) -> BinderResult<f32> {
        let f0 = self.inner.lock().map(|i| i.f0_hz).unwrap_or(170.0);
        Ok(f0)
    }

    fn r#getQFactor(&self) -> BinderResult<f32> {
        Ok(15.0)
    }

    fn r#getFrequencyResolution(&self) -> BinderResult<f32> {
        Ok(1.0)
    }

    fn r#getFrequencyMinimum(&self) -> BinderResult<f32> {
        Ok(100.0)
    }

    fn r#getBandwidthAmplitudeMap(&self) -> BinderResult<Vec<f32>> {
        Ok(vec![])
    }

    fn r#getPwlePrimitiveDurationMax(&self) -> BinderResult<i32> {
        Ok(-1)
    }

    fn r#getPwleCompositionSizeMax(&self) -> BinderResult<i32> {
        Ok(-1)
    }

    fn r#getSupportedBraking(&self) -> BinderResult<Vec<Braking>> {
        Ok(vec![Braking::NONE])
    }

    fn r#composePwle(
        &self,
        _composite: &[PrimitivePwle],
        _callback: Option<&Strong<dyn IVibratorCallback>>,
    ) -> BinderResult<()> {
        Ok(())
    }

    fn r#performVendorEffect(
        &self,
        _vendor_effect: &VendorEffect,
        _callback: Option<&Strong<dyn IVibratorCallback>>,
    ) -> BinderResult<()> {
        Err(rsbinder::StatusCode::ServiceSpecific(4).into())
    }

    fn r#getFrequencyToOutputAccelerationMap(&self) -> BinderResult<Vec<FontMatrixEntry>> {
        Ok(vec![])
    }

    fn r#getPwleV2PrimitiveDurationMaxMillis(&self) -> BinderResult<i32> {
        Ok(-1)
    }

    fn r#getPwleV2CompositionSizeMax(&self) -> BinderResult<i32> {
        Ok(-1)
    }

    fn r#getPwleV2PrimitiveDurationMinMillis(&self) -> BinderResult<i32> {
        Ok(-1)
    }

    fn r#composePwleV2(
        &self,
        _composite: &CompositePwleV2,
        _callback: Option<&Strong<dyn IVibratorCallback>>,
    ) -> BinderResult<()> {
        Ok(())
    }
}

impl rsbinder::Interface for VibratorService {}

fn map_android_effect_to_oplus_id(effect: Effect) -> i32 {
    match effect {
        Effect::TEXTURE_TICK => 6,
        _ => effect.0,
    }
}

fn primitive_duration(primitive: CompositePrimitive) -> u16 {
    match primitive {
        CompositePrimitive::NOOP => 0,
        CompositePrimitive::CLICK => 12,
        CompositePrimitive::LIGHT_TICK => 8,
        CompositePrimitive::LOW_TICK => 14,
        CompositePrimitive::THUD => 28,
        CompositePrimitive::QUICK_RISE => 45,
        CompositePrimitive::SLOW_RISE => 100,
        CompositePrimitive::QUICK_FALL => 55,
        CompositePrimitive::SPIN => 28,
        _ => 15,
    }
}
