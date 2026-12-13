use std::ffi::{c_char, c_int, c_long, c_ulong, c_void, CString};
use std::fs;
use std::io;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

const EVIOCGNAME_64: c_ulong = 0x8040_4506;
const EVIOCGBIT_FF: c_ulong = 0x8010_4535;
const EVIOCSFF: c_ulong = 0x4030_4580;
const EVIOCRMFF: c_ulong = 0x4004_4581;

const EV_FF: u16 = 0x15;
const FF_GAIN: u16 = 0x60;
const FF_PERIODIC: u16 = 0x51;
const FF_CONSTANT: u16 = 0x52;
const FF_CUSTOM: u16 = 0x5d;

const O_RDWR: c_int = 2;
const EINTR: i32 = 4;
const EBUSY: i32 = 16;

/// Qualcomm `qcom-hv-haptics` `FF_PERIODIC` + `FF_CUSTOM` `custom_len` values
/// verified directly from `qcom-hv-haptics.ko` `haptics_upload_effect` (`0x38ec..0x38fc`):
/// - `6` (`0x06`): predefined DT pattern effect (`effect_0..effect_5`)
/// - `24` (`0x18`): custom FIFO PCM stream (8/16/24/48 kHz signed 8-bit)
/// Buffers are padded to `custom_len * sizeof(s16)` bytes so Linux `ff-core` access checks pass.
const QCOM_CUSTOM_DATA_LEN_EFFECT: u32 = 6;
const QCOM_CUSTOM_DATA_LEN_FIFO: u32 = 24;

#[repr(C)]
struct QcomCustomFifo {
    effect_id: u32,
    length: u32,
    sample_rate: u32,
    _pad: u32,
    data: *const u8,
}

extern "C" {
    fn open(path: *const c_char, oflag: c_int) -> c_int;
    fn close(fd: c_int) -> c_int;
    fn write(fd: c_int, buf: *const c_void, count: usize) -> isize;
    fn ioctl(fd: c_int, request: c_ulong, ...) -> c_int;
}

pub const SAMPLE_RATE: u32 = 24_000;

#[derive(Clone, Copy, PartialEq, Eq)]
enum HwMode {
    Idle,
    /// Predefined DT pattern effect (`effect_id` 0..=5, `magnitude`) uploaded in `qcom-hv-haptics`.
    Ram(i16, u16),
    Constant,
    Rtp,
}

pub struct Motor {
    sysfs_dir: PathBuf,
    evdev_fd: c_int,
    /// Persistent FF_PERIODIC slot for 1-shot DT pattern taps (`play_ram`).
    ram_ff_id: i16,
    /// Persistent FF_PERIODIC slot for 24 kHz custom FIFO PCM (`play_pcm_cancellable`).
    rtp_ff_id: i16,
    /// Transient FF_CONSTANT slot (`play_constant`).
    const_ff_id: i16,
    hw_mode: HwMode,
    rtp_done_at: Option<Instant>,
    last_hw_gain: Option<i32>,
    f0_hz: f32,
    f0_raw: i32,
    lra_resistance: i32,
}

impl Motor {
    pub fn open() -> io::Result<Motor> {
        let sysfs_dir = PathBuf::from("/sys/class/qcom-haptics");
        let evdev_fd = find_qcom_haptics_evdev()?;

        // /sys/class/qcom-haptics/lra_frequency_hz reports e.g. "1768 Hz" (f0 * 10) or "176 Hz"
        let f0_raw = read_sysfs_i32(&sysfs_dir, "lra_frequency_hz").unwrap_or(1760);
        let f0_hz = if f0_raw > 500 {
            f0_raw as f32 / 10.0
        } else if f0_raw > 50 {
            f0_raw as f32
        } else {
            176.0
        };
        let lra_resistance = read_sysfs_i32(&sysfs_dir, "lra_impedance").unwrap_or(0);

        let mut m = Motor {
            sysfs_dir,
            evdev_fd,
            ram_ff_id: -1,
            rtp_ff_id: -1,
            const_ff_id: -1,
            hw_mode: HwMode::Idle,
            rtp_done_at: None,
            last_hw_gain: None,
            f0_hz,
            f0_raw,
            lra_resistance,
        };
        let _ = m.set_hw_gain(1.0);
        crate::alogi!(
            "qcom-hv-haptics motor opened (marble): evdev_fd={} f0={:.1}Hz (raw={})",
            m.evdev_fd,
            m.f0_hz,
            m.f0_raw
        );
        Ok(m)
    }

    pub fn f0_hz(&self) -> f32 {
        self.f0_hz
    }

    pub fn f0_raw(&self) -> i32 {
        self.f0_raw
    }

    pub fn lra_resistance(&self) -> i32 {
        self.lra_resistance
    }

    pub fn needs_rtp_idle_stop(&self) -> bool {
        false
    }

    pub fn calibrate(&mut self) {
        let _ = fs::write(self.sysfs_dir.join("lra_calibration"), "1");
        if let Some(v) = read_sysfs_i32(&self.sysfs_dir, "lra_frequency_hz") {
            if v > 500 {
                self.f0_raw = v;
                self.f0_hz = v as f32 / 10.0;
            } else if v > 50 {
                self.f0_raw = v * 10;
                self.f0_hz = v as f32;
            }
        }
        if let Some(r) = read_sysfs_i32(&self.sysfs_dir, "lra_impedance") {
            self.lra_resistance = r;
        }
    }

    /// Maps normalized amplitude 0.0..=1.0 to Qualcomm FF_GAIN (0x1333..=0x7FFF).
    pub fn set_hw_gain(&mut self, amp: f32) -> io::Result<()> {
        let a = amp.clamp(0.0, 1.0);
        let gain = (0x1333u32 + (a * 0x6cccu32 as f32) as u32).min(0x7fff) as i32;
        if self.last_hw_gain == Some(gain) {
            return Ok(());
        }
        let res = self.write_ev_ff(FF_GAIN, gain);
        if res.is_ok() {
            self.last_hw_gain = Some(gain);
        }
        res
    }

    fn write_ev_ff(&self, code: u16, value: i32) -> io::Result<()> {
        // struct input_event on 64-bit Linux: 16B timeval + 2B type + 2B code + 4B value = 24 bytes
        let mut ev = [0u8; 24];
        ev[16..18].copy_from_slice(&EV_FF.to_le_bytes());
        ev[18..20].copy_from_slice(&code.to_le_bytes());
        ev[20..24].copy_from_slice(&value.to_le_bytes());
        write_all_retry(self.evdev_fd, &ev)
    }

    fn remove_ff_slot(&self, id: i16) {
        if id < 0 {
            return;
        }
        loop {
            let rc = unsafe { ioctl(self.evdev_fd, EVIOCRMFF, id as c_long) };
            if rc != -1 {
                break;
            }
            let err = io::Error::last_os_error();
            if err.raw_os_error() != Some(EINTR) {
                break;
            }
        }
    }

    fn stop_constant_if_active(&mut self) {
        if self.const_ff_id >= 0 {
            if self.hw_mode == HwMode::Constant {
                let _ = self.write_ev_ff(self.const_ff_id as u16, 0);
                self.hw_mode = HwMode::Idle;
            }
            self.remove_ff_slot(self.const_ff_id);
            self.const_ff_id = -1;
        }
    }

    fn stop_rtp_if_active(&mut self) {
        if self.rtp_ff_id >= 0 {
            let _ = self.write_ev_ff(self.rtp_ff_id as u16, 0);
            // In qcom-hv-haptics.ko, only haptics_erase (EVIOCRMFF) calls
            // haptics_stop_fifo_play() and clears fifo_empty_irq_en = 0.
            // Without EVIOCRMFF, subsequent custom FIFO EVIOCSFF fails with -EBUSY ("FIFO is busy").
            self.remove_ff_slot(self.rtp_ff_id);
            self.rtp_ff_id = -1;
            self.rtp_done_at = None;
            if self.hw_mode == HwMode::Rtp {
                self.hw_mode = HwMode::Idle;
            }
        }
    }

    pub fn idle_relax_rtp(&mut self) {
        // qcom-hv-haptics releases its PMIC/FIFO state automatically on completion.
    }

    pub fn stop(&mut self) {
        self.stop_constant_if_active();
        self.stop_rtp_if_active();
    }

    /// Plays continuous vibration using FF_CONSTANT for `duration_ms` at `amp` (0.0..=1.0).
    pub fn play_constant(&mut self, duration_ms: u16, amp: f32) -> io::Result<()> {
        self.stop_constant_if_active();
        self.stop_rtp_if_active();
        let a = amp.clamp(0.0, 1.0);
        if a <= 0.001 || duration_ms == 0 {
            return Ok(());
        }
        let _ = self.set_hw_gain(a);

        let mut effect = [0u8; 48];
        effect[0..2].copy_from_slice(&FF_CONSTANT.to_le_bytes());
        effect[2..4].copy_from_slice(&(-1i16).to_le_bytes());
        // replay.length at offset 10
        effect[10..12].copy_from_slice(&duration_ms.to_le_bytes());
        // u.constant.level at offset 16
        let level = (0x3fffu32 + (a * 0x4000u32 as f32) as u32).min(0x7fff) as i16;
        effect[16..18].copy_from_slice(&level.to_le_bytes());

        let id = self.upload_effect(&mut effect)?;
        self.const_ff_id = id;
        self.hw_mode = HwMode::Constant;
        if let Err(e) = self.write_ev_ff(id as u16, 1) {
            self.stop_constant_if_active();
            return Err(e);
        }
        Ok(())
    }

    /// Plays a predefined PM8350B `qcom-hv-haptics` DT pattern effect (`effect_0..effect_5`).
    /// Reuses a persistent FF_PERIODIC slot so consecutive Gboard/UI taps execute as a single
    /// 24-byte `EV_FF(id, 1)` write.
    pub fn play_ram(&mut self, ram_effect_id: i16, amp: f32) -> io::Result<()> {
        let a = amp.clamp(0.0, 1.0);
        if a <= 0.001 {
            return Ok(());
        }
        self.stop_constant_if_active();
        self.stop_rtp_if_active();

        let effect_id = ram_effect_id.clamp(0, 5);
        let mag = (0x3fffu32 + (a * 0x4000u32 as f32) as u32).min(0x7fff) as u16;
        let _ = self.set_hw_gain(a);

        if self.ram_ff_id >= 0 && self.hw_mode == HwMode::Ram(effect_id, mag) {
            return self.write_ev_ff(self.ram_ff_id as u16, 1);
        }

        let mut custom_data = [0i16; 6];
        custom_data[0] = effect_id;

        let mut effect = [0u8; 48];
        effect[0..2].copy_from_slice(&FF_PERIODIC.to_le_bytes());
        effect[2..4].copy_from_slice(&self.ram_ff_id.to_le_bytes());
        effect[16..18].copy_from_slice(&FF_CUSTOM.to_le_bytes());
        effect[20..22].copy_from_slice(&mag.to_le_bytes());
        effect[36..40].copy_from_slice(&QCOM_CUSTOM_DATA_LEN_EFFECT.to_le_bytes());
        effect[40..48].copy_from_slice(&(custom_data.as_ptr() as u64).to_le_bytes());

        let id = self.upload_effect(&mut effect)?;
        self.ram_ff_id = id;
        self.hw_mode = HwMode::Ram(effect_id, mag);
        self.write_ev_ff(id as u16, 1)
    }

    /// Plays 24 kHz signed 8-bit PCM via PM8350B `qcom-hv-haptics` custom FIFO (`custom_len = 24`).
    /// `amp` (0.0..=1.0) scales the PCM samples cleanly with full hardware headroom.
    pub fn play_pcm_cancellable(
        &mut self,
        pcm: &[i8],
        amp: f32,
        gen_arc: &Arc<AtomicU64>,
        expected_gen: u64,
    ) -> io::Result<()> {
        self.stop_constant_if_active();
        let a = amp.clamp(0.0, 1.0);
        if a <= 0.001 || pcm.is_empty() {
            return Ok(());
        }
        if gen_arc.load(Ordering::SeqCst) != expected_gen {
            return Ok(());
        }

        self.stop_rtp_if_active();
        let _ = self.set_hw_gain(1.0);

        // Exponential response curve so low slider positions (e.g. 0.25-0.30) feel very light
        // while high/max slider positions (0.80-1.0) keep full crisp punch on marble's 1.45V LRA.
        let gain_scale = a.powf(1.65).clamp(0.0, 1.0);
        let mut scaled = Vec::with_capacity(pcm.len());
        for &s in pcm {
            let v = ((s as f32) * gain_scale).round().clamp(-128.0, 127.0) as i8;
            scaled.push(v as u8);
        }

        #[repr(C, align(8))]
        struct PaddedFifo {
            fifo: QcomCustomFifo,
            _tail_pad: [u8; 24],
        }
        let fifo_buf = PaddedFifo {
            fifo: QcomCustomFifo {
                effect_id: 0,
                length: scaled.len() as u32,
                sample_rate: SAMPLE_RATE,
                _pad: 0,
                data: scaled.as_ptr(),
            },
            _tail_pad: [0u8; 24],
        };

        let mut effect = [0u8; 48];
        effect[0..2].copy_from_slice(&FF_PERIODIC.to_le_bytes());
        effect[2..4].copy_from_slice(&self.rtp_ff_id.to_le_bytes());
        // u.periodic.waveform at offset 16
        effect[16..18].copy_from_slice(&FF_CUSTOM.to_le_bytes());
        // u.periodic.magnitude at offset 20
        effect[20..22].copy_from_slice(&0x7fffu16.to_le_bytes());
        // u.periodic.custom_len at offset 36 (0x18 = 24, verified in qcom-hv-haptics.ko)
        effect[36..40].copy_from_slice(&QCOM_CUSTOM_DATA_LEN_FIFO.to_le_bytes());
        // u.periodic.custom_data ptr at offset 40 (u64)
        effect[40..48].copy_from_slice(&(&fifo_buf as *const PaddedFifo as u64).to_le_bytes());

        let id = match self.upload_effect_retry(&mut effect, Some((gen_arc, expected_gen))) {
            Ok(Some(id)) => id,
            Ok(None) => return Ok(()), // Superseded by a newer vibration generation
            Err(e) => {
                crate::aloge!("FIFO upload failed (no constant fallback): {}", e);
                return Err(e);
            }
        };

        self.rtp_ff_id = id;
        self.hw_mode = HwMode::Rtp;
        if let Err(e) = self.write_ev_ff(id as u16, 1) {
            self.hw_mode = HwMode::Idle;
            return Err(e);
        }

        let dur_ms = ((pcm.len() as u64 * 1000) / SAMPLE_RATE as u64).max(5);
        self.rtp_done_at = Some(Instant::now() + Duration::from_millis(dur_ms + 20));
        Ok(())
    }

    fn upload_effect(&mut self, effect: &mut [u8; 48]) -> io::Result<i16> {
        match self.upload_effect_retry(effect, None)? {
            Some(id) => Ok(id),
            None => Err(io::Error::from_raw_os_error(EBUSY)),
        }
    }

    /// Uploads an FF effect via `EVIOCSFF`, retrying briefly on `EBUSY` because
    /// `qcom-hv-haptics` rejects uploads while a previous FIFO transfer is still
    /// draining (`fifo_empty_irq_en == 1` / `play_active == 1`).
    fn upload_effect_retry(
        &mut self,
        effect: &mut [u8; 48],
        cancel_gen: Option<(&Arc<AtomicU64>, u64)>,
    ) -> io::Result<Option<i16>> {
        let mut busy_retries = 0u32;
        loop {
            if let Some((gen_arc, expected)) = cancel_gen {
                if gen_arc.load(Ordering::SeqCst) != expected {
                    return Ok(None);
                }
            }
            let rc = unsafe { ioctl(self.evdev_fd, EVIOCSFF, effect.as_mut_ptr()) };
            if rc != -1 {
                let id = i16::from_le_bytes([effect[2], effect[3]]);
                return Ok(Some(id));
            }
            let err = io::Error::last_os_error();
            match err.raw_os_error() {
                Some(EINTR) => continue,
                Some(EBUSY) if busy_retries < 25 => {
                    busy_retries += 1;
                    std::thread::sleep(Duration::from_millis(2));
                    continue;
                }
                _ => {
                    crate::aloge!("EVIOCSFF failed (retries={}): {}", busy_retries, err);
                    return Err(err);
                }
            }
        }
    }
}

impl Drop for Motor {
    fn drop(&mut self) {
        self.stop_constant_if_active();
        self.stop_rtp_if_active();
        if self.rtp_ff_id >= 0 {
            self.remove_ff_slot(self.rtp_ff_id);
        }
        if self.ram_ff_id >= 0 {
            let _ = self.write_ev_ff(self.ram_ff_id as u16, 0);
            self.remove_ff_slot(self.ram_ff_id);
        }
        if self.evdev_fd >= 0 {
            unsafe { close(self.evdev_fd) };
        }
    }
}

fn write_all_retry(fd: c_int, mut buf: &[u8]) -> io::Result<()> {
    while !buf.is_empty() {
        let n = unsafe { write(fd, buf.as_ptr().cast(), buf.len()) };
        if n > 0 {
            buf = &buf[n as usize..];
            continue;
        }
        let err = io::Error::last_os_error();
        if err.raw_os_error() == Some(EINTR) {
            continue;
        }
        return Err(err);
    }
    Ok(())
}

fn read_sysfs_i32(dir: &PathBuf, node: &str) -> Option<i32> {
    let raw = fs::read_to_string(dir.join(node)).ok()?;
    raw.split(|c: char| !c.is_ascii_digit() && c != '-')
        .find(|s| !s.is_empty() && *s != "-")
        .and_then(|s| s.parse::<i32>().ok())
}

fn find_qcom_haptics_evdev() -> io::Result<c_int> {
    let mut entries: Vec<_> = fs::read_dir("/dev/input")?
        .flatten()
        .map(|e| e.path())
        .collect();
    entries.sort();

    let mut fallback_ff: Option<c_int> = None;
    for path in entries {
        let Some(name) = path.to_str() else { continue };
        if !name.contains("event") {
            continue;
        }
        let Ok(cpath) = CString::new(name) else { continue };
        let fd = unsafe { open(cpath.as_ptr(), O_RDWR) };
        if fd < 0 {
            continue;
        }
        let mut dev_name = [0u8; 64];
        unsafe { ioctl(fd, EVIOCGNAME_64, dev_name.as_mut_ptr()) };
        let dev_str = dev_name
            .split(|&b| b == 0)
            .next()
            .map(|b| String::from_utf8_lossy(b).into_owned())
            .unwrap_or_default();

        let mut caps = [0u8; 16];
        unsafe { ioctl(fd, EVIOCGBIT_FF, caps.as_mut_ptr()) };
        let has_ff = (caps[0x0a] & 0x06) != 0;

        if dev_str.contains("qcom-hv-haptics") || dev_str.contains("haptic") {
            if let Some(old) = fallback_ff {
                unsafe { close(old) };
            }
            return Ok(fd);
        }
        if has_ff && fallback_ff.is_none() {
            fallback_ff = Some(fd);
        } else {
            unsafe { close(fd) };
        }
    }

    fallback_ff.ok_or_else(|| {
        io::Error::new(
            io::ErrorKind::NotFound,
            "no qcom-hv-haptics FF input device found",
        )
    })
}
