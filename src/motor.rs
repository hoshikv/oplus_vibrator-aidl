use std::ffi::{c_char, c_int, c_long, c_ulong, c_void, CString};
use std::fs;
use std::io;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::thread;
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

extern "C" {
    fn open(path: *const c_char, oflag: c_int, ...) -> c_int;
    fn close(fd: c_int) -> c_int;
    fn read(fd: c_int, buf: *mut c_void, count: usize) -> isize;
    fn write(fd: c_int, buf: *const c_void, count: usize) -> isize;
    fn ioctl(fd: c_int, request: c_ulong, ...) -> c_int;
}

pub const SAMPLE_RATE: u32 = 24_000;

#[derive(Clone, Copy, PartialEq, Eq)]
enum HwMode {
    Idle,
    /// Dedicated SRAM waveform `(ram_effect_id, magnitude)` already configured in `aw86927`.
    Ram(i16, u16),
    Constant,
    Rtp,
}

pub struct Motor {
    sysfs_dir: PathBuf,
    evdev_fd: c_int,
    wave_fd: c_int,
    custom_wave_id: i16,
    period_size: usize,
    /// Persistent FF_PERIODIC slot for 1-shot SRAM taps (`play_ram`), never erased until Drop.
    ram_ff_id: i16,
    /// Persistent FF_PERIODIC slot for custom_wave RTP streaming (`play_pcm_cancellable`).
    rtp_ff_id: i16,
    /// Transient FF_CONSTANT slot (`play_constant`).
    const_ff_id: i16,
    hw_mode: HwMode,
    rtp_done_at: Option<Instant>,
    /// True iff `aw86927_rtp_work_routine` holds `pm_stay_awake("2-005a")` (RTP mode only).
    rtp_wakelock_held: bool,
    last_hw_gain: Option<i32>,
    f0_hz: f32,
    f0_raw: i32,
    lra_resistance: i32,
    /// aw8624 (miatoll): FF_GAIN is a no-op, gain lives in sysfs, no custom_wave PCM FIFO.
    aw8624: bool,
}

impl Motor {
    pub fn open() -> io::Result<Motor> {
        let sysfs_dir = find_awinic_sysfs()?;
        let evdev_fd = find_awinic_evdev()?;
        let aw8624 = fs::read_to_string(sysfs_dir.join("name"))
            .map(|n| n.trim() == AW8624_NAME)
            .unwrap_or(false);

        let (wave_fd, custom_wave_id, period_size) = open_custom_wave(&sysfs_dir);
        let f0_raw = read_sysfs_i32(&sysfs_dir, "f0_value")
            .or_else(|| read_sysfs_i32(&sysfs_dir, "f0"))
            .unwrap_or(1700);
        let f0_hz = if f0_raw > 500 {
            f0_raw as f32 / 10.0
        } else {
            170.0
        };
        let lra_resistance = read_sysfs_i32(&sysfs_dir, "lra_resistance").unwrap_or(0);

        let _ = fs::write(sysfs_dir.join("auto_boost"), "1");
        let _ = fs::write(sysfs_dir.join("ram_vbat_comp"), "0");
        let _ = fs::write(sysfs_dir.join("bst_vol"), "106 95");

        let mut m = Motor {
            sysfs_dir,
            evdev_fd,
            wave_fd,
            custom_wave_id,
            period_size: period_size.max(512),
            ram_ff_id: -1,
            rtp_ff_id: -1,
            const_ff_id: -1,
            hw_mode: HwMode::Idle,
            rtp_done_at: None,
            rtp_wakelock_held: false,
            last_hw_gain: None,
            f0_hz,
            f0_raw,
            lra_resistance,
            aw8624,
        };
        let _ = m.set_hw_gain(1.0);
        crate::alogi!(
            "motor opened: evdev_fd={} wave_fd={} custom_wave_id={} period={} f0={:.1}Hz",
            m.evdev_fd,
            m.wave_fd,
            m.custom_wave_id,
            m.period_size,
            m.f0_hz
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
        self.rtp_wakelock_held
    }

    pub fn calibrate(&mut self) {
        let _ = fs::write(self.sysfs_dir.join("cali"), "1");
        if let Some(v) = read_sysfs_i32(&self.sysfs_dir, "f0_value")
            .or_else(|| read_sysfs_i32(&self.sysfs_dir, "f0"))
        {
            if v > 500 {
                self.f0_raw = v;
                self.f0_hz = v as f32 / 10.0;
            }
        }
        if let Some(r) = read_sysfs_i32(&self.sysfs_dir, "lra_resistance") {
            self.lra_resistance = r;
        }
    }

    /// Maps normalized amplitude 0.0..=1.0 using exact stock OPlus FF_GAIN formula (0x1333..=0x7FFF).
    /// Deduplicates identical gain values to avoid queueing `aw86927_haptics_set_gain_work_routine`
    /// (which blocks ~10.1ms reading thermal_zone_get_temp).
    pub fn set_hw_gain(&mut self, amp: f32) -> io::Result<()> {
        let a = amp.clamp(0.0, 1.0);
        let gain = if self.aw8624 {
            // aw8624 gain register: 0x00..=0x80, used by RAM-loop (FF_CONSTANT) playback
            // floor at 0x28 like the RAM taps: lower gains barely move this LRA
            (0x28 + (a * 0x58 as f32).round() as i32).min(AW8624_GAIN_MAX)
        } else {
            (0x1333u32 + (a * 0x6cccu32 as f32) as u32).min(0x7fff) as i32
        };
        if self.last_hw_gain == Some(gain) {
            return Ok(());
        }
        let res = if self.aw8624 {
            fs::write(self.sysfs_dir.join("gain"), format!("{:#x}", gain))
        } else {
            self.write_ev_ff(FF_GAIN, gain)
        };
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

    /// Sends EV_FF(rtp_ff_id, 0) while `aw86927->activate_mode` is still 2 (RTP) so
    /// `aw86927_rtp_work_routine(state=0)` runs `pm_relax("2-005a")`.
    fn relax_rtp(&mut self, switching_mode: bool) {
        if self.rtp_ff_id >= 0 && (self.rtp_wakelock_held || self.hw_mode == HwMode::Rtp) {
            let _ = self.write_ev_ff(self.rtp_ff_id as u16, 0);
            self.rtp_wakelock_held = false;
            self.rtp_done_at = None;
            if self.hw_mode == HwMode::Rtp {
                self.hw_mode = HwMode::Idle;
            }
            if switching_mode {
                // Allow `[aw86927_vibrato]` (nice -20) to grab `&aw86927->lock` with `state == 0`
                // and call `pm_relax()` before EVIOCSFF switches `activate_mode` / sets `state = 1`.
                thread::sleep(Duration::from_millis(3));
            }
        }
    }

    pub fn idle_relax_rtp(&mut self) {
        if self.rtp_wakelock_held {
            self.relax_rtp(false);
        }
    }

    pub fn stop(&mut self) {
        // 1-shot SRAM (`HwMode::Ram`) finishes in ~12ms in AW86927 silicon and never holds
        // `pm_stay_awake`, so leave `ram_ff_id` & `HwMode::Ram` warm for 0-overhead typing!
        self.stop_constant_if_active();
        if self.rtp_wakelock_held || self.hw_mode == HwMode::Rtp {
            self.relax_rtp(false);
        }
    }

    /// Plays continuous RAM-loop buzz using FF_CONSTANT for `duration_ms` at `amp` (0.0..=1.0).
    pub fn play_constant(&mut self, duration_ms: u16, amp: f32) -> io::Result<()> {
        self.stop_constant_if_active();
        if self.rtp_wakelock_held || self.hw_mode == HwMode::Rtp {
            self.relax_rtp(true);
        }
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
        let level = (0x3fffu32 + (a * 0x4000 as f32) as u32).min(0x7fff) as i16;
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

    /// Plays a preloaded aw86927 hardware SRAM waveform (`ram_effect_id` 0..5, e.g. 2=tick, 4=pop)
    /// via AW86927_ACTIVATE_RAM_MODE.
    /// Reuses a persistent uploaded FF_PERIODIC slot without FF_GAIN or EVIOCRMFF so consecutive
    /// Gboard taps execute as a single 24-byte `EV_FF(id, 1)` write (<3us, ~2.7ms LRA response).
    pub fn play_ram(&mut self, ram_effect_id: i16, amp: f32) -> io::Result<()> {
        let a = amp.clamp(0.0, 1.0);
        if a <= 0.001 {
            return Ok(());
        }
        self.stop_constant_if_active();
        if self.rtp_wakelock_held || self.hw_mode == HwMode::Rtp {
            self.relax_rtp(true);
        }

        // aw86927_haptic_effect_strength maps magnitude 0x0000..0x7FFF -> level 0x1E..0x80
        // directly inside `aw86927_haptic_play_effect_seq` (no FF_GAIN write needed).
        let mag = if self.aw8624 {
            aw8624_tap_magnitude(a)
        } else {
            (0x3fffu32 + (a * 0x4000u32 as f32) as u32).min(0x7fff) as u16
        };

        if self.ram_ff_id >= 0 && self.hw_mode == HwMode::Ram(ram_effect_id, mag) {
            return self.write_ev_ff(self.ram_ff_id as u16, 1);
        }

        let mut custom_data = [0i16; 3];
        custom_data[0] = if self.aw8624 {
            aw8624_ram_id(ram_effect_id)
        } else {
            ram_effect_id
        };

        let mut effect = [0u8; 48];
        effect[0..2].copy_from_slice(&FF_PERIODIC.to_le_bytes());
        effect[2..4].copy_from_slice(&self.ram_ff_id.to_le_bytes());
        effect[16..18].copy_from_slice(&FF_CUSTOM.to_le_bytes());
        effect[20..22].copy_from_slice(&mag.to_le_bytes());
        effect[36..40].copy_from_slice(&3u32.to_le_bytes());
        effect[40..48].copy_from_slice(&(custom_data.as_ptr() as u64).to_le_bytes());

        let id = self.upload_effect(&mut effect)?;
        self.ram_ff_id = id;
        self.hw_mode = HwMode::Ram(ram_effect_id, mag);
        self.write_ev_ff(id as u16, 1)
    }

    /// Streams 24 kHz signed 8-bit PCM via aw86927 custom_wave RTP FIFO.
    /// `amp` (0.0..=1.0) scales the PCM amplitude cleanly with full hardware headroom.
    /// Checks `gen_arc == expected_gen` between chunks so stop/new-effect cancels immediately.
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
        if self.wave_fd < 0 || self.custom_wave_id < 0 {
            let dur = ((pcm.len() * 1000) / SAMPLE_RATE as usize).clamp(15, 5000) as u16;
            // no PCM FIFO: short effects play the closest preloaded RAM tap, long ones buzz
            if self.aw8624 && dur <= AW8624_TAP_MAX_MS {
                return self.play_ram(aw8624_tap_for_duration(dur), a);
            }
            return self.play_constant(dur, a);
        }

        // Only send EV_FF(rtp_ff_id, 0) if a previous RTP stream is still actively draining;
        // if it already drained, updating `rtp_ff_id` in-place calls `rb_init()` without a 15ms stop stall.
        if self.rtp_ff_id >= 0
            && self.hw_mode == HwMode::Rtp
            && self
                .rtp_done_at
                .map(|t| Instant::now() < t)
                .unwrap_or(false)
        {
            let _ = self.write_ev_ff(self.rtp_ff_id as u16, 0);
        }

        // Keep hardware DAC at full headroom (0x7FFF -> level 0x80) and apply slider scaling
        // cleanly once on PCM samples so max intensity hits full punch without double-attenuation.
        let _ = self.set_hw_gain(1.0);

        let mut custom_data = [0i16; 3];
        custom_data[0] = self.custom_wave_id;

        let mut effect = [0u8; 48];
        effect[0..2].copy_from_slice(&FF_PERIODIC.to_le_bytes());
        effect[2..4].copy_from_slice(&self.rtp_ff_id.to_le_bytes());
        // u.periodic.waveform at offset 16
        effect[16..18].copy_from_slice(&FF_CUSTOM.to_le_bytes());
        // u.periodic.magnitude at offset 20
        effect[20..22].copy_from_slice(&0x7fffu16.to_le_bytes());
        // u.periodic.custom_len at offset 36 (u32)
        effect[36..40].copy_from_slice(&3u32.to_le_bytes());
        // u.periodic.custom_data ptr at offset 40 (u64)
        effect[40..48].copy_from_slice(&(custom_data.as_ptr() as u64).to_le_bytes());

        let id = self.upload_effect(&mut effect)?;
        self.rtp_ff_id = id;
        self.hw_mode = HwMode::Rtp;
        self.rtp_wakelock_held = true;
        if let Err(e) = self.write_ev_ff(id as u16, 1) {
            self.relax_rtp(false);
            return Err(e);
        }

        let period = self.period_size;
        let mut chunk = Vec::with_capacity(period);
        let mut offset = 0usize;
        while offset < pcm.len() {
            if gen_arc.load(Ordering::SeqCst) != expected_gen {
                self.relax_rtp(false);
                return Ok(());
            }
            let end = (offset + period).min(pcm.len());
            chunk.clear();
            for &s in &pcm[offset..end] {
                let scaled = ((s as f32) * a).round().clamp(-128.0, 127.0) as i8;
                chunk.push(scaled as u8);
            }
            if write_all_retry(self.wave_fd, &chunk).is_err() {
                self.relax_rtp(false);
                return Err(io::Error::last_os_error());
            }
            offset = end;
        }

        // aw86927_custom_wave_store calls rb_end() only when count % period_size != 0 || count < period_size.
        // If total PCM length was an exact multiple of period_size, send 1 zero byte to signal EOS.
        if pcm.len() % period == 0 {
            let _ = write_all_retry(self.wave_fd, &[0u8]);
        }

        let dur_ms = ((pcm.len() as u64 * 1000) / SAMPLE_RATE as u64).max(5);
        self.rtp_done_at = Some(Instant::now() + Duration::from_millis(dur_ms + 20));

        Ok(())
    }

    fn upload_effect(&mut self, effect: &mut [u8; 48]) -> io::Result<i16> {
        loop {
            let rc = unsafe { ioctl(self.evdev_fd, EVIOCSFF, effect.as_mut_ptr()) };
            if rc != -1 {
                let id = i16::from_le_bytes([effect[2], effect[3]]);
                return Ok(id);
            }
            let err = io::Error::last_os_error();
            if err.raw_os_error() != Some(EINTR) {
                crate::aloge!("EVIOCSFF failed: {}", err);
                return Err(err);
            }
        }
    }
}

impl Drop for Motor {
    fn drop(&mut self) {
        self.stop_constant_if_active();
        self.relax_rtp(false);
        if self.rtp_ff_id >= 0 {
            self.remove_ff_slot(self.rtp_ff_id);
        }
        if self.ram_ff_id >= 0 {
            let _ = self.write_ev_ff(self.ram_ff_id as u16, 0);
            self.remove_ff_slot(self.ram_ff_id);
        }
        if self.wave_fd >= 0 {
            unsafe { close(self.wave_fd) };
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

const AW8624_NAME: &str = "aw8624_haptic";
const AW8624_GAIN_MAX: i32 = 0x80;
/// Longest PCM effect that maps to a single RAM tap instead of a RAM-loop buzz.
const AW8624_TAP_MAX_MS: u16 = 50;
/// Marker ids for the PCM fallback, outside the aw86927 SRAM id range (0..=5/6).
const AW8624_TAP_BASE: i16 = 100;

/// Excalibur DT RAM slots (`vib_effect_id_boundary = 10`), play time in ms:
/// 0:40 1:40 2:40 3:30 4:30 5:40(x3) 6:25 7:25 8:35 9:15.
fn aw8624_tap_for_duration(dur_ms: u16) -> i16 {
    AW8624_TAP_BASE
        + match dur_ms {
            0..=18 => 9,
            19..=27 => 6,
            28..=32 => 3,
            33..=37 => 8,
            _ => 0,
        }
}

/// RAM tap strength as an FF magnitude: level 0x28..=0x80 times 0xff. It never hits the
/// legacy 0x3fff/0x5fff/0x7fff strengths, so a kernel with linear aw8624 levels follows the
/// slider and an older kernel (gain_flag) still plays full strength.
fn aw8624_tap_magnitude(amp: f32) -> u16 {
    let level = 0x28 + (amp.clamp(0.0, 1.0) * 0x58 as f32).round() as u16;
    level * 0xff
}

/// Maps the aw86927 SRAM ids the service uses (4 = soft tick, 6 = crisp tap) and the
/// duration-picked fallback ids onto aw8624 RAM slots.
fn aw8624_ram_id(id: i16) -> i16 {
    match id {
        AW8624_TAP_BASE.. => id - AW8624_TAP_BASE,
        4 => 6,
        6 => 9,
        _ => id.clamp(0, 9),
    }
}

fn find_awinic_sysfs() -> io::Result<PathBuf> {
    let direct = PathBuf::from("/sys/bus/i2c/drivers/awinic_haptic/2-005a");
    if direct.exists() {
        return Ok(direct);
    }
    for entry in fs::read_dir("/sys/bus/i2c/devices")? {
        let Ok(e) = entry else { continue };
        let p = e.path();
        if let Ok(s) = fs::read_to_string(p.join("name")) {
            if s.trim() == "awinic_haptic" || s.trim() == AW8624_NAME {
                return Ok(p);
            }
        }
    }
    Err(io::Error::new(
        io::ErrorKind::NotFound,
        "awinic_haptic sysfs dir not found",
    ))
}

fn find_awinic_evdev() -> io::Result<c_int> {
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

        if dev_str.contains("awinic_haptic") || dev_str.contains("haptic") {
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

    fallback_ff.ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "no FF input device found"))
}

fn open_custom_wave(sysfs_dir: &PathBuf) -> (c_int, i16, usize) {
    let path = sysfs_dir.join("custom_wave");
    let Some(path_str) = path.to_str() else {
        return (-1, -1, 512);
    };
    let Ok(cpath) = CString::new(path_str) else {
        return (-1, -1, 512);
    };
    let fd = unsafe { open(cpath.as_ptr(), O_RDWR) };
    if fd < 0 {
        crate::aloge!("open {} failed: {}", path_str, io::Error::last_os_error());
        return (-1, -1, 512);
    }
    let mut buf = [0u8; 256];
    let n = unsafe { read(fd, buf.as_mut_ptr().cast(), buf.len() - 1) };
    if n <= 0 {
        unsafe { close(fd) };
        return (-1, -1, 512);
    }
    let text = String::from_utf8_lossy(&buf[..n as usize]);
    let mut wave_id = -1i16;
    let mut period_size = 512usize;
    for part in text.split(|c: char| c == ';' || c.is_whitespace()) {
        if let Some(v) = part.strip_prefix("custom_wave_id=") {
            if let Ok(id) = v.parse::<i16>() {
                wave_id = id;
            }
        } else if let Some(v) = part.strip_prefix("period_size=") {
            if let Ok(ps) = v.parse::<usize>() {
                if ps > 0 {
                    period_size = ps;
                }
            }
        }
    }
    if wave_id < 0 {
        unsafe { close(fd) };
        return (-1, -1, 512);
    }
    (fd, wave_id, period_size)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn aw8624_taps_land_in_dt_slots() {
        for d in 0..=AW8624_TAP_MAX_MS {
            let id = aw8624_ram_id(aw8624_tap_for_duration(d));
            assert!((0..10).contains(&id), "dur {} -> {}", d, id);
        }
        assert_eq!(aw8624_ram_id(aw8624_tap_for_duration(12)), 9);
        assert_eq!(aw8624_ram_id(aw8624_tap_for_duration(40)), 0);
        assert_eq!(aw8624_ram_id(4), 6);
        assert_eq!(aw8624_ram_id(6), 9);
    }

    #[test]
    fn aw8624_tap_magnitude_skips_legacy_strengths() {
        for i in 0..=1000 {
            let m = aw8624_tap_magnitude(i as f32 / 1000.0);
            assert!(![0, 0x3fff, 0x5fff, 0x7fff].contains(&m), "{:#x}", m);
            // kernel: level = (m * 0x80 + 0x3fff) / 0x7fff
            let level = (m as u32 * 0x80 + 0x3fff) / 0x7fff;
            assert!((0x28..=0x80).contains(&level));
        }
        assert_eq!((aw8624_tap_magnitude(1.0) as u32 * 0x80 + 0x3fff) / 0x7fff, 0x80);
    }
}
