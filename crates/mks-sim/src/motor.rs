//! Deterministic model of one MKS SERVO57D on the CAN bus.

use std::time::{Duration, Instant};

use mks_protocol::{
    CalibrationStatus, Command, CurrentStatus, Direction, Frame, GoHomeMode, GoHomeStatus,
    HomeState, Microstep, MotionStatus, MotorStatus, OutputWrite, PidLoop, PidPair, WorkMode, code,
};

use crate::params::MotorParams;

/// Encoder counts per revolution (`0x4000`).
const COUNTS_PER_REV: f64 = 16384.0;
/// Conversion rpm → encoder counts per second.
const RPM_TO_CPS: f64 = COUNTS_PER_REV / 60.0;
/// Angle-error units (`39H`) per encoder count (51200 per revolution).
const ANGLE_ERROR_PER_COUNT: f64 = 51200.0 / COUNTS_PER_REV;
/// Kinematics integration step.
const STEP: Duration = Duration::from_millis(1);
/// Minimum speed of a position move near its target, so moves always finish.
const MIN_CREEP_RPM: f64 = 1.0;
/// Acceleration used when homing (the manual defines no homing acceleration).
const HOMING_ACC: u8 = 200;
/// Commanded-vs-actual error that trips the overcurrent stall protection (1/16 rev).
const OVERCURRENT_TRIP_COUNTS: f64 = COUNTS_PER_REV / 16.0;
/// Simulated bus voltage reported by `38H`.
const BUS_VOLTAGE_MV: u16 = 24_000;

/// Version info reported by `40H`: board S57D_CAN, firmware 1.0.9, CAN boot loader.
const HARDWARE_S57D_CAN: u8 = 4;
const FIRMWARE: [u8; 3] = [1, 0, 9];
const BOOT_CAN: u8 = 0x20;

/// Read-only codes that can be reported periodically with `01H`.
const REPORTABLE: [u8; 12] = [
    code::READ_ENCODER_CARRY,
    code::READ_ENCODER_ADDITION,
    code::READ_SPEED,
    code::READ_PULSES,
    code::READ_IO,
    code::READ_ENCODER_RAW,
    code::READ_VOLTAGE_CURRENT,
    code::READ_ANGLE_ERROR,
    code::READ_ENABLE,
    code::READ_HOME_STATUS,
    code::READ_STALL,
    code::READ_MOTOR_STATUS,
];

/// Acceleration in rpm per second for the `acc` parameter (manual 9.1): the speed
/// changes by 1 rpm every `(256 - acc) * 50 µs`; `acc = 0` means no ramp.
pub fn acc_rpm_per_s(acc: u8) -> f64 {
    if acc == 0 {
        f64::INFINITY
    } else {
        20_000.0 / f64::from(256 - u16::from(acc))
    }
}

/// Moves `v` towards `target` by at most `dv`.
fn approach(v: f64, target: f64, dv: f64) -> f64 {
    if (target - v).abs() <= dv {
        target
    } else {
        v + dv.copysign(target - v)
    }
}

/// Sign of a direction in encoder coordinates: CCW counts up (manual 5.1.1/5.1.3).
fn dir_sign(dir: Direction) -> f64 {
    match dir {
        Direction::Ccw => 1.0,
        Direction::Cw => -1.0,
    }
}

/// What the motor is currently doing.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Motion {
    Idle,
    /// Speed mode (`F6H`) with signed target speed in rpm.
    Speed {
        target_rpm: f64,
        acc: u8,
        until: Option<Instant>,
        active: bool,
    },
    /// Decelerating to standstill; reports `code` status 2 when stopped.
    Stopping {
        code: u8,
        acc: u8,
        active: bool,
    },
    /// Point-to-point move to `target` (encoder counts).
    Position {
        code: u8,
        target: f64,
        max_rpm: f64,
        acc: u8,
        active: bool,
        homing: bool,
    },
}

impl Motion {
    /// Code and active flag of the motion, for status messages.
    fn report(&self) -> Option<(u8, bool)> {
        match *self {
            Motion::Idle => None,
            Motion::Speed { active, .. } => Some((code::SPEED_MODE, active)),
            Motion::Stopping { code, active, .. } | Motion::Position { code, active, .. } => {
                Some((code, active))
            }
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct AutoReport {
    code: u8,
    interval: Duration,
    next: Option<Instant>,
}

/// Snapshot of the observable state of a [`SimMotor`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorState {
    /// Current CAN ID.
    pub can_id: u16,
    /// Current work mode.
    pub work_mode: WorkMode,
    /// Current microstep setting.
    pub microstep: Microstep,
    /// Motor enabled (shaft locked by the driver).
    pub enabled: bool,
    /// Accumulated encoder value (`31H`), 0x4000 per revolution.
    pub position: i64,
    /// Actual speed in rpm (CCW positive).
    pub speed_rpm: f64,
    /// Running status as reported by `F1H`.
    pub status: MotorStatus,
    /// Position angle error (`39H`), 51200 = 360°.
    pub angle_error: i32,
    /// Stall protection triggered (`3EH`).
    pub stalled: bool,
    /// Rotor mechanically locked by fault injection.
    pub rotor_locked: bool,
    /// Encoder calibrated.
    pub calibrated: bool,
    /// Calibration in progress.
    pub calibrating: bool,
    /// Homing in progress.
    pub homing: bool,
}

/// A simulated MKS SERVO57D.
///
/// The model is deterministic and has no threads: feed it received frames with
/// [`SimMotor::handle_frame`] and advance time with [`SimMotor::tick`]. Both return the
/// frames the motor sends.
///
/// # Modelling (manual V1.0.9)
///
/// * Frames are accepted for the motor's CAN ID, the broadcast ID 0 and its group ID;
///   only frames addressed to its own ID are answered. Frames with a wrong checksum,
///   unknown codes or invalid parameters are ignored.
/// * Motion commands (`F4H`/`F5H`/`F6H`/`FDH`/`FEH`) and go-home (`91H`) reply
///   immediately with status 1 (started) or 0 (failed: not a bus mode, disabled,
///   stalled, calibrating or homing); position moves later send 2 (completed). With
///   the sync flag (`4AH`) they reply 5 and wait for `4BH`. `8CH` controls these replies:
///   `respond = false` suppresses them all, `active = false` only the completion.
/// * Speed and acceleration follow 9.1: the speed ramps by 1 rpm every
///   `(256 - acc) * 50 µs`, `acc = 0` changes speed instantly; speeds are clamped to the
///   maximum of the work mode and scaled by `16 / microstep` for microsteps other than
///   16/32/64. Position moves use a trapezoidal profile. CCW counts up.
/// * A stop (speed 0) replies 1 and, after decelerating, 2 (immediately for `acc = 0`);
///   a stop while already standing still replies 2 at once.
/// * Position commands may be re-issued while running; the new target replaces the
///   old one (manual 11.4 "real-time update") without a completion for the old one.
#[derive(Debug, Clone)]
pub struct SimMotor {
    params: MotorParams,
    enabled: bool,
    calibrated: bool,
    stalled: bool,
    rotor_locked: bool,
    /// Commanded position in encoder counts (relative to the zero point).
    cmd_pos: f64,
    /// Actual shaft position in encoder counts (relative to the zero point).
    pos: f64,
    /// Offset of the zero point in raw encoder counts (`35H` = `pos + zero_offset`).
    zero_offset: f64,
    /// Commanded speed in rpm, CCW positive.
    vel: f64,
    phase: MotorStatus,
    motion: Motion,
    pending_sync: Option<(Command, bool)>,
    calibrating: Option<(Instant, bool)>,
    calibration_time: Duration,
    home_travel: f64,
    home_single: HomeState,
    home_state: HomeState,
    inputs: (bool, bool),
    outputs: (bool, bool),
    auto_reports: Vec<AutoReport>,
    last_time: Option<Instant>,
    last_rx: Option<Instant>,
    outbox: Vec<Frame>,
}

impl SimMotor {
    /// A motor with CAN ID `id`, configured for bus control (`SR_vFOC`), disabled,
    /// calibrated, at position 0. All other parameters are factory defaults.
    pub fn new(id: u16) -> Self {
        let params = MotorParams {
            can_id: id,
            work_mode: WorkMode::SrVfoc,
            ..MotorParams::default()
        };
        Self::with_params(params)
    }

    /// A motor with the given parameters, disabled, calibrated, at position 0.
    pub fn with_params(params: MotorParams) -> Self {
        SimMotor {
            params,
            enabled: false,
            calibrated: true,
            stalled: false,
            rotor_locked: false,
            cmd_pos: 0.0,
            pos: 0.0,
            zero_offset: 0.0,
            vel: 0.0,
            phase: MotorStatus::Stopped,
            motion: Motion::Idle,
            pending_sync: None,
            calibrating: None,
            calibration_time: Duration::from_secs(3),
            home_travel: COUNTS_PER_REV / 2.0,
            home_single: HomeState::Failed,
            home_state: HomeState::Failed,
            // Inputs idle high: with the default home trigger level (low) the switches read "open".
            inputs: (true, true),
            outputs: (false, false),
            auto_reports: Vec::new(),
            last_time: None,
            last_rx: None,
            outbox: Vec::new(),
        }
    }

    /// The current CAN ID (changes with `8BH`).
    pub fn id(&self) -> u16 {
        self.params.can_id
    }

    /// The configuration parameters.
    pub fn params(&self) -> &MotorParams {
        &self.params
    }

    /// Mutable access to the configuration parameters (e.g. to preconfigure a test).
    pub fn params_mut(&mut self) -> &mut MotorParams {
        &mut self.params
    }

    /// Enables or disables the motor directly (without a CAN command).
    pub fn set_enabled(&mut self, enabled: bool) {
        if !enabled {
            self.abort_motion();
        }
        self.enabled = enabled;
    }

    /// Sets the IN_1/IN_2 input levels reported by `34H`.
    pub fn set_inputs(&mut self, in1: bool, in2: bool) {
        self.inputs = (in1, in2);
    }

    /// Duration of an encoder calibration (`80H`); default 3 s.
    pub fn set_calibration_time(&mut self, time: Duration) {
        self.calibration_time = time;
    }

    /// Distance in encoder counts the motor travels before the simulated home switch
    /// triggers during "return to zero" (`91H`); default half a revolution.
    pub fn set_home_travel(&mut self, counts: u32) {
        self.home_travel = f64::from(counts);
    }

    /// Locks (`true`) or frees the rotor mechanically (fault injection).
    ///
    /// While locked the shaft does not move, the angle error grows with the commanded
    /// motion and, if the overcurrent (`88H`) or position-error (`9DH`) protection is
    /// enabled, the stall protection trips: the motor is disabled, the running motion
    /// fails (status 0) and `3EH` reports stalled until `3DH` releases it. Freeing the
    /// rotor lets the shaft catch up with the commanded position.
    pub fn set_rotor_locked(&mut self, locked: bool) {
        self.rotor_locked = locked;
        if !locked {
            self.pos = self.cmd_pos;
        }
    }

    /// Trips the stall protection immediately, regardless of the protection settings.
    pub fn trigger_stall_protection(&mut self) {
        if let Some((code, active)) = self.motion.report() {
            self.send_if(active, &[code, MotionStatus::Failed.as_byte()]);
        }
        self.abort_motion();
        self.stalled = true;
        self.enabled = false;
    }

    /// Snapshot of the observable state.
    pub fn state(&self) -> MotorState {
        MotorState {
            can_id: self.params.can_id,
            work_mode: self.params.work_mode,
            microstep: self.params.microstep,
            enabled: self.enabled,
            position: self.position(),
            speed_rpm: self.actual_rpm(),
            status: self.motor_status(),
            angle_error: self.angle_error(),
            stalled: self.stalled,
            rotor_locked: self.rotor_locked,
            calibrated: self.calibrated,
            calibrating: self.calibrating.is_some(),
            homing: self.is_homing(),
        }
    }

    /// Processes a received frame at time `now`.
    ///
    /// Returns the frames the motor sends: asynchronous messages that became due up to
    /// `now`, followed by the replies to `frame`.
    pub fn handle_frame(&mut self, frame: &Frame, now: Instant) -> Vec<Frame> {
        self.advance(now);
        let id = frame.id();
        let direct = id == self.params.can_id;
        let addressed = direct || id == 0 || self.params.group_id == Some(id);
        if addressed {
            if let Ok(cmd) = Command::decode_with(frame, self.params.checksum_mode) {
                self.last_rx = Some(now);
                self.execute(cmd, now, direct);
            }
        }
        std::mem::take(&mut self.outbox)
    }

    /// Advances the simulation to `now` and returns asynchronous messages (motion
    /// completion, calibration result, periodic reports, protection events).
    pub fn tick(&mut self, now: Instant) -> Vec<Frame> {
        self.advance(now);
        std::mem::take(&mut self.outbox)
    }

    // ----- derived values -------------------------------------------------------------

    fn position(&self) -> i64 {
        self.pos.round() as i64
    }

    fn actual_rpm(&self) -> f64 {
        if self.rotor_locked { 0.0 } else { self.vel }
    }

    fn angle_error(&self) -> i32 {
        ((self.cmd_pos - self.pos) * ANGLE_ERROR_PER_COUNT).round() as i32
    }

    fn is_homing(&self) -> bool {
        matches!(self.motion, Motion::Position { homing: true, .. })
    }

    fn is_moving(&self) -> bool {
        self.motion != Motion::Idle || self.vel != 0.0
    }

    fn motor_status(&self) -> MotorStatus {
        if self.calibrating.is_some() {
            MotorStatus::Calibrating
        } else if !self.params.work_mode.is_bus_mode() {
            MotorStatus::QueryFailed
        } else if self.is_homing() {
            MotorStatus::Homing
        } else if !self.is_moving() {
            MotorStatus::Stopped
        } else {
            self.phase
        }
    }

    fn pulses_per_rev(&self) -> f64 {
        200.0 * f64::from(self.params.microstep.get())
    }

    fn pulses_to_counts(&self, pulses: f64) -> f64 {
        pulses * COUNTS_PER_REV / self.pulses_per_rev()
    }

    /// Actual rpm for a speed parameter (manual 9.1).
    fn effective_rpm(&self, speed: u16) -> f64 {
        let ms = self.params.microstep.get();
        let rpm = if matches!(ms, 16 | 32 | 64) {
            f64::from(speed)
        } else {
            f64::from(speed) * 16.0 / f64::from(ms)
        };
        rpm.min(f64::from(self.params.work_mode.max_rpm()))
    }

    fn can_move(&self) -> bool {
        self.params.work_mode.is_bus_mode()
            && self.enabled
            && !self.stalled
            && self.calibrating.is_none()
            && !self.is_homing()
    }

    // ----- output helpers -------------------------------------------------------------

    fn send(&mut self, payload: &[u8]) {
        if let Ok(f) = Frame::with_checksum(self.params.can_id, payload, self.params.checksum_mode)
        {
            self.outbox.push(f);
        }
    }

    fn send_if(&mut self, cond: bool, payload: &[u8]) {
        if cond {
            self.send(payload);
        }
    }

    fn ack(&mut self, answer: bool, code: u8, ok: bool) {
        self.send_if(answer, &[code, u8::from(ok)]);
    }

    // ----- time -----------------------------------------------------------------------

    fn advance(&mut self, now: Instant) {
        let Some(mut t) = self.last_time else {
            self.last_time = Some(now);
            return;
        };
        if now <= t {
            return;
        }
        while t < now {
            if !self.is_moving() {
                break;
            }
            let dt = STEP.min(now - t);
            t += dt;
            self.step(t, dt.as_secs_f64());
        }
        self.last_time = Some(now);

        if let Some((until, answer)) = self.calibrating {
            if now >= until {
                self.calibrating = None;
                self.calibrated = true;
                self.send_if(
                    answer,
                    &[code::CALIBRATE, CalibrationStatus::Success.as_byte()],
                );
            }
        }

        if self.params.heartbeat_ms > 0 && self.is_moving() {
            let timeout = Duration::from_millis(u64::from(self.params.heartbeat_ms));
            if self
                .last_rx
                .is_some_and(|rx| now.saturating_duration_since(rx) > timeout)
            {
                self.abort_motion();
            }
        }

        self.auto_report(now);
    }

    fn auto_report(&mut self, now: Instant) {
        let mut due = Vec::new();
        for r in &mut self.auto_reports {
            let mut next = r.next.unwrap_or(now + r.interval);
            // Catch up on missed periods, but never flood the bus.
            let mut sent = 0;
            while next <= now && sent < 100 {
                due.push(r.code);
                next += r.interval;
                sent += 1;
            }
            if next <= now {
                next = now + r.interval;
            }
            r.next = Some(next);
        }
        for c in due {
            if let Some(payload) = self.read_reply(c) {
                self.send(&payload);
            }
        }
    }

    /// One integration step ending at `t` of length `dt` seconds.
    fn step(&mut self, t: Instant, dt: f64) {
        let before = self.vel.abs();
        match self.motion {
            Motion::Idle => self.vel = approach(self.vel, 0.0, f64::INFINITY),
            Motion::Speed {
                target_rpm,
                acc,
                until,
                active,
            } => {
                if until.is_some_and(|u| t - Duration::from_secs_f64(dt) >= u) {
                    self.motion = Motion::Stopping {
                        code: code::SPEED_MODE,
                        acc,
                        active,
                    };
                }
                let target = if matches!(self.motion, Motion::Speed { .. }) {
                    target_rpm
                } else {
                    0.0
                };
                self.vel = approach(self.vel, target, acc_rpm_per_s(acc) * dt);
                self.cmd_pos += self.vel * RPM_TO_CPS * dt;
                if self.vel == 0.0 && !matches!(self.motion, Motion::Speed { .. }) {
                    self.motion = Motion::Idle;
                    self.send_if(
                        active,
                        &[code::SPEED_MODE, MotionStatus::Completed.as_byte()],
                    );
                }
            }
            Motion::Stopping { code, acc, active } => {
                self.vel = approach(self.vel, 0.0, acc_rpm_per_s(acc) * dt);
                self.cmd_pos += self.vel * RPM_TO_CPS * dt;
                if self.vel == 0.0 {
                    self.motion = Motion::Idle;
                    self.send_if(active, &[code, MotionStatus::Completed.as_byte()]);
                }
            }
            Motion::Position {
                code,
                target,
                max_rpm,
                acc,
                active,
                homing,
            } => {
                let remaining = target - self.cmd_pos;
                let dir = if remaining >= 0.0 { 1.0 } else { -1.0 };
                let rate = acc_rpm_per_s(acc);
                let dv = rate * dt;
                if self.vel * dir < 0.0 {
                    // Moving away from the (updated) target: brake first.
                    self.vel = approach(self.vel, 0.0, dv);
                    self.cmd_pos += self.vel * RPM_TO_CPS * dt;
                } else {
                    let cur = self.vel.abs();
                    let brake_limit = (2.0 * rate * remaining.abs() / RPM_TO_CPS).sqrt();
                    let limit = max_rpm.min(brake_limit);
                    let new = if cur < limit {
                        (cur + dv).min(limit)
                    } else {
                        (cur - dv).max(limit)
                    }
                    .max(MIN_CREEP_RPM.min(max_rpm));
                    let travel = new * RPM_TO_CPS * dt;
                    if travel >= remaining.abs() {
                        self.cmd_pos = target;
                        self.vel = 0.0;
                        self.motion = Motion::Idle;
                        if !self.rotor_locked {
                            self.pos = self.cmd_pos;
                        }
                        self.finish_position(code, active, homing);
                    } else {
                        self.vel = dir * new;
                        self.cmd_pos += dir * travel;
                    }
                }
            }
        }
        let after = self.vel.abs();
        self.phase = if after > before {
            MotorStatus::Accelerating
        } else if after < before {
            MotorStatus::Decelerating
        } else {
            MotorStatus::FullSpeed
        };
        if !self.rotor_locked {
            self.pos = self.cmd_pos;
        } else {
            self.check_protection();
        }
    }

    fn finish_position(&mut self, code: u8, active: bool, homing: bool) {
        if homing {
            // The home switch position becomes the zero point.
            self.zero_offset += self.pos;
            self.pos = 0.0;
            self.cmd_pos = 0.0;
            self.home_state = HomeState::Success;
            self.send_if(active, &[code, GoHomeStatus::Completed.as_byte()]);
        } else {
            self.send_if(active, &[code, MotionStatus::Completed.as_byte()]);
        }
    }

    fn check_protection(&mut self) {
        if !self.enabled {
            return;
        }
        let error = (self.cmd_pos - self.pos).abs();
        let overcurrent = self.params.stall_protection && error > OVERCURRENT_TRIP_COUNTS;
        let pos_error = self.params.position_error_protection
            && error > f64::from(self.params.position_error_limit) * COUNTS_PER_REV / 28000.0;
        if overcurrent || pos_error {
            self.trigger_stall_protection();
        }
    }

    /// Stops immediately without any message (disable, emergency stop, heartbeat).
    fn abort_motion(&mut self) {
        if self.is_homing() {
            self.home_state = HomeState::Failed;
        }
        self.motion = Motion::Idle;
        self.vel = 0.0;
        self.pending_sync = None;
        if self.rotor_locked {
            self.cmd_pos = self.pos;
        } else {
            self.pos = self.cmd_pos;
        }
    }

    fn restart(&mut self) {
        self.abort_motion();
        self.enabled = false;
        self.stalled = false;
        self.calibrating = None;
        self.auto_reports.clear();
        self.last_rx = None;
        // The accumulated encoder value restarts from the single-turn angle.
        let raw = (self.pos + self.zero_offset).rem_euclid(COUNTS_PER_REV);
        self.zero_offset = 0.0;
        self.pos = raw;
        self.cmd_pos = raw;
        self.home_single = HomeState::Failed;
        self.home_state = HomeState::Failed;
    }

    // ----- command execution ----------------------------------------------------------

    /// Payload of the answer to a read-only command, if `c` is one.
    fn read_reply(&self, c: u8) -> Option<Vec<u8>> {
        let mut p = vec![c];
        match c {
            code::READ_ENCODER_CARRY => {
                let counts = self.position();
                let carry = counts.div_euclid(0x4000) as i32;
                let value = counts.rem_euclid(0x4000) as u16;
                p.extend_from_slice(&carry.to_be_bytes());
                p.extend_from_slice(&value.to_be_bytes());
            }
            code::READ_ENCODER_ADDITION => p.extend_from_slice(&i48(self.position())),
            code::READ_ENCODER_RAW => {
                p.extend_from_slice(&i48((self.pos + self.zero_offset).round() as i64));
            }
            code::READ_SPEED => {
                let rpm = self.actual_rpm().round() as i16;
                p.extend_from_slice(&rpm.to_be_bytes());
            }
            code::READ_PULSES => {
                let pulses = (self.pos * self.pulses_per_rev() / COUNTS_PER_REV).round() as i32;
                p.extend_from_slice(&pulses.to_be_bytes());
            }
            code::READ_IO => p.push(
                u8::from(self.inputs.0)
                    | (u8::from(self.inputs.1) << 1)
                    | (u8::from(self.outputs.0) << 2)
                    | (u8::from(self.outputs.1) << 3),
            ),
            code::READ_VOLTAGE_CURRENT => {
                let ma = if !self.enabled {
                    0
                } else if self.is_moving() {
                    self.params.current_ma
                } else {
                    (u32::from(self.params.current_ma)
                        * u32::from(self.params.hold_current.percent())
                        / 100) as u16
                };
                p.extend_from_slice(&BUS_VOLTAGE_MV.to_be_bytes());
                p.extend_from_slice(&ma.to_be_bytes());
            }
            code::READ_ANGLE_ERROR => p.extend_from_slice(&self.angle_error().to_be_bytes()),
            code::READ_ENABLE => p.push(u8::from(self.enabled)),
            code::READ_HOME_STATUS => {
                p.push(self.home_single.as_byte());
                p.push(self.home_state.as_byte());
            }
            code::READ_STALL => p.push(u8::from(self.stalled)),
            code::READ_MOTOR_STATUS => p.push(self.motor_status().as_byte()),
            code::READ_VERSION => {
                p.push((u8::from(self.calibrated) << 4) | HARDWARE_S57D_CAN);
                p.extend_from_slice(&FIRMWARE);
                p.push(BOOT_CAN);
            }
            _ => return None,
        }
        Some(p)
    }

    /// The set command describing the current value of parameter `c` (for `00H`).
    fn param_command(&self, c: u8, sub: Option<u8>) -> Option<Command> {
        let p = &self.params;
        Some(match c {
            code::SET_SYNC_MODE => Command::SetSyncMode(p.sync_mode),
            code::SET_CHECKSUM_MODE => Command::SetChecksumMode(p.checksum_mode),
            code::SET_WORK_MODE => Command::SetWorkMode(p.work_mode),
            code::SET_CURRENT => Command::SetCurrent {
                milliamps: p.current_ma,
                save: true,
            },
            code::SET_MICROSTEP => Command::SetMicrostep(p.microstep),
            code::SET_EN_LEVEL => Command::SetEnLevel(p.en_level),
            code::SET_DIRECTION => Command::SetDirection(p.direction),
            code::SET_AUTO_SCREEN_OFF => Command::SetAutoScreenOff(p.auto_screen_off),
            code::SET_STALL_PROTECTION => Command::SetStallProtection(p.stall_protection),
            code::SET_INTERPOLATION => Command::SetInterpolation(p.interpolation),
            code::SET_CAN_BITRATE => Command::SetCanBitrate(p.bitrate),
            code::SET_CAN_ID => Command::SetCanId(p.can_id),
            code::SET_SLAVE_RESPOND => Command::SetSlaveRespond {
                respond: p.respond,
                active: p.active,
            },
            code::SET_GROUP_ID => Command::SetGroupId(p.group_id?),
            code::SET_KEY_LOCK => Command::SetKeyLock(p.key_lock),
            code::SET_HOME_PARAMS => Command::SetHomeParams(p.home),
            code::SET_HOME_OFFSET_CURRENT => Command::SetHomeOffsetCurrent {
                offset: p.home_offset,
                milliamps: p.home_current_ma,
            },
            code::SET_POSITION_THRESHOLD => Command::SetPositionThreshold {
                enabled: p.position_threshold_enabled,
                threshold: p.position_threshold,
            },
            code::SET_PID_VFOC | code::SET_PID_CLOSE => {
                let (pid_loop, values) = if c == code::SET_PID_VFOC {
                    (PidLoop::Vfoc, p.pid_vfoc)
                } else {
                    (PidLoop::Close, p.pid_close)
                };
                let pair = PidPair::from_byte(sub.unwrap_or(0))?;
                let (first, second) = match pair {
                    PidPair::KpKi => (values[0], values[1]),
                    PidPair::KdKv => (values[2], values[3]),
                };
                Command::SetPid {
                    pid_loop,
                    pair,
                    first,
                    second,
                }
            }
            code::SET_HEARTBEAT => Command::SetHeartbeat {
                timeout_ms: p.heartbeat_ms,
            },
            code::SET_PULSE_DIVIDER => Command::SetPulseDivider {
                high_start: p.pulse_divider_high_start,
                period: p.pulse_divider_period,
            },
            code::SET_SINGLE_TURN_HOME => Command::SetSingleTurnHome(p.single_turn_home),
            code::SET_HOLD_CURRENT => Command::SetHoldCurrent(p.hold_current),
            code::SET_POSITION_ERROR_PROTECTION => Command::SetPositionErrorProtection {
                enabled: p.position_error_protection,
                time: p.position_error_time,
                errors: p.position_error_limit,
            },
            code::SET_LIMIT_REMAP => Command::SetLimitRemap(p.limit_remap),
            code::SET_POWER_ON_AUTORUN => Command::SetPowerOnAutoRun(p.power_on_autorun),
            _ => return None,
        })
    }

    fn execute(&mut self, cmd: Command, now: Instant, answer: bool) {
        use Command as C;
        let c = cmd.code();
        match cmd {
            C::ReadParam { code: pc, sub } => {
                if !answer {
                    return;
                }
                let encoded = self.param_command(pc, sub).and_then(|pcmd| {
                    pcmd.encode_with(self.params.can_id, self.params.checksum_mode)
                        .ok()
                });
                match encoded {
                    Some(f) => self.outbox.push(f),
                    None => self.send(&[pc, 0xFF, 0xFF]),
                }
            }
            C::SetAutoReport {
                code: rc,
                interval_ms,
            } => {
                let ok = REPORTABLE.contains(&rc);
                if ok {
                    self.auto_reports.retain(|r| r.code != rc);
                    if interval_ms > 0 {
                        self.auto_reports.push(AutoReport {
                            code: rc,
                            interval: Duration::from_millis(u64::from(interval_ms)),
                            next: Some(now + Duration::from_millis(u64::from(interval_ms))),
                        });
                    }
                }
                self.send_if(answer, &[code::AUTO_REPORT, rc, u8::from(ok)]);
            }
            C::ReadEncoderCarry
            | C::ReadEncoderAddition
            | C::ReadSpeed
            | C::ReadPulses
            | C::ReadIo
            | C::ReadEncoderRaw
            | C::ReadVoltageCurrent
            | C::ReadAngleError
            | C::ReadEnable
            | C::ReadHomeStatus
            | C::ReadStall
            | C::ReadVersion
            | C::ReadMotorStatus => {
                if answer {
                    if let Some(p) = self.read_reply(c) {
                        self.send(&p);
                    }
                }
            }
            C::WriteIo { out1, out2 } => {
                if let OutputWrite::Set(v) = out1 {
                    self.outputs.0 = v;
                }
                if let OutputWrite::Set(v) = out2 {
                    self.outputs.1 = v;
                }
                self.ack(answer, c, true);
            }
            C::ReleaseStall => {
                self.stalled = false;
                self.ack(answer, c, true);
            }
            C::RestoreDefaults => {
                self.ack(answer, c, true);
                self.params = MotorParams::default();
                self.restart();
            }
            C::Restart => {
                self.ack(answer, c, true);
                self.restart();
            }
            C::ReadUserId => {
                let id = self.params.user_id.to_be_bytes();
                self.send_if(answer, &[c, id[0], id[1], id[2], id[3]]);
            }
            C::WriteUserId(id) => {
                self.params.user_id = id;
                self.ack(answer, c, true);
            }
            C::SetSyncMode(on) => {
                self.params.sync_mode = on;
                if !on {
                    self.pending_sync = None;
                }
                self.ack(answer, c, true);
            }
            C::SyncExecute => {
                if let Some((pending, active)) = self.pending_sync.take() {
                    if self.can_move() {
                        self.start_motion(pending, now, active);
                    } else {
                        self.send_if(active, &[pending.code(), MotionStatus::Failed.as_byte()]);
                    }
                }
            }
            C::SetChecksumMode(m) => {
                // Answered with the old method, then switched.
                self.ack(answer, c, true);
                self.params.checksum_mode = m;
            }
            C::Calibrate => {
                if self.is_moving() || self.calibrating.is_some() {
                    self.send_if(answer, &[c, CalibrationStatus::Failed.as_byte()]);
                } else {
                    self.send_if(answer, &[c, CalibrationStatus::Calibrating.as_byte()]);
                    self.calibrating = Some((now + self.calibration_time, answer));
                }
            }
            C::SetWorkMode(m) => {
                let ok = !self.is_moving();
                if ok {
                    self.params.work_mode = m;
                }
                self.ack(answer, c, ok);
            }
            C::SetCurrent { milliamps, save } => {
                self.params.current_ma = milliamps;
                let status = if save {
                    CurrentStatus::Saved
                } else {
                    CurrentStatus::NotSaved
                };
                self.send_if(answer, &[c, status.as_byte()]);
            }
            C::SetMicrostep(m) => self.set(answer, c, |p| p.microstep = m),
            C::SetEnLevel(l) => self.set(answer, c, |p| p.en_level = l),
            C::SetDirection(d) => self.set(answer, c, |p| p.direction = d),
            C::SetAutoScreenOff(on) => self.set(answer, c, |p| p.auto_screen_off = on),
            C::SetStallProtection(on) => self.set(answer, c, |p| p.stall_protection = on),
            C::SetInterpolation(on) => self.set(answer, c, |p| p.interpolation = on),
            C::SetCanBitrate(b) => self.set(answer, c, |p| p.bitrate = b),
            C::SetCanId(id) => {
                // Answered with the old ID, then switched.
                self.set(answer, c, |p| p.can_id = id);
            }
            C::SetSlaveRespond { respond, active } => self.set(answer, c, |p| {
                p.respond = respond;
                p.active = active;
            }),
            C::SetGroupId(id) => self.set(answer, c, |p| p.group_id = Some(id)),
            C::SetKeyLock(on) => self.set(answer, c, |p| p.key_lock = on),
            C::SetHomeParams(h) => self.set(answer, c, |p| p.home = h),
            C::SetHomeOffsetCurrent { offset, milliamps } => self.set(answer, c, |p| {
                p.home_offset = offset;
                p.home_current_ma = milliamps;
            }),
            C::SetPositionThreshold { enabled, threshold } => self.set(answer, c, |p| {
                p.position_threshold_enabled = enabled;
                p.position_threshold = threshold;
            }),
            C::SetPid {
                pid_loop,
                pair,
                first,
                second,
            } => self.set(answer, c, |p| {
                let values = match pid_loop {
                    PidLoop::Vfoc => &mut p.pid_vfoc,
                    PidLoop::Close => &mut p.pid_close,
                };
                let i = match pair {
                    PidPair::KpKi => 0,
                    PidPair::KdKv => 2,
                };
                values[i] = first;
                values[i + 1] = second;
            }),
            C::SetHeartbeat { timeout_ms } => self.set(answer, c, |p| p.heartbeat_ms = timeout_ms),
            C::SetPulseDivider { high_start, period } => self.set(answer, c, |p| {
                p.pulse_divider_high_start = high_start;
                p.pulse_divider_period = period;
            }),
            C::SetSingleTurnHome(h) => self.set(answer, c, |p| p.single_turn_home = h),
            C::SetHoldCurrent(h) => self.set(answer, c, |p| p.hold_current = h),
            C::SetPositionErrorProtection {
                enabled,
                time,
                errors,
            } => self.set(answer, c, |p| {
                p.position_error_protection = enabled;
                p.position_error_time = time;
                p.position_error_limit = errors;
            }),
            C::SetLimitRemap(on) => self.set(answer, c, |p| p.limit_remap = on),
            // IN_1 mode exists only on 28D/35D/42D; the simulated 57D rejects it.
            C::SetIn1Output(_) => self.ack(answer, c, false),
            C::GoHome(mode) => self.go_home(mode, answer),
            C::SetZero => {
                let ok = !self.is_moving();
                if ok {
                    self.zero_offset += self.pos;
                    self.cmd_pos -= self.pos;
                    self.pos = 0.0;
                }
                self.ack(answer, c, ok);
            }
            C::Enable(on) => {
                let ok = self.params.work_mode.is_bus_mode() && !(on && self.stalled);
                if ok {
                    self.set_enabled(on);
                }
                self.ack(answer, c, ok);
            }
            C::EmergencyStop { .. } => {
                let ok = self.params.work_mode.is_bus_mode();
                if ok {
                    self.abort_motion();
                }
                self.ack(answer, c, ok);
            }
            C::SetPowerOnAutoRun(on) => {
                self.params.power_on_autorun = on;
                self.send_if(
                    answer,
                    &[c, mks_protocol::AutoRunStatus::Completed.as_byte()],
                );
            }
            C::MoveRelativeAxis { speed, acc, .. }
            | C::MoveAbsoluteAxis { speed, acc, .. }
            | C::SpeedMode { speed, acc, .. }
            | C::MoveRelativePulses { speed, acc, .. }
            | C::MoveAbsolutePulses { speed, acc, .. } => {
                let respond = answer && self.params.respond;
                let active = respond && self.params.active;
                if speed == 0 {
                    self.stop(c, acc, respond, active);
                } else if !self.can_move() {
                    self.send_if(respond, &[c, MotionStatus::Failed.as_byte()]);
                } else if self.params.sync_mode {
                    self.pending_sync = Some((cmd, active));
                    self.send_if(respond, &[c, MotionStatus::SyncReceived.as_byte()]);
                } else {
                    self.send_if(respond, &[c, MotionStatus::Started.as_byte()]);
                    self.start_motion(cmd, now, active);
                }
            }
        }
    }

    /// Applies a parameter change and acknowledges it with success.
    fn set(&mut self, answer: bool, c: u8, f: impl FnOnce(&mut MotorParams)) {
        self.ack(answer, c, true);
        f(&mut self.params);
    }

    fn stop(&mut self, c: u8, acc: u8, respond: bool, active: bool) {
        if !self.params.work_mode.is_bus_mode() || self.calibrating.is_some() {
            self.send_if(respond, &[c, MotionStatus::Failed.as_byte()]);
            return;
        }
        self.pending_sync = None;
        if !self.is_moving() {
            self.send_if(respond, &[c, MotionStatus::Completed.as_byte()]);
            return;
        }
        if self.is_homing() {
            self.home_state = HomeState::Failed;
        }
        self.send_if(respond, &[c, MotionStatus::Started.as_byte()]);
        if acc == 0 {
            self.abort_motion();
            self.send_if(active, &[c, MotionStatus::Completed.as_byte()]);
        } else {
            self.motion = Motion::Stopping {
                code: c,
                acc,
                active,
            };
        }
    }

    fn start_motion(&mut self, cmd: Command, now: Instant, active: bool) {
        let c = cmd.code();
        self.phase = MotorStatus::Accelerating;
        let position = |target: f64, speed: u16, acc: u8, this: &Self| Motion::Position {
            code: c,
            target,
            max_rpm: this.effective_rpm(speed),
            acc,
            active,
            homing: false,
        };
        self.motion = match cmd {
            Command::SpeedMode {
                dir,
                speed,
                acc,
                run_time,
            } => Motion::Speed {
                target_rpm: dir_sign(dir) * self.effective_rpm(speed),
                acc,
                until: run_time.map(|t| now + Duration::from_millis(u64::from(t) * 10)),
                active,
            },
            Command::MoveRelativePulses {
                dir,
                speed,
                acc,
                pulses,
            } => {
                let delta = dir_sign(dir) * self.pulses_to_counts(f64::from(pulses));
                position(self.cmd_pos + delta, speed, acc, self)
            }
            Command::MoveAbsolutePulses {
                speed,
                acc,
                position: p,
            } => position(self.pulses_to_counts(f64::from(p)), speed, acc, self),
            Command::MoveRelativeAxis { speed, acc, delta } => {
                position(self.cmd_pos + f64::from(delta), speed, acc, self)
            }
            Command::MoveAbsoluteAxis {
                speed,
                acc,
                position: p,
            } => position(f64::from(p), speed, acc, self),
            _ => return,
        };
    }

    fn go_home(&mut self, mode: GoHomeMode, answer: bool) {
        let respond = answer && self.params.respond;
        let active = respond && self.params.active;
        let speed = self.params.home.speed;
        if !self.can_move() || self.is_moving() || speed == 0 {
            self.send_if(respond, &[code::GO_HOME, GoHomeStatus::Failed.as_byte()]);
            return;
        }
        self.send_if(respond, &[code::GO_HOME, GoHomeStatus::Started.as_byte()]);
        self.phase = MotorStatus::Accelerating;
        let (target, homing) = match mode {
            GoHomeMode::Home => {
                self.home_state = HomeState::InProgress;
                (
                    self.cmd_pos + dir_sign(self.params.home.dir) * self.home_travel,
                    true,
                )
            }
            GoHomeMode::CoordinateZero => (0.0, false),
        };
        self.motion = Motion::Position {
            code: code::GO_HOME,
            target,
            max_rpm: self.effective_rpm(speed),
            acc: HOMING_ACC,
            active,
            homing,
        };
    }
}

/// Lower 48 bits of `v`, big-endian.
fn i48(v: i64) -> [u8; 6] {
    let b = v.to_be_bytes();
    [b[2], b[3], b[4], b[5], b[6], b[7]]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn acc_formula_matches_manual_example() {
        // acc = 236: 1 rpm per (256-236)*50 µs = 1 ms -> 1000 rpm/s.
        assert!((acc_rpm_per_s(236) - 1000.0).abs() < 1e-9);
        assert!(acc_rpm_per_s(0).is_infinite());
        assert!((acc_rpm_per_s(255) - 20_000.0).abs() < 1e-9);
    }

    #[test]
    fn approach_is_bounded() {
        assert_eq!(approach(0.0, 10.0, 3.0), 3.0);
        assert_eq!(approach(9.0, 10.0, 3.0), 10.0);
        assert_eq!(approach(5.0, -5.0, 2.0), 3.0);
        assert_eq!(approach(5.0, 0.0, f64::INFINITY), 0.0);
    }

    #[test]
    fn i48_encoding() {
        assert_eq!(i48(-16), [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0]);
        assert_eq!(i48(0x7FF0), [0, 0, 0, 0, 0x7F, 0xF0]);
    }

    #[test]
    fn effective_speed_scaling() {
        let mut m = SimMotor::new(1);
        assert_eq!(m.effective_rpm(1200), 1200.0);
        m.params_mut().microstep = Microstep::new(128).expect("valid");
        assert_eq!(m.effective_rpm(1200), 150.0);
        m.params_mut().microstep = Microstep::new(8).expect("valid");
        assert_eq!(m.effective_rpm(1200), 2400.0);
        m.params_mut().work_mode = WorkMode::SrOpen;
        assert_eq!(m.effective_rpm(1200), 400.0);
    }
}
