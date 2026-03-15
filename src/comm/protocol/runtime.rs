use core::array;

use heapless::{Deque, Vec};
use tinyframe::ReceivedFrame;

use crate::comm::protocol::codec::{le_f32_at, le_u32_at};
use crate::comm::protocol::server::ProtocolServer;
use crate::comm::protocol::types::{
    ArmCommand, ConfigCommand, CycleCommand, MotionCommand, MotionValueMode, ProtoType,
    ProtocolBody, ProtocolDecodeError, ProtocolEncodeError, ProtocolHandleError, ProtocolHeader,
    ProtocolMessage, ProtocolRequest, ProtocolServerConfig, ProtocolServerStats, STATE_CMD_ARM,
    STATE_CMD_CONFIG, STATE_CMD_CYCLE, STATE_CMD_MOTION, STATE_CMD_SERVO, ServoCommand,
};
use crate::servos::config::{
    ConfigError as ServoConfigError, ConfigManager, Storage as ServoStorage,
};
use crate::servos::controller::{ControlError, ControlUnit, Target};
use crate::servos::engine::{MotionEngine, MotionStatus};
use crate::servos::hal::{HalError, ServoDrivers};
use crate::servos::orchestrator::sequence::{OwnedPose, OwnedSequenceManager, SequenceError};
use crate::servos::profile::{
    ALL_SERVOS, AngleDeg, CorrectionParams, DEFAULT_MID_PWM_US, PulseWidthUs, SERVO_COUNT, ServoId,
};

struct MotionGroupSlot {
    group_id: u32,
    unit: ControlUnit,
}

struct CycleSlot<const MAX_POSES: usize> {
    allocated: bool,
    mode: MotionValueMode,
    unit: ControlUnit,
    sequence: OwnedSequenceManager<MAX_POSES, SERVO_COUNT>,
    active_group_id: u32,
}

impl<const MAX_POSES: usize> CycleSlot<MAX_POSES> {
    fn new() -> Self {
        Self {
            allocated: false,
            mode: MotionValueMode::AngleDeg,
            unit: ControlUnit::new(&[ALL_SERVOS[0]]).unwrap(),
            sequence: OwnedSequenceManager::new(ALL_SERVOS[0]),
            active_group_id: 0,
        }
    }
}

#[derive(Debug)]
pub enum ProtocolRuntimeError {
    UnsupportedCommand { header: ProtocolHeader },
    OutboundQueueFull,
    InvalidServoId(u8),
    InvalidServoCount(usize),
    InvalidArmJointCount(usize),
    NoFreeMotionGroupSlot,
    NoFreeCycleSlot,
    MotionGroupNotFound(u32),
    CycleNotFound(u32),
    Encode(ProtocolEncodeError),
    Config(ServoConfigError),
    Control(ControlError),
    Sequence(SequenceError),
    Hal(HalError),
}

impl From<ProtocolEncodeError> for ProtocolRuntimeError {
    fn from(value: ProtocolEncodeError) -> Self {
        Self::Encode(value)
    }
}

impl From<ServoConfigError> for ProtocolRuntimeError {
    fn from(value: ServoConfigError) -> Self {
        Self::Config(value)
    }
}

impl From<ControlError> for ProtocolRuntimeError {
    fn from(value: ControlError) -> Self {
        Self::Control(value)
    }
}

impl From<SequenceError> for ProtocolRuntimeError {
    fn from(value: SequenceError) -> Self {
        Self::Sequence(value)
    }
}

impl From<HalError> for ProtocolRuntimeError {
    fn from(value: HalError) -> Self {
        Self::Hal(value)
    }
}

pub struct ProtocolRuntime<
    S,
    const OUTBOUND_CAPACITY: usize,
    const OUTBOUND_QUEUE_DEPTH: usize,
    const MOTION_GROUP_SLOTS: usize,
    const CYCLE_SLOTS: usize,
    const MAX_CYCLE_POSES: usize,
> where
    S: ServoStorage,
{
    core: ProtocolServer,
    config_mgr: ConfigManager<S>,
    engine: MotionEngine,
    servo_units: [ControlUnit; SERVO_COUNT],
    arm_unit: ControlUnit,
    servo_notify_mask: u32,
    motion_groups: [Option<MotionGroupSlot>; MOTION_GROUP_SLOTS],
    cycles: [CycleSlot<MAX_CYCLE_POSES>; CYCLE_SLOTS],
    pending_outbound: Deque<ProtocolMessage<OUTBOUND_CAPACITY>, OUTBOUND_QUEUE_DEPTH>,
    next_group_id: u32,
}

impl<
    S,
    const OUTBOUND_CAPACITY: usize,
    const OUTBOUND_QUEUE_DEPTH: usize,
    const MOTION_GROUP_SLOTS: usize,
    const CYCLE_SLOTS: usize,
    const MAX_CYCLE_POSES: usize,
>
    ProtocolRuntime<
        S,
        OUTBOUND_CAPACITY,
        OUTBOUND_QUEUE_DEPTH,
        MOTION_GROUP_SLOTS,
        CYCLE_SLOTS,
        MAX_CYCLE_POSES,
    >
where
    S: ServoStorage,
{
    pub fn new(
        config: ProtocolServerConfig,
        config_mgr: ConfigManager<S>,
        engine: MotionEngine,
    ) -> Self {
        Self {
            core: ProtocolServer::new(config),
            config_mgr,
            engine,
            servo_units: array::from_fn(|index| ControlUnit::new(&[ALL_SERVOS[index]]).unwrap()),
            arm_unit: ControlUnit::new(&ALL_SERVOS).unwrap(),
            servo_notify_mask: 0,
            motion_groups: array::from_fn(|_| None),
            cycles: array::from_fn(|_| CycleSlot::new()),
            pending_outbound: Deque::new(),
            next_group_id: 1,
        }
    }

    pub fn stats(&self) -> ProtocolServerStats {
        self.core.stats()
    }

    pub fn config_manager(&self) -> &ConfigManager<S> {
        &self.config_mgr
    }

    pub fn config_manager_mut(&mut self) -> &mut ConfigManager<S> {
        &mut self.config_mgr
    }

    pub fn engine_mut(&mut self) -> &mut MotionEngine {
        &mut self.engine
    }

    pub fn decode<'a>(
        &mut self,
        frame: ReceivedFrame<'a>,
    ) -> Result<ProtocolRequest<'a>, ProtocolDecodeError> {
        self.core.decode(frame)
    }

    pub fn handle<const N: usize>(
        &mut self,
        request: ProtocolRequest<'_>,
    ) -> Result<Option<ProtocolMessage<N>>, ProtocolRuntimeError> {
        match request.body {
            ProtocolBody::Sys(_) => self.core.handle(request).map_err(|error| match error {
                ProtocolHandleError::UnsupportedCommand { header } => {
                    ProtocolRuntimeError::UnsupportedCommand { header }
                }
                ProtocolHandleError::Encode(error) => ProtocolRuntimeError::Encode(error),
            }),
            ProtocolBody::Servo(command) => {
                self.handle_servo(command)?;
                Ok(None)
            }
            ProtocolBody::Motion(command) => {
                self.handle_motion(command)?;
                Ok(None)
            }
            ProtocolBody::Cycle(command) => {
                self.handle_cycle(command)?;
                Ok(None)
            }
            ProtocolBody::Arm(command) => {
                self.handle_arm(command)?;
                Ok(None)
            }
            ProtocolBody::Config(command) => {
                self.handle_config(command)?;
                Ok(None)
            }
            ProtocolBody::State(_) | ProtocolBody::Debug(_) => {
                Err(ProtocolRuntimeError::UnsupportedCommand {
                    header: request.header,
                })
            }
        }
    }

    pub fn tick_1ms(&mut self) -> Result<(), ProtocolRuntimeError> {
        let completed_mask = self.engine.update_1ms();
        let mut completed_servos = Vec::<ServoId, SERVO_COUNT>::new();
        let mut completed_groups = Vec::<u32, MOTION_GROUP_SLOTS>::new();
        let mut cycle_updates = Vec::<(u32, u32, u32, bool), CYCLE_SLOTS>::new();
        let mut cycle_statuses = Vec::<u32, CYCLE_SLOTS>::new();

        for index in 0..SERVO_COUNT {
            let was_active = self.servo_units[index].is_active();
            self.servo_units[index].on_completed_mask(completed_mask);
            if was_active
                && !self.servo_units[index].is_active()
                && (self.servo_notify_mask & (1 << index)) != 0
            {
                self.servo_notify_mask &= !(1 << index);
                let _ = completed_servos.push(ALL_SERVOS[index]);
            }
        }

        self.arm_unit.on_completed_mask(completed_mask);

        for slot in &mut self.motion_groups {
            let Some(group) = slot.as_mut() else {
                continue;
            };

            let was_active = group.unit.is_active();
            group.unit.on_completed_mask(completed_mask);
            if was_active && !group.unit.is_active() {
                let _ = completed_groups.push(group.group_id);
                *slot = None;
            }
        }

        for cycle_index in 0..CYCLE_SLOTS {
            let slot = &mut self.cycles[cycle_index];
            if !slot.allocated || !slot.sequence.is_active() {
                continue;
            }

            let before_loops = slot.sequence.loops_done();
            let finished = slot.sequence.tick(
                &mut slot.unit,
                &mut self.engine,
                &self.config_mgr,
                completed_mask,
            )?;

            if slot.sequence.loops_done() != before_loops {
                let remaining = if slot.sequence.loops_total() == u32::MAX {
                    u32::MAX
                } else {
                    slot.sequence
                        .loops_total()
                        .saturating_sub(slot.sequence.loops_done())
                };
                let _ = cycle_updates.push((
                    cycle_index as u32,
                    slot.sequence.loops_done(),
                    remaining,
                    finished,
                ));
            }

            if finished {
                let _ = cycle_statuses.push(cycle_index as u32);
            }
        }

        for servo in completed_servos {
            self.enqueue_servo_status(0x06, servo)?;
        }

        for group_id in completed_groups {
            self.enqueue_motion_status(0x07, group_id, true)?;
        }

        for (cycle_index, loop_count, remaining, finished) in cycle_updates {
            self.enqueue_cycle_status_update(cycle_index, loop_count, remaining, finished)?;
        }

        for cycle_index in cycle_statuses {
            self.enqueue_cycle_status(cycle_index)?;
        }

        Ok(())
    }

    pub fn sync_outputs<'a, const N: usize>(
        &self,
        outputs: &mut ServoDrivers<'a, N>,
    ) -> Result<(), ProtocolRuntimeError> {
        self.engine
            .sync_to_hardware(|id, pulse| outputs.set_pulse_width(id, pulse))?;
        Ok(())
    }

    pub fn pop_pending_message(&mut self) -> Option<ProtocolMessage<OUTBOUND_CAPACITY>> {
        self.pending_outbound.pop_front()
    }

    fn handle_servo(&mut self, command: ServoCommand) -> Result<(), ProtocolRuntimeError> {
        match command {
            ServoCommand::Enable => Ok(()),
            ServoCommand::Disable { id } => {
                if let Some(id) = id {
                    let servo = servo_id_from_u8(id)?;
                    self.servo_units[servo.index()].stop(&mut self.engine);
                    self.servo_notify_mask &= !(1 << servo.index());
                } else {
                    for servo in ALL_SERVOS {
                        self.servo_units[servo.index()].stop(&mut self.engine);
                    }
                    self.servo_notify_mask = 0;
                    for slot in &mut self.motion_groups {
                        *slot = None;
                    }
                    for cycle in &mut self.cycles {
                        cycle.sequence.stop(&mut cycle.unit, &mut self.engine);
                        cycle.allocated = false;
                        cycle.active_group_id = 0;
                    }
                    self.arm_unit.stop(&mut self.engine);
                }
                Ok(())
            }
            ServoCommand::SetPwm {
                id,
                pwm,
                duration_ms,
            } => {
                let servo = servo_id_from_u8(id)?;
                let target = [Target::Pwm(PulseWidthUs::new(pwm as u16))];
                self.servo_units[servo.index()].start(
                    &mut self.engine,
                    &self.config_mgr,
                    &target,
                    duration_ms,
                    None,
                )?;
                self.servo_notify_mask |= 1 << servo.index();
                Ok(())
            }
            ServoCommand::SetPos {
                id,
                angle_deg,
                duration_ms,
            } => {
                let servo = servo_id_from_u8(id)?;
                let target = [Target::Angle(
                    AngleDeg::new(angle_deg).map_err(|_| ControlError::InvalidAngle)?,
                )];
                self.servo_units[servo.index()].start(
                    &mut self.engine,
                    &self.config_mgr,
                    &target,
                    duration_ms,
                    None,
                )?;
                self.servo_notify_mask |= 1 << servo.index();
                Ok(())
            }
            ServoCommand::GetStatus { id } => {
                let servo = servo_id_from_u8(id)?;
                self.enqueue_servo_status(0x05, servo)
            }
            ServoCommand::Home => {
                for servo in ALL_SERVOS {
                    let target = [Target::Pwm(PulseWidthUs::new(DEFAULT_MID_PWM_US))];
                    self.servo_units[servo.index()].start(
                        &mut self.engine,
                        &self.config_mgr,
                        &target,
                        1000,
                        None,
                    )?;
                    self.servo_notify_mask |= 1 << servo.index();
                }
                Ok(())
            }
            ServoCommand::Status(_) => Ok(()),
        }
    }

    fn handle_motion(&mut self, command: MotionCommand<'_>) -> Result<(), ProtocolRuntimeError> {
        match command {
            MotionCommand::Start(payload) => {
                let (ids, count) = servo_ids_from_bytes(payload.ids)?;
                let mut targets = [Target::Pwm(PulseWidthUs(0)); SERVO_COUNT];

                for index in 0..count {
                    targets[index] = match payload.mode {
                        MotionValueMode::Pwm => {
                            Target::Pwm(PulseWidthUs::new(
                                le_u32_at(payload.values, index * 4) as u16
                            ))
                        }
                        MotionValueMode::AngleDeg => Target::Angle(
                            AngleDeg::new(le_f32_at(payload.values, index * 4))
                                .map_err(|_| ControlError::InvalidAngle)?,
                        ),
                    };
                }

                let group_id = self.alloc_group_id();
                let unit = ControlUnit::new(&ids[..count])?;
                let mut slot = MotionGroupSlot { group_id, unit };
                slot.unit.start(
                    &mut self.engine,
                    &self.config_mgr,
                    &targets[..count],
                    payload.duration_ms,
                    None,
                )?;

                let free_slot = self
                    .motion_groups
                    .iter_mut()
                    .find(|slot| slot.is_none())
                    .ok_or(ProtocolRuntimeError::NoFreeMotionGroupSlot)?;
                *free_slot = Some(slot);
                self.enqueue_motion_start(group_id)
            }
            MotionCommand::Stop { group_id } => {
                let index = self.find_motion_group_index(group_id)?;
                let slot = self.motion_groups[index]
                    .as_mut()
                    .ok_or(ProtocolRuntimeError::MotionGroupNotFound(group_id))?;
                slot.unit.stop(&mut self.engine);
                self.remove_motion_group(group_id);
                Ok(())
            }
            MotionCommand::Pause { group_id } => {
                let index = self.find_motion_group_index(group_id)?;
                let slot = self.motion_groups[index]
                    .as_mut()
                    .ok_or(ProtocolRuntimeError::MotionGroupNotFound(group_id))?;
                slot.unit.pause(&mut self.engine)?;
                Ok(())
            }
            MotionCommand::Resume { group_id } => {
                let index = self.find_motion_group_index(group_id)?;
                let slot = self.motion_groups[index]
                    .as_mut()
                    .ok_or(ProtocolRuntimeError::MotionGroupNotFound(group_id))?;
                slot.unit.resume(&mut self.engine)?;
                Ok(())
            }
            MotionCommand::GetStatus { group_id } => {
                let slot = self.find_motion_group_mut(group_id)?;
                let mask = slot.unit.pending_mask().unwrap_or(0);
                let complete = !slot.unit.is_active();
                self.enqueue_motion_get_status(group_id, mask, complete)
            }
            MotionCommand::SetPlan { .. } | MotionCommand::Status(_) => Ok(()),
        }
    }

    fn handle_cycle(&mut self, command: CycleCommand<'_>) -> Result<(), ProtocolRuntimeError> {
        match command {
            CycleCommand::Create(payload) => {
                let cycle_index = self
                    .cycles
                    .iter()
                    .position(|slot| !slot.allocated)
                    .ok_or(ProtocolRuntimeError::NoFreeCycleSlot)?;

                let (ids, servo_count) = servo_ids_from_bytes(payload.ids)?;
                let pose_count = payload.pose_count as usize;
                if pose_count == 0 || pose_count > MAX_CYCLE_POSES {
                    return Err(ProtocolRuntimeError::InvalidServoCount(pose_count));
                }

                let mut owned_poses = [OwnedPose::empty(ALL_SERVOS[0]); MAX_CYCLE_POSES];
                let mut durations = [0u32; MAX_CYCLE_POSES];
                for pose_index in 0..pose_count {
                    durations[pose_index] = le_u32_at(payload.durations_ms, pose_index * 4);
                }

                for pose_index in 0..pose_count {
                    let mut angles = [0.0f32; SERVO_COUNT];
                    for servo_index in 0..servo_count {
                        let value_offset = (pose_index * servo_count + servo_index) * 4;
                        angles[servo_index] = match payload.mode {
                            MotionValueMode::AngleDeg => le_f32_at(payload.values, value_offset),
                            MotionValueMode::Pwm => {
                                let pwm = PulseWidthUs::new(
                                    le_u32_at(payload.values, value_offset) as u16,
                                );
                                self.engine
                                    .profile(ids[servo_index])
                                    .pwm_to_angle(pwm)
                                    .as_f32()
                            }
                        };
                    }
                    owned_poses[pose_index].fill(
                        &ids[..servo_count],
                        &angles[..servo_count],
                        durations[pose_index],
                    )?;
                }

                let slot = &mut self.cycles[cycle_index];
                slot.mode = payload.mode;
                slot.sequence
                    .configure(&owned_poses[..pose_count], payload.max_loops)?;
                slot.unit = ControlUnit::new(&ids[..servo_count])?;
                slot.active_group_id = 0;
                slot.allocated = true;
                self.enqueue_cycle_list()
            }
            CycleCommand::Start { cycle_index } => {
                let group_id = self.alloc_group_id();
                let index = self.find_cycle_index(cycle_index)?;
                let slot = &mut self.cycles[index];
                slot.active_group_id = group_id;
                slot.sequence
                    .start(&mut slot.unit, &mut self.engine, &self.config_mgr)?;
                self.enqueue_cycle_list()
            }
            CycleCommand::Restart { cycle_index } => {
                let group_id = self.alloc_group_id();
                let index = self.find_cycle_index(cycle_index)?;
                let slot = &mut self.cycles[index];
                slot.active_group_id = group_id;
                slot.sequence
                    .restart(&mut slot.unit, &mut self.engine, &self.config_mgr)?;
                self.enqueue_cycle_list()
            }
            CycleCommand::Pause { cycle_index } => {
                let index = self.find_cycle_index(cycle_index)?;
                let slot = &mut self.cycles[index];
                slot.sequence.pause(&mut slot.unit, &mut self.engine)?;
                self.enqueue_cycle_list()
            }
            CycleCommand::Release { cycle_index } => {
                let index = self.find_cycle_index(cycle_index)?;
                let slot = &mut self.cycles[index];
                slot.sequence.stop(&mut slot.unit, &mut self.engine);
                slot.allocated = false;
                slot.active_group_id = 0;
                self.enqueue_cycle_list()
            }
            CycleCommand::GetStatus { cycle_index } => self.enqueue_cycle_status(cycle_index),
            CycleCommand::Status(payload) if payload.payload.len() >= 4 => {
                self.enqueue_cycle_status(le_u32_at(payload.payload, 0))
            }
            CycleCommand::List => self.enqueue_cycle_list(),
            CycleCommand::Status(_) => Ok(()),
        }
    }

    fn handle_arm(&mut self, command: ArmCommand<'_>) -> Result<(), ProtocolRuntimeError> {
        match command {
            ArmCommand::Home { duration_ms } => {
                let targets =
                    [Target::Angle(AngleDeg::new(0.0).map_err(|_| ControlError::InvalidAngle)?);
                        SERVO_COUNT];
                self.arm_unit.start(
                    &mut self.engine,
                    &self.config_mgr,
                    &targets,
                    duration_ms.unwrap_or(1_000),
                    None,
                )?;
                Ok(())
            }
            ArmCommand::Stop => {
                self.arm_unit.stop(&mut self.engine);
                Ok(())
            }
            ArmCommand::SetPose {
                duration_ms,
                angles_deg_bytes,
            } => {
                let joint_count = angles_deg_bytes.len() / 4;
                if joint_count != SERVO_COUNT {
                    return Err(ProtocolRuntimeError::InvalidArmJointCount(joint_count));
                }

                let mut targets = [Target::Pwm(PulseWidthUs(0)); SERVO_COUNT];
                for index in 0..SERVO_COUNT {
                    targets[index] = Target::Angle(
                        AngleDeg::new(le_f32_at(angles_deg_bytes, index * 4))
                            .map_err(|_| ControlError::InvalidAngle)?,
                    );
                }

                self.arm_unit.start(
                    &mut self.engine,
                    &self.config_mgr,
                    &targets,
                    duration_ms,
                    None,
                )?;
                Ok(())
            }
            ArmCommand::GetStatus => {
                self.enqueue_state_payload(STATE_CMD_ARM, &self.engine.moving_mask().to_le_bytes())
            }
            ArmCommand::Status { .. } => Ok(()),
        }
    }

    fn handle_config(&mut self, command: ConfigCommand<'_>) -> Result<(), ProtocolRuntimeError> {
        match command {
            ConfigCommand::Get => self.enqueue_state_payload(STATE_CMD_CONFIG, &[]),
            ConfigCommand::Set { .. } => Ok(()),
            ConfigCommand::Save { .. } => {
                self.config_mgr.save()?;
                self.enqueue_state_payload(STATE_CMD_CONFIG, &[])
            }
            ConfigCommand::Load { .. } => {
                let _ = self.config_mgr.load()?;
                self.enqueue_state_payload(STATE_CMD_CONFIG, &[])
            }
            ConfigCommand::Reset { .. } => {
                for servo in ALL_SERVOS {
                    self.config_mgr
                        .set_correction(servo, CorrectionParams::default());
                }
                self.enqueue_state_payload(STATE_CMD_CONFIG, &[])
            }
        }
    }

    fn enqueue_state_payload(
        &mut self,
        state_cmd: u8,
        payload: &[u8],
    ) -> Result<(), ProtocolRuntimeError> {
        let mut message = ProtocolMessage::<OUTBOUND_CAPACITY>::new(ProtoType::State, state_cmd)?;
        message.extend_from_slice(payload)?;
        self.pending_outbound
            .push_back(message)
            .map_err(|_| ProtocolRuntimeError::OutboundQueueFull)
    }

    fn enqueue_servo_status(
        &mut self,
        subcmd: u8,
        servo: ServoId,
    ) -> Result<(), ProtocolRuntimeError> {
        let mut payload = [0u8; 18];
        payload[0] = subcmd;
        payload[1..5].copy_from_slice(&(servo.index() as u32).to_le_bytes());
        payload[5] = matches!(self.engine.status(servo), MotionStatus::Moving) as u8;
        payload[6..10]
            .copy_from_slice(&u32::from(self.engine.current_pwm(servo).as_u16()).to_le_bytes());
        payload[10..14].copy_from_slice(
            &self
                .engine
                .profile(servo)
                .pwm_to_angle(self.engine.target_pwm(servo))
                .as_f32()
                .to_le_bytes(),
        );
        payload[14..18].copy_from_slice(&self.engine.remaining_ms(servo).to_le_bytes());
        self.enqueue_state_payload(STATE_CMD_SERVO, &payload)
    }

    fn enqueue_motion_start(&mut self, group_id: u32) -> Result<(), ProtocolRuntimeError> {
        let mut payload = [0u8; 5];
        payload[0] = 0x01;
        payload[1..5].copy_from_slice(&group_id.to_le_bytes());
        self.enqueue_state_payload(STATE_CMD_MOTION, &payload)
    }

    fn enqueue_motion_status(
        &mut self,
        subcmd: u8,
        group_id: u32,
        complete: bool,
    ) -> Result<(), ProtocolRuntimeError> {
        let mut payload = [0u8; 6];
        payload[0] = subcmd;
        payload[1..5].copy_from_slice(&group_id.to_le_bytes());
        payload[5] = complete as u8;
        self.enqueue_state_payload(STATE_CMD_MOTION, &payload)
    }

    fn enqueue_motion_get_status(
        &mut self,
        group_id: u32,
        mask: u32,
        complete: bool,
    ) -> Result<(), ProtocolRuntimeError> {
        let mut payload = [0u8; 10];
        payload[0] = 0x06;
        payload[1..5].copy_from_slice(&group_id.to_le_bytes());
        payload[5..9].copy_from_slice(&mask.to_le_bytes());
        payload[9] = complete as u8;
        self.enqueue_state_payload(STATE_CMD_MOTION, &payload)
    }

    fn enqueue_cycle_list(&mut self) -> Result<(), ProtocolRuntimeError> {
        let count = self.cycles.iter().filter(|slot| slot.allocated).count();
        let mut payload = Vec::<u8, OUTBOUND_CAPACITY>::new();
        payload
            .push(0x07)
            .map_err(|_| ProtocolRuntimeError::OutboundQueueFull)?;
        payload
            .push(count as u8)
            .map_err(|_| ProtocolRuntimeError::OutboundQueueFull)?;

        for (index, slot) in self.cycles.iter().enumerate() {
            if !slot.allocated {
                continue;
            }
            payload
                .extend_from_slice(&[
                    index as u8,
                    slot.allocated as u8,
                    (slot.sequence.is_active() && !slot.sequence.is_paused()) as u8,
                    slot.sequence.current_pose_index() as u8,
                    slot.sequence.pose_count() as u8,
                ])
                .map_err(|_| ProtocolRuntimeError::OutboundQueueFull)?;
            payload
                .extend_from_slice(&slot.sequence.loops_done().to_le_bytes())
                .map_err(|_| ProtocolRuntimeError::OutboundQueueFull)?;
            payload
                .extend_from_slice(&slot.sequence.loops_total().to_le_bytes())
                .map_err(|_| ProtocolRuntimeError::OutboundQueueFull)?;
            payload
                .extend_from_slice(&slot.active_group_id.to_le_bytes())
                .map_err(|_| ProtocolRuntimeError::OutboundQueueFull)?;
        }

        self.enqueue_state_payload(STATE_CMD_CYCLE, payload.as_slice())
    }

    fn enqueue_cycle_status(&mut self, cycle_index: u32) -> Result<(), ProtocolRuntimeError> {
        let slot = self.find_cycle_mut(cycle_index)?;
        let mut payload = [0u8; 21];
        payload[0] = 0x05;
        payload[1..5].copy_from_slice(&cycle_index.to_le_bytes());
        payload[5] = slot.allocated as u8;
        payload[6] = (slot.sequence.is_active() && !slot.sequence.is_paused()) as u8;
        payload[7] = slot.sequence.current_pose_index() as u8;
        payload[8] = slot.sequence.pose_count() as u8;
        payload[9..13].copy_from_slice(&slot.sequence.loops_done().to_le_bytes());
        payload[13..17].copy_from_slice(&slot.sequence.loops_total().to_le_bytes());
        payload[17..21].copy_from_slice(&slot.active_group_id.to_le_bytes());
        self.enqueue_state_payload(STATE_CMD_CYCLE, &payload)
    }

    fn enqueue_cycle_status_update(
        &mut self,
        cycle_index: u32,
        loop_count: u32,
        remaining: u32,
        finished: bool,
    ) -> Result<(), ProtocolRuntimeError> {
        let mut payload = [0u8; 14];
        payload[0] = 0x06;
        payload[1..5].copy_from_slice(&cycle_index.to_le_bytes());
        payload[5..9].copy_from_slice(&loop_count.to_le_bytes());
        payload[9..13].copy_from_slice(&remaining.to_le_bytes());
        payload[13] = finished as u8;
        self.enqueue_state_payload(STATE_CMD_CYCLE, &payload)
    }

    fn alloc_group_id(&mut self) -> u32 {
        let id = self.next_group_id;
        self.next_group_id = self.next_group_id.wrapping_add(1).max(1);
        id
    }

    fn find_motion_group_mut(
        &mut self,
        group_id: u32,
    ) -> Result<&mut MotionGroupSlot, ProtocolRuntimeError> {
        self.motion_groups
            .iter_mut()
            .find_map(|slot| slot.as_mut().filter(|slot| slot.group_id == group_id))
            .ok_or(ProtocolRuntimeError::MotionGroupNotFound(group_id))
    }

    fn find_motion_group_index(&self, group_id: u32) -> Result<usize, ProtocolRuntimeError> {
        self.motion_groups
            .iter()
            .position(|slot| {
                slot.as_ref()
                    .map(|slot| slot.group_id == group_id)
                    .unwrap_or(false)
            })
            .ok_or(ProtocolRuntimeError::MotionGroupNotFound(group_id))
    }

    fn remove_motion_group(&mut self, group_id: u32) {
        if let Some(slot) = self.motion_groups.iter_mut().find(|slot| {
            slot.as_ref()
                .map(|slot| slot.group_id == group_id)
                .unwrap_or(false)
        }) {
            *slot = None;
        }
    }

    fn find_cycle_mut(
        &mut self,
        cycle_index: u32,
    ) -> Result<&mut CycleSlot<MAX_CYCLE_POSES>, ProtocolRuntimeError> {
        let index = self.find_cycle_index(cycle_index)?;
        let slot = self
            .cycles
            .get_mut(index)
            .ok_or(ProtocolRuntimeError::CycleNotFound(cycle_index))?;
        if !slot.allocated {
            return Err(ProtocolRuntimeError::CycleNotFound(cycle_index));
        }
        Ok(slot)
    }

    fn find_cycle_index(&self, cycle_index: u32) -> Result<usize, ProtocolRuntimeError> {
        let index = usize::try_from(cycle_index)
            .map_err(|_| ProtocolRuntimeError::CycleNotFound(cycle_index))?;
        let slot = self
            .cycles
            .get(index)
            .ok_or(ProtocolRuntimeError::CycleNotFound(cycle_index))?;
        if !slot.allocated {
            return Err(ProtocolRuntimeError::CycleNotFound(cycle_index));
        }
        Ok(index)
    }
}

fn servo_id_from_u8(value: u8) -> Result<ServoId, ProtocolRuntimeError> {
    ALL_SERVOS
        .get(value as usize)
        .copied()
        .ok_or(ProtocolRuntimeError::InvalidServoId(value))
}

fn servo_ids_from_bytes(
    bytes: &[u8],
) -> Result<([ServoId; SERVO_COUNT], usize), ProtocolRuntimeError> {
    if bytes.is_empty() || bytes.len() > SERVO_COUNT {
        return Err(ProtocolRuntimeError::InvalidServoCount(bytes.len()));
    }

    let mut ids = [ALL_SERVOS[0]; SERVO_COUNT];
    for (index, &id) in bytes.iter().enumerate() {
        ids[index] = servo_id_from_u8(id)?;
    }
    Ok((ids, bytes.len()))
}
