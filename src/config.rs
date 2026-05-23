use crate::bindings;

pub const FR_COMMAND_CAN_ID: u32 = bindings::CAN_ID_VCUINVFR;
pub const FR_FEEDBACK_1_CAN_ID: u32 = bindings::CAN_ID_INVERTERFR1;
pub const FR_FEEDBACK_2_CAN_ID: u32 = bindings::CAN_ID_INVERTERFR2;

pub const INVERTER_FRAME_TIMEOUT_MS: u64 = 500;
pub const CAN_RECONNECT_INTERVAL_MS: u64 = 1000;
pub const TORQUE_RAMP_UP_MS: u64 = 500;
pub const TORQUE_RAMP_DOWN_MS: u64 = 500;
