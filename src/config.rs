use crate::bindings;

#[allow(dead_code)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InverterPosition {
    Fr,
    Fl,
    Rl,
    Rr,
}

pub const CONTROLLED_INVERTER: InverterPosition = InverterPosition::Fr;

impl InverterPosition {
    pub const fn control_word_can_id(self) -> u32 {
        match self {
            Self::Fr => bindings::CAN1_CAN_ID_CONTROLWORDFR,
            Self::Fl => bindings::CAN1_CAN_ID_CONTROLWORDFL,
            Self::Rl => bindings::CAN1_CAN_ID_CONTROLWORDRL,
            Self::Rr => bindings::CAN1_CAN_ID_CONTROLWORDRR,
        }
    }

    pub const fn control_word_can_dlc(self) -> usize {
        match self {
            Self::Fr => bindings::CAN1_CAN_DLC_CONTROLWORDFR as usize,
            Self::Fl => bindings::CAN1_CAN_DLC_CONTROLWORDFL as usize,
            Self::Rl => bindings::CAN1_CAN_DLC_CONTROLWORDRL as usize,
            Self::Rr => bindings::CAN1_CAN_DLC_CONTROLWORDRR as usize,
        }
    }

    pub const fn setpoints_can_id(self) -> u32 {
        match self {
            Self::Fr => bindings::CAN1_CAN_ID_SETPOINTSFR,
            Self::Fl => bindings::CAN1_CAN_ID_SETPOINTSFL,
            Self::Rl => bindings::CAN1_CAN_ID_SETPOINTSRL,
            Self::Rr => bindings::CAN1_CAN_ID_SETPOINTSRR,
        }
    }

    pub const fn setpoints_can_dlc(self) -> usize {
        match self {
            Self::Fr => bindings::CAN1_CAN_DLC_SETPOINTSFR as usize,
            Self::Fl => bindings::CAN1_CAN_DLC_SETPOINTSFL as usize,
            Self::Rl => bindings::CAN1_CAN_DLC_SETPOINTSRL as usize,
            Self::Rr => bindings::CAN1_CAN_DLC_SETPOINTSRR as usize,
        }
    }

    pub const fn statusword_can_id(self) -> u32 {
        match self {
            Self::Fr => bindings::CAN1_CAN_ID_STATUSWORDFR,
            Self::Fl => bindings::CAN1_CAN_ID_STATUSWORDFL,
            Self::Rl => bindings::CAN1_CAN_ID_STATUSWORDRL,
            Self::Rr => bindings::CAN1_CAN_ID_STATUSWORDRR,
        }
    }

    pub const fn statusword_can_dlc(self) -> usize {
        match self {
            Self::Fr => bindings::CAN1_CAN_DLC_STATUSWORDFR as usize,
            Self::Fl => bindings::CAN1_CAN_DLC_STATUSWORDFL as usize,
            Self::Rl => bindings::CAN1_CAN_DLC_STATUSWORDRL as usize,
            Self::Rr => bindings::CAN1_CAN_DLC_STATUSWORDRR as usize,
        }
    }

    pub const fn statusword_errors_can_id(self) -> u32 {
        match self {
            Self::Fr => bindings::CAN1_CAN_ID_ERRORSFR,
            Self::Fl => bindings::CAN1_CAN_ID_ERRORSFL,
            Self::Rl => bindings::CAN1_CAN_ID_ERRORSRL,
            Self::Rr => bindings::CAN1_CAN_ID_ERRORSRR,
        }
    }

    pub const fn statusword_errors_can_dlc(self) -> usize {
        match self {
            Self::Fr => bindings::CAN1_CAN_DLC_ERRORSFR as usize,
            Self::Fl => bindings::CAN1_CAN_DLC_ERRORSFL as usize,
            Self::Rl => bindings::CAN1_CAN_DLC_ERRORSRL as usize,
            Self::Rr => bindings::CAN1_CAN_DLC_ERRORSRR as usize,
        }
    }

    pub const fn actual_values_can_id(self) -> u32 {
        match self {
            Self::Fr => bindings::CAN1_CAN_ID_ACTUALVALUESFR,
            Self::Fl => bindings::CAN1_CAN_ID_ACTUALVALUESFL,
            Self::Rl => bindings::CAN1_CAN_ID_ACTUALVALUESRL,
            Self::Rr => bindings::CAN1_CAN_ID_ACTUALVALUESRR,
        }
    }

    pub const fn actual_values_can_dlc(self) -> usize {
        match self {
            Self::Fr => bindings::CAN1_CAN_DLC_ACTUALVALUESFR as usize,
            Self::Fl => bindings::CAN1_CAN_DLC_ACTUALVALUESFL as usize,
            Self::Rl => bindings::CAN1_CAN_DLC_ACTUALVALUESRL as usize,
            Self::Rr => bindings::CAN1_CAN_DLC_ACTUALVALUESRR as usize,
        }
    }

    pub const fn actual_values_2_can_id(self) -> u32 {
        match self {
            Self::Fr => bindings::CAN1_CAN_ID_ACTUALVALUES2FR,
            Self::Fl => bindings::CAN1_CAN_ID_ACTUALVALUES2FL,
            Self::Rl => bindings::CAN1_CAN_ID_ACTUALVALUES2RL,
            Self::Rr => bindings::CAN1_CAN_ID_ACTUALVALUES2RR,
        }
    }

    pub const fn actual_values_2_can_dlc(self) -> usize {
        match self {
            Self::Fr => bindings::CAN1_CAN_DLC_ACTUALVALUES2FR as usize,
            Self::Fl => bindings::CAN1_CAN_DLC_ACTUALVALUES2FL as usize,
            Self::Rl => bindings::CAN1_CAN_DLC_ACTUALVALUES2RL as usize,
            Self::Rr => bindings::CAN1_CAN_DLC_ACTUALVALUES2RR as usize,
        }
    }

    pub const fn actual_values_3_can_id(self) -> u32 {
        match self {
            Self::Fr => bindings::CAN1_CAN_ID_ACTUALVALUES3FR,
            Self::Fl => bindings::CAN1_CAN_ID_ACTUALVALUES3FL,
            Self::Rl => bindings::CAN1_CAN_ID_ACTUALVALUES3RL,
            Self::Rr => bindings::CAN1_CAN_ID_ACTUALVALUES3RR,
        }
    }

    pub const fn actual_values_3_can_dlc(self) -> usize {
        match self {
            Self::Fr => bindings::CAN1_CAN_DLC_ACTUALVALUES3FR as usize,
            Self::Fl => bindings::CAN1_CAN_DLC_ACTUALVALUES3FL as usize,
            Self::Rl => bindings::CAN1_CAN_DLC_ACTUALVALUES3RL as usize,
            Self::Rr => bindings::CAN1_CAN_DLC_ACTUALVALUES3RR as usize,
        }
    }

    pub const fn actual_values_4_can_id(self) -> u32 {
        match self {
            Self::Fr => bindings::CAN1_CAN_ID_ACTUALVALUES4FR,
            Self::Fl => bindings::CAN1_CAN_ID_ACTUALVALUES4FL,
            Self::Rl => bindings::CAN1_CAN_ID_ACTUALVALUES4RL,
            Self::Rr => bindings::CAN1_CAN_ID_ACTUALVALUES4RR,
        }
    }

    pub const fn actual_values_4_can_dlc(self) -> usize {
        match self {
            Self::Fr => bindings::CAN1_CAN_DLC_ACTUALVALUES4FR as usize,
            Self::Fl => bindings::CAN1_CAN_DLC_ACTUALVALUES4FL as usize,
            Self::Rl => bindings::CAN1_CAN_DLC_ACTUALVALUES4RL as usize,
            Self::Rr => bindings::CAN1_CAN_DLC_ACTUALVALUES4RR as usize,
        }
    }

    pub const fn actual_values_5_can_id(self) -> u32 {
        match self {
            Self::Fr => bindings::CAN1_CAN_ID_ACTUALVALUES5FR,
            Self::Fl => bindings::CAN1_CAN_ID_ACTUALVALUES5FL,
            Self::Rl => bindings::CAN1_CAN_ID_ACTUALVALUES5RL,
            Self::Rr => bindings::CAN1_CAN_ID_ACTUALVALUES5RR,
        }
    }

    pub const fn actual_values_5_can_dlc(self) -> usize {
        match self {
            Self::Fr => bindings::CAN1_CAN_DLC_ACTUALVALUES5FR as usize,
            Self::Fl => bindings::CAN1_CAN_DLC_ACTUALVALUES5FL as usize,
            Self::Rl => bindings::CAN1_CAN_DLC_ACTUALVALUES5RL as usize,
            Self::Rr => bindings::CAN1_CAN_DLC_ACTUALVALUES5RR as usize,
        }
    }

    #[allow(dead_code)]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Fr => "FR",
            Self::Fl => "FL",
            Self::Rl => "RL",
            Self::Rr => "RR",
        }
    }
}

pub const CONTROL_WORD_CAN_ID: u32 = CONTROLLED_INVERTER.control_word_can_id();
pub const CONTROL_WORD_CAN_DLC: usize = CONTROLLED_INVERTER.control_word_can_dlc();
pub const SETPOINT_CAN_ID: u32 = CONTROLLED_INVERTER.setpoints_can_id();
pub const SETPOINT_CAN_DLC: usize = CONTROLLED_INVERTER.setpoints_can_dlc();
pub const STATUSWORD_CAN_ID: u32 = CONTROLLED_INVERTER.statusword_can_id();
#[allow(dead_code)]
pub const STATUSWORD_CAN_DLC: usize = CONTROLLED_INVERTER.statusword_can_dlc();
pub const STATUSWORD_ERRORS_CAN_ID: u32 = CONTROLLED_INVERTER.statusword_errors_can_id();
#[allow(dead_code)]
pub const STATUSWORD_ERRORS_CAN_DLC: usize = CONTROLLED_INVERTER.statusword_errors_can_dlc();
pub const ACTUAL_VALUES_CAN_ID: u32 = CONTROLLED_INVERTER.actual_values_can_id();
#[allow(dead_code)]
pub const ACTUAL_VALUES_CAN_DLC: usize = CONTROLLED_INVERTER.actual_values_can_dlc();
pub const ACTUAL_VALUES_2_CAN_ID: u32 = CONTROLLED_INVERTER.actual_values_2_can_id();
#[allow(dead_code)]
pub const ACTUAL_VALUES_2_CAN_DLC: usize = CONTROLLED_INVERTER.actual_values_2_can_dlc();
pub const MID_FREQ_CAN_ID: u32 = CONTROLLED_INVERTER.actual_values_3_can_id();
#[allow(dead_code)]
pub const MID_FREQ_CAN_DLC: usize = CONTROLLED_INVERTER.actual_values_3_can_dlc();
pub const LOW_FREQ_CAN_ID: u32 = CONTROLLED_INVERTER.actual_values_4_can_id();
#[allow(dead_code)]
pub const LOW_FREQ_CAN_DLC: usize = CONTROLLED_INVERTER.actual_values_4_can_dlc();
pub const LOG_CAN_ID: u32 = CONTROLLED_INVERTER.actual_values_5_can_id();
#[allow(dead_code)]
pub const LOG_CAN_DLC: usize = CONTROLLED_INVERTER.actual_values_5_can_dlc();

pub const INVERTER_FRAME_TIMEOUT_MS: u64 = 500;
pub const CAN_RECONNECT_INTERVAL_MS: u64 = 1000;
pub const TORQUE_RAMP_UP_MS: u64 = 500;
pub const TORQUE_RAMP_DOWN_MS: u64 = 500;
pub const NOMINAL_TORQUE_NM: f32 = 11.1;
pub const MAX_TORQUE_NM: f32 = 29.0;
