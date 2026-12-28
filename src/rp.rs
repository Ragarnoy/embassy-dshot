mod bidirectional;
mod unidirectional;

pub use bidirectional::{BidirDshotPio, BidirDshotProgram};
pub use unidirectional::DshotPio;

use crate::{Command, DshotError};
use dshot_frame::{DshotProtocol, Frame, NormalDshot};

pub use crate::dshot_speed::DshotSpeed;

/// Idle throttle value (maps to `DShot` protocol value 48).
pub const THROTTLE_IDLE: u16 = 0;

/// Convert 12-bit telemetry value (eeem mmmm mmmm) to eRPM.
#[allow(clippy::cast_lossless)]
const fn telemetry_to_erpm(value: u16) -> (u32, Option<u32>) {
    if value == 0 || value == 0x0FFF {
        return (0, None);
    }
    let exponent = (value >> 9) & 0x07;
    let mantissa = value & 0x1FF;
    let period_us = (mantissa as u32) << (exponent as u32);
    if period_us == 0 {
        return (0, None);
    }
    let erpm = 60_000_000 / period_us;
    (erpm, Some(period_us))
}

#[must_use]
pub const fn raw_to_command(cmd: u16) -> Option<Command> {
    match cmd {
        0 => Some(Command::MotorStop),
        1 => Some(Command::Beep1),
        2 => Some(Command::Beep2),
        3 => Some(Command::Beep3),
        4 => Some(Command::Beep4),
        5 => Some(Command::Beep5),
        6 => Some(Command::ESCInfo),
        7 => Some(Command::SpinDirection1),
        8 => Some(Command::SpinDirection2),
        9 => Some(Command::ThreeDModeOn),
        10 => Some(Command::ThreeDModeOff),
        11 => Some(Command::SettingsRequest),
        12 => Some(Command::SettingsSave),
        13 => Some(Command::ExtendedTelemetryEnable),
        14 => Some(Command::ExtendedTelemetryDisable),
        20 => Some(Command::SpinDirectionNormal),
        21 => Some(Command::SpinDirectonReversed),
        22 => Some(Command::Led0On),
        23 => Some(Command::Led1On),
        24 => Some(Command::Led2On),
        25 => Some(Command::Led3On),
        26 => Some(Command::Led0Off),
        27 => Some(Command::Led1Off),
        28 => Some(Command::Led2Off),
        29 => Some(Command::Led3Off),
        30 => Some(Command::AudioStreamModeToggle),
        31 => Some(Command::SilentModeToggle),
        32 => Some(Command::SignalLineTelemetryEnable),
        33 => Some(Command::SignalLineTelemetryDisable),
        34 => Some(Command::SignalLineContinuousERPMTelemetry),
        35 => Some(Command::SignalLineContinuousERPMPeriodTelemetry),
        42 => Some(Command::SignalLineTemperatureTelemetry),
        43 => Some(Command::SignalLineVoltageTelemetry),
        44 => Some(Command::SignalLineCurrentTelemetry),
        45 => Some(Command::SignalLineConsumptionTelemetry),
        46 => Some(Command::SignalLineERPMTelemetry),
        47 => Some(Command::SignalLineERPMPeriodTelemetry),
        _ => None,
    }
}

/// Build a command frame that ESC firmware will act on.
///
/// `BLHeli_S` and Bluejay ignore commands 1-47 unless the telemetry bit is set.
/// `MotorStop` is a zero throttle rather than a command, so it doesn't need it.
fn command_frame<P: DshotProtocol>(cmd: Command) -> Frame<P> {
    Frame::command(cmd, !matches!(cmd, Command::MotorStop))
}

fn make_command_frame(cmd: u16) -> Result<Frame<NormalDshot>, DshotError> {
    if cmd < 48 {
        let command = raw_to_command(cmd).ok_or(DshotError::InvalidThrottle)?;
        Ok(command_frame(command))
    } else {
        Frame::<NormalDshot>::new(cmd.saturating_sub(48), false).ok_or(DshotError::InvalidThrottle)
    }
}

#[cfg(test)]
mod tests {
    use super::make_command_frame;

    /// ESC firmware drops commands 1-47 unless the telemetry bit is set.
    #[test]
    fn commands_set_the_telemetry_bit() {
        for cmd in [1, 7, 8, 12, 20, 21, 47] {
            let frame = make_command_frame(cmd).unwrap();
            assert!(frame.telemetry_enabled(), "command {cmd}");
        }
    }

    /// Motor stop and throttle are not commands, so they don't ask for telemetry.
    #[test]
    fn stop_and_throttle_leave_the_telemetry_bit_clear() {
        for value in [0, 48, 1000, 2047] {
            let frame = make_command_frame(value).unwrap();
            assert!(!frame.telemetry_enabled(), "value {value}");
        }
    }
}
