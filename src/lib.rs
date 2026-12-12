#![no_std]

use core::fmt::{self, Write};
use heapless::String;

#[derive(Default)]
pub struct Heartbeat {
    sequence: u32,
}

impl Heartbeat {
    pub fn send(&mut self, serial: &mut impl Write) -> fmt::Result {
        let mut line = String::<64>::new();
        write!(line, "Radict XIAO ESP32-C3 seq={}\r\n", self.sequence)?;
        self.sequence = self.sequence.wrapping_add(1);
        serial.write_str(&line)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sends_one_numbered_line_per_tick() {
        let mut heartbeat = Heartbeat::default();
        let mut output = String::<64>::new();
        heartbeat.send(&mut output).unwrap();
        heartbeat.send(&mut output).unwrap();
        assert_eq!(
            output.as_str(),
            "Radict XIAO ESP32-C3 seq=0\r\nRadict XIAO ESP32-C3 seq=1\r\n"
        );
    }

    #[test]
    fn skips_a_failed_write_and_resumes_on_the_next_tick() {
        let mut heartbeat = Heartbeat::default();
        let mut unavailable = String::<1>::new();
        assert_eq!(heartbeat.send(&mut unavailable), Err(fmt::Error));
        let mut output = String::<64>::new();
        heartbeat.send(&mut output).unwrap();
        assert_eq!(output.as_str(), "Radict XIAO ESP32-C3 seq=1\r\n");
    }

    #[test]
    fn maximum_sequence_fits_one_packet_then_wraps() {
        let mut heartbeat = Heartbeat { sequence: u32::MAX };
        let mut output = String::<64>::new();
        heartbeat.send(&mut output).unwrap();
        assert_eq!(output.as_str(), "Radict XIAO ESP32-C3 seq=4294967295\r\n");
        output.clear();
        heartbeat.send(&mut output).unwrap();
        assert_eq!(output.as_str(), "Radict XIAO ESP32-C3 seq=0\r\n");
    }
}
