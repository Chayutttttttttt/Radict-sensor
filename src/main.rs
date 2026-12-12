#![no_std]
#![no_main]

use core::panic::PanicInfo;
use esp_hal::{
    delay::Delay,
    time::{Duration, Instant},
    usb::usb_serial_jtag::{Config, UsbSerialJtag},
};
use radict_sensor::Heartbeat;

esp_bootloader_esp_idf::esp_app_desc!();

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    let mut serial = UsbSerialJtag::new(
        peripherals.USB_DEVICE,
        peripherals.GPIO19,
        peripherals.GPIO18,
        Config::default(),
    )
    .expect("XIAO ESP32-C3 native USB pins");

    let delay = Delay::new();
    let mut heartbeat = Heartbeat::default();
    loop {
        let start = Instant::now();
        let _ = heartbeat.send(&mut serial);
        delay.delay(Duration::from_secs(1).saturating_sub(start.elapsed()));
    }
}

#[panic_handler]
fn panic(_: &PanicInfo) -> ! {
    loop {
        core::hint::spin_loop();
    }
}
