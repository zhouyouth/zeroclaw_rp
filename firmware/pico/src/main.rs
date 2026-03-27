#![no_std]
#![no_main]

use defmt::info;
use embassy_executor::Spawner;
use embassy_rp::bind_interrupts;
use embassy_rp::gpio::{AnyPin, Flex};
use embassy_rp::adc::{Adc, Async, Channel, Config as AdcConfig, InterruptHandler as AdcInterruptHandler};
use core::fmt::Write;

use embassy_rp::peripherals::USB;
use embassy_rp::usb::{Driver, InterruptHandler};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::driver::EndpointError;
use embassy_usb::{Builder, Config};
use heapless::String;
use {defmt_rtt as _, panic_probe as _};
use serde::{Deserialize, Serialize};

// ─── USB Interrupt Binding ───────────────────────────────────────────

bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => InterruptHandler<USB>;
    ADC_IRQ_FIFO => AdcInterruptHandler;
});

// ─── Global State ────────────────────────────────────────────────────

static mut PIN_OUTPUT_STATE: u32 = 0;
static mut PIN_VALUE_STATE: u32 = 0;

// ─── Hardware Constants (RP2040 SIO) ─────────────────────────────────
const SIO_BASE: u32 = 0xd0000000;
const GPIO_OUT_SET: *mut u32 = (SIO_BASE + 0x14) as *mut u32;
const GPIO_OUT_CLR: *mut u32 = (SIO_BASE + 0x18) as *mut u32;
const GPIO_OE_SET: *mut u32 = (SIO_BASE + 0x24) as *mut u32;
const GPIO_OE_CLR: *mut u32 = (SIO_BASE + 0x28) as *mut u32;

// ─── Protocol Structs ────────────────────────────────────────────────

#[derive(Deserialize, Default)]
struct RequestArgs {
    #[serde(default)]
    pin: Option<u8>,
    #[serde(default)]
    value: Option<u8>,
}

#[derive(Deserialize)]
struct Request<'a> {
    id: &'a str,
    cmd: &'a str,
    args: RequestArgs,
}

#[derive(Serialize)]
struct Response<'a> {
    id: &'a str,
    ok: bool,
    result: &'a str,
    #[serde(skip_serializing_if = "Option::is_none")]
    error: Option<&'a str>,
}

// ─── Main ────────────────────────────────────────────────────────────

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    info!("ZeroClaw Pico Firmware Starting...");
    let p = embassy_rp::init(Default::default());

    // USB Driver Setup
    let driver = Driver::new(p.USB, Irqs);
    let mut config = Config::new(0xCAFE, 0x0001);
    config.manufacturer = Some("ZeroClaw Labs");
    config.product = Some("ZeroClaw Pico Bridge");
    config.serial_number = Some("ZC-PICO-001");
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    // USB Buffers
    // let mut device_descriptor = [0; 256];
    let mut config_descriptor = [0; 256];
    let mut bos_descriptor = [0; 256];
    let mut msos_descriptor = [0; 256];
    let mut control_buf = [0; 64];

    // ADC Setup
    let mut adc = Adc::new(p.ADC, Irqs, AdcConfig::default());
    let mut temp_sensor = Channel::new_temp_sensor(p.ADC_TEMP_SENSOR);

    let mut state = State::new();
    let mut builder = Builder::new(
        driver,
        config,
        // &mut device_descriptor,
        &mut config_descriptor,
        &mut bos_descriptor,
        &mut msos_descriptor,
        &mut control_buf,
    );

    // Create CDC ACM class (Serial Port)
    let mut class = CdcAcmClass::new(&mut builder, &mut state, 64);
    let mut usb = builder.build();

    // Run USB in a background task
    let usb_fut = usb.run();

    // Run the Protocol Loop
    let protocol_fut = async {
        loop {
            class.wait_connection().await;
            info!("Host connected");
            let _ = handle_serial_loop(&mut class, &mut adc, &mut temp_sensor).await;
            info!("Host disconnected");
        }
    };

    // Run both concurrently
    embassy_futures::join::join(usb_fut, protocol_fut).await;
}

async fn handle_serial_loop<'d, D: embassy_usb::driver::Driver<'d>>(
    class: &mut CdcAcmClass<'d, D>,
    adc: &mut Adc<'_, Async>,
    temp_sensor: &mut Channel<'_>,
) -> Result<(), EndpointError> {
    let mut buf = [0u8; 1024];
    let mut line_buf: String<512> = String::new();

    loop {
        let n = class.read_packet(&mut buf).await?;
        let data = &buf[..n];

        for &b in data {
            if b == b'\n' || b == b'\r' {
                if !line_buf.is_empty() {
                    process_line(class, adc, temp_sensor, &line_buf).await?;
                    line_buf.clear();
                }
            } else if line_buf.len() < line_buf.capacity() {
                line_buf.push(b as char).ok();
            }
        }
    }
}

async fn process_line<'d, D: embassy_usb::driver::Driver<'d>>(
    class: &mut CdcAcmClass<'d, D>,
    adc: &mut Adc<'_, Async>,
    temp_sensor: &mut Channel<'_>,
    line: &str,
) -> Result<(), EndpointError> {
    // Try parse JSON
    match serde_json_core::from_str::<Request>(line) {
        Ok((req, _)) => {
            let (ok, result, error) = execute_command(&req, adc, temp_sensor).await;
            let resp = Response {
                id: req.id,
                ok,
                result: &result,
                error: if ok { None } else { Some(&error) },
            };
            send_json(class, &resp).await?;
        }
        Err(_) => {
            // Ignore malformed lines
        }
    }
    Ok(())
}

async fn execute_command(
    req: &Request<'_>,
    adc: &mut Adc<'_, Async>,
    temp_sensor: &mut Channel<'_>
) -> (bool, String<256>, String<128>) {
    let mut result: String<256> = String::new();
    let mut error: String<128> = String::new();

    match req.cmd {
        "ping" => {
            result.push_str("pong").ok();
            (true, result, error)
        }
        "capabilities" => {
            // Report all user GPIOs (0-28) and LED (25)
            result.push_str(r#"{"gpio":[0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,25,26,27,28],"led_pin":25}"#).ok();
            (true, result, error)
        }
        "read_temp" => {
            // RP2040 Internal Temp Sensor: T = 27 - (ADC_Voltage - 0.706) / 0.001721
            // ADC_Voltage = Raw * 3.3 / 4096
            match adc.read(temp_sensor).await {
                Ok(raw) => {
                    let voltage = (raw as f32 * 3.3) / 4096.0;
                    let temp_c = 27.0 - (voltage - 0.706) / 0.001721;
                    write!(result, "{:.2}", temp_c).ok();
                    (true, result, error)
                }
                Err(_) => {
                    error.push_str("ADC Error").ok();
                    (false, result, error)
                }
            }
        }
        "gpio_write" => {
            if let (Some(pin_num), Some(val)) = (req.args.pin, req.args.value) {
                if pin_num > 29 {
                    error.push_str("Invalid pin").ok();
                    return (false, result, error);
                }
                
                // DYNAMIC PIN ACCESS:
                // We construct a pin on the fly. This is 'unsafe' because Embassy expects pins to be singletons.
                // Since we are the only code running and logic is serialized, this is acceptable for a bridge firmware.
                let pin = unsafe { AnyPin::steal(pin_num) };
                let mut p = Flex::new(pin);
                p.set_as_output();
                // Set maximum drive strength (12mA) to prevent voltage sag
                p.set_drive_strength(embassy_rp::gpio::Drive::_12mA);
                
                if val > 0 { 
                    p.set_high();
                    // Force atomic register writes to guarantee hardware state (Output Level + Output Enable)
                    unsafe { core::ptr::write_volatile(GPIO_OUT_SET, 1u32 << pin_num); }
                    unsafe { core::ptr::write_volatile(GPIO_OE_SET, 1u32 << pin_num); } 
                    unsafe { PIN_VALUE_STATE |= 1u32 << pin_num; }
                } else { 
                    p.set_low();
                    unsafe { core::ptr::write_volatile(GPIO_OUT_CLR, 1u32 << pin_num); }
                    // Keep Output Enable SET even when driving low (active 0V drive), don't let it float
                    unsafe { core::ptr::write_volatile(GPIO_OE_SET, 1u32 << pin_num); }
                    unsafe { PIN_VALUE_STATE &= !(1u32 << pin_num); }
                }
                
                // Prevent 'Flex' destructor from potentially messing with pin state
                core::mem::forget(p);
                unsafe { PIN_OUTPUT_STATE |= 1u32 << pin_num; }
                
                result.push_str("done").ok();
                (true, result, error)
            } else {
                error.push_str("Missing pin/value").ok();
                (false, result, error)
            }
        }
        "gpio_read" => {
             if let Some(pin_num) = req.args.pin {
                if pin_num > 29 {
                    error.push_str("Invalid pin").ok();
                    return (false, result, error);
                }

                let is_output = unsafe { (PIN_OUTPUT_STATE & (1u32 << pin_num)) != 0 };
                
                if is_output {
                    // Read cached value to avoid resetting pin via Flex::new()
                    let is_high = unsafe { (PIN_VALUE_STATE & (1u32 << pin_num)) != 0 };
                    let level = if is_high { "1" } else { "0" };
                    result.push_str(level).ok();
                    (true, result, error)
                } else {
                    let pin = unsafe { AnyPin::steal(pin_num) };
                    let mut p = Flex::new(pin);
                    p.set_as_input();
                    let level = if p.is_high() { "1" } else { "0" };
                    result.push_str(level).ok();
                    (true, result, error)
                }
            } else {
                error.push_str("Missing pin").ok();
                (false, result, error)
            }
        }
        _ => {
            error.push_str("Unknown cmd").ok();
            (false, result, error)
        }
    }
}

async fn send_json<'d, D: embassy_usb::driver::Driver<'d>, T: Serialize>(
    class: &mut CdcAcmClass<'d, D>,
    resp: &T,
) -> Result<(), EndpointError> {
    let mut buf = [0u8; 512];
    if let Ok(n) = serde_json_core::to_slice(resp, &mut buf) {
        class.write_packet(&buf[..n]).await?;
        class.write_packet(b"\n").await?;
    }
    Ok(())
}