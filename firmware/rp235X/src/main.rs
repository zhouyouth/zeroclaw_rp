#![no_std]
#![no_main]
use embassy_rp::block::ImageDef;

use core::fmt::Write;
use defmt::info;
use embassy_executor::Spawner;
use embassy_rp::adc::{Adc, Async, Channel, Config as AdcConfig, InterruptHandler as AdcInterruptHandler};
use embassy_rp::bind_interrupts;
use embassy_rp::gpio::{AnyPin, Flex, Drive};
use embassy_rp::peripherals::USB;
use embassy_rp::usb::{Driver, InterruptHandler as UsbInterruptHandler};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::driver::EndpointError;
use embassy_usb::{Builder, Config};
use heapless::String;
use serde::{Deserialize, Serialize};
use {defmt_rtt as _, panic_probe as _};

// --- Interrupt Bindings ---
bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => UsbInterruptHandler<USB>;
    ADC_IRQ_FIFO => AdcInterruptHandler;
});

// --- Protocol Structs ---
#[derive(Deserialize, Default)]
struct RequestParams {
    #[serde(default)]
    pin: Option<u8>,
    #[serde(default)]
    value: Option<u8>,
}

#[derive(Deserialize)]
struct Request<'a> {
    #[serde(default)]
    id: Option<&'a str>,
    cmd: &'a str,
    params: RequestParams,
}

#[derive(Serialize)]
struct Response<'a> {
    #[serde(skip_serializing_if = "Option::is_none")]
    id: Option<&'a str>,
    ok: bool,
    result: &'a str,
    #[serde(skip_serializing_if = "Option::is_none")]
    error: Option<&'a str>,
}

// --- Main Entry Point ---
#[link_section = ".start_block"]
#[used]
pub static IMAGE_DEF: ImageDef = ImageDef::non_secure_exe();

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    info!("ZeroClaw RP235X Firmware Starting...");
    
    // Initialize RP2350 with default clocks
    let p = embassy_rp::init(Default::default());

    // USB Driver Setup
    let driver = Driver::new(p.USB, Irqs);
    let mut config = Config::new(0xCAFE, 0x0002); // Increment PID for RP2350
    config.manufacturer = Some("ZeroClaw Labs");
    config.product = Some("ZeroClaw RP235X Bridge");
    config.serial_number = Some("ZC-235X-001");
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    // USB Buffers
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
        &mut config_descriptor,
        &mut bos_descriptor,
        &mut msos_descriptor,
        &mut control_buf,
    );

    let mut class = CdcAcmClass::new(&mut builder, &mut state, 64);
    let mut usb = builder.build();

    // Run USB and Protocol logic concurrently
    let usb_fut = usb.run();
    let protocol_fut = async {
        loop {
            class.wait_connection().await;
            info!("USB Connected");
            let _ = handle_serial_loop(&mut class, &mut adc, &mut temp_sensor).await;
            info!("USB Disconnected");
        }
    };

    embassy_futures::join::join(usb_fut, protocol_fut).await;
}

async fn handle_serial_loop<'d, D: embassy_usb::driver::Driver<'d>>(
    class: &mut CdcAcmClass<'d, D>,
    adc: &mut Adc<'_, Async>,
    temp_sensor: &mut Channel<'_>,
) -> Result<(), EndpointError> {
    let mut buf = [0u8; 512];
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
    if let Ok((req, _)) = serde_json_core::from_str::<Request>(line) {
        let (ok, result, error) = execute_command(&req, adc, temp_sensor).await;
        let resp = Response {
            id: req.id,
            ok,
            result: &result,
            error: if ok { None } else { Some(&error) },
        };
        send_json(class, &resp).await?;
    }
    Ok(())
}

async fn execute_command(
    req: &Request<'_>,
    adc: &mut Adc<'_, Async>,
    temp_sensor: &mut Channel<'_>
) -> (bool, String<128>, String<64>) {
    let mut result: String<128> = String::new();
    let mut error: String<64> = String::new();

    match req.cmd {
        "ping" => {
            result.push_str("pong").ok();
            (true, result, error)
        }
        "hardware_capabilities" => {
            // 告诉 Agent 本设备支持 GPIO 控制、模拟信号读取和温度检测
            result.push_str("gpio,adc,temp_sensor").ok();
            (true, result, error)
        }
        "read_temp" => {
            // RP2350 ADC calculation (similar to RP2040 but check datasheet for Vref shifts)
            match adc.read(temp_sensor).await {
                Ok(raw) => {
                    let voltage = (raw as f32 * 3.3) / 4096.0;
                    let temp_c = 27.0 - (voltage - 0.706) / 0.001721;
                    write!(result, "{:.2}", temp_c).ok();
                    (true, result, error)
                }
                Err(_) => {
                    error.push_str("ADC_ERR").ok();
                    (false, result, error)
                }
            }
        }
        "gpio_read" => {
            if let Some(pin_num) = req.params.pin {
                if pin_num > 47 {
                    error.push_str("INVALID_PIN").ok();
                    return (false, result, error);
                }
                let pin = unsafe { AnyPin::steal(pin_num) };
                let p = Flex::new(pin);
                let val = if p.is_high() { "1" } else { "0" };
                result.push_str(val).ok();
                (true, result, error)
            } else {
                error.push_str("MISSING_PIN").ok();
                (false, result, error)
            }
        }
        "gpio_write" => {
            if let (Some(pin_num), Some(val)) = (req.params.pin, req.params.value) {
                if pin_num > 47 { // RP2350 has up to 48 GPIOs in some packages
                    error.push_str("INVALID_PIN").ok();
                    return (false, result, error);
                }
                
                // 动态控制引脚
                let pin = unsafe { AnyPin::steal(pin_num) };
                let mut p = Flex::new(pin);
                p.set_drive_strength(Drive::_12mA);
                p.set_as_output();
                
                if val > 0 { p.set_high(); } else { p.set_low(); }
                
                // 关键：防止 Flex 离开作用域时将引脚重置为输入状态
                core::mem::forget(p);
                
                result.push_str("ok").ok();
                (true, result, error)
            } else {
                error.push_str("MISSING_ARGS").ok();
                (false, result, error)
            }
        }
        _ => {
            error.push_str("UNKNOWN_CMD").ok();
            (false, result, error)
        }
    }
}

async fn send_json<'d, D: embassy_usb::driver::Driver<'d>, T: Serialize>(
    class: &mut CdcAcmClass<'d, D>,
    resp: &T,
) -> Result<(), EndpointError> {
    let mut buf = [0u8; 256];
    if let Ok(n) = serde_json_core::to_slice(resp, &mut buf) {
        class.write_packet(&buf[..n]).await?;
        class.write_packet(b"\n").await?;
    }
    Ok(())
}