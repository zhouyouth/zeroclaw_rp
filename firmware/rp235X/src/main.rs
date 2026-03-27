#![no_std]
#![no_main]
#![allow(async_fn_in_trait)]

use core::fmt::Write;
use defmt::{info};
use embassy_executor::Spawner;
use embassy_futures::join::{join, join3};
use embassy_rp::adc::{Adc, Async, Channel, Config as AdcConfig, InterruptHandler as AdcInterruptHandler};
use embassy_rp::bind_interrupts;
use embassy_rp::block::ImageDef;
use embassy_rp::gpio::{AnyPin, Drive, Flex};
use embassy_rp::peripherals::{PIO0, USB};
use embassy_rp::pio_programs::uart::{PioUartRx, PioUartRxProgram, PioUartTx, PioUartTxProgram};
use embassy_rp::usb::{Driver as UsbDriver, InterruptHandler as UsbInterruptHandler};
use embassy_rp::{pio};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::pipe::Pipe;
use embassy_usb::class::cdc_acm::{CdcAcmClass, Receiver, Sender, State};
use embassy_usb::driver::EndpointError;
use embassy_usb::{Builder, Config};
use embedded_io_async::{Read, Write as _};
use heapless::String;
use portable_atomic::AtomicU32;
use serde::{Deserialize, Serialize};
use {defmt_rtt as _, panic_probe as _};

// --- Interrupt Bindings ---
bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => UsbInterruptHandler<USB>;
    ADC_IRQ_FIFO => AdcInterruptHandler;
    PIO0_IRQ_0 => pio::InterruptHandler<PIO0>;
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

// --- Global State for Pin Tracking ---
static PIN_OUTPUT_MASK: AtomicU32 = AtomicU32::new(0);
static PIN_VALUE_MASK: AtomicU32 = AtomicU32::new(0);

// --- Main Entry Point ---
#[link_section = ".start_block"]
#[used]
pub static IMAGE_DEF: ImageDef = ImageDef::secure_exe();

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    info!("ZeroClaw RP235X Firmware Starting...");
    
    // Initialize RP2350 with default clocks
    let p = embassy_rp::init(Default::default());

    // USB Driver Setup
    let driver = UsbDriver::new(p.USB, Irqs);
    let mut config = Config::new(0xCAFE, 0x0002); // Increment PID for RP2350
    config.manufacturer = Some("ZeroClaw Labs");
    config.product = Some("ZeroClaw RP235X PIO-Bridge");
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

    // PIO UART Setup (PIN 4 TX, PIN 5 RX)
    let pio::Pio { mut common, sm0, sm1, .. } = pio::Pio::new(p.PIO0, Irqs);
    let tx_program = PioUartTxProgram::new(&mut common);
    let _uart_tx = PioUartTx::new(115200, &mut common, sm0, p.PIN_4, &tx_program);
    let rx_program = PioUartRxProgram::new(&mut common);
    let _uart_rx = PioUartRx::new(115200, &mut common, sm1, p.PIN_5, &rx_program);

    // Pipes for internal command routing (Size 512 for JSON compatibility)
    let mut cmd_pipe: Pipe<NoopRawMutex, 512> = Pipe::new();
    let (cmd_reader, mut cmd_writer) = cmd_pipe.split();

    let mut resp_pipe: Pipe<NoopRawMutex, 512> = Pipe::new();
    let (resp_reader, mut resp_writer) = resp_pipe.split();

    let mut state = State::new();
    let mut builder = Builder::new(
        driver,
        config,
        &mut config_descriptor,
        &mut bos_descriptor,
        &mut msos_descriptor,
        &mut control_buf,
    );

    let class = CdcAcmClass::new(&mut builder, &mut state, 64);
    let mut usb = builder.build();
    let (mut usb_tx, mut usb_rx) = class.split();

    // Task 1: USB Run
    let usb_fut = usb.run();

    // Task 2: USB Interface Handler (Pipe data between USB and Internal Queues)
    let usb_interface_fut = async {
        loop {
            usb_rx.wait_connection().await;
            info!("USB Connected");
            let _ = join(
                usb_read(&mut usb_rx, &mut cmd_writer),
                usb_write(&mut usb_tx, &resp_reader),
            ).await;
            info!("USB Disconnected");
        }
    };

    // Task 3: Command Processor (Consumes lines from cmd_pipe, outputs to resp_pipe)
    let command_worker_fut = command_worker(cmd_reader, &mut resp_writer, &mut adc, &mut temp_sensor);

    // Task 4: Optional PIO UART Bridge (Can be used for background logging or external serial)
    // For now, let's keep it initialized but not blocking the main logic.

    join3(usb_fut, usb_interface_fut, command_worker_fut).await;
}

/// Read from USB and write to the command pipe
async fn usb_read<'d, D: embassy_usb::driver::Driver<'d>>(
    usb_rx: &mut Receiver<'d, D>,
    cmd_writer: &mut embassy_sync::pipe::Writer<'_, NoopRawMutex, 512>,
) -> Result<(), EndpointError> {
    let mut buf = [0u8; 64];
    loop {
        let n = usb_rx.read_packet(&mut buf).await?;
        let _ = cmd_writer.write(&buf[..n]).await;
    }
}

/// Read from response pipe and write to USB
async fn usb_write<'d, D: embassy_usb::driver::Driver<'d>>(
    usb_tx: &mut Sender<'d, D>,
    resp_reader: &embassy_sync::pipe::Reader<'_, NoopRawMutex, 512>,
) -> Result<(), EndpointError> {
    let mut buf = [0u8; 64];
    loop {
        let n = resp_reader.read(&mut buf).await;
        usb_tx.write_packet(&buf[..n]).await?;
    }
}

/// Command processor task: Line-buffers data from pipe and executes commands
async fn command_worker(
    mut cmd_reader: embassy_sync::pipe::Reader<'_, NoopRawMutex, 512>,
    resp_writer: &mut embassy_sync::pipe::Writer<'_, NoopRawMutex, 512>,
    adc: &mut Adc<'_, Async>,
    temp_sensor: &mut Channel<'_>,
) -> ! {
    let mut line_buf: String<512> = String::new();
    let mut chunk = [0u8; 1];

    loop {
        cmd_reader.read_exact(&mut chunk).await.ok();
        let b = chunk[0];

        if b == b'\n' || b == b'\r' {
            if !line_buf.is_empty() {
                if let Ok((req, _)) = serde_json_core::from_str::<Request>(&line_buf) {
                    let (ok, result, error) = execute_command(&req, adc, temp_sensor).await;
                    let resp = Response {
                        id: req.id,
                        ok,
                        result: &result,
                        error: if ok { None } else { Some(&error) },
                    };
                    
                    let mut send_buf = [0u8; 256];
                    if let Ok(n) = serde_json_core::to_slice(&resp, &mut send_buf) {
                        let _ = resp_writer.write(&send_buf[..n]).await;
                        let _ = resp_writer.write(b"\n").await;
                    }
                }
                line_buf.clear();
            }
        } else if line_buf.len() < line_buf.capacity() {
            line_buf.push(b as char).ok();
        }
    }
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

                let output_mask = PIN_OUTPUT_MASK.load(core::sync::atomic::Ordering::Relaxed);
                if (output_mask & (1 << pin_num)) != 0 {
                    let value_mask = PIN_VALUE_MASK.load(core::sync::atomic::Ordering::Relaxed);
                    let val = if (value_mask & (1 << pin_num)) != 0 { "1" } else { "0" };
                    result.push_str(val).ok();
                    (true, result, error)
                } else {
                    let pin = unsafe { AnyPin::steal(pin_num) };
                    let mut p = Flex::new(pin);
                    p.set_as_input();
                    let val = if p.is_high() { "1" } else { "0" };
                    result.push_str(val).ok();
                    (true, result, error)
                }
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
                
                if val > 0 { 
                    p.set_high();
                    PIN_VALUE_MASK.fetch_or(1 << pin_num, core::sync::atomic::Ordering::Relaxed);
                } else { 
                    p.set_low();
                    PIN_VALUE_MASK.fetch_and(!(1 << pin_num), core::sync::atomic::Ordering::Relaxed);
                }
                
                // 关键：防止 Flex 离开作用域时将引脚重置为输入状态
                core::mem::forget(p);
                PIN_OUTPUT_MASK.fetch_or(1 << pin_num, core::sync::atomic::Ordering::Relaxed);
                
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