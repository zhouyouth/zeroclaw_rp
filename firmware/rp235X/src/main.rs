#![no_std]
#![no_main]
#![allow(async_fn_in_trait)]

use core::fmt::Write;
use cyw43::aligned_bytes;
use cyw43_pio::{PioSpi, RM2_CLOCK_DIVIDER};
use defmt::{info};
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_rp::adc::{Adc, Async, Channel, Config as AdcConfig, InterruptHandler as AdcInterruptHandler};
use embassy_rp::bind_interrupts;
use embassy_rp::block::ImageDef;
use embassy_rp::gpio::{AnyPin, Flex, Level, Output};
use embassy_rp::peripherals::{DMA_CH0, PIO0, USB, PIN_23, PIN_24, PIN_25, PIN_29};
use embassy_rp::usb::{Driver as UsbDriver, InterruptHandler as UsbInterruptHandler};
use embassy_rp::{pio, Peri, interrupt::{InterruptExt, Priority}};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use cyw43::Control;
use embassy_sync::pipe::Pipe;
use embassy_sync::mutex::Mutex;
use embassy_usb::class::cdc_acm::{CdcAcmClass, Receiver, Sender, State};
use embassy_usb::driver::EndpointError;
use embassy_usb::{Builder, Config};
use embassy_time::{Duration, Timer};
use heapless::String;
use serde::{Deserialize, Serialize};
use static_cell::StaticCell;
use {defmt_rtt as _, panic_probe as _};

// --- Interrupt Bindings ---
bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => UsbInterruptHandler<USB>;
    ADC_IRQ_FIFO => AdcInterruptHandler;
    PIO0_IRQ_0 => pio::InterruptHandler<PIO0>;
    DMA_IRQ_0 => embassy_rp::dma::InterruptHandler<DMA_CH0>;
});

// --- Protocol Structs ---
#[derive(Deserialize, Default)]
struct RequestParams<'a> {
    #[serde(default)]
    pin: Option<u8>,
    #[serde(default)]
    value: Option<u8>,
    #[serde(default)]
    ssid: Option<&'a str>,
    #[serde(default)]
    password: Option<&'a str>,
}

#[derive(Deserialize)]
struct Request<'a> {
    #[serde(default)]
    id: Option<&'a str>,
    cmd: &'a str,
    #[serde(default)]
    args: RequestParams<'a>,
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

// --- Global State ---
static WIFI_CONTROL: StaticCell<Mutex<NoopRawMutex, Option<Control<'static>>>> = StaticCell::new();

#[link_section = ".start_block"]
#[used]
pub static IMAGE_DEF: ImageDef = ImageDef::secure_exe();

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    // USB Priority
    embassy_rp::interrupt::USBCTRL_IRQ.set_priority(Priority::P0);

    let driver = UsbDriver::new(p.USB, Irqs);
    let mut config = Config::new(0xCAFE, 0x000B);
    config.manufacturer = Some("ZeroClaw Labs");
    config.product = Some("ZeroClaw RP235X PIO-Bridge");
    config.serial_number = Some("ZC-235X-001");
    config.max_power = 500;

    static CONFIG_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
    static MSOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static USB_STATE: StaticCell<State> = StaticCell::new();

    let mut builder = Builder::new(
        driver, config,
        CONFIG_DESCRIPTOR.init([0; 256]),
        BOS_DESCRIPTOR.init([0; 256]),
        MSOS_DESCRIPTOR.init([0; 256]),
        CONTROL_BUF.init([0; 64]),
    );

    let class = CdcAcmClass::new(&mut builder, USB_STATE.init(State::new()), 64);
    let usb = builder.build();

    // Pipes
    static CMD_PIPE: StaticCell<Pipe<NoopRawMutex, 512>> = StaticCell::new();
    let cmd_pipe = CMD_PIPE.init(Pipe::new());
    let (cmd_reader, mut cmd_writer) = cmd_pipe.split();

    static RESP_PIPE: StaticCell<Pipe<NoopRawMutex, 512>> = StaticCell::new();
    let resp_pipe = RESP_PIPE.init(Pipe::new());
    let (resp_reader, resp_writer) = resp_pipe.split();

    // 1. Start USB Task
    spawner.spawn(usb_task(usb).unwrap());
    spawner.spawn(usb_interface_task(class, cmd_writer, resp_reader).unwrap());

    // 2. Start Command Worker Task (IMMEDIATELY)
    let adc = Adc::new(p.ADC, Irqs, AdcConfig::default());
    let temp_sensor = Channel::new_temp_sensor(p.ADC_TEMP_SENSOR);
    let wifi_ctrl_mutex = WIFI_CONTROL.init(Mutex::new(None));

    spawner.spawn(command_worker_task(cmd_reader, resp_writer, adc, temp_sensor, wifi_ctrl_mutex).unwrap());

    // 3. Background WiFi Init
    spawner.spawn(wifi_init_task(
        p.PIO0, p.PIN_23, p.PIN_25, p.PIN_24, p.PIN_29, p.DMA_CH0,
        wifi_ctrl_mutex
    ).unwrap());
}

#[embassy_executor::task]
async fn usb_task(mut usb: embassy_usb::UsbDevice<'static, UsbDriver<'static, USB>>) {
    usb.run().await;
}

#[embassy_executor::task]
async fn usb_interface_task(
    class: CdcAcmClass<'static, UsbDriver<'static, USB>>,
    mut cmd_writer: embassy_sync::pipe::Writer<'static, NoopRawMutex, 512>,
    resp_reader: embassy_sync::pipe::Reader<'static, NoopRawMutex, 512>,
) {
    let (mut usb_tx, mut usb_rx) = class.split();
    loop {
        usb_rx.wait_connection().await;
        let _ = join(
            usb_read(&mut usb_rx, &mut cmd_writer),
            usb_write(&mut usb_tx, &resp_reader),
        ).await;
    }
}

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

#[embassy_executor::task]
async fn command_worker_task(
    cmd_reader: embassy_sync::pipe::Reader<'static, NoopRawMutex, 512>,
    resp_writer: embassy_sync::pipe::Writer<'static, NoopRawMutex, 512>,
    mut adc: Adc<'static, Async>,
    mut temp_sensor: Channel<'static>,
    wifi_ctrl: &'static Mutex<NoopRawMutex, Option<Control<'static>>>,
) {
    let mut line_buf: String<512> = String::new();
    let mut chunk = [0u8; 1];

    loop {
        if cmd_reader.read(&mut chunk).await > 0 {
            let b = chunk[0];
            if b == b'\n' || b == b'\r' {
                if !line_buf.is_empty() {
                    if let Ok((req, _)) = serde_json_core::from_str::<Request>(&line_buf) {
                        let mut ctrl_guard = wifi_ctrl.lock().await;
                        let (ok, result, error) = execute_command(&req, &mut adc, &mut temp_sensor, ctrl_guard.as_mut()).await;

                        let resp = Response {
                            id: req.id, ok, result: &result,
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
                let _ = line_buf.push(b as char);
            }
        }
    }
}

#[embassy_executor::task]
async fn wifi_init_task(
    pio_periph: Peri<'static, PIO0>,
    pwr_pin: Peri<'static, PIN_23>,
    cs_pin: Peri<'static, PIN_25>,
    dio_pin: Peri<'static, PIN_24>,
    clk_pin: Peri<'static, PIN_29>,
    dma_ch: Peri<'static, DMA_CH0>,
    wifi_ctrl: &'static Mutex<NoopRawMutex, Option<Control<'static>>>,
) {
    let fw = aligned_bytes!("../cyw43-firmware/43439A0.bin");
    let clm = aligned_bytes!("../cyw43-firmware/43439A0_clm.bin");
    let nvram = aligned_bytes!("../cyw43-firmware/nvram_rp2040.bin");

    // Initial delay to ensure USB is stable
    Timer::after(Duration::from_secs(5)).await;

    let pwr = Output::new(pwr_pin, Level::Low);
    let cs = Output::new(cs_pin, Level::High);
    let mut pio = pio::Pio::new(pio_periph, Irqs);
    let dma = embassy_rp::dma::Channel::new(dma_ch, Irqs);
    let spi = PioSpi::new(&mut pio.common, pio.sm0, RM2_CLOCK_DIVIDER, pio.irq0, cs, dio_pin, clk_pin, dma);

    static STATE: StaticCell<cyw43::State> = StaticCell::new();
    let state = STATE.init(cyw43::State::new());
    let (_net_device, mut control, runner) = cyw43::new(state, pwr, spi, fw, nvram).await;

    let spawner = unsafe { embassy_executor::Spawner::for_current_executor().await };
    spawner.spawn(cyw43_runner_task(runner).unwrap());

    control.init(clm).await;
    control.set_power_management(cyw43::PowerManagementMode::PowerSave).await;

    wifi_ctrl.lock().await.replace(control);
    info!("WiFi Controller Ready.");
}

type CywBus = cyw43::SpiBus<Output<'static>, cyw43_pio::PioSpi<'static, PIO0, 0>>;
#[embassy_executor::task]
async fn cyw43_runner_task(runner: cyw43::Runner<'static, CywBus>) -> ! {
    runner.run().await
}

async fn execute_command(
    req: &Request<'_>,
    adc: &mut Adc<'_, Async>,
    temp_sensor: &mut Channel<'_>,
    control: Option<&mut Control<'static>>,
) -> (bool, String<128>, String<64>) {
    let mut result: String<128> = String::new();
    let mut error: String<64> = String::new();

    match req.cmd {
        "ping" => {
            let _ = result.push_str("pong");
            (true, result, error)
        }
        "capabilities" | "hardware_capabilities" => {
            let _ = result.push_str(r#"{"gpio":[0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,26,27,28],"led_pin":25,"wifi":true}"#);
            (true, result, error)
        }
        "read_temp" => {
            match adc.read(temp_sensor).await {
                Ok(raw) => {
                    let voltage = (raw as f32 * 3.3) / 4096.0;
                    let temp_c = 27.0 - (voltage - 0.706) / 0.001721;
                    let _ = write!(result, "{:.2}", temp_c);
                    (true, result, error)
                }
                Err(_) => {
                    let _ = error.push_str("ADC_ERR");
                    (false, result, error)
                }
            }
        }
        "wifi_status" => {
            if control.is_some() {
                let _ = result.push_str("active");
            } else {
                let _ = result.push_str("initializing");
            }
            (true, result, error)
        }
        "gpio_write" => {
            let pin_num = req.args.pin.unwrap_or(255);
            let val = req.args.value.unwrap_or(0) > 0;

            if pin_num == 25 {
                if let Some(c) = control {
                    c.gpio_set(0, val).await;
                    let _ = result.push_str("done");
                    return (true, result, error);
                } else {
                    let _ = error.push_str("WIFI_NOT_READY");
                    return (false, result, error);
                }
            }

            if [23, 24, 29].contains(&pin_num) {
                let _ = error.push_str("RESERVED_PIN");
                return (false, result, error);
            }

            use embassy_rp::gpio::AnyPin;
            let pin = unsafe { AnyPin::steal(pin_num) };
            let mut p = Flex::new(pin);
            p.set_as_output();
            if val { p.set_high(); } else { p.set_low(); }
            core::mem::forget(p);
            let _ = result.push_str("done");
            (true, result, error)
        }
        _ => {
            let _ = error.push_str("UNKNOWN_CMD");
            (false, result, error)
        }
    }
}
