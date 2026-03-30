#![no_std]
#![no_main]
#![allow(async_fn_in_trait)]

use core::fmt::Write;
use defmt::{info};
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_rp::adc::{Adc, Async, Channel, Config as AdcConfig, InterruptHandler as AdcInterruptHandler};
use embassy_rp::bind_interrupts;
use embassy_rp::block::ImageDef;
use embassy_time::{Duration, Timer};
use embassy_rp::gpio::{AnyPin, Drive, Flex, Level, Output};
use embassy_rp::peripherals::{DMA_CH0, PIO0, PIO1, USB, PIN_23, PIN_24, PIN_25, PIN_29};
use embassy_rp::pio_programs::uart::{PioUartRx, PioUartRxProgram, PioUartTx, PioUartTxProgram};
use embassy_rp::usb::{Driver as UsbDriver, InterruptHandler as UsbInterruptHandler};
use embassy_rp::{pio, Peri, interrupt::{InterruptExt, Priority}};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use cyw43::{A4, Aligned, Control};
use embassy_sync::pipe::Pipe;
use embassy_usb::class::cdc_acm::{CdcAcmClass, Receiver, Sender, State};
use embassy_usb::driver::EndpointError;
use embassy_usb::{Builder, Config};
use embedded_io_async::{Read, Write as _};
use heapless::String;
use portable_atomic::AtomicU32;
use serde::{Deserialize, Serialize};
use static_cell::StaticCell;
use {defmt_rtt as _, panic_probe as _};

// --- Interrupt Bindings ---
bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => UsbInterruptHandler<USB>;
    ADC_IRQ_FIFO => AdcInterruptHandler;
    PIO0_IRQ_0 => pio::InterruptHandler<PIO0>;
    DMA_IRQ_0 => embassy_rp::dma::InterruptHandler<DMA_CH0>;
    PIO1_IRQ_0 => pio::InterruptHandler<PIO1>;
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
// --- 静态存储固件数据，防止栈溢出 ---
#[link_section = ".flash_data"]
static FW: Aligned<A4, [u8; 231077]> = Aligned(*include_bytes!("../cyw43-firmware/43439A0.bin"));

#[link_section = ".flash_data"]
static CLM: Aligned<A4, [u8; 984]> = Aligned(*include_bytes!("../cyw43-firmware/43439A0_clm.bin"));

// --- Main Entry Point ---
#[link_section = ".start_block"]
#[used]
pub static IMAGE_DEF: ImageDef = ImageDef::secure_exe();

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    info!("ZeroClaw RP235X Firmware Starting...");

    // Initialize RP2350 with default clocks
    let p = embassy_rp::init(Default::default());

    // --- 关键修复：提升 USB 中断优先级 ---
    // 在 RP2350 上，默认优先级为 P3（最低）。将其设为 P0（最高）确保串口不掉线。
    unsafe {
        embassy_rp::interrupt::USBCTRL_IRQ.set_priority(Priority::P0);
    }

    // USB Driver Setup
    let driver = UsbDriver::new(p.USB, Irqs);
    let mut config = Config::new(0xCAFE, 0x000B); // 更新 PID 强制主机重新识别
    config.manufacturer = Some("ZeroClaw Labs");
    config.product = Some("ZeroClaw RP235X PIO-Bridge");
    config.serial_number = Some("ZC-235X-001");
    config.max_power = 500; // 增加供电申请，防止 Wi-Fi 启动时电压不稳导致 USB 断开
    config.max_packet_size_0 = 64;

    // // USB Buffers
    // let mut config_descriptor = [0; 256];
    // let mut bos_descriptor = [0; 256];
    // let mut msos_descriptor = [0; 256];
    // let mut control_buf = [0; 64];
    // USB Buffers must be 'static
    static CONFIG_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
    static MSOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();

    // ADC Setup
    let  adc = Adc::new(p.ADC, Irqs, AdcConfig::default());
    let  temp_sensor = Channel::new_temp_sensor(p.ADC_TEMP_SENSOR);

    // PIO UART Setup (PIN 4 TX, PIN 5 RX)
    let pio::Pio { mut common, sm0, sm1, .. } = pio::Pio::new(p.PIO0, Irqs);
    let tx_program = PioUartTxProgram::new(&mut common);
    let _uart_tx = PioUartTx::new(115200, &mut common, sm0, p.PIN_4, &tx_program);
    let rx_program = PioUartRxProgram::new(&mut common);
    let _uart_rx = PioUartRx::new(115200, &mut common, sm1, p.PIN_5, &rx_program);

    // Pipes for internal command routing (Size 512 for JSON compatibility)
    static CMD_PIPE: StaticCell<Pipe<NoopRawMutex, 512>> = StaticCell::new();
    let cmd_pipe = CMD_PIPE.init(Pipe::new());
    let (cmd_reader, mut cmd_writer) = cmd_pipe.split();

    static RESP_PIPE: StaticCell<Pipe<NoopRawMutex, 512>> = StaticCell::new();
    let resp_pipe = RESP_PIPE.init(Pipe::new());
    let (resp_reader, resp_writer) = resp_pipe.split();

    static USB_STATE: StaticCell<State> = StaticCell::new();
    let usb_state = USB_STATE.init(State::new());

    let mut builder = Builder::new(
        driver,
        config,
        CONFIG_DESCRIPTOR.init([0; 256]),
        BOS_DESCRIPTOR.init([0; 256]),
        MSOS_DESCRIPTOR.init([0; 256]),
        CONTROL_BUF.init([0; 64]),
    );

    let class = CdcAcmClass::new(&mut builder, usb_state, 64);
    let usb = builder.build();

    // --- 1. 优先启动 USB 任务 ---
    // 将 USB 逻辑打包成独立任务，确保即使 Wi-Fi 挂起，USB 握手也可能已经完成
    _spawner.spawn(usb_task(usb).unwrap());
    _spawner.spawn(usb_interface_task(class, cmd_writer, resp_reader).unwrap());

    // --- 2. 延迟启动 Wi-Fi 任务 ---
    _spawner.spawn(init_wifi_and_worker(
        p.PIO1, p.PIN_23, p.PIN_25, p.PIN_24, p.PIN_29, p.DMA_CH0,
        cmd_reader, resp_writer, adc, temp_sensor,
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
        info!("USB Serial Connected");
        let _ = join(
            usb_read(&mut usb_rx, &mut cmd_writer),
            usb_write(&mut usb_tx, &resp_reader),
        ).await;
    }
}

#[embassy_executor::task]
async fn init_wifi_and_worker(
    pio_periph: Peri<'static, PIO1>,
    pwr_pin: Peri<'static, PIN_23>,
    cs_pin: Peri<'static, PIN_25>,
    dio_pin: Peri<'static, PIN_24>,
    clk_pin: Peri<'static, PIN_29>,
    dma_ch: Peri<'static, DMA_CH0>,
    cmd_reader: embassy_sync::pipe::Reader<'static, NoopRawMutex, 512>,
    resp_writer: embassy_sync::pipe::Writer<'static, NoopRawMutex, 512>,
    mut adc: Adc<'static, Async>,
    mut temp_sensor: Channel<'static>,
) {
    // 显著延长延迟，直到 USB 稳定
    Timer::after(Duration::from_secs(3)).await;

    // 1. 显式开启电源 (关键：Pico 2 W 必须将 23 脚拉高)
    let mut pwr = Output::new(pwr_pin, Level::High);
    pwr.set_high();

    let cs = Output::new(cs_pin, Level::High);
    let mut pio_wifi = pio::Pio::new(pio_periph, Irqs);
    let pio_freq = fixed::FixedU32::from_num(25_000_000);
    let dma_instance = embassy_rp::dma::Channel::new(dma_ch, Irqs);

    // 初始化 PIO SPI
    let spi = cyw43_pio::PioSpi::new(
        &mut pio_wifi.common,
        pio_wifi.sm0,
        pio_freq,
        pio_wifi.irq0,
        cs, // 这里 cs 必须由 PioSpi 接管
        dio_pin,
        clk_pin,
        dma_instance,
    );

    static STATE: StaticCell<cyw43::State> = StaticCell::new();
    let state = STATE.init(cyw43::State::new());

    // 2. 初始化驱动并启动 Runner (必须启动 Runner 否则会阻塞中断)
    let (_net_device, mut control, runner) = cyw43::new(state, pwr, spi, &FW, &CLM).await;

    // 必须在初始化硬件后立即 spawn cyw43_task
    let spawner = unsafe { embassy_executor::Spawner::for_current_executor() }.await;
    spawner.spawn(cyw43_task(runner).unwrap());
    
    // 初始化控制界面
    // 在某些版本中，如果 init 挂起，会让出 CPU，确保不会影响 USB
    control.init(&*CLM).await;

    info!("ZeroClaw: CYW43 Initialized successfully.");
    
    // 启动指令处理循环
    command_worker(cmd_reader, resp_writer, &mut adc, &mut temp_sensor, Some(control)).await;
}
/// 定义符合 Runner 生成逻辑的 Bus 类型
type CywBus = cyw43::SpiBus<Output<'static>, cyw43_pio::PioSpi<'static, PIO1, 0>>;

#[embassy_executor::task]
async fn cyw43_task(runner: cyw43::Runner<'static, CywBus>) -> ! {
    runner.run().await
}


/// 从 USB 读取并写入指令管道
async fn usb_read<'d, D: embassy_usb::driver::Driver<'d>>(
    usb_rx: &mut Receiver<'d, D>,
    cmd_writer: &mut embassy_sync::pipe::Writer<'_, NoopRawMutex, 512>,
) -> Result<(), EndpointError> {
    let mut buf = [0u8; 64];
    loop {
        if let Ok(n) = usb_rx.read_packet(&mut buf).await {
            let _ = cmd_writer.write(&buf[..n]).await;
        }
    }
}

/// 从响应管道读取并写入 USB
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

/// 指令处理任务：从管道读取数据并执行指令
async fn command_worker(
    mut cmd_reader: embassy_sync::pipe::Reader<'_, NoopRawMutex, 512>,
    resp_writer: embassy_sync::pipe::Writer<'static, NoopRawMutex, 512>,
    adc: &mut Adc<'static, Async>,
    temp_sensor: &mut Channel<'static>,
    mut control: Option<Control<'static>>,
) -> ! {
    let mut line_buf: String<512> = String::new();
    let mut chunk = [0u8; 1];

    loop {
        cmd_reader.read_exact(&mut chunk).await.ok();
        let b = chunk[0];

        if b == b'\n' || b == b'\r' {
            if !line_buf.is_empty() {
                if let Ok((req, _)) = serde_json_core::from_str::<Request>(&line_buf) {
                    // 直接传递 adc 和 temp_sensor，不需要 &mut，因为它们本身已经是可变引用
                    let (ok, result, error) = execute_command(&req, adc, temp_sensor, control.as_mut()).await;
                    let resp = Response {
                        id: req.id,
                        ok,
                        result: &result,
                        error: if ok { None } else { Some(&error) },
                    };

                    let mut send_buf = [0u8; 256];
                    if let Ok(n) = serde_json_core::to_slice(&resp, &mut send_buf) {
                        let _ = resp_writer.write(&send_buf[..n]).await; // 显式处理 Result
                        let _ = resp_writer.write(b"\n").await; // 显式处理 Result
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
    temp_sensor: &mut Channel<'_>,
    control: Option<&mut Control<'static>>,
) -> (bool, String<128>, String<64>) {
    let mut result: String<128> = String::new();
    let mut error: String<64> = String::new();

    match req.cmd {
        "ping" => {
            result.push_str("pong").ok();
            (true, result, error)
        }
        "hardware_board_info" => {
            result.push_str(r#"{"board":"rp2350","cpu":"cortex-m33","family":"rp235x","manufacturer":"ZeroClaw"}"#).ok();
            (true, result, error)
        }
        "hardware_capabilities" => {
            result.push_str("gpio,adc,temp_sensor,pio_uart").ok();
            (true, result, error)
        }
        "hardware_memory_map" => {
            // 返回 RP2350 的标准内存布局
            result.push_str(r#"{"flash":{"start":268435456,"size":4194304},"ram":{"start":536870912,"size":532480}}"#).ok();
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

                // 安全检查：严禁通过通用指令操作 Wi-Fi 关键引脚
                if [23, 24, 29].contains(&pin_num) {
                    error.push_str("RESERVED_WIFI_PIN").ok();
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

                // 安全检查：严禁通过通用指令操作 Wi-Fi 关键引脚
                if [23, 24, 29].contains(&pin_num) {
                    error.push_str("RESERVED_WIFI_PIN").ok();
                    return (false, result, error);
                }

                // 特殊处理：如果是引脚 25 (Pico 2 W 的逻辑 LED 引脚)
                if pin_num == 25 {
                    if let Some(c) = control {
                        c.gpio_set(0, val > 0).await;
                        result.push_str("done").ok();
                        return (true, result, error);
                    } else {
                        error.push_str("CYW43_NOT_READY").ok();
                        return (false, result, error);
                    }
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

                result.push_str("done").ok();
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