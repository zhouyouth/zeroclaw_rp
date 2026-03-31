//! Serial peripheral — STM32 and similar boards over USB CDC/serial.
//!
//! Protocol: newline-delimited JSON.
//! Request:  {"id":"1","cmd":"gpio_write","args":{"pin":13,"value":1}}
//! Response: {"id":"1","ok":true,"result":"done"}

use crate::config::PeripheralBoardConfig;
use crate::peripherals::traits::Peripheral;
use crate::tools::traits::{Tool, ToolResult};
use async_trait::async_trait;
use std::sync::atomic::{AtomicU64, Ordering};
use serde_json::{json, Value};
use std::sync::Arc;
use tracing::{info, warn, debug};
use tokio::io::{AsyncBufReadExt, AsyncReadExt, AsyncWriteExt, BufReader};
use tokio::sync::Mutex;
use tokio_serial::{SerialPort, SerialPortBuilderExt, SerialStream};

/// Allowed serial path patterns (security: deny arbitrary paths).
const ALLOWED_PATH_PREFIXES: &[&str] = &[
    "/dev/ttyACM",
    "/dev/ttyUSB",
    "/dev/tty.usbmodem",
    "/dev/cu.usbmodem",
    "/dev/tty.usbserial",
    "/dev/cu.usbserial",
    "COM",
];

fn is_path_allowed(path: &str) -> bool {
    ALLOWED_PATH_PREFIXES.iter().any(|p| path.starts_with(p))
}

/// JSON request/response over serial.
async fn send_request_raw(port: &mut BufReader<SerialStream>, cmd: &str, args: Value) -> anyhow::Result<Value> {
    static ID: AtomicU64 = AtomicU64::new(0);
    let id = ID.fetch_add(1, Ordering::Relaxed);
    let id_str = id.to_string();

    let req = json!({
        "id": id_str,
        "cmd": cmd,
        "args": args
    });
    let line = format!("{}\n", req);

    // 1. Clear any stale data from the buffer before sending.
    // We use a small timeout and read into a temporary buffer.
    // This is safer than read_line which might hang if no newline is present.
    let mut discard = [0u8; 1024];
    while let Ok(Ok(n)) = tokio::time::timeout(std::time::Duration::from_millis(20), port.read(&mut discard)).await {
        if n == 0 { break; }
        debug!("Discarded {} bytes of stale serial data", n);
    }

    // 2. Send request
    debug!("Serial TX: {}", line.trim());
    // Send an extra newline to ensure the board's line parser is reset
    port.write_all(b"\n").await?;
    port.write_all(line.as_bytes()).await?;
    port.flush().await?;

    // 3. Read response with timeout
    for _ in 0..3 {
        let mut line_str = String::new();
        match tokio::time::timeout(std::time::Duration::from_secs(10), port.read_line(&mut line_str)).await {
            Ok(Ok(n)) => {
                if n == 0 { return Err(anyhow::anyhow!("Serial connection closed")); }
                let trimmed = line_str.trim();
                if trimmed.is_empty() { continue; }

                debug!("Serial RX: {}", trimmed);
                let resp: Value = serde_json::from_str(trimmed)
                    .map_err(|e| anyhow::anyhow!("Invalid JSON from serial: {} (raw: '{}')", e, trimmed))?;

                let resp_id = resp["id"].as_str().unwrap_or("");
                if resp_id != id_str {
                    warn!("Response ID mismatch: expected {}, got {}. Retrying read...", id_str, resp_id);
                    continue;
                }
                return Ok(resp);
            }
            Ok(Err(e)) => return Err(anyhow::anyhow!("Serial read error: {}", e)),
            Err(_) => return Err(anyhow::anyhow!("Serial response timeout (10s)")),
        }
    }

    Err(anyhow::anyhow!("Failed to receive valid response after retries"))
}

/// Shared serial transport for tools.
pub(crate) struct SerialTransport {
    path: String,
    baud: u32,
    port: Mutex<Option<BufReader<SerialStream>>>,
}

/// Timeout for serial request/response (seconds).
const SERIAL_TIMEOUT_SECS: u64 = 15;

impl SerialTransport {
    /// Execute a command with auto-reconnection and busy-wait logic.
    pub(crate) async fn call(&self, cmd: &str, args: Value) -> anyhow::Result<Value> {
        let mut guard = self.port.lock().await;

        for attempt in 0..3 {
            if guard.is_none() {
                info!("Connecting to serial peripheral at {} (Attempt {})...", self.path, attempt + 1);

                let path = self.path.clone();
                let baud = self.baud;

                // WRAP OPEN IN SPAWN_BLOCKING with explicit DTR/RTS and exclusive mode disabled
                let open_result = tokio::task::spawn_blocking(move || {
                    tokio_serial::new(&path, baud)
                        .flow_control(tokio_serial::FlowControl::None)
                        .exclusive(false) // Sometimes helps on macOS
                        .open_native_async()
                }).await?;

                match open_result {
                    Ok(mut p) => {
                        // Set DTR and RTS high - required by some CDC ACM implementations
                        let _ = p.write_data_terminal_ready(true);
                        let _ = p.write_request_to_send(true);

                        let reader = BufReader::with_capacity(2048, p);
                        *guard = Some(reader);
                        info!("Connected to {} successfully.", self.path);
                        // Wait for firmware boot/stabilization
                        tokio::time::sleep(std::time::Duration::from_secs(5)).await;
                    }
                    Err(e) => {
                        let err_msg = e.to_string();
                        if err_msg.contains("Busy") || err_msg.contains("busy") {
                            warn!("Serial port {} is busy. Waiting for OS release...", self.path);
                            tokio::time::sleep(std::time::Duration::from_millis(1500)).await;
                            continue;
                        }
                        if attempt == 2 { return Err(anyhow::anyhow!("Failed to connect to {}: {}", self.path, e)); }
                        warn!("Connection to {} failed: {}. Retrying...", self.path, e);
                        tokio::time::sleep(std::time::Duration::from_millis(500)).await;
                        continue;
                    }
                }
            }

            if let Some(port) = guard.as_mut() {
                match send_request_raw(port, cmd, args.clone()).await {
                    Ok(v) => return Ok(v),
                    Err(e) => {
                        warn!("Serial I/O error on {}: {}. Resetting connection.", self.path, e);
                        *guard = None;
                        tokio::time::sleep(std::time::Duration::from_millis(500)).await;
                    }
                }
            }
        }

        Err(anyhow::anyhow!("Device {} unreachable or busy after retries", self.path))
    }

    async fn request(&self, cmd: &str, args: Value) -> anyhow::Result<ToolResult> {
        let resp = tokio::time::timeout(
            std::time::Duration::from_secs(SERIAL_TIMEOUT_SECS),
            self.call(cmd, args),
        )
        .await
        .map_err(|_| anyhow::anyhow!("Serial request timed out after {}s", SERIAL_TIMEOUT_SECS))??;

        Ok(ToolResult {
            success: resp["ok"].as_bool().unwrap_or(false),
            output: resp["result"].as_str().map(String::from).unwrap_or_else(|| resp["result"].to_string()),
            error: resp["error"].as_str().map(String::from),
        })
    }

    pub async fn capabilities(&self) -> anyhow::Result<ToolResult> {
        self.request("capabilities", json!({})).await
    }
}

pub struct SerialPeripheral {
    name: String,
    board_type: String,
    transport: Arc<SerialTransport>,
}

impl SerialPeripheral {
    pub async fn connect(config: &PeripheralBoardConfig) -> anyhow::Result<Self> {
        let raw_path = config.path.as_deref().ok_or_else(|| anyhow::anyhow!("Serial path required"))?;

        if !is_path_allowed(raw_path) {
            anyhow::bail!("Forbidden serial path: {}", raw_path);
        }

        #[cfg(target_os = "macos")]
        let path = if raw_path.contains("tty.usbmodem") {
            raw_path.replace("tty.usbmodem", "cu.usbmodem")
        } else if raw_path.contains("tty.usbserial") {
            raw_path.replace("tty.usbserial", "cu.usbserial")
        } else {
            raw_path.to_string()
        };

        #[cfg(not(target_os = "macos"))]
        let path = raw_path.to_string();

        let name = format!("{}-{}", config.board, path.replace('/', "_"));
        let transport = Arc::new(SerialTransport {
            path,
            baud: config.baud,
            port: Mutex::new(None),
        });

        Ok(Self {
            name,
            board_type: config.board.clone(),
            transport,
        })
    }
}

#[async_trait]
impl Peripheral for SerialPeripheral {
    fn name(&self) -> &str { &self.name }
    fn board_type(&self) -> &str { &self.board_type }
    async fn connect(&mut self) -> anyhow::Result<()> { Ok(()) }
    async fn disconnect(&mut self) -> anyhow::Result<()> {
        let mut guard = self.transport.port.lock().await;
        *guard = None;
        Ok(())
    }
    async fn health_check(&self) -> bool {
        self.transport.request("ping", json!({})).await.map(|r| r.success).unwrap_or(false)
    }
    fn tools(&self) -> Vec<Box<dyn Tool>> {
        vec![
            Box::new(GpioReadTool { board_name: self.board_type.clone(), transport: self.transport.clone() }),
            Box::new(GpioWriteTool { board_name: self.board_type.clone(), transport: self.transport.clone() }),
            Box::new(ReadTempTool { board_name: self.board_type.clone(), transport: self.transport.clone() }),
            Box::new(SetWifiTool { board_name: self.board_type.clone(), transport: self.transport.clone() }),
            Box::new(WifiStatusTool { board_name: self.board_type.clone(), transport: self.transport.clone() }),
        ]
    }
}

impl SerialPeripheral {
    pub(crate) fn transport(&self) -> Arc<SerialTransport> { self.transport.clone() }
}

struct GpioReadTool { board_name: String, transport: Arc<SerialTransport> }
#[async_trait]
impl Tool for GpioReadTool {
    fn name(&self) -> &str { "gpio_read" }
    fn description(&self) -> &str { Box::leak(format!("Read GPIO (0/1) on '{}' board. Pico 2 W Pin 25 is LED.", self.board_name).into_boxed_str()) }
    fn parameters_schema(&self) -> Value {
        json!({ "type": "object", "properties": { "pin": { "type": "integer" } }, "required": ["pin"] })
    }
    async fn execute(&self, args: Value) -> anyhow::Result<ToolResult> {
        let pin = args.get("pin").and_then(|v| v.as_u64()).ok_or_else(|| anyhow::anyhow!("Missing 'pin'"))?;
        self.transport.request("gpio_read", json!({ "pin": pin })).await
    }
}

struct GpioWriteTool { board_name: String, transport: Arc<SerialTransport> }
#[async_trait]
impl Tool for GpioWriteTool {
    fn name(&self) -> &str { "gpio_write" }
    fn description(&self) -> &str { Box::leak(format!("Set GPIO (0/1) on '{}' board. CRITICAL: For Raspberry Pi Pico 2 W, the onboard LED is on Pin 25.", self.board_name).into_boxed_str()) }
    fn parameters_schema(&self) -> Value {
        json!({ "type": "object", "properties": { "pin": { "type": "integer" }, "value": { "type": "integer" } }, "required": ["pin", "value"] })
    }
    async fn execute(&self, args: Value) -> anyhow::Result<ToolResult> {
        let pin = args.get("pin").and_then(|v| v.as_u64()).ok_or_else(|| anyhow::anyhow!("Missing 'pin'"))?;
        let value = args.get("value").and_then(|v| v.as_u64()).ok_or_else(|| anyhow::anyhow!("Missing 'value'"))?;
        self.transport.request("gpio_write", json!({ "pin": pin, "value": value })).await
    }
}

struct ReadTempTool { board_name: String, transport: Arc<SerialTransport> }
#[async_trait]
impl Tool for ReadTempTool {
    fn name(&self) -> &str { "read_temperature" }
    fn description(&self) -> &str { Box::leak(format!("Read internal temperature of '{}' board", self.board_name).into_boxed_str()) }
    fn parameters_schema(&self) -> Value { json!({ "type": "object", "properties": {} }) }
    async fn execute(&self, _args: Value) -> anyhow::Result<ToolResult> {
        let resp = self.transport.call("read_temp", json!({})).await?;

        let ok = resp["ok"].as_bool().unwrap_or(false);
        let result_str = resp["result"].as_str().unwrap_or("");
        let error = resp["error"].as_str().map(String::from);

        let output = if ok {
            let temp_val = result_str.parse::<f64>().unwrap_or(0.0);
            json!({
                "temperature_celsius": temp_val,
                "raw_response": result_str
            }).to_string()
        } else {
            result_str.to_string()
        };

        Ok(ToolResult {
            success: ok,
            output,
            error,
        })
    }
}

struct SetWifiTool { board_name: String, transport: Arc<SerialTransport> }
#[async_trait]
impl Tool for SetWifiTool {
    fn name(&self) -> &str { "set_wifi" }
    fn description(&self) -> &str { Box::leak(format!("Configure WiFi on '{}' board", self.board_name).into_boxed_str()) }
    fn parameters_schema(&self) -> Value {
        json!({ "type": "object", "properties": { "ssid": { "type": "string" }, "password": { "type": "string" } }, "required": ["ssid", "password"] })
    }
    async fn execute(&self, args: Value) -> anyhow::Result<ToolResult> {
        let ssid = args.get("ssid").and_then(|v| v.as_str()).ok_or_else(|| anyhow::anyhow!("Missing 'ssid' parameter"))?;
        let password = args.get("password").and_then(|v| v.as_str()).ok_or_else(|| anyhow::anyhow!("Missing 'password' parameter"))?;

        self.transport
            .request("set_wifi", json!({ "ssid": ssid, "password": password }))
            .await
    }
}

struct WifiStatusTool { board_name: String, transport: Arc<SerialTransport> }
#[async_trait]
impl Tool for WifiStatusTool {
    fn name(&self) -> &str { "wifi_status" }
    fn description(&self) -> &str { Box::leak(format!("Check WiFi status on '{}' board", self.board_name).into_boxed_str()) }
    fn parameters_schema(&self) -> Value {
        json!({
            "type": "object",
            "properties": {},
            "required": []
        })
    }

    async fn execute(&self, _args: Value) -> anyhow::Result<ToolResult> {
        self.transport
            .request("wifi_status", json!({}))
            .await
    }
}
