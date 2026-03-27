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
use tracing::{error, info,warn};
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::sync::Mutex;
use tokio_serial::{SerialPortBuilderExt, SerialStream};

/// Allowed serial path patterns (security: deny arbitrary paths).
const ALLOWED_PATH_PREFIXES: &[&str] = &[
    "/dev/ttyACM",
    "/dev/ttyUSB",
    "/dev/tty.usbmodem",
    "/dev/cu.usbmodem",
    "/dev/tty.usbserial",
    "/dev/cu.usbserial", // Arduino Uno (FTDI), clones
    "COM",               // Windows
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

    port.write_all(line.as_bytes()).await?;
    port.flush().await?;

    let mut line_str = String::new();
    port.read_line(&mut line_str).await?;

    let resp: Value = serde_json::from_str(line_str.trim()).map_err(|e| anyhow::anyhow!("Invalid JSON from serial: {} (raw len: {})", e, line_str.len()))?;
    let resp_id = resp["id"].as_str().unwrap_or("");
    if resp_id != id_str {
        anyhow::bail!("Response id mismatch: expected {}, got {}", id_str, resp_id);
    }
    Ok(resp)
}

/// Shared serial transport for tools. Pub(crate) for capabilities tool.
pub(crate) struct SerialTransport {
    //store config for reconnection
    path: String,
    baud: u32,
    //Port is Option to allow disconnected state
    port: Mutex<Option<BufReader<SerialStream>>>,
}

/// Timeout for serial request/response (seconds).
const SERIAL_TIMEOUT_SECS: u64 = 5;

impl SerialTransport {
    /// Execute a command with auto-reconnection logic.
    pub(crate) async fn call(&self, cmd: &str, args: Value) -> anyhow::Result<Value> {
        let mut guard = self.port.lock().await;

        // Try up to 2 times: 1st attempt, and 1 retry if connection was broken/re-established
        for i in 0..2 {
            // 1. Connect if needed
            if guard.is_none() {
                match tokio_serial::new(&self.path, self.baud).open_native_async() {
                    Ok(p) => {
                        *guard = Some(BufReader::new(p));
                        // Only log reconnection if it's not the very first silent try
                        info!("(Re)Connected to serial peripheral at {}", self.path);
                    }
                    Err(e) => {
                        // If we can't connect on the last attempt, fail
                        if i == 1 { return Err(anyhow::anyhow!("Failed to connect to {}: {}", self.path, e)); }

                        // Otherwise wait a bit and retry loop
                        warn!("Connection to {} failed: {}. Retrying...", self.path, e);
                        tokio::time::sleep(std::time::Duration::from_millis(500)).await;
                        continue;
                    }
                }
            }

            // 2. Execute
            if let Some(port) = guard.as_mut() {
                match send_request_raw(port, cmd, args.clone()).await {
                    Ok(v) => return Ok(v),
                    Err(e) => {
                        warn!("Serial I/O error on {}: {}. Dropping connection.", self.path, e);
                        *guard = None; // Mark as broken so next loop re-connects
                    }
                }
            }
        }

        Err(anyhow::anyhow!("Device {} unreachable after retries", self.path))
    }

    /// Helper to execute a tool command and return a standard ToolResult.
    async fn request(&self, cmd: &str, args: Value) -> anyhow::Result<ToolResult> {
        let resp = tokio::time::timeout(
            std::time::Duration::from_secs(SERIAL_TIMEOUT_SECS),
            self.call(cmd, args),
        )
        .await
        .map_err(|_| anyhow::anyhow!("Serial request timed out after {}s", SERIAL_TIMEOUT_SECS))??;

        let ok = resp["ok"].as_bool().unwrap_or(false);
        let result = resp["result"]
            .as_str()
            .map(String::from)
            .unwrap_or_else(|| resp["result"].to_string());
        let error = resp["error"].as_str().map(String::from);

        Ok(ToolResult {
            success: ok,
            output: result,
            error,
        })
    }

    /// Phase C: fetch capabilities from device (gpio pins, led_pin).
    pub async fn capabilities(&self) -> anyhow::Result<ToolResult> {
        self.request("capabilities", json!({})).await
    }
}

/// Serial peripheral for STM32, Arduino, etc. over USB CDC.
pub struct SerialPeripheral {
    name: String,
    board_type: String,
    transport: Arc<SerialTransport>,
}

impl SerialPeripheral {
    /// Create and connect to a serial peripheral.
    #[allow(clippy::unused_async)]
    pub async fn connect(config: &PeripheralBoardConfig) -> anyhow::Result<Self> {
        let path = config
            .path
            .as_deref()
            .ok_or_else(|| anyhow::anyhow!("Serial peripheral requires path"))?;

        if !is_path_allowed(path) {
            anyhow::bail!(
                "Serial path not allowed: {}. Allowed: /dev/ttyACM*, /dev/ttyUSB*, /dev/tty.usbmodem*, /dev/cu.usbmodem*",
                path
            );
        }

        // Try initial connection, but don't fail hard if unplugged.
        let port_stream = tokio_serial::new(path, config.baud).open_native_async().ok().map(BufReader::new);

        if port_stream.is_some() {
            info!("Connected to serial peripheral: {} at {} ({} baud)", config.board, path, config.baud);
        } else {
            warn!("Could not connect to {} at startup. Will retry on first use.", path);
        }

        let name = format!("{}-{}", config.board, path.replace('/', "_"));
        let transport = Arc::new(SerialTransport {
            path: path.to_string(),
            baud: config.baud,
            port: Mutex::new(port_stream),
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
    fn name(&self) -> &str {
        &self.name
    }

    fn board_type(&self) -> &str {
        &self.board_type
    }

    async fn connect(&mut self) -> anyhow::Result<()> {
        Ok(())
    }

    async fn disconnect(&mut self) -> anyhow::Result<()> {
        Ok(())
    }

    async fn health_check(&self) -> bool {
        self.transport
            .request("ping", json!({}))
            .await
            .map(|r| r.success)
            .unwrap_or(false)
    }

    fn tools(&self) -> Vec<Box<dyn Tool>> {
        vec![
            Box::new(GpioReadTool {
                board_name: self.board_type.clone(),
                transport: self.transport.clone(),
            }),
            Box::new(GpioWriteTool {
                board_name: self.board_type.clone(),
                transport: self.transport.clone(),
            }),
            // --- 新增这一项 ---
            Box::new(ReadTempTool {
                board_name: self.board_type.clone(),
                transport: self.transport.clone(),
            }),
            Box::new(SetWifiTool {
                board_name: self.board_type.clone(),
                transport: self.transport.clone(),
            }),
        ]
    }
}

impl SerialPeripheral {
    /// Expose transport for capabilities tool (Phase C).
    pub(crate) fn transport(&self) -> Arc<SerialTransport> {
        self.transport.clone()
    }
}

/// Tool: read GPIO pin value.
struct GpioReadTool {
    board_name: String,
    transport: Arc<SerialTransport>,
}

#[async_trait]
impl Tool for GpioReadTool {
    fn name(&self) -> &str {
        "gpio_read"
    }

    fn description(&self) -> &str {
        // Dynamic description helps LLM identify the specific board
        Box::leak(format!("Read the value (0 or 1) of a GPIO pin on the connected '{}' board", self.board_name).into_boxed_str())
    }

    fn parameters_schema(&self) -> Value {
        json!({
            "type": "object",
            "properties": {
                "pin": {
                    "type": "integer",
                    "description": "GPIO pin number"
                }
            },
            "required": ["pin"]
        })
    }

    async fn execute(&self, args: Value) -> anyhow::Result<ToolResult> {
        let pin = args
            .get("pin")
            .and_then(|v| v.as_u64())
            .ok_or_else(|| anyhow::anyhow!("Missing 'pin' parameter"))?;
        self.transport
            .request("gpio_read", json!({ "pin": pin }))
            .await
    }
}

/// Tool: write GPIO pin value.
struct GpioWriteTool {
    board_name: String,
    transport: Arc<SerialTransport>,
}
/// Tool: read internal temperature.
struct ReadTempTool {
    board_name: String,
    transport: Arc<SerialTransport>,
}

#[async_trait]
impl Tool for ReadTempTool {
    fn name(&self) -> &str {
        "read_temperature"
    }

    fn description(&self) -> &str {
        Box::leak(format!("Read the internal temperature (Celsius) of the connected '{}' board", self.board_name).into_boxed_str())
    }

    fn parameters_schema(&self) -> Value {
        json!({
            "type": "object",
            "properties": {},
            "required": []
        })
    }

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

#[async_trait]
impl Tool for GpioWriteTool {
    fn name(&self) -> &str {
        "gpio_write"
    }

    fn description(&self) -> &str {
        Box::leak(format!("Set a GPIO pin high (1) or low (0) on the connected '{}' board (e.g. Pin 25 for Pico LED)", self.board_name).into_boxed_str())
    }

    fn parameters_schema(&self) -> Value {
        json!({
            "type": "object",
            "properties": {
                "pin": {
                    "type": "integer",
                    "description": "GPIO pin number"
                },
                "value": {
                    "type": "integer",
                    "description": "0 for low, 1 for high"
                }
            },
            "required": ["pin", "value"]
        })
    }

    async fn execute(&self, args: Value) -> anyhow::Result<ToolResult> {
        let pin = args
            .get("pin")
            .and_then(|v| v.as_u64())
            .ok_or_else(|| anyhow::anyhow!("Missing 'pin' parameter"))?;
        let value = args
            .get("value")
            .and_then(|v| v.as_u64())
            .ok_or_else(|| anyhow::anyhow!("Missing 'value' parameter"))?;
        self.transport
            .request("gpio_write", json!({ "pin": pin, "value": value }))
            .await
    }
}

/// Tool: configure WiFi credentials.
struct SetWifiTool {
    board_name: String,
    transport: Arc<SerialTransport>,
}

#[async_trait]
impl Tool for SetWifiTool {
    fn name(&self) -> &str {
        "set_wifi"
    }

    fn description(&self) -> &str {
        Box::leak(format!("Configure WiFi credentials for the connected '{}' board", self.board_name).into_boxed_str())
    }

    fn parameters_schema(&self) -> Value {
        json!({
            "type": "object",
            "properties": {
                "ssid": {
                    "type": "string",
                    "description": "WiFi SSID"
                },
                "password": {
                    "type": "string",
                    "description": "WiFi Password"
                }
            },
            "required": ["ssid", "password"]
        })
    }

    async fn execute(&self, args: Value) -> anyhow::Result<ToolResult> {
        let ssid = args.get("ssid").and_then(|v| v.as_str()).ok_or_else(|| anyhow::anyhow!("Missing 'ssid' parameter"))?;
        let password = args.get("password").and_then(|v| v.as_str()).ok_or_else(|| anyhow::anyhow!("Missing 'password' parameter"))?;

        self.transport
            .request("set_wifi", json!({ "ssid": ssid, "password": password }))
            .await
    }
}
