require('dotenv').config();

/**
 * ============================================================================
 * POWERLAY // ESP32-S3 SOLAR MPPT & MICROGRID SCADA GATEWAY SERVER
 * Firmware Target: POWERLAY ESP32-S3 Solar MPPT Controller (ST7789 LovyanGFX)
 * Hardware Specs: 10W PV Panel | 3S Li-ion (12.6V) | Dual INA219 | PZEM-004T
 * Environmental Engine: OpenWeatherMap API (Gwalior: 26.2183°N, 78.1828°E)
 * ============================================================================
 */

const express = require('express');
const http = require('http');
const { Server } = require('socket.io');
const path = require('path');
const axios = require('axios');
const { SerialPort, ReadlineParser } = require('serialport');

const app = express();
const server = http.createServer(app);

// Socket.io with wildcard CORS for cloud and direct ESP32 connections
const io = new Server(server, {
  cors: {
    origin: "*",
    methods: ["GET", "POST"]
  }
});

// Direct USB Serial connection to ESP32 on COM7
const port = new SerialPort({ path: 'COM7', baudRate: 115200 });
const parser = port.pipe(new ReadlineParser({ delimiter: '\r\n' }));

port.on('error', (err) => {
  console.error('[SerialPort] Port error:', err.message);
});

// Listen for incoming serial data from ESP32
parser.on('data', (data) => {
  if (data.startsWith('{')) {
    try {
      const payload = JSON.parse(data);
      if (typeof latestWeather !== 'undefined') {
        payload.weather = latestWeather;
      }
      latestTelemetry = payload;
      io.emit('browser_update', payload);
    } catch (err) {
      console.error('[SerialPort] Error parsing JSON:', err.message);
    }
  } else {
    console.log(data);
  }
});

const PORT = process.env.PORT || 3000;

// Serve public static dashboard files
app.use(express.static(path.join(__dirname, 'public')));

// Latest Environmental Weather State (Gwalior, India)
let latestWeather = {
  temp: 22.8,
  clouds: 0,
  description: 'Clear sky',
  humidity: 45,
  city: 'Gwalior',
  last_updated: new Date().toISOString()
};

/**
 * Fetch real-time weather data for Gwalior (Lat: 26.2183, Lon: 78.1828)
 * Polled every 10 minutes to stay well within free OpenWeatherMap API quotas.
 */
async function fetchGwaliorWeather() {
  const apiKey = process.env.WEATHER_API_KEY;
  if (!apiKey) {
    console.warn('[OpenWeatherMap] Warning: WEATHER_API_KEY not defined in .env');
    return;
  }
  const lat = 26.2183;
  const lon = 78.1828;
  const url = `https://api.openweathermap.org/data/2.5/weather?lat=${lat}&lon=${lon}&appid=${apiKey}&units=metric`;

  try {
    const res = await axios.get(url, { timeout: 8000 });
    const data = res.data;
    latestWeather = {
      temp: parseFloat(parseFloat(data.main?.temp ?? 22.8).toFixed(1)),
      clouds: parseInt(data.clouds?.all ?? 0, 10),
      description: String(data.weather?.[0]?.description || 'Clear sky'),
      humidity: parseInt(data.main?.humidity ?? 45, 10),
      city: String(data.name || 'Gwalior'),
      last_updated: new Date().toISOString()
    };
    console.log(`[OpenWeatherMap] Weather synced for ${latestWeather.city}: ${latestWeather.temp}°C, Clouds: ${latestWeather.clouds}% (${latestWeather.description})`);
  } catch (err) {
    console.error('[OpenWeatherMap] Weather fetch error:', err.message);
  }
}

// Initial fetch on boot and recurring 10-minute schedule
fetchGwaliorWeather();
setInterval(fetchGwaliorWeather, 10 * 60 * 1000);

// SCADA Health check & status endpoint
app.get('/api/health', (req, res) => {
  res.json({
    status: 'ONLINE',
    system: 'POWERLAY ESP32-S3 SCADA Digital Twin',
    firmware_target: 'POWERLAY — ESP32-S3 Solar MPPT Controller',
    weather: latestWeather,
    uptime: Math.round(process.uptime()),
    timestamp: new Date().toISOString()
  });
});

let latestTelemetry = null;
let lastHardwarePacketTime = 0;

/**
 * Sanitize telemetry from physical ESP32-S3 hardware.
 * Strictly enforces pure number parsing (parseFloat/Number, never raw strings).
 */
function sanitizeHardwareTelemetry(raw) {
  if (!raw) return null;
  if (typeof raw === 'string') {
    try {
      raw = JSON.parse(raw);
    } catch (e) {
      console.error('[SCADA Gateway] Failed to parse JSON string from hardware:', e.message);
      return null;
    }
  }
  if (typeof raw !== 'object') return null;

  const cellArray = Array.isArray(raw.cell_v)
    ? raw.cell_v.map((c) => parseFloat(parseFloat(c || 0).toFixed(2)))
    : (raw.cell_1_v !== undefined || raw.cell_2_v !== undefined)
      ? [
          parseFloat(parseFloat(raw.cell_1_v || 0).toFixed(2)),
          parseFloat(parseFloat(raw.cell_2_v || 0).toFixed(2)),
          parseFloat(parseFloat(raw.cell_3_v || 0).toFixed(2)),
          parseFloat(parseFloat(raw.cell_4_v || 0).toFixed(2))
        ]
      : [4.18, 4.17, 4.19, 0.0];

  while (cellArray.length < 4) cellArray.push(0.0);

  const solar_v = parseFloat(parseFloat(raw.solar_v ?? 17.60).toFixed(2));
  const solar_a = parseFloat(parseFloat(raw.solar_a ?? 0.48).toFixed(2));
  const solar_w = parseFloat(parseFloat(raw.solar_w ?? (solar_v * solar_a)).toFixed(2));

  const mppt_v = parseFloat(parseFloat(raw.mppt_v ?? 12.58).toFixed(2));
  const mppt_a = parseFloat(parseFloat(raw.mppt_a ?? 0.62).toFixed(2));
  const mppt_w = parseFloat(parseFloat(raw.mppt_w ?? (mppt_v * mppt_a)).toFixed(2));

  let calcEff = solar_w > 0.05 ? ((mppt_w / solar_w) * 100) : 0;
  if (calcEff > 100) calcEff = 100;
  const efficiency = parseFloat(parseFloat(raw.efficiency ?? calcEff).toFixed(1));

  const batt_cells_config = parseInt(raw.batt_cells_config ?? 3, 10);
  const cellSum = cellArray.slice(0, batt_cells_config).reduce((acc, v) => acc + v, 0);
  const batt_pack_v = parseFloat(parseFloat(raw.batt_pack_v ?? raw.batt_v ?? cellSum).toFixed(2));

  return {
    mppt_state: String(raw.mppt_state || 'TRACKING'),
    fault_reason: String(raw.fault_reason || 'NONE'),
    batt_relay_connected: Boolean(raw.batt_relay_connected !== undefined ? raw.batt_relay_connected : true),
    batt_cells_config: batt_cells_config,
    vout_target: parseFloat(parseFloat(raw.vout_target ?? 12.60).toFixed(2)),
    iout_max: parseFloat(parseFloat(raw.iout_max ?? 0.60).toFixed(2)),
    ina_in_ok: Boolean(raw.ina_in_ok !== undefined ? raw.ina_in_ok : true),
    ina_out_ok: Boolean(raw.ina_out_ok !== undefined ? raw.ina_out_ok : true),
    solar_v: solar_v,
    solar_a: solar_a,
    solar_w: solar_w,
    mppt_v: mppt_v,
    mppt_a: mppt_a,
    mppt_w: mppt_w,
    efficiency: efficiency,
    cv_duty: Math.min(1023, Math.max(0, parseInt(raw.cv_duty ?? 410, 10))),
    cc_duty: Math.min(1023, Math.max(0, parseInt(raw.cc_duty ?? 315, 10))),
    cv_stable: Boolean(raw.cv_stable !== undefined ? raw.cv_stable : true),
    batt_pack_v: batt_pack_v,
    batt_v: batt_pack_v,
    batt_soc: Math.min(100, Math.max(0, parseInt(raw.batt_soc ?? 88, 10))),
    cells_available: Boolean(raw.cells_available !== undefined ? raw.cells_available : true),
    cell_v: cellArray,
    cell_1_v: cellArray[0],
    cell_2_v: cellArray[1],
    cell_3_v: cellArray[2],
    cell_4_v: cellArray[3],
    pzem_online: Boolean(raw.pzem_online !== undefined ? raw.pzem_online : true),
    ac_v: parseFloat(parseFloat(raw.ac_v ?? 230.4).toFixed(1)),
    ac_a: parseFloat(parseFloat(raw.ac_a ?? 0.35).toFixed(2)),
    ac_w: parseFloat(parseFloat(raw.ac_w ?? 80.6).toFixed(1)),
    ac_freq: parseFloat(parseFloat(raw.ac_freq ?? 50.0).toFixed(1)),
    ac_pf: parseFloat(parseFloat(raw.ac_pf ?? 0.98).toFixed(2)),
    ac_kwh: parseFloat(parseFloat(raw.ac_kwh ?? 1.24).toFixed(2)),
    relay_1_low: Boolean(raw.relay_1_low !== undefined ? raw.relay_1_low : false),
    relay_2_med: Boolean(raw.relay_2_med !== undefined ? raw.relay_2_med : true),
    relay_3_high: Boolean(raw.relay_3_high !== undefined ? raw.relay_3_high : true),
    ac_load_w: parseFloat(parseFloat(raw.ac_load_w ?? 46.0).toFixed(1)),
    est_temp_c: parseFloat(parseFloat(raw.est_temp_c ?? 28.5).toFixed(1)),
    total_savings: parseFloat(parseFloat(raw.total_savings ?? 14.80).toFixed(2)),
    weather: latestWeather
  };
}

// Socket.io Connection & Telemetry Distribution
io.on('connection', (socket) => {
  console.log(`[SCADA Gateway] Web client connected: ${socket.id}`);

  // Immediate state synchronization on client connect
  if (latestTelemetry) {
    latestTelemetry.weather = latestWeather;
    socket.emit('browser_update', latestTelemetry);
  }

  socket.on('disconnect', () => {
    console.log(`[SCADA Gateway] Web client disconnected: ${socket.id}`);
  });
});



server.listen(PORT, () => {
  console.log(`=======================================================`);
  console.log(`POWERLAY SCADA Gateway active on port :${PORT}`);
  console.log(`Target: ESP32-S3 Solar MPPT Controller Firmware Twin`);
  console.log(`Dashboard URL: http://localhost:${PORT}`);
  console.log(`Environmental Engine: OpenWeatherMap (Gwalior Active)`);
  console.log(`=======================================================`);
});
