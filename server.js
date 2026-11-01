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

const app = express();
const server = http.createServer(app);

// Socket.io with wildcard CORS for cloud and direct ESP32 connections
const io = new Server(server, {
  cors: {
    origin: "*",
    methods: ["GET", "POST"]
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
  const batt_pack_v = parseFloat(parseFloat(raw.batt_pack_v ?? cellSum).toFixed(2));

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
    batt_soc: Math.min(100, Math.max(0, parseInt(raw.batt_soc ?? 88, 10))),
    cells_available: Boolean(raw.cells_available !== undefined ? raw.cells_available : true),
    cell_v: cellArray,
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

  // Receive live telemetry packets from physical ESP32-S3
  socket.on('esp32_data', (payload) => {
    try {
      lastHardwarePacketTime = Date.now();
      const sanitized = sanitizeHardwareTelemetry(payload);
      if (sanitized) {
        sanitized.weather = latestWeather;
        latestTelemetry = sanitized;
        io.emit('browser_update', sanitized);
      }
    } catch (err) {
      console.error('[SCADA Gateway] Error parsing esp32_data:', err.message);
    }
  });

  socket.on('disconnect', () => {
    console.log(`[SCADA Gateway] Web client disconnected: ${socket.id}`);
  });
});

/**
 * ============================================================================
 * 1000ms Mock Telemetry Generator
 * Strictly sends pure numbers (parseFloat / Number) matching exact C++ structs:
 * liveSolar, liveOutput, convCtrl, liveBattery, liveAC, activeSettings
 * Appends live OpenWeatherMap ambient temperature & cloud cover to payload.
 * ============================================================================
 */
let tick = 0;
let energyKwhAcc = 1.24;

setInterval(() => {
  // If physical hardware transmitted within the last 2500ms, pause mock stream
  if (Date.now() - lastHardwarePacketTime < 2500) {
    return;
  }

  tick++;

  // Operational Cycle across 60 seconds:
  // 0 - 24s: TRACKING (MPPT P&O search around MPP)
  // 25 - 44s: CV_HOLD (Constant Voltage clamp at 12.60V)
  // 45 - 59s: CURR_LIM (Current Ceiling clamp at 0.60A max)
  const cyclePhase = tick % 60;
  let mppt_state = 'TRACKING';
  let cv_stable = true;
  let solar_v_raw = 17.6;
  let solar_a_raw = 0.48;
  let mppt_v_raw = 12.58;
  let mppt_a_raw = 0.62;
  let cv_duty_val = 410;
  let cc_duty_val = 315;
  const fault_reason = 'NONE';

  if (cyclePhase < 25) {
    mppt_state = 'TRACKING';
    solar_v_raw = 17.50 + Math.sin(tick * 0.15) * 0.35 + (Math.random() * 0.1 - 0.05);
    solar_a_raw = 0.48 + Math.cos(tick * 0.15) * 0.02 + (Math.random() * 0.015 - 0.007);
    mppt_v_raw = 12.56 + Math.sin(tick * 0.18) * 0.05 + (Math.random() * 0.02 - 0.01);
    mppt_a_raw = 0.62 + Math.cos(tick * 0.18) * 0.02 + (Math.random() * 0.015 - 0.007);
    cv_duty_val = Math.round(410 + Math.sin(tick * 0.2) * 12 + (Math.random() * 4 - 2));
    cc_duty_val = Math.round(315 + Math.cos(tick * 0.2) * 8 + (Math.random() * 4 - 2));
    cv_stable = Math.abs(mppt_v_raw - 12.60) <= 0.05;
  } else if (cyclePhase < 45) {
    mppt_state = 'CV_HOLD';
    solar_v_raw = 17.75 + Math.sin(tick * 0.1) * 0.2 + (Math.random() * 0.06 - 0.03);
    mppt_v_raw = 12.60 + (Math.random() * 0.02 - 0.01);
    mppt_a_raw = 0.54 - ((cyclePhase - 25) / 20) * 0.12 + (Math.random() * 0.015 - 0.007);
    solar_a_raw = (mppt_v_raw * mppt_a_raw) / (solar_v_raw * 0.925);
    cv_duty_val = Math.round(416 + (Math.random() * 4 - 2));
    cc_duty_val = Math.round(275 + (Math.random() * 6 - 3));
    cv_stable = true;
  } else {
    mppt_state = 'CURR_LIM';
    solar_v_raw = 17.35 + Math.sin(tick * 0.12) * 0.25 + (Math.random() * 0.06 - 0.03);
    mppt_a_raw = 0.60 + (Math.random() * 0.008 - 0.004);
    mppt_v_raw = 12.48 + Math.sin(tick * 0.1) * 0.04 + (Math.random() * 0.02 - 0.01);
    solar_a_raw = (mppt_v_raw * mppt_a_raw) / (solar_v_raw * 0.915);
    cv_duty_val = Math.round(398 + (Math.random() * 4 - 2));
    cc_duty_val = Math.round(338 + (Math.random() * 4 - 2));
    cv_stable = false;
  }

  // Parse strictly with parseFloat and Number (NO raw .toFixed() strings)
  const solar_v = parseFloat(solar_v_raw.toFixed(2));
  const solar_a = parseFloat(solar_a_raw.toFixed(2));
  const solar_w = parseFloat((solar_v * solar_a).toFixed(2));

  const mppt_v = parseFloat(mppt_v_raw.toFixed(2));
  const mppt_a = parseFloat(mppt_a_raw.toFixed(2));
  const mppt_w = parseFloat((mppt_v * mppt_a).toFixed(2));

  let effCalc = solar_w > 0.05 ? ((mppt_w / solar_w) * 100) : 0;
  if (effCalc > 94.5) effCalc = 93.8;
  if (effCalc < 88.0 && effCalc > 0) effCalc = 91.2;
  const efficiency = parseFloat(effCalc.toFixed(1));

  // 3S cell voltages (C1-C3 active, C4 = 0.0 for 3S config)
  const c1 = parseFloat((4.18 + Math.sin(tick * 0.05) * 0.01 + (Math.random() * 0.004 - 0.002)).toFixed(2));
  const c2 = parseFloat((4.17 + Math.cos(tick * 0.06) * 0.01 + (Math.random() * 0.004 - 0.002)).toFixed(2));
  const c3 = parseFloat((4.19 + Math.sin(tick * 0.07) * 0.01 + (Math.random() * 0.004 - 0.002)).toFixed(2));
  const c4 = 0.0;
  const cell_v = [c1, c2, c3, c4];

  // Calculate cell_v[0] + cell_v[1] + cell_v[2] as batt_pack_v
  const batt_pack_v = parseFloat((c1 + c2 + c3).toFixed(2));
  const avgCell = (c1 + c2 + c3) / 3;
  let socCalc = Math.round(88 + (avgCell - 4.18) * 120);
  socCalc = Math.max(0, Math.min(100, socCalc));

  // PZEM-004T AC Inverter Telemetry
  const ac_v = parseFloat((230.4 + Math.sin(tick * 0.08) * 0.6 + (Math.random() * 0.2 - 0.1)).toFixed(1));
  const ac_a = parseFloat((0.35 + Math.cos(tick * 0.09) * 0.015 + (Math.random() * 0.008 - 0.004)).toFixed(2));
  const ac_pf = parseFloat((0.98 + (Math.random() * 0.01 - 0.005)).toFixed(2));
  const ac_w = parseFloat((ac_v * ac_a * ac_pf).toFixed(1));
  const ac_freq = parseFloat((50.0 + (Math.random() * 0.06 - 0.03)).toFixed(1));

  energyKwhAcc += (ac_w / 3600000);
  const ac_kwh = parseFloat(energyKwhAcc.toFixed(2));

  // Priority Load Shedding Cycle
  const relay_1_low = (cyclePhase < 45); // Shed when current limiting/high load
  const relay_2_med = true;
  const relay_3_high = true;

  // Clamping PWM duty as pure integers between 0 and 1023
  const cv_duty = Math.min(1023, Math.max(0, cv_duty_val));
  const cc_duty = Math.min(1023, Math.max(0, cc_duty_val));

  // Exact C++ struct matching JSON payload + OpenWeatherMap ambient data
  const payload = {
    mppt_state: mppt_state,
    fault_reason: fault_reason,
    batt_relay_connected: true,
    batt_cells_config: 3,
    vout_target: 12.6,
    iout_max: 0.6,
    ina_in_ok: true,
    ina_out_ok: true,
    solar_v: solar_v,
    solar_a: solar_a,
    solar_w: solar_w,
    mppt_v: mppt_v,
    mppt_a: mppt_a,
    mppt_w: mppt_w,
    efficiency: efficiency,
    cv_duty: cv_duty,
    cc_duty: cc_duty,
    cv_stable: cv_stable,
    batt_pack_v: batt_pack_v,
    batt_soc: socCalc,
    cells_available: true,
    cell_v: cell_v,
    pzem_online: true,
    ac_v: ac_v,
    ac_a: ac_a,
    ac_w: ac_w,
    ac_freq: ac_freq,
    ac_pf: ac_pf,
    ac_kwh: ac_kwh,
    relay_1_low: relay_1_low,
    relay_2_med: relay_2_med,
    relay_3_high: relay_3_high,
    ac_load_w: 46.0,
    est_temp_c: 28.5,
    total_savings: parseFloat((energyKwhAcc * 8.0).toFixed(2)),
    weather: latestWeather
  };

  latestTelemetry = payload;
  io.emit('browser_update', payload);
}, 1000);

server.listen(PORT, () => {
  console.log(`=======================================================`);
  console.log(`POWERLAY SCADA Gateway active on port :${PORT}`);
  console.log(`Target: ESP32-S3 Solar MPPT Controller Firmware Twin`);
  console.log(`Dashboard URL: http://localhost:${PORT}`);
  console.log(`Environmental Engine: OpenWeatherMap (Gwalior Active)`);
  console.log(`=======================================================`);
});
