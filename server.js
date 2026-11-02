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
      if (payload.batt_v !== undefined && payload.batt_pack_v === undefined) {
        payload.batt_pack_v = payload.batt_v;
      }
      if (payload.cell_1_v !== undefined && !payload.cell_v) {
        payload.cell_v = [payload.cell_1_v, payload.cell_2_v, payload.cell_3_v, payload.cell_4_v || 0];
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
