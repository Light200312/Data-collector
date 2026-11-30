import 'dotenv/config';
import cors from 'cors';
import express from 'express';
import mongoose from 'mongoose';

const app = express();
const port = Number(process.env.PORT || 5000);

app.use(cors());
app.use(express.json({ limit: '25mb' }));

const recordingSchema = new mongoose.Schema({
  name: String,
  source: String,
  createdAt: { type: Date, default: Date.now },
  durationSec: Number,
  sampleRateHz: Number,
  sampleCount: Number,
  channels: [String],
  calibrationOffset: [Number],
  samples: Array,
});

const calibrationSchema = new mongoose.Schema({
  name: String,
  q_offset_wxyz: [Number],
  euler_deg: {
    roll: Number,
    pitch: Number,
    yaw: Number,
  },
  createdAt: { type: Date, default: Date.now },
});

const Recording = mongoose.model('Recording', recordingSchema);
const Calibration = mongoose.model('Calibration', calibrationSchema);

async function connectMongo() {
  if (!process.env.MONGO_URI) {
    console.warn('MONGO_URI is not set. MongoDB sync is disabled.');
    return;
  }

  await mongoose.connect(process.env.MONGO_URI);
  console.log('MongoDB connected');
}

function normalizeBaseUrl(rawUrl) {
  let url;
  try {
    url = new URL(rawUrl || 'http://10.169.137.141:8080');
  } catch {
    throw new Error('Invalid Phyphox URL');
  }

  if (url.protocol !== 'http:' && url.protocol !== 'https:') {
    throw new Error('Phyphox URL must use HTTP or HTTPS');
  }

  if (!url.port && url.protocol === 'http:') url.port = '8080';
  url.pathname = '';
  url.search = '';
  url.hash = '';
  return url.origin;
}

app.get('/api/health', (_req, res) => {
  res.json({
    ok: true,
    mongoConnected: mongoose.connection.readyState === 1,
  });
});

app.get('/api/phyphox/poll', async (req, res) => {
  try {
    const base = normalizeBaseUrl(req.query.url);
    const since = req.query.since ? `=${req.query.since}` : '=full';
    const query = [
      `accX${since}`,
      `accY${since}`,
      `accZ${since}`,
      `gyrX${since}`,
      `gyrY${since}`,
      `gyrZ${since}`,
      `linX${since}`,
      `linY${since}`,
      `linZ${since}`,
      `graX${since}`,
      `graY${since}`,
      `graZ${since}`,
      `acc_time${since}`,
    ].join('&');

    const response = await fetch(`${base}/get?${query}`, {
      signal: AbortSignal.timeout(1500),
    });
    if (!response.ok) throw new Error(`Phyphox returned HTTP ${response.status}`);

    res.json(await response.json());
  } catch (error) {
    res.status(502).json({
      error: 'Phyphox unreachable',
      detail: error.message,
    });
  }
});

app.get('/api/recordings', async (_req, res) => {
  if (mongoose.connection.readyState !== 1) {
    return res.status(503).json({ error: 'MongoDB is not connected' });
  }
  res.json(await Recording.find().sort({ createdAt: -1 }));
});

app.post('/api/recordings', async (req, res) => {
  if (mongoose.connection.readyState !== 1) {
    return res.status(503).json({ error: 'MongoDB is not connected' });
  }
  res.status(201).json(await Recording.create(req.body));
});

app.delete('/api/recordings/:id', async (req, res) => {
  if (mongoose.connection.readyState !== 1) {
    return res.status(503).json({ error: 'MongoDB is not connected' });
  }
  await Recording.findByIdAndDelete(req.params.id);
  res.json({ ok: true });
});

app.get('/api/calibrations', async (_req, res) => {
  if (mongoose.connection.readyState !== 1) {
    return res.status(503).json({ error: 'MongoDB is not connected' });
  }
  res.json(await Calibration.find().sort({ createdAt: -1 }));
});

app.post('/api/calibrations', async (req, res) => {
  if (mongoose.connection.readyState !== 1) {
    return res.status(503).json({ error: 'MongoDB is not connected' });
  }
  res.status(201).json(await Calibration.create(req.body));
});

app.delete('/api/calibrations/:id', async (req, res) => {
  if (mongoose.connection.readyState !== 1) {
    return res.status(503).json({ error: 'MongoDB is not connected' });
  }
  await Calibration.findByIdAndDelete(req.params.id);
  res.json({ ok: true });
});

connectMongo()
  .catch((error) => console.error('MongoDB connection failed:', error.message))
  .finally(() => {
    app.listen(port, () => {
      console.log(`IMU Studio API running at http://localhost:${port}`);
    });
  });
