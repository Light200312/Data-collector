import { useState, useEffect, useRef, useMemo, useCallback } from 'react';
import {
  Activity,
  Compass,
  Database,
  Download,
  Play,
  Pause,
  RotateCcw,
  Save,
  Search,
  Square,
  Trash2,
  Wifi,
  Check,
  Copy,
  Crosshair,
  Eye,
  EyeOff,
  Server,
  Terminal,
  AlertCircle,
  CheckCircle2,
} from 'lucide-react';

// ============================================================================
// 1. DESIGN TOKENS, CONSTANTS & QUATERNION / EULER KINEMATICS UTILITIES
// ============================================================================

const AXIS_COLORS = {
  x: '#f43f5e', // Coral Red (+X / Roll)
  y: '#10b981', // Emerald (+Y / Pitch)
  z: '#38bdf8', // Sky Blue (+Z / Yaw)
  w: '#a78bfa', // Violet (Quaternion W / Reference)
};

const GRAVITY_MS2 = 9.80665;
const RAD_TO_DEG = 180 / Math.PI;
const DEG_TO_RAD = Math.PI / 180;

const STORAGE_KEYS = {
  PHYPHOX_IP: 'imu_studio_phyphox_ip_v1',
  CALIBRATIONS: 'imu_studio_calibrations_v1',
  RECORDINGS: 'imu_studio_recordings_v1',
};

const ALL_CHANNELS = [
  { id: 'accel', label: 'Accel (X,Y,Z)' },
  { id: 'linear_accel', label: 'Linear Accel' },
  { id: 'gravity', label: 'Gravity Vec' },
  { id: 'gyro', label: 'Gyroscope' },
  { id: 'orientation', label: 'Euler (R,P,Y)' },
  { id: 'quaternion', label: 'Quaternion' },
];

/**
 * Normalizes user-entered IP or hostname into a valid Phyphox HTTP endpoint.
 * Examples:
 *   "10.169.137.141" -> "http://10.169.137.141:8080"
 *   "192.168.1.24:8080" -> "http://192.168.1.24:8080"
 *   "http://10.0.0.12/" -> "http://10.0.0.12:8080"
 */
function normalizePhyphoxUrl(rawInput) {
  const trimmed = (rawInput || '').trim();
  if (!trimmed) return 'http://10.169.137.141:8080';

  let withProtocol = /^https?:\/\//i.test(trimmed) ? trimmed : `http://${trimmed}`;
  withProtocol = withProtocol.replace(/\/+$/, '');

  try {
    const parsed = new URL(withProtocol);
    if (!parsed.port) {
      parsed.port = '8080';
    }
    return parsed.origin;
  } catch {
    return withProtocol.includes(':') ? withProtocol : `${withProtocol}:8080`;
  }
}

/**
 * Quaternion algebra helpers using [w, x, y, z] convention
 */
function quatNormalize([w, x, y, z]) {
  const mag = Math.hypot(w, x, y, z) || 1;
  return [w / mag, x / mag, y / mag, z / mag];
}

function quatInvert([w, x, y, z]) {
  const normSq = w * w + x * x + y * y + z * z || 1;
  return [w / normSq, -x / normSq, -y / normSq, -z / normSq];
}

function quatMultiply([w1, x1, y1, z1], [w2, x2, y2, z2]) {
  return [
    w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
    w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
    w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
  ];
}

function quatRotateVec([w, x, y, z], [vx, vy, vz]) {
  // v' = q * [0, v] * q^-1
  const tx = 2 * (y * vz - z * vy);
  const ty = 2 * (z * vx - x * vz);
  const tz = 2 * (x * vy - y * vx);
  return [
    vx + w * tx + (y * tz - z * ty),
    vy + w * ty + (z * tx - x * tz),
    vz + w * tz + (x * ty - y * tx),
  ];
}

function quatFromAxisAngle([ax, ay, az], rad) {
  const half = rad * 0.5;
  const s = Math.sin(half);
  const len = Math.hypot(ax, ay, az) || 1;
  return [Math.cos(half), (ax / len) * s, (ay / len) * s, (az / len) * s];
}

/**
 * Intrinsic ZYX aerospace Euler angles (roll X, pitch Y, yaw Z) in radians
 */
function eulerToQuat(rollRad, pitchRad, yawRad) {
  const cr = Math.cos(rollRad * 0.5);
  const sr = Math.sin(rollRad * 0.5);
  const cp = Math.cos(pitchRad * 0.5);
  const sp = Math.sin(pitchRad * 0.5);
  const cy = Math.cos(yawRad * 0.5);
  const sy = Math.sin(yawRad * 0.5);

  return quatNormalize([
    cr * cp * cy + sr * sp * sy,
    sr * cp * cy - cr * sp * sy,
    cr * sp * cy + sr * cp * sy,
    cr * cp * sy - sr * sp * cy,
  ]);
}

function quatToEulerZYX([w, x, y, z]) {
  const sinrCosp = 2 * (w * x + y * z);
  const cosrCosp = 1 - 2 * (x * x + y * y);
  const roll = Math.atan2(sinrCosp, cosrCosp);

  const sinp = 2 * (w * y - z * x);
  const pitch = Math.abs(sinp) >= 1 ? Math.sign(sinp) * (Math.PI / 2) : Math.asin(sinp);

  const sinyCosp = 2 * (w * z + x * y);
  const cosyCosp = 1 - 2 * (y * y + z * z);
  const yaw = Math.atan2(sinyCosp, cosyCosp);

  return { roll, pitch, yaw };
}

function slerpQuat(qA, qB, t) {
  let [w1, x1, y1, z1] = qA;
  let [w2, x2, y2, z2] = qB;
  let dot = w1 * w2 + x1 * x2 + y1 * y2 + z1 * z2;

  if (dot < 0) {
    dot = -dot;
    w2 = -w2;
    x2 = -x2;
    y2 = -y2;
    z2 = -z2;
  }

  if (dot > 0.9995) {
    return quatNormalize([
      w1 + t * (w2 - w1),
      x1 + t * (x2 - x1),
      y1 + t * (y2 - y1),
      z1 + t * (z2 - z1),
    ]);
  }

  const theta0 = Math.acos(Math.min(1, Math.max(-1, dot)));
  const theta = theta0 * t;
  const sinTheta = Math.sin(theta);
  const sinTheta0 = Math.sin(theta0);

  const s0 = Math.cos(theta) - (dot * sinTheta) / sinTheta0;
  const s1 = sinTheta / sinTheta0;

  return quatNormalize([
    s0 * w1 + s1 * w2,
    s0 * x1 + s1 * x2,
    s0 * y1 + s1 * y2,
    s0 * z1 + s1 * z2,
  ]);
}

function wrapAngleRad(rad) {
  let a = (rad + Math.PI) % (2 * Math.PI);
  if (a < 0) a += 2 * Math.PI;
  return a - Math.PI;
}

/**
 * Unwraps a sequence of angles (in radians) to prevent -pi to +pi jump discontinuities
 */
function unwrapAnglesRad(angles) {
  if (!angles.length) return [];
  const out = [angles[0]];
  let offset = 0;
  for (let i = 1; i < angles.length; i++) {
    const diff = angles[i] - angles[i - 1];
    if (diff > Math.PI) offset -= 2 * Math.PI;
    else if (diff < -Math.PI) offset += 2 * Math.PI;
    out.push(angles[i] + offset);
  }
  return out;
}

function formatDuration(sec) {
  const mins = Math.floor(sec / 60);
  const rem = sec % 60;
  return `${String(mins).padStart(2, '0')}:${rem.toFixed(1).padStart(4, '0')}`;
}

// ============================================================================
// 2. SYNTHETIC 9-DOF KINEMATICS & PRE-POPULATED MONGODB SAMPLE RECORDINGS
// ============================================================================

/**
 * Evaluates physically consistent 9-DOF kinematics at time t (seconds)
 * for either the live Physics Simulator or pre-populated sample recordings.
 */
function evaluateSimulatedKinematics(t, profile = 'figure8') {
  let roll;
  let pitch;
  let yaw;
  let linWorld;

  if (profile === 'drone_yaw') {
    roll = 0.24 * Math.sin(t * 1.4);
    pitch = 0.19 * Math.cos(t * 1.1);
    yaw = wrapAngleRad(t * 0.85); // Continuous 360° yaw sweep to showcase Yaw Unwrap!
    linWorld = [
      0.65 * Math.cos(t * 1.1),
      0.55 * Math.sin(t * 1.4),
      0.32 * Math.sin(t * 2.2),
    ];
  } else if (profile === 'vehicle_loop') {
    roll = 0.12 * Math.sin(t * 0.9);
    pitch = 0.08 * Math.cos(t * 1.5);
    yaw = wrapAngleRad(t * 0.55 + 0.3 * Math.sin(t * 0.6));
    linWorld = [
      1.4 * Math.cos(yaw) - 0.6 * Math.sin(yaw),
      1.4 * Math.sin(yaw) + 0.6 * Math.cos(yaw),
      0.12 * Math.sin(t * 3.1),
    ];
  } else {
    // Default smooth 3D figure-8 + full yaw rotation
    roll = 0.38 * Math.sin(t * 1.15);
    pitch = 0.31 * Math.sin(t * 0.85 + 0.4);
    yaw = wrapAngleRad(t * 0.62 + 0.45 * Math.sin(t * 0.5));
    linWorld = [
      1.15 * Math.cos(t * 0.9),
      1.15 * Math.sin(t * 0.9),
      0.28 * Math.sin(t * 1.9),
    ];
  }

  const q = eulerToQuat(roll, pitch, yaw);
  const qInv = quatInvert(q);

  // Gravity in Z-up world is [0, 0, -9.80665]
  const gravityBody = quatRotateVec(qInv, [0, 0, -GRAVITY_MS2]);
  const linearAccelBody = quatRotateVec(qInv, linWorld);

  // Raw accelerometer measures specific force = linear_accel - gravity
  const noise = () => (Math.random() - 0.5) * 0.04;
  const accel = [
    linearAccelBody[0] - gravityBody[0] + noise(),
    linearAccelBody[1] - gravityBody[1] + noise(),
    linearAccelBody[2] - gravityBody[2] + noise(),
  ];

  // Finite-difference angular velocity in body frame (rad/s)
  const dt = 0.005;
  const r2 =
    profile === 'drone_yaw'
      ? 0.24 * Math.sin((t + dt) * 1.4)
      : profile === 'vehicle_loop'
      ? 0.12 * Math.sin((t + dt) * 0.9)
      : 0.38 * Math.sin((t + dt) * 1.15);
  const p2 =
    profile === 'drone_yaw'
      ? 0.19 * Math.cos((t + dt) * 1.1)
      : profile === 'vehicle_loop'
      ? 0.08 * Math.cos((t + dt) * 1.5)
      : 0.31 * Math.sin((t + dt) * 0.85 + 0.4);
  const y2 =
    profile === 'drone_yaw'
      ? wrapAngleRad((t + dt) * 0.85)
      : profile === 'vehicle_loop'
      ? wrapAngleRad((t + dt) * 0.55 + 0.3 * Math.sin((t + dt) * 0.6))
      : wrapAngleRad((t + dt) * 0.62 + 0.45 * Math.sin((t + dt) * 0.5));

  const qNext = eulerToQuat(r2, p2, y2);
  const dq = quatMultiply(qInv, qNext);
  const sign = dq[0] < 0 ? -1 : 1;
  const gyro = [
    ((2 * sign * dq[1]) / dt) + noise() * 0.3,
    ((2 * sign * dq[2]) / dt) + noise() * 0.3,
    ((2 * sign * dq[3]) / dt) + noise() * 0.3,
  ];

  return {
    t,
    accel,
    linear_accel: linearAccelBody,
    gravity: gravityBody,
    gyro,
    orientation: { roll, pitch, yaw },
    quaternion: q,
  };
}

function generateDefaultRecordings() {
  const specs = [
    {
      _id: 'rec_674a1f01c9e1a001',
      name: 'Drone_Hover_&_Yaw_Sweep_360',
      source: 'Physics Simulator',
      createdAt: new Date(Date.now() - 1000 * 60 * 145).toISOString(),
      sampleRateHz: 50,
      durationSec: 10.0,
      profile: 'drone_yaw',
      channels: ['accel', 'linear_accel', 'gravity', 'gyro', 'orientation', 'quaternion'],
      calibrationOffset: [1, 0, 0, 0],
    },
    {
      _id: 'rec_674a1f01c9e1a002',
      name: 'Phyphox_Hand_Figure8_Calibration',
      source: 'Phyphox (Wi-Fi)',
      createdAt: new Date(Date.now() - 1000 * 60 * 52).toISOString(),
      sampleRateHz: 50,
      durationSec: 8.0,
      profile: 'figure8',
      channels: ['accel', 'linear_accel', 'gravity', 'gyro', 'orientation', 'quaternion'],
      calibrationOffset: [0.996195, 0, 0, 0.087156],
    },
    {
      _id: 'rec_674a1f01c9e1a003',
      name: 'Vehicle_Roundabout_EKF_Run',
      source: 'Phyphox (Wi-Fi)',
      createdAt: new Date(Date.now() - 1000 * 60 * 14).toISOString(),
      sampleRateHz: 50,
      durationSec: 12.0,
      profile: 'vehicle_loop',
      channels: ['accel', 'linear_accel', 'gyro', 'orientation', 'quaternion'],
      calibrationOffset: [1, 0, 0, 0],
    },
  ];

  return specs.map((spec) => {
    const count = Math.round(spec.durationSec * spec.sampleRateHz);
    const samples = [];
    for (let i = 0; i < count; i++) {
      const t = i / spec.sampleRateHz;
      samples.push(evaluateSimulatedKinematics(t, spec.profile));
    }
    return {
      _id: spec._id,
      name: spec.name,
      source: spec.source,
      createdAt: spec.createdAt,
      durationSec: spec.durationSec,
      sampleRateHz: spec.sampleRateHz,
      sampleCount: samples.length,
      channels: spec.channels,
      calibrationOffset: spec.calibrationOffset,
      samples,
    };
  });
}

// ============================================================================
// 3. 2D HEADING-FRAME EXTENDED KALMAN FILTER (JOSEPH-FORM COVARIANCE UPDATE)
// ============================================================================

function createInitialEKF() {
  return {
    t: 0,
    gpsAccum: 0,
    prevYaw: null,
    // Ground-truth synthetic trajectory state [px, py, vx, vy, yaw]
    truth: { px: 0, py: 0, vx: 0, vy: 2.2, yaw: Math.PI / 2 },
    // EKF estimated state x = [px, py, vx, vy, psi]
    x: [0, 0, 0, 2.2, Math.PI / 2],
    // 5x5 covariance matrix P (row-major flat 25 elements)
    P: [
      1.0, 0, 0, 0, 0,
      0, 1.0, 0, 0, 0,
      0, 0, 0.5, 0, 0,
      0, 0, 0, 0.5, 0,
      0, 0, 0, 0, 0.1,
    ],
    lastGps: { x: 0, y: 0 },
    lastResidual: 0,
    rmseSumSq: 0,
    gpsRmseSumSq: 0,
    rmseSamples: 0,
    history: [], // { truthX, truthY, gpsX, gpsY, estX, estY }
  };
}

function matMul5(A, B) {
  const C = new Float64Array(25);
  for (let i = 0; i < 5; i++) {
    for (let k = 0; k < 5; k++) {
      const aik = A[i * 5 + k];
      if (aik === 0) continue;
      for (let j = 0; j < 5; j++) {
        C[i * 5 + j] += aik * B[k * 5 + j];
      }
    }
  }
  return C;
}

function matTranspose5(A) {
  const T = new Float64Array(25);
  for (let i = 0; i < 5; i++) {
    for (let j = 0; j < 5; j++) {
      T[j * 5 + i] = A[i * 5 + j];
    }
  }
  return T;
}

function gaussianNoise() {
  // Box-Muller transform
  const u1 = Math.max(1e-7, Math.random());
  const u2 = Math.random();
  return Math.sqrt(-2.0 * Math.log(u1)) * Math.cos(2.0 * Math.PI * u2);
}

/**
 * Advances the 2D Heading-Frame EKF by real dt using:
 *  - Heading-rotated body linear acceleration
 *  - Gyroscope yaw rate (with fallback to differentiated yaw)
 *  - Simulated 5 Hz GPS measurements with R = sigma^2 * I_2
 *  - Joseph-form covariance update P = (I - K H) P (I - K H)^T + K R K^T
 */
function stepHeadingEKF(ekf, sample, dt, gpsSigma, processNoiseQ) {
  const clampedDt = Math.min(0.25, Math.max(0.001, dt));
  ekf.t += clampedDt;
  ekf.gpsAccum += clampedDt;

  // 1. Determine angular yaw rate (use gyro.z if non-trivial, else differentiate yaw)
  let omegaZ = sample.gyro[2];
  if (Math.abs(omegaZ) < 1e-5 && ekf.prevYaw !== null) {
    omegaZ = wrapAngleRad(sample.orientation.yaw - ekf.prevYaw) / clampedDt;
  }
  ekf.prevYaw = sample.orientation.yaw;

  // 2. Advance synthetic ground-truth closed-loop figure-8 / racetrack trajectory
  const truthOmega = 0.42 + 0.28 * Math.sin(ekf.t * 0.45);
  const speed = 2.6 + 0.65 * Math.cos(ekf.t * 0.6);
  const aForwardTrue = -0.65 * 0.6 * Math.sin(ekf.t * 0.6);
  const aLateralTrue = speed * truthOmega;

  ekf.truth.yaw = wrapAngleRad(ekf.truth.yaw + truthOmega * clampedDt);
  const cT = Math.cos(ekf.truth.yaw);
  const sT = Math.sin(ekf.truth.yaw);
  const axWorldTrue = aForwardTrue * cT - aLateralTrue * sT;
  const ayWorldTrue = aForwardTrue * sT + aLateralTrue * cT;

  ekf.truth.px += ekf.truth.vx * clampedDt + 0.5 * axWorldTrue * clampedDt * clampedDt;
  ekf.truth.py += ekf.truth.vy * clampedDt + 0.5 * ayWorldTrue * clampedDt * clampedDt;
  ekf.truth.vx = speed * cT;
  ekf.truth.vy = speed * sT;

  // Measured body-frame linear acceleration includes slight sensor noise + live IMU excitation
  const axBodyMeas = aForwardTrue + sample.linear_accel[0] * 0.18 + gaussianNoise() * 0.12;
  const ayBodyMeas = aLateralTrue + sample.linear_accel[1] * 0.18 + gaussianNoise() * 0.12;
  const omegaMeas = truthOmega + omegaZ * 0.08 + gaussianNoise() * 0.02;

  // 3. EKF Prediction Step (rotate body linear accel into world frame using estimated heading psi)
  let [px, py, vx, vy, psi] = ekf.x;
  const cosPsi = Math.cos(psi);
  const sinPsi = Math.sin(psi);

  const axWorld = axBodyMeas * cosPsi - ayBodyMeas * sinPsi;
  const ayWorld = axBodyMeas * sinPsi + ayBodyMeas * cosPsi;

  px += vx * clampedDt + 0.5 * axWorld * clampedDt * clampedDt;
  py += vy * clampedDt + 0.5 * ayWorld * clampedDt * clampedDt;
  vx += axWorld * clampedDt;
  vy += ayWorld * clampedDt;
  psi = wrapAngleRad(psi + omegaMeas * clampedDt);
  ekf.x = [px, py, vx, vy, psi];

  // State transition Jacobian F (5x5)
  const dAxDpsi = -axBodyMeas * sinPsi - ayBodyMeas * cosPsi;
  const dAyDpsi = axBodyMeas * cosPsi - ayBodyMeas * sinPsi;
  const halfDt2 = 0.5 * clampedDt * clampedDt;

  const F = new Float64Array([
    1, 0, clampedDt, 0, halfDt2 * dAxDpsi,
    0, 1, 0, clampedDt, halfDt2 * dAyDpsi,
    0, 0, 1, 0, clampedDt * dAxDpsi,
    0, 0, 0, 1, clampedDt * dAyDpsi,
    0, 0, 0, 0, 1,
  ]);

  const FT = matTranspose5(F);
  const Ppred = matMul5(matMul5(F, ekf.P), FT);

  // Add process noise Q * dt
  const qPos = processNoiseQ * 0.15 * clampedDt;
  const qVel = processNoiseQ * clampedDt;
  const qYaw = processNoiseQ * 0.05 * clampedDt;
  Ppred[0] += qPos;
  Ppred[6] += qPos;
  Ppred[12] += qVel;
  Ppred[18] += qVel;
  Ppred[24] += qYaw;
  ekf.P = Ppred;

  // 4. Simulated GPS Measurement Update (~5 Hz) with R = sigma^2 * I_2
  if (ekf.gpsAccum >= 0.2) {
    ekf.gpsAccum = 0;

    const gpsX = ekf.truth.px + gaussianNoise() * gpsSigma;
    const gpsY = ekf.truth.py + gaussianNoise() * gpsSigma;
    ekf.lastGps = { x: gpsX, y: gpsY };

    // Innovation residual y = z - H x (where H = [I_2 | 0_{2x3}])
    const y0 = gpsX - ekf.x[0];
    const y1 = gpsY - ekf.x[1];
    ekf.lastResidual = Math.hypot(y0, y1);

    // R = sigma^2 * I_2
    const Rvar = Math.max(0.01, gpsSigma * gpsSigma);

    // S = H P H^T + R (2x2 symmetric)
    const s00 = ekf.P[0] + Rvar;
    const s01 = ekf.P[1];
    const s10 = ekf.P[5];
    const s11 = ekf.P[6] + Rvar;

    // Exact 2x2 analytical solve for S^-1
    const det = s00 * s11 - s01 * s10 || 1e-9;
    const invS00 = s11 / det;
    const invS01 = -s01 / det;
    const invS10 = -s10 / det;
    const invS11 = s00 / det;

    // Kalman Gain K = P H^T S^-1 (5x2 matrix, stored as K0[0..4], K1[0..4])
    const K0 = new Float64Array(5);
    const K1 = new Float64Array(5);
    for (let i = 0; i < 5; i++) {
      const p_i0 = ekf.P[i * 5 + 0];
      const p_i1 = ekf.P[i * 5 + 1];
      K0[i] = p_i0 * invS00 + p_i1 * invS10;
      K1[i] = p_i0 * invS01 + p_i1 * invS11;
    }

    // Update state x = x + K y
    for (let i = 0; i < 5; i++) {
      ekf.x[i] += K0[i] * y0 + K1[i] * y1;
    }
    ekf.x[4] = wrapAngleRad(ekf.x[4]);

    // Joseph-form covariance update: P = (I - K H) P (I - K H)^T + K R K^T
    const I_KH = new Float64Array(25);
    for (let i = 0; i < 5; i++) {
      for (let j = 0; j < 5; j++) {
        I_KH[i * 5 + j] = (i === j ? 1 : 0) - (j === 0 ? K0[i] : j === 1 ? K1[i] : 0);
      }
    }
    const I_KH_T = matTranspose5(I_KH);
    const term1 = matMul5(matMul5(I_KH, ekf.P), I_KH_T);

    // Add K R K^T where R = diag(Rvar, Rvar)
    for (let i = 0; i < 5; i++) {
      for (let j = 0; j < 5; j++) {
        term1[i * 5 + j] += Rvar * (K0[i] * K0[j] + K1[i] * K1[j]);
      }
    }
    ekf.P = term1;

    // Accumulate RMSE metrics
    const errEst = Math.hypot(ekf.x[0] - ekf.truth.px, ekf.x[1] - ekf.truth.py);
    const errGps = Math.hypot(gpsX - ekf.truth.px, gpsY - ekf.truth.py);
    ekf.rmseSumSq += errEst * errEst;
    ekf.gpsRmseSumSq += errGps * errGps;
    ekf.rmseSamples += 1;

    ekf.history.push({
      truthX: ekf.truth.px,
      truthY: ekf.truth.py,
      gpsX,
      gpsY,
      estX: ekf.x[0],
      estY: ekf.x[1],
    });
    if (ekf.history.length > 450) {
      ekf.history.shift();
    }
  }
}

// ============================================================================
// 4. DECOUPLED 30 FPS MULTI-AXIS STRIP CHART (HTML5 CANVAS + CROSSHAIR)
// ============================================================================

function MultiAxisChart({
  title,
  unitLabel,
  seriesConfig,
  bufferRef,
  timeWindowSec,
  paused,
  unwrapYaw = false,
  hoverTimeRef,
  onHoverTimeChange,
  valueScale = 1,
}) {
  const canvasRef = useRef(null);
  const containerRef = useRef(null);
  const [hoverReadout, setHoverReadout] = useState(null);

  useEffect(() => {
    let rafId = null;
    let lastDraw = 0;

    const draw = (now) => {
      rafId = requestAnimationFrame(draw);
      // Throttle canvas rendering to ~30 FPS to decouple UI from 50–100 Hz sensor stream
      if (now - lastDraw < 32) return;
      lastDraw = now;

      const canvas = canvasRef.current;
      const container = containerRef.current;
      if (!canvas || !container) return;

      const rect = container.getBoundingClientRect();
      const width = Math.max(200, Math.floor(rect.width));
      const height = 164;
      const dpr = Math.min(window.devicePixelRatio || 1, 2);

      if (canvas.width !== width * dpr || canvas.height !== height * dpr) {
        canvas.width = width * dpr;
        canvas.height = height * dpr;
      }

      const ctx = canvas.getContext('2d');
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, width, height);

      const padLeft = 46;
      const padRight = 12;
      const padTop = 12;
      const padBottom = 22;
      const plotW = width - padLeft - padRight;
      const plotH = height - padTop - padBottom;

      const samples = bufferRef.current || [];
      if (samples.length < 2) {
        ctx.fillStyle = '#64748b';
        ctx.font = '12px Inter, sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText('Waiting for telemetry samples...', width / 2, height / 2);
        return;
      }

      const latestT = samples[samples.length - 1].t;
      const minT = latestT - timeWindowSec;

      // Filter visible window
      const visible = [];
      for (let i = samples.length - 1; i >= 0; i--) {
        if (samples[i].t < minT) break;
        visible.push(samples[i]);
      }
      visible.reverse();

      if (visible.length < 2) return;

      // Extract series arrays (applying Yaw Unwrap if requested)
      const extracted = seriesConfig.map((s) => {
        const rawVals = visible.map((item) => s.accessor(item));
        const processed = s.isYaw && unwrapYaw ? unwrapAnglesRad(rawVals) : rawVals;
        return processed.map((v) => v * valueScale);
      });

      // Compute symmetric or auto-scaled Y bounds
      let yMin = Infinity;
      let yMax = -Infinity;
      extracted.forEach((arr) => {
        for (let i = 0; i < arr.length; i++) {
          const v = arr[i];
          if (Number.isFinite(v)) {
            if (v < yMin) yMin = v;
            if (v > yMax) yMax = v;
          }
        }
      });

      if (!Number.isFinite(yMin) || !Number.isFinite(yMax)) {
        yMin = -1;
        yMax = 1;
      }
      const span = Math.max(0.25, yMax - yMin);
      yMin -= span * 0.14;
      yMax += span * 0.14;

      const mapX = (t) => padLeft + ((t - minT) / timeWindowSec) * plotW;
      const mapY = (v) => padTop + plotH - ((v - yMin) / (yMax - yMin)) * plotH;

      // Subtle background gridlines
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.06)';
      ctx.lineWidth = 1;
      ctx.font = '10px JetBrains Mono, monospace';
      ctx.fillStyle = '#64748b';
      ctx.textAlign = 'right';
      ctx.textBaseline = 'middle';

      const gridSteps = 4;
      for (let i = 0; i <= gridSteps; i++) {
        const frac = i / gridSteps;
        const val = yMax - frac * (yMax - yMin);
        const y = padTop + frac * plotH;

        ctx.beginPath();
        ctx.moveTo(padLeft, y);
        ctx.lineTo(padLeft + plotW, y);
        ctx.stroke();

        ctx.fillText(val.toFixed(1), padLeft - 6, y);
      }

      // Zero axis line if visible
      if (yMin < 0 && yMax > 0) {
        const zeroY = mapY(0);
        ctx.strokeStyle = 'rgba(255, 255, 255, 0.15)';
        ctx.setLineDash([4, 4]);
        ctx.beginPath();
        ctx.moveTo(padLeft, zeroY);
        ctx.lineTo(padLeft + plotW, zeroY);
        ctx.stroke();
        ctx.setLineDash([]);
      }

      // Time ticks along X axis
      ctx.textAlign = 'center';
      ctx.textBaseline = 'top';
      for (let i = 0; i <= 4; i++) {
        const relSec = -timeWindowSec + (i / 4) * timeWindowSec;
        const x = padLeft + (i / 4) * plotW;
        ctx.fillText(`${relSec.toFixed(0)}s`, x, padTop + plotH + 6);
      }

      // Draw each axis trace
      seriesConfig.forEach((s, sIdx) => {
        const vals = extracted[sIdx];
        ctx.strokeStyle = s.color;
        ctx.lineWidth = 1.75;
        ctx.lineJoin = 'round';
        ctx.beginPath();

        let started = false;
        for (let i = 0; i < visible.length; i++) {
          const x = mapX(visible[i].t);
          const y = mapY(vals[i]);

          // If Yaw Unwrap is OFF and there's a sudden 180° wrap jump, break the segment cleanly
          if (
            s.isYaw &&
            !unwrapYaw &&
            i > 0 &&
            Math.abs(vals[i] - vals[i - 1]) > 180 * DEG_TO_RAD * valueScale
          ) {
            ctx.moveTo(x, y);
            continue;
          }

          if (!started) {
            ctx.moveTo(x, y);
            started = true;
          } else {
            ctx.lineTo(x, y);
          }
        }
        ctx.stroke();
      });

      // Synchronized Crosshair Readout
      const hoverT = hoverTimeRef.current;
      if (hoverT !== null && hoverT >= minT && hoverT <= latestT) {
        const cx = mapX(hoverT);
        ctx.strokeStyle = 'rgba(248, 250, 252, 0.45)';
        ctx.lineWidth = 1;
        ctx.setLineDash([3, 3]);
        ctx.beginPath();
        ctx.moveTo(cx, padTop);
        ctx.lineTo(cx, padTop + plotH);
        ctx.stroke();
        ctx.setLineDash([]);

        // Find nearest sample
        let bestIdx = 0;
        let bestDiff = Infinity;
        for (let i = 0; i < visible.length; i++) {
          const d = Math.abs(visible[i].t - hoverT);
          if (d < bestDiff) {
            bestDiff = d;
            bestIdx = i;
          }
        }

        seriesConfig.forEach((s, sIdx) => {
          const v = extracted[sIdx][bestIdx];
          const cy = mapY(v);
          ctx.fillStyle = s.color;
          ctx.beginPath();
          ctx.arc(cx, cy, 3.5, 0, Math.PI * 2);
          ctx.fill();
        });
      }
    };

    rafId = requestAnimationFrame(draw);
    return () => cancelAnimationFrame(rafId);
  }, [bufferRef, timeWindowSec, paused, unwrapYaw, seriesConfig, hoverTimeRef, valueScale]);

  const handlePointerMove = (e) => {
    const container = containerRef.current;
    const samples = bufferRef.current || [];
    if (!container || samples.length < 2) return;

    const rect = container.getBoundingClientRect();
    const padLeft = 46;
    const padRight = 12;
    const plotW = Math.max(1, rect.width - padLeft - padRight);
    const relX = Math.min(1, Math.max(0, (e.clientX - rect.left - padLeft) / plotW));

    const latestT = samples[samples.length - 1].t;
    const targetT = latestT - timeWindowSec + relX * timeWindowSec;
    onHoverTimeChange(targetT);

    // Compute nearest sample for inline legend readout
    let best = samples[samples.length - 1];
    let bestDiff = Infinity;
    for (let i = samples.length - 1; i >= 0; i--) {
      if (samples[i].t < latestT - timeWindowSec) break;
      const d = Math.abs(samples[i].t - targetT);
      if (d < bestDiff) {
        bestDiff = d;
        best = samples[i];
      }
    }

    setHoverReadout({
      relSec: (best.t - latestT).toFixed(2),
      values: seriesConfig.map((s) => ({
        label: s.label,
        color: s.color,
        val: (s.accessor(best) * valueScale).toFixed(2),
      })),
    });
  };

  const handlePointerLeave = () => {
    onHoverTimeChange(null);
    setHoverReadout(null);
  };

  return (
    <div className="rounded-xl bg-[#141822]/90 border border-white/10 p-3.5 flex flex-col gap-2 shadow-lg">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div className="flex items-center gap-2">
          <h3 className="text-xs font-semibold text-slate-200 tracking-wide">{title}</h3>
          <span className="px-1.5 py-0.5 rounded bg-white/5 text-[10px] font-mono text-slate-400">
            {unitLabel}
          </span>
        </div>

        <div className="flex flex-wrap items-center gap-3 text-[11px] font-mono tabular-nums">
          {hoverReadout && (
            <span className="text-slate-400">t={hoverReadout.relSec}s</span>
          )}
          {seriesConfig.map((s, idx) => (
            <span key={s.label} className="flex items-center gap-1.5 text-slate-300">
              <span
                className="w-2 h-2 rounded-full shrink-0"
                style={{ backgroundColor: s.color }}
              />
              <span>{s.label}:</span>
              <span className="text-white font-semibold">
                {hoverReadout ? hoverReadout.values[idx].val : '—'}
              </span>
            </span>
          ))}
        </div>
      </div>

      <div
        ref={containerRef}
        onPointerMove={handlePointerMove}
        onPointerLeave={handlePointerLeave}
        className="relative w-full h-[164px] cursor-crosshair select-none"
      >
        <canvas ref={canvasRef} className="w-full h-full block" />
      </div>
    </div>
  );
}

// ============================================================================
// 5. TOP STATUS & CONNECTION HEADER
// ============================================================================

function TopHeader({
  source,
  onSourceChange,
  phyphoxIp,
  onPhyphoxIpChange,
  connectionState,
  onToggleConnect,
  sampleRateHz,
  latencyMs,
  isRecording,
  recordElapsedSec,
  recordSampleCount,
  onToggleRecord,
  units,
  onToggleUnit,
  mongoConnected,
}) {
  const statusBadge = {
    connected: {
      label: 'Connected',
      cls: 'bg-emerald-500/15 text-emerald-300 border-emerald-400/30',
      dot: 'bg-emerald-400 animate-pulse',
    },
    connecting: {
      label: 'Connecting...',
      cls: 'bg-amber-500/15 text-amber-300 border-amber-400/30',
      dot: 'bg-amber-400 animate-ping',
    },
    offline: {
      label: 'Offline / Demo',
      cls: 'bg-rose-500/15 text-rose-300 border-rose-400/30',
      dot: 'bg-rose-400',
    },
  }[connectionState] || {
    label: 'Connected',
    cls: 'bg-emerald-500/15 text-emerald-300 border-emerald-400/30',
    dot: 'bg-emerald-400',
  };

  return (
    <header className="w-full bg-[#131722]/95 backdrop-blur-xl border-b border-white/10 px-3 sm:px-5 py-2.5 z-40 shrink-0">
      <div className="flex flex-wrap items-center justify-between gap-3">
        {/* Left: Brand + Active Source Pill */}
        <div className="flex items-center gap-3">
          <div className="flex items-center gap-2.5">
            <div className="w-8 h-8 rounded-xl bg-gradient-to-br from-emerald-500/25 to-sky-500/25 border border-emerald-400/35 flex items-center justify-center shadow-inner">
              <Compass className="w-4 h-4 text-emerald-400" />
            </div>
            <div>
              <div className="flex items-center gap-2">
                <span className="text-sm font-bold tracking-tight text-white">IMU Studio</span>
                <span className="px-1.5 py-0.5 rounded bg-emerald-500/15 border border-emerald-400/25 text-[10px] font-mono font-semibold text-emerald-300">
                  MERN v2.0
                </span>
              </div>
              <div className="flex items-center gap-2 text-[10px] text-slate-400">
                <span className="flex items-center gap-1">
                  <Database className="w-2.5 h-2.5 text-sky-400" />
                  {mongoConnected ? 'MongoDB Synced' : 'Local Cache + API Ready'}
                </span>
              </div>
            </div>
          </div>

          {/* Data Source Selector */}
          <div className="flex items-center gap-1.5 bg-[#0f1117] border border-white/10 rounded-xl p-1">
            {['Phyphox (Wi-Fi)', 'Physics Simulator', 'CSV Replay'].map((src) => {
              const active = source === src;
              return (
                <button
                  key={src}
                  type="button"
                  onClick={() => onSourceChange(src)}
                  className={`px-2.5 py-1 rounded-lg text-[11px] font-medium transition ${
                    active
                      ? 'bg-white/12 text-white shadow-sm'
                      : 'text-slate-400 hover:text-slate-200'
                  }`}
                >
                  {src}
                </button>
              );
            })}
          </div>

          {/* Phyphox IP Input & Connect Button when Phyphox selected */}
          {source === 'Phyphox (Wi-Fi)' && (
            <div className="flex items-center gap-1.5">
              <div className="relative flex items-center">
                <Wifi className="w-3.5 h-3.5 text-slate-400 absolute left-2.5 pointer-events-none" />
                <input
                  type="text"
                  value={phyphoxIp}
                  onChange={(e) => onPhyphoxIpChange(e.target.value)}
                  placeholder="10.169.137.141"
                  aria-label="Phyphox IP Address"
                  className="pl-8 pr-2.5 py-1.5 w-44 sm:w-52 rounded-lg bg-[#0f1117] border border-white/12 focus:border-emerald-400/50 focus:outline-none text-xs font-mono text-slate-200"
                />
              </div>
              <button
                type="button"
                onClick={onToggleConnect}
                className={`px-2.5 py-1.5 rounded-lg text-xs font-medium border transition ${
                  connectionState === 'connected'
                    ? 'bg-rose-500/15 hover:bg-rose-500/25 border-rose-400/30 text-rose-200'
                    : 'bg-emerald-500/20 hover:bg-emerald-500/30 border-emerald-400/35 text-emerald-200'
                }`}
              >
                {connectionState === 'connected' ? 'Disconnect' : 'Connect'}
              </button>
            </div>
          )}

          {/* Connection State Badge */}
          <span
            className={`inline-flex items-center gap-1.5 px-2.5 py-1 rounded-full border text-[11px] font-medium ${statusBadge.cls}`}
          >
            <span className={`w-1.5 h-1.5 rounded-full ${statusBadge.dot}`} />
            {statusBadge.label}
          </span>
        </div>

        {/* Right: Global Unit Toggles, Telemetry Rate/Latency & Record Button */}
        <div className="flex flex-wrap items-center gap-3">
          {/* Global Unit Toggles */}
          <div className="hidden xl:flex items-center gap-1.5 bg-[#0f1117] border border-white/10 rounded-xl px-2 py-1 text-[11px]">
            <button
              type="button"
              onClick={() => onToggleUnit('angle')}
              className="px-2 py-0.5 rounded bg-white/5 hover:bg-white/10 text-slate-300 font-mono transition"
              title="Toggle Angle Units (deg / rad)"
            >
              Angle: <span className="text-white font-semibold">{units.angle}</span>
            </button>
            <button
              type="button"
              onClick={() => onToggleUnit('gyro')}
              className="px-2 py-0.5 rounded bg-white/5 hover:bg-white/10 text-slate-300 font-mono transition"
              title="Toggle Gyro Units (deg/s / rad/s)"
            >
              Gyro: <span className="text-white font-semibold">{units.gyro}</span>
            </button>
            <button
              type="button"
              onClick={() => onToggleUnit('accel')}
              className="px-2 py-0.5 rounded bg-white/5 hover:bg-white/10 text-slate-300 font-mono transition"
              title="Toggle Accel Units (m/s² / g)"
            >
              Accel: <span className="text-white font-semibold">{units.accel}</span>
            </button>
          </div>

          {/* Sample Rate & True Latency Readouts (with clean spacing) */}
          <div className="flex items-center gap-3 px-3 py-1 rounded-xl bg-[#0f1117] border border-white/10 font-mono text-xs tabular-nums">
            <div>
              <span className="text-slate-500 text-[10px] mr-1.5">RATE</span>
              <span className="text-emerald-300 font-semibold">{sampleRateHz.toFixed(1)} Hz</span>
            </div>
            <span className="text-white/15">|</span>
            <div>
              <span className="text-slate-500 text-[10px] mr-1.5">LATENCY</span>
              <span className="text-sky-300 font-semibold">{latencyMs.toFixed(1)} ms</span>
            </div>
          </div>

          {/* Prominent Record / Stop Button */}
          <button
            type="button"
            onClick={onToggleRecord}
            title="Start or Stop MongoDB Telemetry Recording (Shortcut: R)"
            className={`flex items-center gap-2 px-3.5 py-1.5 rounded-xl font-medium text-xs border transition shadow-lg ${
              isRecording
                ? 'bg-rose-500/25 hover:bg-rose-500/35 border-rose-400/50 text-rose-100'
                : 'bg-white/8 hover:bg-white/14 border-white/15 text-white'
            }`}
          >
            {isRecording ? (
              <>
                <Square className="w-3.5 h-3.5 fill-rose-400 text-rose-400 animate-pulse" />
                <span className="font-mono font-semibold tabular-nums">
                  {formatDuration(recordElapsedSec)}
                </span>
                <span className="px-1.5 py-0.5 rounded bg-rose-500/30 text-[10px] font-mono">
                  {recordSampleCount} smp
                </span>
              </>
            ) : (
              <>
                <span className="w-2.5 h-2.5 rounded-full bg-rose-500" />
                <span>Record</span>
              </>
            )}
          </button>
        </div>
      </div>
    </header>
  );
}

// ============================================================================
// 6. TAB 1 — LIVE TELEMETRY DASHBOARD
// ============================================================================

function DashboardTab({
  latestSample,
  calibratedQuat,
  calibratedEuler,
  bufferRef,
  units,
  onToggleUnit,
  paused,
  onTogglePause,
  phyphoxBanner,
  onSwitchToSimulator,
}) {
  const [timeWindowSec, setTimeWindowSec] = useState(10);
  const [unwrapYaw, setUnwrapYaw] = useState(true);
  const hoverTimeRef = useRef(null);
  const [, setHoverTick] = useState(0);

  const handleHoverTimeChange = useCallback((t) => {
    hoverTimeRef.current = t;
    setHoverTick((v) => (v + 1) % 1000);
  }, []);

  // Unit multipliers
  const accelMult = units.accel === 'g' ? 1 / GRAVITY_MS2 : 1;
  const gyroMult = units.gyro === 'deg/s' ? RAD_TO_DEG : 1;
  const angleMult = units.angle === 'deg' ? RAD_TO_DEG : 1;

  const accelUnitStr = units.accel === 'g' ? 'g' : 'm/s²';
  const gyroUnitStr = units.gyro === 'deg/s' ? '°/s' : 'rad/s';
  const angleUnitStr = units.angle === 'deg' ? 'deg' : 'rad';

  // Memoized chart series definitions
  const accelSeries = useMemo(
    () => [
      { label: 'X', color: AXIS_COLORS.x, accessor: (s) => s.accel[0] },
      { label: 'Y', color: AXIS_COLORS.y, accessor: (s) => s.accel[1] },
      { label: 'Z', color: AXIS_COLORS.z, accessor: (s) => s.accel[2] },
    ],
    []
  );

  const linearGravitySeries = useMemo(
    () => [
      { label: 'Lin X', color: AXIS_COLORS.x, accessor: (s) => s.linear_accel[0] },
      { label: 'Lin Y', color: AXIS_COLORS.y, accessor: (s) => s.linear_accel[1] },
      { label: 'Lin Z', color: AXIS_COLORS.z, accessor: (s) => s.linear_accel[2] },
      {
        label: '|G|',
        color: AXIS_COLORS.w,
        accessor: (s) => Math.hypot(s.gravity[0], s.gravity[1], s.gravity[2]),
      },
    ],
    []
  );

  const gyroSeries = useMemo(
    () => [
      { label: 'X', color: AXIS_COLORS.x, accessor: (s) => s.gyro[0] },
      { label: 'Y', color: AXIS_COLORS.y, accessor: (s) => s.gyro[1] },
      { label: 'Z', color: AXIS_COLORS.z, accessor: (s) => s.gyro[2] },
    ],
    []
  );

  const orientationSeries = useMemo(
    () => [
      { label: 'Roll', color: AXIS_COLORS.x, accessor: (s) => s.calEuler.roll },
      { label: 'Pitch', color: AXIS_COLORS.y, accessor: (s) => s.calEuler.pitch },
      { label: 'Yaw', color: AXIS_COLORS.z, accessor: (s) => s.calEuler.yaw, isYaw: true },
    ],
    []
  );

  const fmt = (val, dec = 2) => {
    if (!Number.isFinite(val)) return '0.00';
    const clean = Math.abs(val) < 0.0005 ? 0 : val;
    return clean.toFixed(dec);
  };

  return (
    <div className="p-4 sm:p-5 space-y-4 max-w-[1680px] mx-auto">
      {/* Helpful Empty / Phyphox Waiting State Banner */}
      {phyphoxBanner && (
        <div className="flex flex-wrap items-center justify-between gap-3 px-4 py-3 rounded-xl bg-amber-500/12 border border-amber-400/30 text-amber-200 text-xs">
          <div className="flex items-center gap-2.5">
            <AlertCircle className="w-4 h-4 text-amber-400 shrink-0" />
            <span>{phyphoxBanner}</span>
          </div>
          <button
            type="button"
            onClick={onSwitchToSimulator}
            className="px-3 py-1.5 rounded-lg bg-amber-400/20 hover:bg-amber-400/30 border border-amber-400/40 font-medium text-amber-100 transition"
          >
            Switch to Physics Simulator
          </button>
        </div>
      )}

      {/* Responsive Telemetry Readout Cards (Zero clipping at all viewports) */}
      <div className="grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-3 xl:grid-cols-5 gap-3">
        {/* Card 1: Accelerometer */}
        <div className="min-w-0 rounded-xl bg-[#141822]/90 border border-white/10 p-3.5 shadow-md">
          <div className="flex items-center justify-between mb-2.5">
            <span className="text-[11px] font-semibold uppercase tracking-wider text-slate-400 truncate">
              Accelerometer
            </span>
            <button
              type="button"
              onClick={() => onToggleUnit('accel')}
              className="px-1.5 py-0.5 rounded bg-white/5 hover:bg-white/10 text-[10px] font-mono text-slate-300"
            >
              {accelUnitStr}
            </button>
          </div>
          <div className="grid grid-cols-3 gap-1.5 font-mono tabular-nums text-center">
            <div className="min-w-0 rounded-lg bg-[#0f1117] p-2">
              <span className="text-[10px] block" style={{ color: AXIS_COLORS.x }}>X</span>
              <span className="text-sm font-semibold text-white truncate block">
                {fmt(latestSample.accel[0] * accelMult)}
              </span>
            </div>
            <div className="min-w-0 rounded-lg bg-[#0f1117] p-2">
              <span className="text-[10px] block" style={{ color: AXIS_COLORS.y }}>Y</span>
              <span className="text-sm font-semibold text-white truncate block">
                {fmt(latestSample.accel[1] * accelMult)}
              </span>
            </div>
            <div className="min-w-0 rounded-lg bg-[#0f1117] p-2">
              <span className="text-[10px] block" style={{ color: AXIS_COLORS.z }}>Z</span>
              <span className="text-sm font-semibold text-white truncate block">
                {fmt(latestSample.accel[2] * accelMult)}
              </span>
            </div>
          </div>
        </div>

        {/* Card 2: Linear Acceleration */}
        <div className="min-w-0 rounded-xl bg-[#141822]/90 border border-white/10 p-3.5 shadow-md">
          <div className="flex items-center justify-between mb-2.5">
            <span className="text-[11px] font-semibold uppercase tracking-wider text-slate-400 truncate">
              Linear Accel
            </span>
            <span className="px-1.5 py-0.5 rounded bg-white/5 text-[10px] font-mono text-slate-400">
              {accelUnitStr}
            </span>
          </div>
          <div className="grid grid-cols-3 gap-1.5 font-mono tabular-nums text-center">
            <div className="min-w-0 rounded-lg bg-[#0f1117] p-2">
              <span className="text-[10px] block" style={{ color: AXIS_COLORS.x }}>X</span>
              <span className="text-sm font-semibold text-white truncate block">
                {fmt(latestSample.linear_accel[0] * accelMult)}
              </span>
            </div>
            <div className="min-w-0 rounded-lg bg-[#0f1117] p-2">
              <span className="text-[10px] block" style={{ color: AXIS_COLORS.y }}>Y</span>
              <span className="text-sm font-semibold text-white truncate block">
                {fmt(latestSample.linear_accel[1] * accelMult)}
              </span>
            </div>
            <div className="min-w-0 rounded-lg bg-[#0f1117] p-2">
              <span className="text-[10px] block" style={{ color: AXIS_COLORS.z }}>Z</span>
              <span className="text-sm font-semibold text-white truncate block">
                {fmt(latestSample.linear_accel[2] * accelMult)}
              </span>
            </div>
          </div>
        </div>

        {/* Card 3: Gyroscope */}
        <div className="min-w-0 rounded-xl bg-[#141822]/90 border border-white/10 p-3.5 shadow-md">
          <div className="flex items-center justify-between mb-2.5">
            <span className="text-[11px] font-semibold uppercase tracking-wider text-slate-400 truncate">
              Gyroscope
            </span>
            <button
              type="button"
              onClick={() => onToggleUnit('gyro')}
              className="px-1.5 py-0.5 rounded bg-white/5 hover:bg-white/10 text-[10px] font-mono text-slate-300"
            >
              {gyroUnitStr}
            </button>
          </div>
          <div className="grid grid-cols-3 gap-1.5 font-mono tabular-nums text-center">
            <div className="min-w-0 rounded-lg bg-[#0f1117] p-2">
              <span className="text-[10px] block" style={{ color: AXIS_COLORS.x }}>X</span>
              <span className="text-sm font-semibold text-white truncate block">
                {fmt(latestSample.gyro[0] * gyroMult)}
              </span>
            </div>
            <div className="min-w-0 rounded-lg bg-[#0f1117] p-2">
              <span className="text-[10px] block" style={{ color: AXIS_COLORS.y }}>Y</span>
              <span className="text-sm font-semibold text-white truncate block">
                {fmt(latestSample.gyro[1] * gyroMult)}
              </span>
            </div>
            <div className="min-w-0 rounded-lg bg-[#0f1117] p-2">
              <span className="text-[10px] block" style={{ color: AXIS_COLORS.z }}>Z</span>
              <span className="text-sm font-semibold text-white truncate block">
                {fmt(latestSample.gyro[2] * gyroMult)}
              </span>
            </div>
          </div>
        </div>

        {/* Card 4: Euler Orientation (Calibrated) */}
        <div className="min-w-0 rounded-xl bg-[#141822]/90 border border-white/10 p-3.5 shadow-md">
          <div className="flex items-center justify-between mb-2.5">
            <span className="text-[11px] font-semibold uppercase tracking-wider text-slate-400 truncate">
              Euler Orientation
            </span>
            <button
              type="button"
              onClick={() => onToggleUnit('angle')}
              className="px-1.5 py-0.5 rounded bg-white/5 hover:bg-white/10 text-[10px] font-mono text-slate-300"
            >
              {angleUnitStr}
            </button>
          </div>
          <div className="grid grid-cols-3 gap-1.5 font-mono tabular-nums text-center">
            <div className="min-w-0 rounded-lg bg-[#0f1117] p-2">
              <span className="text-[10px] block" style={{ color: AXIS_COLORS.x }}>Roll</span>
              <span className="text-sm font-semibold text-white truncate block">
                {fmt(calibratedEuler.roll * angleMult, 1)}
              </span>
            </div>
            <div className="min-w-0 rounded-lg bg-[#0f1117] p-2">
              <span className="text-[10px] block" style={{ color: AXIS_COLORS.y }}>Pitch</span>
              <span className="text-sm font-semibold text-white truncate block">
                {fmt(calibratedEuler.pitch * angleMult, 1)}
              </span>
            </div>
            <div className="min-w-0 rounded-lg bg-[#0f1117] p-2">
              <span className="text-[10px] block" style={{ color: AXIS_COLORS.z }}>Yaw</span>
              <span className="text-sm font-semibold text-white truncate block">
                {fmt(calibratedEuler.yaw * angleMult, 1)}
              </span>
            </div>
          </div>
        </div>

        {/* Card 5: Quaternion [w, x, y, z] */}
        <div className="min-w-0 rounded-xl bg-[#141822]/90 border border-white/10 p-3.5 shadow-md sm:col-span-2 lg:col-span-1">
          <div className="flex items-center justify-between mb-2.5">
            <span className="text-[11px] font-semibold uppercase tracking-wider text-slate-400 truncate">
              Quaternion
            </span>
            <span className="px-1.5 py-0.5 rounded bg-white/5 text-[10px] font-mono text-slate-400">
              [w,x,y,z]
            </span>
          </div>
          <div className="grid grid-cols-4 gap-1 font-mono tabular-nums text-center">
            <div className="min-w-0 rounded-lg bg-[#0f1117] py-2 px-1">
              <span className="text-[10px] block" style={{ color: AXIS_COLORS.w }}>w</span>
              <span className="text-xs font-semibold text-white truncate block">
                {fmt(calibratedQuat[0], 3)}
              </span>
            </div>
            <div className="min-w-0 rounded-lg bg-[#0f1117] py-2 px-1">
              <span className="text-[10px] block" style={{ color: AXIS_COLORS.x }}>x</span>
              <span className="text-xs font-semibold text-white truncate block">
                {fmt(calibratedQuat[1], 3)}
              </span>
            </div>
            <div className="min-w-0 rounded-lg bg-[#0f1117] py-2 px-1">
              <span className="text-[10px] block" style={{ color: AXIS_COLORS.y }}>y</span>
              <span className="text-xs font-semibold text-white truncate block">
                {fmt(calibratedQuat[2], 3)}
              </span>
            </div>
            <div className="min-w-0 rounded-lg bg-[#0f1117] py-2 px-1">
              <span className="text-[10px] block" style={{ color: AXIS_COLORS.z }}>z</span>
              <span className="text-xs font-semibold text-white truncate block">
                {fmt(calibratedQuat[3], 3)}
              </span>
            </div>
          </div>
        </div>
      </div>

      {/* Strip Chart Controls Bar */}
      <div className="flex flex-wrap items-center justify-between gap-3 px-4 py-2.5 rounded-xl bg-[#141822]/90 border border-white/10">
        <div className="flex items-center gap-2">
          <span className="text-xs font-medium text-slate-400">Time Window:</span>
          <div className="inline-flex p-0.5 rounded-lg bg-[#0f1117] border border-white/10">
            {[5, 10, 30, 60].map((sec) => (
              <button
                key={sec}
                type="button"
                onClick={() => setTimeWindowSec(sec)}
                className={`px-2.5 py-1 rounded-md text-xs font-mono transition ${
                  timeWindowSec === sec
                    ? 'bg-white/12 text-white font-semibold'
                    : 'text-slate-400 hover:text-slate-200'
                }`}
              >
                {sec}s
              </button>
            ))}
          </div>
        </div>

        <div className="flex flex-wrap items-center gap-2">
          {/* Yaw Unwrap Toggle */}
          <button
            type="button"
            onClick={() => setUnwrapYaw((v) => !v)}
            className={`flex items-center gap-1.5 px-3 py-1.5 rounded-lg text-xs font-medium border transition ${
              unwrapYaw
                ? 'bg-sky-500/20 border-sky-400/40 text-sky-200'
                : 'bg-white/5 border-white/10 text-slate-400 hover:text-slate-200'
            }`}
            title="Prevents -180° to +180° vertical wrap spikes on the Yaw plot"
          >
            <Activity className="w-3.5 h-3.5" />
            <span>Yaw Unwrap: {unwrapYaw ? 'ON' : 'OFF'}</span>
          </button>

          {/* Pause / Freeze Toggle */}
          <button
            type="button"
            onClick={onTogglePause}
            className={`flex items-center gap-1.5 px-3 py-1.5 rounded-lg text-xs font-medium border transition ${
              paused
                ? 'bg-amber-500/20 border-amber-400/40 text-amber-200'
                : 'bg-white/8 hover:bg-white/12 border-white/12 text-slate-200'
            }`}
            title="Pause or resume stream (Shortcut: Space)"
          >
            {paused ? <Play className="w-3.5 h-3.5" /> : <Pause className="w-3.5 h-3.5" />}
            <span>{paused ? 'Resume (Space)' : 'Pause / Freeze'}</span>
          </button>
        </div>
      </div>

      {/* 2x2 Responsive Grid of 30 FPS Multi-Axis Strip Charts */}
      <div className="grid grid-cols-1 lg:grid-cols-2 gap-4">
        <MultiAxisChart
          title="Accelerometer (Specific Force)"
          unitLabel={accelUnitStr}
          seriesConfig={accelSeries}
          bufferRef={bufferRef}
          timeWindowSec={timeWindowSec}
          paused={paused}
          hoverTimeRef={hoverTimeRef}
          onHoverTimeChange={handleHoverTimeChange}
          valueScale={accelMult}
        />

        <MultiAxisChart
          title="Linear Acceleration & Gravity Magnitude"
          unitLabel={accelUnitStr}
          seriesConfig={linearGravitySeries}
          bufferRef={bufferRef}
          timeWindowSec={timeWindowSec}
          paused={paused}
          hoverTimeRef={hoverTimeRef}
          onHoverTimeChange={handleHoverTimeChange}
          valueScale={accelMult}
        />

        <MultiAxisChart
          title="Gyroscope Angular Rate"
          unitLabel={gyroUnitStr}
          seriesConfig={gyroSeries}
          bufferRef={bufferRef}
          timeWindowSec={timeWindowSec}
          paused={paused}
          hoverTimeRef={hoverTimeRef}
          onHoverTimeChange={handleHoverTimeChange}
          valueScale={gyroMult}
        />

        <MultiAxisChart
          title="Calibrated Euler Orientation (Roll / Pitch / Yaw)"
          unitLabel={angleUnitStr}
          seriesConfig={orientationSeries}
          bufferRef={bufferRef}
          timeWindowSec={timeWindowSec}
          paused={paused}
          unwrapYaw={unwrapYaw}
          hoverTimeRef={hoverTimeRef}
          onHoverTimeChange={handleHoverTimeChange}
          valueScale={angleMult}
        />
      </div>
    </div>
  );
}

// ============================================================================
// 7. TAB 2 — 3D ALIGNMENT & ORIENTATION STUDIO (BLENDER-INSPIRED GIZMO)
// ============================================================================

function AlignmentStudioTab({
  rawQuat,
  tareQuat,
  onSetTare,
  onClearTare,
  calibrationProfiles,
  onSaveProfile,
  onApplyProfile,
  onDeleteProfile,
}) {
  const threeMountRef = useRef(null);
  const gizmoCanvasRef = useRef(null);
  const gizmoWrapperRef = useRef(null);

  const [threeReady, setThreeReady] = useState(Boolean(window.THREE));
  const [viewportMode, setViewportMode] = useState('orbit'); // 'orbit' | 'object'
  const [gizmoDriveMode, setGizmoDriveMode] = useState('manual'); // 'manual' | 'live'
  const [snapDegrees, setSnapDegrees] = useState(0); // 0 | 15 | 45
  const [showTareGhost, setShowTareGhost] = useState(true);
  const [profileName, setProfileName] = useState('');
  const [gizmoHint, setGizmoHint] = useState('Drag sphere · Click axis');
  const [readoutQuat, setReadoutQuat] = useState([1, 0, 0, 0]);
  const [readoutEuler, setReadoutEuler] = useState({ roll: 0, pitch: 0, yaw: 0 });

  // Refs synced for 60fps animation loop without re-renders
  const liveRawQuatRef = useRef(rawQuat);
  const tareQuatRef = useRef(tareQuat);
  const gizmoDriveModeRef = useRef(gizmoDriveMode);
  const snapDegreesRef = useRef(snapDegrees);
  const viewportModeRef = useRef(viewportMode);
  const showTareGhostRef = useRef(showTareGhost);

  useEffect(() => {
    liveRawQuatRef.current = rawQuat;
    tareQuatRef.current = tareQuat;
    gizmoDriveModeRef.current = gizmoDriveMode;
    snapDegreesRef.current = snapDegrees;
    viewportModeRef.current = viewportMode;
    showTareGhostRef.current = showTareGhost;
  }, [rawQuat, tareQuat, gizmoDriveMode, snapDegrees, viewportMode, showTareGhost]);

  // Manual pose quaternion controlled by the Blender-style sphere gizmo & ±90° steps
  const manualQuatRef = useRef([1, 0, 0, 0]);
  const slerpAnimRef = useRef({
    active: false,
    startTime: 0,
    duration: 300,
    from: [1, 0, 0, 0],
    to: [1, 0, 0, 0],
  });

  // Dynamically load Three.js r128 from cdnjs if not already on window
  useEffect(() => {
    if (window.THREE) return;
    const existing = document.querySelector('script[data-three-cdn="true"]');
    if (existing) {
      existing.addEventListener('load', () => setThreeReady(true));
      return;
    }
    const script = document.createElement('script');
    script.src = 'https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js';
    script.async = true;
    script.dataset.threeCdn = 'true';
    script.onload = () => setThreeReady(true);
    document.head.appendChild(script);
  }, []);

  const triggerManualSlerp = useCallback((targetQuat, duration = 300) => {
    setGizmoDriveMode('manual');
    slerpAnimRef.current = {
      active: true,
      startTime: performance.now(),
      duration,
      from: [...manualQuatRef.current],
      to: quatNormalize(targetQuat),
    };
  }, []);

  const applySnapEuler = useCallback((qArr) => {
    const step = snapDegreesRef.current;
    if (!step) return qArr;
    const stepRad = step * DEG_TO_RAD;
    const e = quatToEulerZYX(qArr);
    return eulerToQuat(
      Math.round(e.roll / stepRad) * stepRad,
      Math.round(e.pitch / stepRad) * stepRad,
      Math.round(e.yaw / stepRad) * stepRad
    );
  }, []);

  // Main Three.js Z-Up Scene & Blender-Inspired Sphere Gizmo Effect
  useEffect(() => {
    if (!threeReady || !window.THREE || !threeMountRef.current || !gizmoCanvasRef.current) {
      return;
    }

    const THREE = window.THREE;
    const mount = threeMountRef.current;
    const gizmoCanvas = gizmoCanvasRef.current;
    const gizmoCtx = gizmoCanvas.getContext('2d');

    // 1. Initialize Z-Up Scene & Renderer
    const scene = new THREE.Scene();
    scene.background = new THREE.Color('#0f1117');
    scene.fog = new THREE.FogExp2('#0f1117', 0.028);

    const width = mount.clientWidth || 640;
    const height = mount.clientHeight || 480;

    const camera = new THREE.PerspectiveCamera(42, width / height, 0.1, 100);
    camera.up.set(0, 0, 1); // Z-up studio convention!

    // Spherical Orbit State for smooth custom camera orbit & zoom
    const orbit = {
      theta: 0.72,
      phi: 1.02, // angle from +Z axis
      radius: 6.4,
      dragging: false,
      lastX: 0,
      lastY: 0,
    };

    const updateCameraFromOrbit = () => {
      const sinPhi = Math.sin(orbit.phi);
      camera.position.set(
        orbit.radius * sinPhi * Math.cos(orbit.theta),
        orbit.radius * sinPhi * Math.sin(orbit.theta),
        orbit.radius * Math.cos(orbit.phi)
      );
      camera.lookAt(0, 0, 0);
    };
    updateCameraFromOrbit();

    const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setSize(width, height);
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    mount.innerHTML = '';
    mount.appendChild(renderer.domElement);

    // 2. Studio Lighting
    const hemiLight = new THREE.HemisphereLight('#e0f2fe', '#1e293b', 0.85);
    hemiLight.position.set(0, 0, 10);
    scene.add(hemiLight);

    const keyLight = new THREE.DirectionalLight('#ffffff', 1.45);
    keyLight.position.set(5, -4, 8);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.set(1024, 1024);
    scene.add(keyLight);

    const fillLight = new THREE.DirectionalLight('#38bdf8', 0.55);
    fillLight.position.set(-6, 5, 4);
    scene.add(fillLight);

    // 3. Z-Up XY Ground Grid & Fixed World Reference Frame
    const grid = new THREE.GridHelper(18, 18, '#283247', '#19202e');
    grid.rotation.x = Math.PI / 2; // Rotate XZ grid into XY ground plane
    grid.position.z = -1.35;
    scene.add(grid);

    const worldRefGroup = new THREE.Group();
    const refBox = new THREE.LineSegments(
      new THREE.EdgesGeometry(new THREE.BoxGeometry(3.26, 2.06, 0.2)),
      new THREE.LineBasicMaterial({ color: '#64748b', transparent: true, opacity: 0.25 })
    );
    worldRefGroup.add(refBox);

    const makeWorldLine = (end, color) => {
      const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, 0, 0), end]);
      return new THREE.Line(
        geo,
        new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.35 })
      );
    };
    worldRefGroup.add(
      makeWorldLine(new THREE.Vector3(2.8, 0, 0), AXIS_COLORS.x),
      makeWorldLine(new THREE.Vector3(0, 2.4, 0), AXIS_COLORS.y),
      makeWorldLine(new THREE.Vector3(0, 0, 2.2), AXIS_COLORS.z)
    );
    scene.add(worldRefGroup);

    // 4. Tare Reference Ghost Wireframe
    const tareGhost = new THREE.LineSegments(
      new THREE.EdgesGeometry(new THREE.BoxGeometry(3.24, 2.04, 0.18)),
      new THREE.LineBasicMaterial({ color: '#a78bfa', transparent: true, opacity: 0.6 })
    );
    scene.add(tareGhost);

    // 5. Detailed Flat Z-Up IMU PCB Board at 0°
    const pcbGroup = new THREE.Group();

    // Procedural PCB Silkscreen CanvasTexture
    const texCanvas = document.createElement('canvas');
    texCanvas.width = 1024;
    texCanvas.height = 640;
    const tctx = texCanvas.getContext('2d');
    tctx.fillStyle = '#0d362b';
    tctx.fillRect(0, 0, 1024, 640);

    // Copper traces
    tctx.strokeStyle = '#154e3f';
    tctx.lineWidth = 4;
    [
      [[170, 210], [340, 210], [410, 285]],
      [[170, 430], [340, 430], [410, 355]],
      [[615, 285], [730, 285], [780, 245], [890, 245]],
      [[615, 355], [730, 355], [780, 395], [890, 395]],
    ].forEach((pts) => {
      tctx.beginPath();
      tctx.moveTo(pts[0][0], pts[0][1]);
      for (let i = 1; i < pts.length; i++) tctx.lineTo(pts[i][0], pts[i][1]);
      tctx.stroke();
    });

    tctx.strokeStyle = 'rgba(248, 250, 252, 0.45)';
    tctx.lineWidth = 4;
    tctx.strokeRect(24, 24, 976, 592);

    // Bold +X FWD Silkscreen Arrow
    tctx.fillStyle = '#f8fafc';
    tctx.fillRect(675, 306, 155, 28);
    tctx.beginPath();
    tctx.moveTo(825, 266);
    tctx.lineTo(930, 320);
    tctx.lineTo(825, 374);
    tctx.closePath();
    tctx.fill();

    tctx.font = 'bold 34px Inter, sans-serif';
    tctx.textAlign = 'center';
    tctx.fillText('FWD +X', 795, 238);

    tctx.font = 'bold 30px JetBrains Mono, monospace';
    tctx.textAlign = 'left';
    tctx.fillText('IMU-STUDIO 9DOF', 150, 88);
    tctx.font = '500 20px JetBrains Mono, monospace';
    tctx.fillStyle = 'rgba(203, 213, 225, 0.78)';
    tctx.fillText('Z-UP FLAT CALIBRATION PCB', 150, 120);

    // Pinout silkscreen
    ['VCC', 'GND', 'SCL', 'SDA', 'INT'].forEach((pin, idx) => {
      tctx.fillText(pin, 380 + idx * 65, 535);
    });

    const topTex = new THREE.CanvasTexture(texCanvas);
    topTex.anisotropy = 8;

    const pcbW = 3.2; // Along X
    const pcbD = 2.0; // Along Y
    const pcbH = 0.14; // Thickness along Z (flat at 0°)

    const edgeMat = new THREE.MeshStandardMaterial({ color: '#0a2920', roughness: 0.6 });
    const topMat = new THREE.MeshStandardMaterial({ map: topTex, roughness: 0.42, metalness: 0.12 });
    const botMat = new THREE.MeshStandardMaterial({ color: '#09261e', roughness: 0.6 });

    // In Three.js BoxGeometry(X, Y, Z), index 4 is +Z (Top in Z-up!)
    const pcbMesh = new THREE.Mesh(new THREE.BoxGeometry(pcbW, pcbD, pcbH), [
      edgeMat,
      edgeMat,
      edgeMat,
      edgeMat,
      topMat,
      botMat,
    ]);
    pcbMesh.castShadow = true;
    pcbMesh.receiveShadow = true;
    pcbGroup.add(pcbMesh);

    // Translucent Specular Conformal Coating Overlay (properly translucent, never solid white!)
    const specularOverlay = new THREE.Mesh(
      new THREE.BoxGeometry(pcbW + 0.006, pcbD + 0.006, pcbH + 0.006),
      new THREE.MeshPhysicalMaterial({
        color: '#ffffff',
        transparent: true,
        opacity: 0.07,
        roughness: 0.1,
        depthWrite: false,
      })
    );
    pcbGroup.add(specularOverlay);

    // Gold Corner Mounting Holes (oriented along Z axis)
    const goldMat = new THREE.MeshStandardMaterial({
      color: '#eab308',
      metalness: 0.88,
      roughness: 0.24,
    });
    const holeMat = new THREE.MeshStandardMaterial({ color: '#090b10', roughness: 0.9 });
    [
      [pcbW / 2 - 0.22, pcbD / 2 - 0.22],
      [-pcbW / 2 + 0.22, pcbD / 2 - 0.22],
      [pcbW / 2 - 0.22, -pcbD / 2 + 0.22],
      [-pcbW / 2 + 0.22, -pcbD / 2 + 0.22],
    ].forEach(([cx, cy]) => {
      const ring = new THREE.Mesh(
        new THREE.CylinderGeometry(0.14, 0.14, pcbH + 0.016, 24),
        goldMat
      );
      ring.rotation.x = Math.PI / 2;
      ring.position.set(cx, cy, 0);

      const hole = new THREE.Mesh(
        new THREE.CylinderGeometry(0.08, 0.08, pcbH + 0.024, 20),
        holeMat
      );
      hole.rotation.x = Math.PI / 2;
      hole.position.set(cx, cy, 0);
      pcbGroup.add(ring, hole);
    });

    // Central MEMS IC Chip with Pin-1 Dot on +Z top surface
    const icMesh = new THREE.Mesh(
      new THREE.BoxGeometry(0.62, 0.62, 0.12),
      new THREE.MeshStandardMaterial({ color: '#171a21', roughness: 0.35 })
    );
    icMesh.position.set(0, 0, pcbH / 2 + 0.06);
    pcbGroup.add(icMesh);

    const pin1Dot = new THREE.Mesh(
      new THREE.CylinderGeometry(0.038, 0.038, 0.015, 16),
      new THREE.MeshStandardMaterial({ color: '#f8fafc', emissive: '#94a3b8', emissiveIntensity: 0.3 })
    );
    pin1Dot.rotation.x = Math.PI / 2;
    pin1Dot.position.set(-0.21, 0.21, pcbH / 2 + 0.122);
    pcbGroup.add(pin1Dot);

    // Metallic USB-C Port on -X edge
    const usbMat = new THREE.MeshStandardMaterial({
      color: '#cbd5e1',
      metalness: 0.9,
      roughness: 0.22,
    });
    const usbShell = new THREE.Mesh(new THREE.BoxGeometry(0.46, 0.56, 0.2), usbMat);
    usbShell.position.set(-pcbW / 2 + 0.12, 0, pcbH / 2 + 0.1);
    pcbGroup.add(usbShell);

    // Pulsing Emerald Status LED
    const ledMat = new THREE.MeshStandardMaterial({
      color: '#34d399',
      emissive: '#10b981',
      emissiveIntensity: 2.0,
    });
    const ledMesh = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.09, 0.08), ledMat);
    ledMesh.position.set(-0.98, 0.52, pcbH / 2 + 0.04);
    pcbGroup.add(ledMesh);

    const ledLight = new THREE.PointLight('#10b981', 0.8, 2.2);
    ledLight.position.set(-0.98, 0.52, pcbH / 2 + 0.22);
    pcbGroup.add(ledLight);

    // Attached Local RGB Axes (+X Coral, +Y Emerald, +Z Sky Blue)
    const buildAxisArrow = (dirVec, len, hex) => {
      const g = new THREE.Group();
      const mat = new THREE.MeshStandardMaterial({
        color: hex,
        emissive: hex,
        emissiveIntensity: 0.25,
      });
      const headLen = 0.26;
      const shaftLen = len - headLen;
      const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.03, shaftLen, 14), mat);
      shaft.position.y = shaftLen / 2;
      const head = new THREE.Mesh(new THREE.ConeGeometry(0.085, headLen, 18), mat);
      head.position.y = shaftLen + headLen / 2;
      g.add(shaft, head);
      g.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dirVec.clone().normalize());
      return g;
    };

    pcbGroup.add(
      buildAxisArrow(new THREE.Vector3(1, 0, 0), 2.35, AXIS_COLORS.x),
      buildAxisArrow(new THREE.Vector3(0, 1, 0), 1.95, AXIS_COLORS.y),
      buildAxisArrow(new THREE.Vector3(0, 0, 1), 1.85, AXIS_COLORS.z)
    );
    scene.add(pcbGroup);

    // 6. Blender-Inspired 2D HiDPI Sphere Gizmo Setup
    const GIZMO_AXES = [
      {
        id: '+X',
        label: 'X',
        hoverLabel: '+X',
        dir: new THREE.Vector3(1, 0, 0),
        positive: true,
        color: AXIS_COLORS.x,
        hoverColor: '#fb7185',
        snapQuat: eulerToQuat(0, -Math.PI / 2, 0),
        flipQuat: eulerToQuat(0, Math.PI / 2, 0),
      },
      {
        id: '-X',
        label: '',
        hoverLabel: '-X',
        dir: new THREE.Vector3(-1, 0, 0),
        positive: false,
        color: '#881337',
        hoverColor: AXIS_COLORS.x,
        snapQuat: eulerToQuat(0, Math.PI / 2, 0),
        flipQuat: eulerToQuat(0, -Math.PI / 2, 0),
      },
      {
        id: '+Y',
        label: 'Y',
        hoverLabel: '+Y',
        dir: new THREE.Vector3(0, 1, 0),
        positive: true,
        color: AXIS_COLORS.y,
        hoverColor: '#34d399',
        snapQuat: eulerToQuat(Math.PI / 2, 0, 0),
        flipQuat: eulerToQuat(-Math.PI / 2, 0, 0),
      },
      {
        id: '-Y',
        label: '',
        hoverLabel: '-Y',
        dir: new THREE.Vector3(0, -1, 0),
        positive: false,
        color: '#064e3b',
        hoverColor: AXIS_COLORS.y,
        snapQuat: eulerToQuat(-Math.PI / 2, 0, 0),
        flipQuat: eulerToQuat(Math.PI / 2, 0, 0),
      },
      {
        id: '+Z',
        label: 'Z',
        hoverLabel: '+Z',
        dir: new THREE.Vector3(0, 0, 1),
        positive: true,
        color: AXIS_COLORS.z,
        hoverColor: '#7dd3fc',
        snapQuat: [1, 0, 0, 0],
        flipQuat: eulerToQuat(Math.PI, 0, 0),
      },
      {
        id: '-Z',
        label: '',
        hoverLabel: '-Z',
        dir: new THREE.Vector3(0, 0, -1),
        positive: false,
        color: '#0c4a6e',
        hoverColor: AXIS_COLORS.z,
        snapQuat: eulerToQuat(Math.PI, 0, 0),
        flipQuat: [1, 0, 0, 0],
      },
    ];

    const gizmoState = {
      size: 168,
      hoveredBackdrop: false,
      hoveredAxis: null,
      dragging: false,
      pointerId: null,
      startX: 0,
      startY: 0,
      lastX: 0,
      lastY: 0,
      moved: false,
      unsnappedQuat: [1, 0, 0, 0],
      projected: [],
    };

    const resizeGizmo = () => {
      const rect = gizmoWrapperRef.current?.getBoundingClientRect();
      gizmoState.size = Math.round(rect?.width || 168);
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      gizmoCanvas.width = gizmoState.size * dpr;
      gizmoCanvas.height = gizmoState.size * dpr;
      gizmoCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
    };
    resizeGizmo();

    const applyTrackballDrag = (qArr, dx, dy, sens = 0.013) => {
      const camRight = new THREE.Vector3(1, 0, 0).applyQuaternion(camera.quaternion).normalize();
      const camUp = new THREE.Vector3(0, 1, 0).applyQuaternion(camera.quaternion).normalize();
      const qYaw = quatFromAxisAngle([camUp.x, camUp.y, camUp.z], dx * sens);
      const qPitch = quatFromAxisAngle([camRight.x, camRight.y, camRight.z], dy * sens);
      return quatNormalize(quatMultiply(quatMultiply(qYaw, qPitch), qArr));
    };

    const hitTestGizmo = (lx, ly) => {
      for (let i = gizmoState.projected.length - 1; i >= 0; i--) {
        const item = gizmoState.projected[i];
        const dist = Math.hypot(lx - item.sx, ly - item.sy);
        if (dist <= item.r + 4) return item.axis;
      }
      return null;
    };

    const isQuatClose = (a, b) =>
      Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]) > 0.996;

    // Gizmo Pointer Events
    const onGizmoDown = (e) => {
      e.stopPropagation();
      const rect = gizmoCanvas.getBoundingClientRect();
      const x = e.clientX - rect.left;
      const y = e.clientY - rect.top;
      const c = gizmoState.size / 2;
      if (Math.hypot(x - c, y - c) > gizmoState.size * 0.49) return;

      gizmoCanvas.setPointerCapture(e.pointerId);
      gizmoState.dragging = true;
      gizmoState.pointerId = e.pointerId;
      gizmoState.startX = x;
      gizmoState.startY = y;
      gizmoState.lastX = x;
      gizmoState.lastY = y;
      gizmoState.moved = false;
      gizmoState.unsnappedQuat = [...manualQuatRef.current];
    };

    const onGizmoMove = (e) => {
      const rect = gizmoCanvas.getBoundingClientRect();
      const x = e.clientX - rect.left;
      const y = e.clientY - rect.top;
      const c = gizmoState.size / 2;
      gizmoState.hoveredBackdrop = Math.hypot(x - c, y - c) <= gizmoState.size * 0.47;

      if (gizmoState.dragging && e.pointerId === gizmoState.pointerId) {
        if (Math.hypot(x - gizmoState.startX, y - gizmoState.startY) > 5) {
          gizmoState.moved = true;
          slerpAnimRef.current.active = false;
          setGizmoDriveMode('manual');
        }
        if (gizmoState.moved) {
          const dx = x - gizmoState.lastX;
          const dy = y - gizmoState.lastY;
          gizmoState.unsnappedQuat = applyTrackballDrag(gizmoState.unsnappedQuat, dx, dy, 0.014);
          manualQuatRef.current = applySnapEuler(gizmoState.unsnappedQuat);
          setGizmoHint(
            snapDegreesRef.current
              ? `Rotating (${snapDegreesRef.current}° snap)`
              : 'Rotating freely'
          );
        }
        gizmoState.lastX = x;
        gizmoState.lastY = y;
        return;
      }

      const hit = hitTestGizmo(x, y);
      gizmoState.hoveredAxis = hit ? hit.id : null;
      if (hit) {
        setGizmoHint(
          isQuatClose(manualQuatRef.current, hit.snapQuat)
            ? `Click to flip ${hit.id} 180°`
            : `Click to snap ${hit.id} Up`
        );
      } else {
        setGizmoHint('Drag sphere · Click axis');
      }
    };

    const onGizmoUp = (e) => {
      if (!gizmoState.dragging || e.pointerId !== gizmoState.pointerId) return;
      const rect = gizmoCanvas.getBoundingClientRect();
      const x = e.clientX - rect.left;
      const y = e.clientY - rect.top;
      const wasClick = !gizmoState.moved;

      gizmoState.dragging = false;
      gizmoState.pointerId = null;
      try {
        gizmoCanvas.releasePointerCapture(e.pointerId);
        } catch {
          // The pointer may already have been released.
        }

      if (wasClick) {
        const hit = hitTestGizmo(x, y);
        if (hit) {
          const target = isQuatClose(manualQuatRef.current, hit.snapQuat)
            ? hit.flipQuat
            : hit.snapQuat;
          triggerManualSlerp(target, 300);
        }
      }
      setGizmoHint('Drag sphere · Click axis');
    };

    gizmoCanvas.addEventListener('pointerdown', onGizmoDown);
    gizmoCanvas.addEventListener('pointermove', onGizmoMove);
    gizmoCanvas.addEventListener('pointerup', onGizmoUp);
    gizmoCanvas.addEventListener('pointercancel', onGizmoUp);

    // Main Viewport Orbit / Direct Object Rotation Pointer Events
    const vpCanvas = renderer.domElement;
    const objDrag = { active: false, pointerId: null, lastX: 0, lastY: 0, unsnapped: [1, 0, 0, 0] };

    const onVpDown = (e) => {
      if (viewportModeRef.current === 'orbit') {
        orbit.dragging = true;
        orbit.lastX = e.clientX;
        orbit.lastY = e.clientY;
        vpCanvas.setPointerCapture(e.pointerId);
      } else {
        slerpAnimRef.current.active = false;
        setGizmoDriveMode('manual');
        objDrag.active = true;
        objDrag.pointerId = e.pointerId;
        objDrag.lastX = e.clientX;
        objDrag.lastY = e.clientY;
        objDrag.unsnapped = [...manualQuatRef.current];
        vpCanvas.setPointerCapture(e.pointerId);
      }
    };

    const onVpMove = (e) => {
      if (orbit.dragging) {
        const dx = e.clientX - orbit.lastX;
        const dy = e.clientY - orbit.lastY;
        orbit.lastX = e.clientX;
        orbit.lastY = e.clientY;
        orbit.theta -= dx * 0.008;
        orbit.phi = Math.min(Math.PI - 0.12, Math.max(0.12, orbit.phi - dy * 0.008));
        updateCameraFromOrbit();
      } else if (objDrag.active && e.pointerId === objDrag.pointerId) {
        const dx = e.clientX - objDrag.lastX;
        const dy = e.clientY - objDrag.lastY;
        objDrag.lastX = e.clientX;
        objDrag.lastY = e.clientY;
        objDrag.unsnapped = applyTrackballDrag(objDrag.unsnapped, dx, dy, 0.009);
        manualQuatRef.current = applySnapEuler(objDrag.unsnapped);
      }
    };

    const onVpUp = (e) => {
      orbit.dragging = false;
      if (objDrag.active && e.pointerId === objDrag.pointerId) {
        objDrag.active = false;
        objDrag.pointerId = null;
      }
      try {
        vpCanvas.releasePointerCapture(e.pointerId);
      } catch {
        // The pointer may already have been released.
      }
    };

    const onVpWheel = (e) => {
      e.preventDefault();
      orbit.radius = Math.min(13, Math.max(3.2, orbit.radius + e.deltaY * 0.004));
      updateCameraFromOrbit();
    };

    vpCanvas.addEventListener('pointerdown', onVpDown);
    vpCanvas.addEventListener('pointermove', onVpMove);
    vpCanvas.addEventListener('pointerup', onVpUp);
    vpCanvas.addEventListener('pointercancel', onVpUp);
    vpCanvas.addEventListener('wheel', onVpWheel, { passive: false });

    const onResize = () => {
      const w = mount.clientWidth || 640;
      const h = mount.clientHeight || 480;
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
      resizeGizmo();
    };
    const ro = new ResizeObserver(onResize);
    ro.observe(mount);

    // 7. 60 FPS Render Loop
    let rafId = null;
    let lastUiSync = 0;

    const animate = (now) => {
      rafId = requestAnimationFrame(animate);

      // Update SLERP animation if active
      if (slerpAnimRef.current.active) {
        const t = Math.min(1, (now - slerpAnimRef.current.startTime) / slerpAnimRef.current.duration);
        const eased = 1 - Math.pow(1 - t, 3);
        manualQuatRef.current = slerpQuat(
          slerpAnimRef.current.from,
          slerpAnimRef.current.to,
          eased
        );
        if (t >= 1) slerpAnimRef.current.active = false;
      }

      // Active board quaternion: either Manual Alignment Pose or Live Calibrated Sensor Pose
      let activeQ;
      if (gizmoDriveModeRef.current === 'live') {
        activeQ = quatNormalize(
          quatMultiply(quatInvert(tareQuatRef.current), liveRawQuatRef.current)
        );
        manualQuatRef.current = activeQ;
      } else {
        activeQ = manualQuatRef.current;
      }

      // Apply [w, x, y, z] -> Three.js Quaternion(x, y, z, w)
      pcbGroup.quaternion.set(activeQ[1], activeQ[2], activeQ[3], activeQ[0]);

      // Update Tare Ghost Wireframe
      const tq = tareQuatRef.current;
      tareGhost.quaternion.set(tq[1], tq[2], tq[3], tq[0]);
      tareGhost.visible = showTareGhostRef.current;

      // Subtle LED breathing
      ledMat.emissiveIntensity = 1.6 + Math.sin(now * 0.004) * 0.6;
      ledLight.intensity = 0.55 + Math.sin(now * 0.004) * 0.25;

      renderer.render(scene, camera);

      // Render Blender-inspired Sphere Gizmo synced to PCB orientation
      const size = gizmoState.size;
      const cx = size / 2;
      const cy = size / 2;
      const outerR = size * 0.455;
      const armLen = size * 0.325;
      const baseR = size * 0.095;

      gizmoCtx.clearRect(0, 0, size, size);
      gizmoCtx.save();
      gizmoCtx.beginPath();
      gizmoCtx.arc(cx, cy, outerR, 0, Math.PI * 2);
      if (gizmoState.dragging) {
        gizmoCtx.fillStyle = 'rgba(255, 255, 255, 0.14)';
        gizmoCtx.strokeStyle = 'rgba(255, 255, 255, 0.28)';
      } else if (gizmoState.hoveredBackdrop || gizmoState.hoveredAxis) {
        gizmoCtx.fillStyle = 'rgba(255, 255, 255, 0.085)';
        gizmoCtx.strokeStyle = 'rgba(255, 255, 255, 0.18)';
      } else {
        gizmoCtx.fillStyle = 'rgba(18, 22, 32, 0.6)';
        gizmoCtx.strokeStyle = 'rgba(255, 255, 255, 0.09)';
      }
      gizmoCtx.lineWidth = 1.25;
      gizmoCtx.fill();
      gizmoCtx.stroke();
      gizmoCtx.restore();

      const camInv = camera.quaternion.clone().invert();
      const relQuat = camInv.multiply(pcbGroup.quaternion);

      const projected = GIZMO_AXES.map((axis) => {
        const v = axis.dir.clone().applyQuaternion(relQuat);
        const depthNorm = (v.z + 1) * 0.5;
        return {
          axis,
          sx: cx + v.x * armLen,
          sy: cy - v.y * armLen,
          depth: v.z,
          depthNorm,
          r: baseR * (0.76 + depthNorm * 0.28),
        };
      });
      projected.sort((a, b) => a.depth - b.depth);
      gizmoState.projected = projected;

      projected.forEach(({ axis, sx, sy, depthNorm, r }) => {
        const isHov = gizmoState.hoveredAxis === axis.id;
        const alpha = isHov ? 1 : 0.45 + depthNorm * 0.55;

        if (axis.positive || isHov) {
          gizmoCtx.save();
          gizmoCtx.beginPath();
          gizmoCtx.moveTo(cx, cy);
          gizmoCtx.lineTo(sx, sy);
          gizmoCtx.strokeStyle = axis.color;
          gizmoCtx.globalAlpha = axis.positive ? 0.35 + depthNorm * 0.55 : 0.55;
          gizmoCtx.lineWidth = axis.positive ? 2.5 : 1.5;
          gizmoCtx.lineCap = 'round';
          gizmoCtx.stroke();
          gizmoCtx.restore();
        }

        gizmoCtx.save();
        gizmoCtx.globalAlpha = alpha;
        gizmoCtx.beginPath();
        gizmoCtx.arc(sx, sy, isHov ? r * 1.12 : r, 0, Math.PI * 2);

        if (axis.positive) {
          const grad = gizmoCtx.createRadialGradient(
            sx - r * 0.3,
            sy - r * 0.3,
            r * 0.1,
            sx,
            sy,
            r * 1.15
          );
          grad.addColorStop(0, isHov ? '#ffffff' : axis.hoverColor);
          grad.addColorStop(0.4, isHov ? axis.hoverColor : axis.color);
          grad.addColorStop(1, axis.color);
          gizmoCtx.fillStyle = grad;
          gizmoCtx.fill();
          if (isHov) {
            gizmoCtx.strokeStyle = '#ffffff';
            gizmoCtx.lineWidth = 1.75;
            gizmoCtx.stroke();
          }
        } else {
          gizmoCtx.fillStyle = isHov ? axis.hoverColor : 'rgba(15, 17, 23, 0.8)';
          gizmoCtx.fill();
          gizmoCtx.strokeStyle = isHov ? '#ffffff' : axis.hoverColor;
          gizmoCtx.lineWidth = 1.8;
          gizmoCtx.stroke();
        }

        const label = axis.positive ? axis.label : isHov ? axis.hoverLabel : '';
        if (label) {
          gizmoCtx.fillStyle = axis.positive ? '#0b0e14' : '#ffffff';
          gizmoCtx.font = `700 ${Math.round(size * (label.length > 1 ? 0.062 : 0.072))}px Inter, sans-serif`;
          gizmoCtx.textAlign = 'center';
          gizmoCtx.textBaseline = 'middle';
          gizmoCtx.fillText(label, sx, sy + 0.5);
        }
        gizmoCtx.restore();
      });

      // Throttle React numeric telemetry readout to ~15 FPS
      if (now - lastUiSync > 65) {
        lastUiSync = now;
        setReadoutQuat([...activeQ]);
        setReadoutEuler(quatToEulerZYX(activeQ));
      }
    };

    rafId = requestAnimationFrame(animate);

    return () => {
      cancelAnimationFrame(rafId);
      ro.disconnect();
      gizmoCanvas.removeEventListener('pointerdown', onGizmoDown);
      gizmoCanvas.removeEventListener('pointermove', onGizmoMove);
      gizmoCanvas.removeEventListener('pointerup', onGizmoUp);
      gizmoCanvas.removeEventListener('pointercancel', onGizmoUp);
      vpCanvas.removeEventListener('pointerdown', onVpDown);
      vpCanvas.removeEventListener('pointermove', onVpMove);
      vpCanvas.removeEventListener('pointerup', onVpUp);
      vpCanvas.removeEventListener('pointercancel', onVpUp);
      vpCanvas.removeEventListener('wheel', onVpWheel);
      renderer.dispose();
    };
  }, [threeReady, applySnapEuler, triggerManualSlerp]);

  const handleLocalStep = (axisIdx, deg) => {
    const axisVec = axisIdx === 0 ? [1, 0, 0] : axisIdx === 1 ? [0, 1, 0] : [0, 0, 1];
    const base = slerpAnimRef.current.active ? slerpAnimRef.current.to : manualQuatRef.current;
    const stepQ = quatFromAxisAngle(axisVec, deg * DEG_TO_RAD);
    triggerManualSlerp(quatMultiply(base, stepQ), 260);
  };

  const handleSaveCalibration = () => {
    const offsetQ =
      gizmoDriveMode === 'manual' ? [...manualQuatRef.current] : [...tareQuat];
    const name = profileName.trim() || `Mount_Cal_${new Date().toLocaleTimeString([], { hour12: false })}`;
    onSaveProfile({
      name,
      q_offset_wxyz: offsetQ.map((v) => Number(v.toFixed(6))),
      euler_deg: {
        roll: Number((quatToEulerZYX(offsetQ).roll * RAD_TO_DEG).toFixed(2)),
        pitch: Number((quatToEulerZYX(offsetQ).pitch * RAD_TO_DEG).toFixed(2)),
        yaw: Number((quatToEulerZYX(offsetQ).yaw * RAD_TO_DEG).toFixed(2)),
      },
    });
    setProfileName('');
  };

  return (
    <div className="flex flex-col lg:flex-row w-full h-[calc(100vh-108px)] min-h-[560px] overflow-hidden">
      {/* Left/Main 3D Viewport */}
      <div className="relative flex-1 h-[54vh] lg:h-full bg-[#0f1117] overflow-hidden">
        <div ref={threeMountRef} className="w-full h-full" />

        {/* Top-Left Viewport Mode & Gizmo Target Controls */}
        <div className="pointer-events-none absolute top-3 left-3 sm:top-4 sm:left-4 z-20 flex flex-col gap-2">
          <div className="pointer-events-auto inline-flex items-center p-1 bg-[#141822]/90 backdrop-blur-xl border border-white/10 rounded-xl shadow-lg w-fit">
            <button
              type="button"
              onClick={() => setViewportMode('orbit')}
              className={`px-2.5 py-1.5 text-[11px] font-medium rounded-lg transition ${
                viewportMode === 'orbit'
                  ? 'bg-white/12 text-white shadow-sm'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              Orbit Camera
            </button>
            <button
              type="button"
              onClick={() => setViewportMode('object')}
              className={`px-2.5 py-1.5 text-[11px] font-medium rounded-lg transition ${
                viewportMode === 'object'
                  ? 'bg-white/12 text-white shadow-sm'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              Rotate IMU
            </button>
          </div>

          <div className="pointer-events-auto inline-flex items-center p-1 bg-[#141822]/90 backdrop-blur-xl border border-white/10 rounded-xl shadow-lg w-fit">
            <button
              type="button"
              onClick={() => setGizmoDriveMode('manual')}
              className={`px-2.5 py-1 text-[11px] font-medium rounded-lg transition ${
                gizmoDriveMode === 'manual'
                  ? 'bg-emerald-500/20 text-emerald-200 border border-emerald-400/30'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              Manual Gizmo Pose
            </button>
            <button
              type="button"
              onClick={() => setGizmoDriveMode('live')}
              className={`px-2.5 py-1 text-[11px] font-medium rounded-lg transition ${
                gizmoDriveMode === 'live'
                  ? 'bg-sky-500/20 text-sky-200 border border-sky-400/30'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              Live Sensor Stream
            </button>
          </div>
        </div>

        {/* Top-Right Blender-Inspired Orientation Sphere Gizmo */}
        <div className="absolute top-3 right-3 sm:top-4 sm:right-4 z-20 flex flex-col items-center">
          <div
            ref={gizmoWrapperRef}
            className="w-[144px] h-[144px] sm:w-[168px] sm:h-[168px] rounded-full cursor-grab active:cursor-grabbing"
            title="Click an axis sphere to snap, click again to flip 180°, or drag to rotate freely"
          >
            <canvas ref={gizmoCanvasRef} className="w-full h-full rounded-full block" />
          </div>
          <div className="mt-1 px-2.5 py-0.5 rounded-full bg-[#141822]/90 backdrop-blur-md border border-white/10 text-[10px] font-medium text-slate-300 shadow">
            {gizmoHint}
          </div>
        </div>

        {/* Bottom-Left Z-Up Coordinate Legend */}
        <div className="pointer-events-none hidden sm:flex absolute bottom-4 left-4 z-10 items-center gap-3 px-3 py-1.5 rounded-xl bg-[#141822]/80 backdrop-blur-md border border-white/10 text-[11px] text-slate-300">
          <span className="flex items-center gap-1.5">
            <span className="w-2 h-2 rounded-full" style={{ backgroundColor: AXIS_COLORS.x }} />
            +X Forward
          </span>
          <span className="flex items-center gap-1.5">
            <span className="w-2 h-2 rounded-full" style={{ backgroundColor: AXIS_COLORS.y }} />
            +Y Lateral
          </span>
          <span className="flex items-center gap-1.5">
            <span className="w-2 h-2 rounded-full" style={{ backgroundColor: AXIS_COLORS.z }} />
            +Z Up (Flat at 0°)
          </span>
        </div>
      </div>

      {/* Right Alignment & Calibration Sidebar */}
      <aside className="w-full lg:w-[360px] h-[46vh] lg:h-full bg-[#141822]/95 border-t lg:border-t-0 lg:border-l border-white/10 flex flex-col overflow-hidden">
        <div className="flex items-center justify-between px-4 py-3 border-b border-white/10 shrink-0">
          <span className="text-xs font-semibold uppercase tracking-wider text-slate-200">
            3D Alignment & Calibration
          </span>
          <button
            type="button"
            onClick={() => triggerManualSlerp([1, 0, 0, 0], 300)}
            className="px-2.5 py-1 rounded-lg bg-white/5 hover:bg-white/10 border border-white/10 text-[11px] font-medium text-slate-300 hover:text-white transition"
          >
            Reset Identity
          </button>
        </div>

        <div className="flex-1 overflow-y-auto p-4 space-y-4">
          {/* Live Orientation & Quaternion Readout */}
          <section className="rounded-xl bg-white/[0.03] border border-white/10 p-3 space-y-2.5">
            <div className="grid grid-cols-3 gap-1.5 font-mono text-center tabular-nums">
              <div className="rounded-lg bg-[#0f1117] p-2">
                <span className="text-[10px] block" style={{ color: AXIS_COLORS.x }}>Roll (X)</span>
                <span className="text-sm font-semibold text-white">
                  {(readoutEuler.roll * RAD_TO_DEG).toFixed(1)}°
                </span>
              </div>
              <div className="rounded-lg bg-[#0f1117] p-2">
                <span className="text-[10px] block" style={{ color: AXIS_COLORS.y }}>Pitch (Y)</span>
                <span className="text-sm font-semibold text-white">
                  {(readoutEuler.pitch * RAD_TO_DEG).toFixed(1)}°
                </span>
              </div>
              <div className="rounded-lg bg-[#0f1117] p-2">
                <span className="text-[10px] block" style={{ color: AXIS_COLORS.z }}>Yaw (Z)</span>
                <span className="text-sm font-semibold text-white">
                  {(readoutEuler.yaw * RAD_TO_DEG).toFixed(1)}°
                </span>
              </div>
            </div>

            <div className="grid grid-cols-4 gap-1.5 font-mono text-[11px] text-center tabular-nums">
              {['w', 'x', 'y', 'z'].map((k, idx) => (
                <div key={k} className="rounded bg-[#0f1117] py-1">
                  <span className="text-[9px] text-slate-500 block">{k}</span>
                  <span className="text-slate-200">{readoutQuat[idx].toFixed(3)}</span>
                </div>
              ))}
            </div>
          </section>

          {/* Quick ±90° Local Mounting Steps */}
          <section className="rounded-xl bg-white/[0.03] border border-white/10 p-3 space-y-2">
            <div className="flex items-center justify-between">
              <span className="text-[11px] font-semibold uppercase tracking-wider text-slate-400">
                ±90° Local Mounting Steps
              </span>
              <span className="text-[10px] text-slate-500">SLERP</span>
            </div>
            {[
              { label: 'X Roll', idx: 0, color: AXIS_COLORS.x },
              { label: 'Y Pitch', idx: 1, color: AXIS_COLORS.y },
              { label: 'Z Yaw', idx: 2, color: AXIS_COLORS.z },
            ].map((row) => (
              <div key={row.label} className="grid grid-cols-[1fr_auto_1fr] items-center gap-2">
                <button
                  type="button"
                  onClick={() => handleLocalStep(row.idx, -90)}
                  className="py-1.5 rounded-lg bg-white/5 hover:bg-white/12 border border-white/10 text-xs font-mono text-slate-200 transition"
                >
                  -90°
                </button>
                <span
                  className="text-[11px] font-semibold w-14 text-center"
                  style={{ color: row.color }}
                >
                  {row.label}
                </span>
                <button
                  type="button"
                  onClick={() => handleLocalStep(row.idx, 90)}
                  className="py-1.5 rounded-lg bg-white/5 hover:bg-white/12 border border-white/10 text-xs font-mono text-slate-200 transition"
                >
                  +90°
                </button>
              </div>
            ))}
          </section>

          {/* Drag Angle Snap Mode */}
          <section className="rounded-xl bg-white/[0.03] border border-white/10 p-3 space-y-2">
            <span className="text-[11px] font-semibold uppercase tracking-wider text-slate-400 block">
              Trackball Drag Snap
            </span>
            <div className="grid grid-cols-3 gap-1.5 p-1 rounded-lg bg-[#0f1117] border border-white/5">
              {[0, 15, 45].map((deg) => (
                <button
                  key={deg}
                  type="button"
                  onClick={() => setSnapDegrees(deg)}
                  className={`py-1 rounded text-xs font-medium transition ${
                    snapDegrees === deg
                      ? 'bg-white/12 text-white'
                      : 'text-slate-400 hover:text-slate-200'
                  }`}
                >
                  {deg === 0 ? 'Free' : `${deg}° Snap`}
                </button>
              ))}
            </div>
          </section>

          {/* Tare / Zero Offset Calibration */}
          <section className="rounded-xl bg-white/[0.03] border border-white/10 p-3 space-y-2.5">
            <div className="flex items-center justify-between">
              <span className="text-[11px] font-semibold uppercase tracking-wider text-slate-400">
                Tare / Zero Offset
              </span>
              <button
                type="button"
                onClick={() => setShowTareGhost((v) => !v)}
                className="flex items-center gap-1 text-[10px] text-violet-300 hover:text-violet-200"
              >
                {showTareGhost ? <Eye className="w-3 h-3" /> : <EyeOff className="w-3 h-3" />}
                <span>Ghost Wireframe</span>
              </button>
            </div>

            <div className="flex gap-2">
              <button
                type="button"
                onClick={() => {
                  const targetOffset =
                    gizmoDriveMode === 'manual' ? manualQuatRef.current : rawQuat;
                  onSetTare(targetOffset);
                }}
                className="flex-1 py-2 px-3 rounded-lg bg-violet-500/20 hover:bg-violet-500/30 border border-violet-400/35 text-violet-200 text-xs font-medium transition"
              >
                Set Tare Offset (q_cal = q_off⁻¹·q)
              </button>
              <button
                type="button"
                onClick={onClearTare}
                className="px-2.5 py-2 rounded-lg bg-white/5 hover:bg-rose-500/20 border border-white/10 text-xs text-slate-300 transition"
              >
                Clear
              </button>
            </div>

            <div className="text-[10px] font-mono text-slate-400 bg-[#0f1117] px-2.5 py-1.5 rounded-lg tabular-nums">
              q_offset: [{tareQuat.map((v) => v.toFixed(3)).join(', ')}]
            </div>
          </section>

          {/* Save Calibration Profile to MongoDB API */}
          <section className="rounded-xl bg-white/[0.03] border border-white/10 p-3 space-y-2.5">
            <span className="text-[11px] font-semibold uppercase tracking-wider text-slate-400 block">
              MongoDB Calibration Profiles
            </span>
            <div className="flex gap-1.5">
              <input
                type="text"
                value={profileName}
                onChange={(e) => setProfileName(e.target.value)}
                placeholder="Profile name (e.g. Drone_45deg)"
                className="flex-1 min-w-0 px-2.5 py-1.5 rounded-lg bg-[#0f1117] border border-white/12 text-xs text-slate-200 focus:outline-none focus:border-emerald-400/50"
              />
              <button
                type="button"
                onClick={handleSaveCalibration}
                className="flex items-center gap-1 px-3 py-1.5 rounded-lg bg-emerald-500/20 hover:bg-emerald-500/30 border border-emerald-400/35 text-emerald-200 text-xs font-medium transition shrink-0"
              >
                <Save className="w-3.5 h-3.5" />
                <span>Save</span>
              </button>
            </div>

            {calibrationProfiles.length > 0 && (
              <div className="space-y-1.5 max-h-36 overflow-y-auto pt-1">
                {calibrationProfiles.map((prof) => (
                  <div
                    key={prof._id}
                    className="flex items-center justify-between gap-2 px-2.5 py-1.5 rounded-lg bg-[#0f1117] border border-white/5 text-xs"
                  >
                    <div className="min-w-0">
                      <div className="font-medium text-slate-200 truncate">{prof.name}</div>
                      <div className="text-[10px] font-mono text-slate-500 truncate">
                        [{prof.q_offset_wxyz.map((n) => n.toFixed(2)).join(', ')}]
                      </div>
                    </div>
                    <div className="flex items-center gap-1 shrink-0">
                      <button
                        type="button"
                        onClick={() => {
                          onApplyProfile(prof);
                          triggerManualSlerp(prof.q_offset_wxyz, 300);
                        }}
                        className="px-2 py-1 rounded bg-sky-500/20 hover:bg-sky-500/30 text-sky-200 text-[10px] font-medium"
                      >
                        Apply
                      </button>
                      <button
                        type="button"
                        onClick={() => onDeleteProfile(prof._id)}
                        className="p-1 rounded hover:bg-rose-500/20 text-slate-400 hover:text-rose-300"
                        title="Delete Profile"
                      >
                        <Trash2 className="w-3 h-3" />
                      </button>
                    </div>
                  </div>
                ))}
              </div>
            )}
          </section>
        </div>
      </aside>
    </div>
  );
}

// ============================================================================
// 8. TAB 3 — KALMAN LAB (2D HEADING-FRAME EKF WITH JOSEPH COVARIANCE UPDATE)
// ============================================================================

function KalmanLabTab({
  ekfRef,
  gpsSigma,
  onGpsSigmaChange,
  processNoiseQ,
  onProcessNoiseQChange,
  onResetEkf,
}) {
  const canvasRef = useRef(null);
  const containerRef = useRef(null);
  const [metrics, setMetrics] = useState({
    ekfRmse: 0,
    gpsRmse: 0,
    residual: 0,
    traceP: 0,
    stateX: [0, 0, 0, 0, 0],
  });

  useEffect(() => {
    let rafId = null;
    let lastDraw = 0;

    const renderTrajectory = (now) => {
      rafId = requestAnimationFrame(renderTrajectory);
      if (now - lastDraw < 33) return;
      lastDraw = now;

      const ekf = ekfRef.current;
      const canvas = canvasRef.current;
      const container = containerRef.current;
      if (!ekf || !canvas || !container) return;

      const rect = container.getBoundingClientRect();
      const width = Math.max(280, Math.floor(rect.width));
      const height = Math.max(320, Math.floor(rect.height));
      const dpr = Math.min(window.devicePixelRatio || 1, 2);

      if (canvas.width !== width * dpr || canvas.height !== height * dpr) {
        canvas.width = width * dpr;
        canvas.height = height * dpr;
      }

      const ctx = canvas.getContext('2d');
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, width, height);

      const hist = ekf.history;
      if (hist.length < 2) {
        ctx.fillStyle = '#64748b';
        ctx.font = '13px Inter, sans-serif';
        ctx.textAlign = 'center';
        ctx.fillText('Accumulating heading-frame EKF states...', width / 2, height / 2);
        return;
      }

      // Compute auto-fit bounding box across Truth, GPS, and EKF Estimate
      let minX = Infinity;
      let maxX = -Infinity;
      let minY = Infinity;
      let maxY = -Infinity;
      hist.forEach((pt) => {
        minX = Math.min(minX, pt.truthX, pt.gpsX, pt.estX);
        maxX = Math.max(maxX, pt.truthX, pt.gpsX, pt.estX);
        minY = Math.min(minY, pt.truthY, pt.gpsY, pt.estY);
        maxY = Math.max(maxY, pt.truthY, pt.gpsY, pt.estY);
      });

      const pad = 42;
      const spanX = Math.max(6, maxX - minX);
      const spanY = Math.max(6, maxY - minY);
      const scale = Math.min((width - pad * 2) / spanX, (height - pad * 2) / spanY);
      const midX = (minX + maxX) / 2;
      const midY = (minY + maxY) / 2;

      const toPx = (wx) => width / 2 + (wx - midX) * scale;
      const toPy = (wy) => height / 2 - (wy - midY) * scale;

      // Subtle metric grid
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.05)';
      ctx.lineWidth = 1;
      const gridStepPx = Math.max(28, scale * 2);
      for (let gx = (width / 2) % gridStepPx; gx < width; gx += gridStepPx) {
        ctx.beginPath();
        ctx.moveTo(gx, 0);
        ctx.lineTo(gx, height);
        ctx.stroke();
      }
      for (let gy = (height / 2) % gridStepPx; gy < height; gy += gridStepPx) {
        ctx.beginPath();
        ctx.moveTo(0, gy);
        ctx.lineTo(width, gy);
        ctx.stroke();
      }

      // 1. Noisy GPS Scatter & Faint Connecting Line (Coral Red)
      ctx.strokeStyle = 'rgba(244, 63, 94, 0.25)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      hist.forEach((pt, idx) => {
        const x = toPx(pt.gpsX);
        const y = toPy(pt.gpsY);
        if (idx === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();

      ctx.fillStyle = 'rgba(244, 63, 94, 0.65)';
      hist.forEach((pt) => {
        ctx.beginPath();
        ctx.arc(toPx(pt.gpsX), toPy(pt.gpsY), 2.5, 0, Math.PI * 2);
        ctx.fill();
      });

      // 2. Ground Truth Trajectory (Emerald Dashed)
      ctx.strokeStyle = AXIS_COLORS.y;
      ctx.lineWidth = 2;
      ctx.setLineDash([6, 4]);
      ctx.beginPath();
      hist.forEach((pt, idx) => {
        const x = toPx(pt.truthX);
        const y = toPy(pt.truthY);
        if (idx === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();
      ctx.setLineDash([]);

      // 3. EKF Fused Estimate Trajectory (Sky Blue Solid)
      ctx.strokeStyle = AXIS_COLORS.z;
      ctx.lineWidth = 2.75;
      ctx.beginPath();
      hist.forEach((pt, idx) => {
        const x = toPx(pt.estX);
        const y = toPy(pt.estY);
        if (idx === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();

      // Current EKF Pose Marker + Heading Vector
      const curX = toPx(ekf.x[0]);
      const curY = toPy(ekf.x[1]);
      const psi = ekf.x[4];

      ctx.fillStyle = AXIS_COLORS.z;
      ctx.beginPath();
      ctx.arc(curX, curY, 5.5, 0, Math.PI * 2);
      ctx.fill();

      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(curX, curY);
      ctx.lineTo(curX + Math.cos(psi) * 18, curY - Math.sin(psi) * 18);
      ctx.stroke();

      // Update summary metrics
      const n = Math.max(1, ekf.rmseSamples);
      const traceP = ekf.P[0] + ekf.P[6] + ekf.P[12] + ekf.P[18] + ekf.P[24];
      setMetrics({
        ekfRmse: Math.sqrt(ekf.rmseSumSq / n),
        gpsRmse: Math.sqrt(ekf.gpsRmseSumSq / n),
        residual: ekf.lastResidual,
        traceP,
        stateX: [...ekf.x],
      });
    };

    rafId = requestAnimationFrame(renderTrajectory);
    return () => cancelAnimationFrame(rafId);
  }, [ekfRef]);

  return (
    <div className="p-4 sm:p-5 space-y-4 max-w-[1680px] mx-auto">
      {/* Top Info & Simulation Notice Header */}
      <div className="flex flex-wrap items-center justify-between gap-3 px-4 py-3 rounded-xl bg-[#141822]/90 border border-white/10">
        <div className="flex flex-wrap items-center gap-2.5">
          <span className="px-2.5 py-1 rounded-full bg-violet-500/20 border border-violet-400/35 text-violet-200 text-xs font-semibold">
            Synthetic GPS + Ground-Truth Simulation
          </span>
          <span className="text-xs text-slate-400">
            5-State EKF <code className="font-mono text-slate-300">[px, py, vx, vy, ψ]</code> with heading-rotated linear accel & Joseph-form covariance update
          </span>
        </div>

        <button
          type="button"
          onClick={onResetEkf}
          className="flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-white/8 hover:bg-white/14 border border-white/12 text-xs font-medium text-white transition"
        >
          <RotateCcw className="w-3.5 h-3.5" />
          <span>Reset EKF State</span>
        </button>
      </div>

      {/* Main Grid: Trajectory Canvas + EKF Tuning & Telemetry */}
      <div className="grid grid-cols-1 lg:grid-cols-[1fr_360px] gap-4">
        {/* 2D Trajectory Plot */}
        <div className="rounded-xl bg-[#141822]/90 border border-white/10 p-4 flex flex-col gap-3 shadow-lg">
          <div className="flex flex-wrap items-center justify-between gap-2">
            <h3 className="text-xs font-semibold uppercase tracking-wider text-slate-200">
              2D Navigation Trajectory (North-East Frame)
            </h3>
            <div className="flex flex-wrap items-center gap-4 text-xs">
              <span className="flex items-center gap-1.5 text-slate-300">
                <span className="w-3 h-0.5 border-t-2 border-dashed" style={{ borderColor: AXIS_COLORS.y }} />
                Ground Truth
              </span>
              <span className="flex items-center gap-1.5 text-slate-300">
                <span className="w-2.5 h-2.5 rounded-full" style={{ backgroundColor: AXIS_COLORS.x }} />
                Noisy GPS (σ={gpsSigma.toFixed(1)}m)
              </span>
              <span className="flex items-center gap-1.5 text-slate-300">
                <span className="w-3 h-1 rounded" style={{ backgroundColor: AXIS_COLORS.z }} />
                EKF Estimate
              </span>
            </div>
          </div>

          <div ref={containerRef} className="w-full h-[430px] rounded-xl bg-[#0f1117] border border-white/5 overflow-hidden">
            <canvas ref={canvasRef} className="w-full h-full block" />
          </div>
        </div>

        {/* EKF Parameters & Performance Metrics */}
        <div className="space-y-4">
          {/* Metrics Card */}
          <div className="rounded-xl bg-[#141822]/90 border border-white/10 p-4 space-y-3 shadow-lg">
            <h4 className="text-xs font-semibold uppercase tracking-wider text-slate-400">
              Filter Accuracy & Covariance
            </h4>

            <div className="grid grid-cols-2 gap-2.5 font-mono tabular-nums">
              <div className="rounded-lg bg-[#0f1117] border border-sky-400/20 p-2.5">
                <span className="text-[10px] text-sky-300 block">EKF Position RMSE</span>
                <span className="text-lg font-bold text-white">{metrics.ekfRmse.toFixed(2)} m</span>
              </div>
              <div className="rounded-lg bg-[#0f1117] border border-rose-400/20 p-2.5">
                <span className="text-[10px] text-rose-300 block">Raw GPS RMSE</span>
                <span className="text-lg font-bold text-slate-300">{metrics.gpsRmse.toFixed(2)} m</span>
              </div>
              <div className="rounded-lg bg-[#0f1117] p-2.5">
                <span className="text-[10px] text-slate-400 block">Innovation ||y||</span>
                <span className="text-sm font-semibold text-white">{metrics.residual.toFixed(2)} m</span>
              </div>
              <div className="rounded-lg bg-[#0f1117] p-2.5">
                <span className="text-[10px] text-slate-400 block">Covariance tr(P)</span>
                <span className="text-sm font-semibold text-emerald-300">{metrics.traceP.toFixed(3)}</span>
              </div>
            </div>

            <div className="rounded-lg bg-[#0f1117] p-2.5 font-mono text-[11px] text-slate-300 space-y-1 tabular-nums">
              <div className="flex justify-between">
                <span className="text-slate-500">Est Pos (px, py):</span>
                <span>
                  ({metrics.stateX[0].toFixed(1)}, {metrics.stateX[1].toFixed(1)}) m
                </span>
              </div>
              <div className="flex justify-between">
                <span className="text-slate-500">Est Vel (vx, vy):</span>
                <span>
                  ({metrics.stateX[2].toFixed(2)}, {metrics.stateX[3].toFixed(2)}) m/s
                </span>
              </div>
              <div className="flex justify-between">
                <span className="text-slate-500">Est Heading (ψ):</span>
                <span>{(metrics.stateX[4] * RAD_TO_DEG).toFixed(1)}°</span>
              </div>
            </div>
          </div>

          {/* Interactive Noise Sliders */}
          <div className="rounded-xl bg-[#141822]/90 border border-white/10 p-4 space-y-4 shadow-lg">
            <h4 className="text-xs font-semibold uppercase tracking-wider text-slate-400">
              Noise Covariance Tuning
            </h4>

            <div className="space-y-1.5">
              <div className="flex justify-between text-xs">
                <span className="text-slate-300 font-medium">GPS Noise σ (m)</span>
                <span className="font-mono text-sky-300">
                  σ = {gpsSigma.toFixed(1)} m → R = {(gpsSigma * gpsSigma).toFixed(2)} m²
                </span>
              </div>
              <input
                type="range"
                min="0.2"
                max="8.0"
                step="0.2"
                value={gpsSigma}
                onChange={(e) => onGpsSigmaChange(parseFloat(e.target.value))}
                className="w-full accent-sky-400 cursor-pointer"
              />
            </div>

            <div className="space-y-1.5">
              <div className="flex justify-between text-xs">
                <span className="text-slate-300 font-medium">IMU Process Noise Q</span>
                <span className="font-mono text-emerald-300">{processNoiseQ.toFixed(2)}</span>
              </div>
              <input
                type="range"
                min="0.05"
                max="2.5"
                step="0.05"
                value={processNoiseQ}
                onChange={(e) => onProcessNoiseQChange(parseFloat(e.target.value))}
                className="w-full accent-emerald-400 cursor-pointer"
              />
            </div>

            <div className="rounded-lg bg-[#0f1117] border border-white/5 p-2.5 text-[11px] font-mono text-slate-400 leading-relaxed">
              P_k|k = (I - K·H)·P·(I - K·H)ᵀ + K·R·Kᵀ
            </div>
          </div>
        </div>
      </div>
    </div>
  );
}

// ============================================================================
// 9. TAB 4 — MONGODB RECORDINGS BROWSER & DOWNLOAD MANAGER
// ============================================================================

function RecordingsTab({
  recordings,
  isRecording,
  recordElapsedSec,
  recordSampleCount,
  sessionNameInput,
  onSessionNameChange,
  selectedChannels,
  onToggleChannel,
  onToggleRecord,
  onLoadIntoReplay,
  onDeleteRecording,
  mongoConnected,
  showToast,
}) {
  const [searchQuery, setSearchQuery] = useState('');
  const [sourceFilter, setSourceFilter] = useState('All');
  const [confirmDeleteId, setConfirmDeleteId] = useState(null);

  const filtered = useMemo(() => {
    return recordings.filter((rec) => {
      const matchesSource = sourceFilter === 'All' || rec.source === sourceFilter;
      const matchesSearch =
        !searchQuery.trim() ||
        rec.name.toLowerCase().includes(searchQuery.toLowerCase()) ||
        rec.source.toLowerCase().includes(searchQuery.toLowerCase());
      return matchesSource && matchesSearch;
    });
  }, [recordings, searchQuery, sourceFilter]);

  const triggerFileDownload = (content, filename, mimeType) => {
    const blob = new Blob([content], { type: mimeType });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    URL.revokeObjectURL(url);
  };

  const handleDownloadCsv = (rec) => {
    const ch = rec.channels || ALL_CHANNELS.map((c) => c.id);
    const headers = ['time_s'];
    if (ch.includes('accel')) headers.push('accel_x_ms2', 'accel_y_ms2', 'accel_z_ms2');
    if (ch.includes('linear_accel')) headers.push('lin_accel_x_ms2', 'lin_accel_y_ms2', 'lin_accel_z_ms2');
    if (ch.includes('gravity')) headers.push('gravity_x_ms2', 'gravity_y_ms2', 'gravity_z_ms2');
    if (ch.includes('gyro')) headers.push('gyro_x_rads', 'gyro_y_rads', 'gyro_z_rads');
    if (ch.includes('orientation')) headers.push('roll_deg', 'pitch_deg', 'yaw_deg');
    if (ch.includes('quaternion')) headers.push('qw', 'qx', 'qy', 'qz');

    const rows = [headers.join(',')];
    (rec.samples || []).forEach((s) => {
      const row = [s.t.toFixed(4)];
      if (ch.includes('accel')) row.push(...s.accel.map((v) => v.toFixed(6)));
      if (ch.includes('linear_accel')) row.push(...s.linear_accel.map((v) => v.toFixed(6)));
      if (ch.includes('gravity')) row.push(...s.gravity.map((v) => v.toFixed(6)));
      if (ch.includes('gyro')) row.push(...s.gyro.map((v) => v.toFixed(6)));
      if (ch.includes('orientation')) {
        row.push(
          (s.orientation.roll * RAD_TO_DEG).toFixed(4),
          (s.orientation.pitch * RAD_TO_DEG).toFixed(4),
          (s.orientation.yaw * RAD_TO_DEG).toFixed(4)
        );
      }
      if (ch.includes('quaternion')) row.push(...s.quaternion.map((v) => v.toFixed(6)));
      rows.push(row.join(','));
    });

    const safeName = rec.name.replace(/[^a-zA-Z0-9_-]/g, '_');
    triggerFileDownload(rows.join('\n'), `${safeName}.csv`, 'text/csv;charset=utf-8;');
    showToast(`Downloaded ${safeName}.csv (${rec.sampleCount} samples)`);
  };

  const handleDownloadJson = (rec) => {
    const safeName = rec.name.replace(/[^a-zA-Z0-9_-]/g, '_');
    triggerFileDownload(
      JSON.stringify(rec, null, 2),
      `${safeName}.json`,
      'application/json;charset=utf-8;'
    );
    showToast(`Downloaded ${safeName}.json`);
  };

  return (
    <div className="p-4 sm:p-5 space-y-4 max-w-[1680px] mx-auto">
      {/* 1. Recording Configuration & Capture Bar */}
      <div className="rounded-xl bg-[#141822]/90 border border-white/10 p-4 space-y-3 shadow-lg">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <div className="flex items-center gap-2">
            <Database className="w-4 h-4 text-emerald-400" />
            <h3 className="text-xs font-semibold uppercase tracking-wider text-slate-200">
              New Telemetry Recording Session
            </h3>
          </div>
          <span className="px-2.5 py-0.5 rounded-full bg-white/5 border border-white/10 text-[11px] font-mono text-slate-400">
            Endpoint: POST /api/recordings ({mongoConnected ? 'MongoDB Online' : 'Local Sync Ready'})
          </span>
        </div>

        <div className="flex flex-col lg:flex-row lg:items-center gap-3">
          <input
            type="text"
            value={sessionNameInput}
            onChange={(e) => onSessionNameChange(e.target.value)}
            placeholder="Session name (auto-named if blank)..."
            disabled={isRecording}
            className="px-3 py-2 rounded-lg bg-[#0f1117] border border-white/12 text-xs text-slate-200 focus:outline-none focus:border-emerald-400/50 lg:w-72 disabled:opacity-60"
          />

          {/* Channel Checkboxes */}
          <div className="flex flex-wrap items-center gap-2 flex-1">
            {ALL_CHANNELS.map((ch) => {
              const checked = selectedChannels.includes(ch.id);
              return (
                <label
                  key={ch.id}
                  className={`flex items-center gap-1.5 px-2.5 py-1.5 rounded-lg border text-xs cursor-pointer transition select-none ${
                    checked
                      ? 'bg-emerald-500/15 border-emerald-400/35 text-emerald-200'
                      : 'bg-[#0f1117] border-white/10 text-slate-400 hover:text-slate-200'
                  }`}
                >
                  <input
                    type="checkbox"
                    checked={checked}
                    disabled={isRecording}
                    onChange={() => onToggleChannel(ch.id)}
                    className="accent-emerald-400"
                  />
                  <span>{ch.label}</span>
                </label>
              );
            })}
          </div>

          <button
            type="button"
            onClick={onToggleRecord}
            className={`flex items-center justify-center gap-2 px-4 py-2 rounded-xl font-medium text-xs border transition shrink-0 ${
              isRecording
                ? 'bg-rose-500/25 hover:bg-rose-500/35 border-rose-400/50 text-rose-100'
                : 'bg-emerald-500/20 hover:bg-emerald-500/30 border-emerald-400/40 text-emerald-200'
            }`}
          >
            {isRecording ? (
              <>
                <Square className="w-3.5 h-3.5 fill-rose-400 text-rose-400 animate-pulse" />
                <span>
                  Stop & Save ({formatDuration(recordElapsedSec)} · {recordSampleCount} smp)
                </span>
              </>
            ) : (
              <>
                <span className="w-2.5 h-2.5 rounded-full bg-rose-500" />
                <span>Start Recording (R)</span>
              </>
            )}
          </button>
        </div>
      </div>

      {/* 2. Search & Source Filter Bar */}
      <div className="flex flex-wrap items-center justify-between gap-3">
        <div className="relative flex-1 min-w-[240px] max-w-md">
          <Search className="w-4 h-4 text-slate-400 absolute left-3 top-1/2 -translate-y-1/2 pointer-events-none" />
          <input
            type="text"
            value={searchQuery}
            onChange={(e) => setSearchQuery(e.target.value)}
            placeholder="Search MongoDB recordings by session name or source..."
            className="w-full pl-9 pr-3 py-2 rounded-xl bg-[#141822] border border-white/10 text-xs text-slate-200 focus:outline-none focus:border-sky-400/50"
          />
        </div>

        <div className="flex flex-wrap items-center gap-1.5 bg-[#141822] border border-white/10 rounded-xl p-1">
          {['All', 'Phyphox (Wi-Fi)', 'Physics Simulator', 'CSV Replay'].map((src) => (
            <button
              key={src}
              type="button"
              onClick={() => setSourceFilter(src)}
              className={`px-2.5 py-1 rounded-lg text-xs font-medium transition ${
                sourceFilter === src
                  ? 'bg-white/12 text-white'
                  : 'text-slate-400 hover:text-slate-200'
              }`}
            >
              {src}
            </button>
          ))}
        </div>
      </div>

      {/* 3. Recordings Collection Cards */}
      <div className="grid grid-cols-1 gap-3">
        {filtered.length === 0 ? (
          <div className="rounded-xl bg-[#141822]/90 border border-white/10 p-8 text-center text-slate-400 text-sm">
            No recordings match the current filter. Start a new recording above or clear your search.
          </div>
        ) : (
          filtered.map((rec) => (
            <div
              key={rec._id}
              className="rounded-xl bg-[#141822]/90 border border-white/10 hover:border-white/20 p-4 flex flex-col lg:flex-row lg:items-center justify-between gap-4 transition shadow-md"
            >
              <div className="space-y-1.5 min-w-0">
                <div className="flex flex-wrap items-center gap-2">
                  <span className="text-sm font-semibold text-white truncate">{rec.name}</span>
                  <span className="px-2 py-0.5 rounded-md bg-sky-500/15 border border-sky-400/30 text-[10px] font-medium text-sky-300">
                    {rec.source}
                  </span>
                  <span className="text-[11px] font-mono text-slate-500">
                    {new Date(rec.createdAt).toLocaleString()}
                  </span>
                </div>

                <div className="flex flex-wrap items-center gap-3 text-xs font-mono text-slate-300 tabular-nums">
                  <span>Duration: {rec.durationSec.toFixed(1)}s</span>
                  <span className="text-white/15">|</span>
                  <span>Rate: {rec.sampleRateHz} Hz</span>
                  <span className="text-white/15">|</span>
                  <span>Samples: {rec.sampleCount}</span>
                  <span className="text-white/15">|</span>
                  <span className="text-violet-300">
                    q_offset: [{(rec.calibrationOffset || [1, 0, 0, 0]).map((v) => v.toFixed(2)).join(', ')}]
                  </span>
                </div>

                <div className="flex flex-wrap gap-1.5 pt-0.5">
                  {(rec.channels || []).map((ch) => (
                    <span
                      key={ch}
                      className="px-2 py-0.5 rounded bg-white/5 text-[10px] font-mono text-slate-400"
                    >
                      {ch}
                    </span>
                  ))}
                </div>
              </div>

              {/* Action Buttons: Load into Replay, Download CSV, Download JSON, Delete */}
              <div className="flex flex-wrap items-center gap-2 shrink-0">
                <button
                  type="button"
                  onClick={() => onLoadIntoReplay(rec)}
                  className="flex items-center gap-1.5 px-3 py-2 rounded-lg bg-emerald-500/20 hover:bg-emerald-500/30 border border-emerald-400/35 text-emerald-200 text-xs font-medium transition"
                >
                  <Play className="w-3.5 h-3.5" />
                  <span>Load into Replay</span>
                </button>

                <button
                  type="button"
                  onClick={() => handleDownloadCsv(rec)}
                  className="flex items-center gap-1.5 px-3 py-2 rounded-lg bg-white/8 hover:bg-white/14 border border-white/12 text-slate-200 text-xs font-medium transition"
                >
                  <Download className="w-3.5 h-3.5 text-sky-400" />
                  <span>CSV</span>
                </button>

                <button
                  type="button"
                  onClick={() => handleDownloadJson(rec)}
                  className="flex items-center gap-1.5 px-3 py-2 rounded-lg bg-white/8 hover:bg-white/14 border border-white/12 text-slate-200 text-xs font-medium transition"
                >
                  <Download className="w-3.5 h-3.5 text-violet-400" />
                  <span>JSON</span>
                </button>

                {confirmDeleteId === rec._id ? (
                  <button
                    type="button"
                    onClick={() => {
                      onDeleteRecording(rec._id);
                      setConfirmDeleteId(null);
                    }}
                    className="px-2.5 py-2 rounded-lg bg-rose-500/30 border border-rose-400/50 text-rose-100 text-xs font-semibold transition"
                  >
                    Confirm Delete
                  </button>
                ) : (
                  <button
                    type="button"
                    onClick={() => setConfirmDeleteId(rec._id)}
                    className="p-2 rounded-lg bg-white/5 hover:bg-rose-500/20 border border-white/10 text-slate-400 hover:text-rose-300 transition"
                    title="Delete Recording"
                  >
                    <Trash2 className="w-4 h-4" />
                  </button>
                )}
              </div>
            </div>
          ))
        )}
      </div>
    </div>
  );
}

// ============================================================================
// 10. TAB 5 — MERN ARCHITECTURE & PHYPHOX WI-FI SETUP GUIDE
// ============================================================================

function SetupGuideTab({ showToast }) {
  const [copied, setCopied] = useState(false);

  const serverCode = `// server.js — Node.js / Express + MongoDB Backend for IMU Studio (MERN)
// Install: npm install express mongoose cors
const express = require('express');
const mongoose = require('mongoose');
const cors = require('cors');

const app = express();
app.use(cors());
app.use(express.json({ limit: '25mb' }));

mongoose.connect(process.env.MONGO_URI || 'mongodb://127.0.0.1:27017/imu_studio');

const RecordingSchema = new mongoose.Schema({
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

const CalibrationSchema = new mongoose.Schema({
  name: String,
  q_offset_wxyz: [Number],
  euler_deg: { roll: Number, pitch: Number, yaw: Number },
  createdAt: { type: Date, default: Date.now },
});

const Recording = mongoose.model('Recording', RecordingSchema);
const Calibration = mongoose.model('Calibration', CalibrationSchema);

// Incremental Phyphox Wi-Fi Proxy (eliminates browser CORS & dropped samples)
app.get('/api/phyphox/poll', async (req, res) => {
  try {
    const base = req.query.url || 'http://10.169.137.141:8080';
    const since = req.query.since ? \`=\${req.query.since}\` : '=full';
    const query = \`accX\${since}&accY\${since}&accZ\${since}&gyrX\${since}&gyrY\${since}&gyrZ\${since}&linX\${since}&linY\${since}&linZ\${since}&graX\${since}&graY\${since}&graZ\${since}&acc_time\${since}\`;
    const r = await fetch(\`\${base}/get?\${query}\`, { signal: AbortSignal.timeout(1500) });
    const data = await r.json();
    res.json(data);
  } catch (err) {
    res.status(502).json({ error: 'Phyphox unreachable', detail: err.message });
  }
});

app.get('/api/recordings', async (_req, res) => res.json(await Recording.find().sort({ createdAt: -1 })));
app.post('/api/recordings', async (req, res) => res.status(201).json(await Recording.create(req.body)));
app.delete('/api/recordings/:id', async (req, res) => {
  await Recording.findByIdAndDelete(req.params.id);
  res.json({ ok: true });
});

app.get('/api/calibrations', async (_req, res) => res.json(await Calibration.find().sort({ createdAt: -1 })));
app.post('/api/calibrations', async (req, res) => res.status(201).json(await Calibration.create(req.body)));
app.delete('/api/calibrations/:id', async (req, res) => {
  await Calibration.findByIdAndDelete(req.params.id);
  res.json({ ok: true });
});

app.listen(5000, () => console.log('IMU Studio MERN API running on http://localhost:5000'));`;

  const handleCopyServerCode = () => {
    const ta = document.createElement('textarea');
    ta.value = serverCode;
    ta.style.position = 'fixed';
    ta.style.left = '-9999px';
    document.body.appendChild(ta);
    ta.select();
    try {
      document.execCommand('copy');
      setCopied(true);
      showToast('Copied Express + MongoDB server.js to clipboard');
      setTimeout(() => setCopied(false), 2000);
    } finally {
      document.body.removeChild(ta);
    }
  };

  return (
    <div className="p-4 sm:p-5 space-y-4 max-w-[1400px] mx-auto">
      <div className="grid grid-cols-1 md:grid-cols-2 gap-4">
        {/* Step 1: Phyphox Wi-Fi Setup */}
        <div className="rounded-xl bg-[#141822]/90 border border-white/10 p-5 space-y-3 shadow-lg">
          <div className="flex items-center gap-2 text-emerald-300 font-semibold text-sm">
            <Wifi className="w-4 h-4" />
            <span>1. Phyphox Remote Access (Wi-Fi) Setup</span>
          </div>
          <ol className="list-decimal list-inside space-y-2 text-xs text-slate-300 leading-relaxed">
            <li>
              Open the <strong>Phyphox</strong> app on your smartphone and select{' '}
              <span className="font-mono text-emerald-300">Acceleration + Gyroscope</span> (or custom 9-DOF experiment).
            </li>
            <li>
              Tap the top-right <strong>⋮ Menu → Allow remote access</strong> and press the{' '}
              <strong>Play (▶)</strong> button on your phone.
            </li>
            <li>
              Enter the displayed IP address (e.g.{' '}
              <code className="font-mono text-sky-300">10.169.137.141</code>) into the top bar of IMU Studio—port{' '}
              <code className="font-mono text-sky-300">:8080</code> and <code className="font-mono text-sky-300">http://</code> are normalized automatically.
            </li>
            <li>
              Incremental timestamp polling (<code className="font-mono text-slate-400">?accX=last_time</code>) fetches every buffered sample without duplicates or UI stalls.
            </li>
          </ol>
        </div>

        {/* Step 2: MERN Stack Architecture */}
        <div className="rounded-xl bg-[#141822]/90 border border-white/10 p-5 space-y-3 shadow-lg">
          <div className="flex items-center gap-2 text-sky-300 font-semibold text-sm">
            <Server className="w-4 h-4" />
            <span>2. MERN Stack & Key Engineering Upgrades</span>
          </div>
          <ul className="space-y-2 text-xs text-slate-300 leading-relaxed">
            <li>
              <strong>Decoupled 30 FPS Rendering:</strong> Sensor packets push into bounded ring buffers while HTML5 Canvases and Three.js render independently without React re-render overhead.
            </li>
            <li>
              <strong>Z-Up Flat PCB + Blender Sphere Gizmo:</strong> Eliminates the vertical-wall 0° bug and solid-white specular box bug while offering click-to-snap & 180° flip SLERP.
            </li>
            <li>
              <strong>Heading-Frame EKF:</strong> Rotates body linear acceleration into the navigation frame, ties <code className="font-mono text-sky-300">R = σ²</code>, and uses Joseph-form covariance updates.
            </li>
            <li>
              <strong>Keyboard Shortcuts:</strong> <kbd className="px-1.5 py-0.5 rounded bg-white/10 font-mono">1–5</kbd> switch tabs,{' '}
              <kbd className="px-1.5 py-0.5 rounded bg-white/10 font-mono">Space</kbd> pauses charts,{' '}
              <kbd className="px-1.5 py-0.5 rounded bg-white/10 font-mono">R</kbd> toggles recording.
            </li>
          </ul>
        </div>
      </div>

      {/* Express + Mongoose Backend Reference Code */}
      <div className="rounded-xl bg-[#141822]/90 border border-white/10 p-4 space-y-3 shadow-lg">
        <div className="flex items-center justify-between">
          <div className="flex items-center gap-2 text-xs font-semibold uppercase tracking-wider text-slate-300">
            <Terminal className="w-4 h-4 text-violet-400" />
            <span>Express + MongoDB Backend Server (server.js)</span>
          </div>
          <button
            type="button"
            onClick={handleCopyServerCode}
            className="flex items-center gap-1.5 px-3 py-1.5 rounded-lg bg-white/8 hover:bg-white/14 border border-white/12 text-xs font-medium text-slate-200 transition"
          >
            {copied ? <Check className="w-3.5 h-3.5 text-emerald-400" /> : <Copy className="w-3.5 h-3.5" />}
            <span>{copied ? 'Copied!' : 'Copy server.js'}</span>
          </button>
        </div>

        <pre className="p-3.5 rounded-xl bg-[#0b0d13] border border-white/5 text-[11px] font-mono text-slate-300 overflow-x-auto leading-relaxed">
          {serverCode}
        </pre>
      </div>
    </div>
  );
}

// ============================================================================
// 11. MAIN APPLICATION SHELL (STATE, SENSOR LOOP, MONGODB SYNC & SHORTCUTS)
// ============================================================================

export default function App() {
  const [activeTab, setActiveTab] = useState(0); // 0..4
  const [source, setSource] = useState('Physics Simulator');
  const [phyphoxIp, setPhyphoxIp] = useState(() => {
    try {
      return localStorage.getItem(STORAGE_KEYS.PHYPHOX_IP) || '10.169.137.141';
    } catch {
      return '10.169.137.141';
    }
  });
  const [connectionState, setConnectionState] = useState('connected'); // 'connected' | 'connecting' | 'offline'
  const [phyphoxBanner, setPhyphoxBanner] = useState('');
  const [paused, setPaused] = useState(false);

  // Global Display Units
  const [units, setUnits] = useState({
    angle: 'deg', // 'deg' | 'rad'
    gyro: 'deg/s', // 'deg/s' | 'rad/s'
    accel: 'm/s²', // 'm/s²' | 'g'
  });

  // Calibration Tare Quaternion [w, x, y, z]
  const [tareQuat, setTareQuat] = useState([1, 0, 0, 0]);
  const tareQuatRef = useRef(tareQuat);

  useEffect(() => {
    tareQuatRef.current = tareQuat;
  }, [tareQuat]);

  // Saved Calibration Profiles (MongoDB + localStorage fallback)
  const [calibrationProfiles, setCalibrationProfiles] = useState(() => {
    try {
      const saved = localStorage.getItem(STORAGE_KEYS.CALIBRATIONS);
      return saved
        ? JSON.parse(saved)
        : [
            {
              _id: 'cal_default_flat',
              name: 'Level_Bench_Identity',
              q_offset_wxyz: [1, 0, 0, 0],
              euler_deg: { roll: 0, pitch: 0, yaw: 0 },
            },
          ];
    } catch {
      return [];
    }
  });

  // MongoDB Recordings Collection (Pre-populated + persisted)
  const [recordings, setRecordings] = useState(() => {
    try {
      const saved = localStorage.getItem(STORAGE_KEYS.RECORDINGS);
      if (saved) {
        const parsed = JSON.parse(saved);
        if (Array.isArray(parsed) && parsed.length > 0) return parsed;
      }
    } catch {
      // Keep the generated sample recordings when storage is unavailable.
    }
    return generateDefaultRecordings();
  });

  const [mongoConnected, setMongoConnected] = useState(false);
  const [replayRecording, setReplayRecording] = useState(() => generateDefaultRecordings()[0]);
  const replayIndexRef = useRef(0);

  // Recording State
  const [isRecording, setIsRecording] = useState(false);
  const [sessionNameInput, setSessionNameInput] = useState('');
  const [selectedChannels, setSelectedChannels] = useState(ALL_CHANNELS.map((c) => c.id));
  const [recordElapsedSec, setRecordElapsedSec] = useState(0);
  const [recordSampleCount, setRecordSampleCount] = useState(0);
  const recordingBufferRef = useRef([]);
  const recordingStartRef = useRef(0);

  // Live Metrics & Ring Buffer
  const ringBufferRef = useRef([]);
  const [latestSample, setLatestSample] = useState(() => evaluateSimulatedKinematics(0));
  const [sampleRateHz, setSampleRateHz] = useState(50.0);
  const [latencyMs, setLatencyMs] = useState(4.2);

  // Kalman Lab State
  const ekfRef = useRef(createInitialEKF());
  const [gpsSigma, setGpsSigma] = useState(2.0);
  const [processNoiseQ, setProcessNoiseQ] = useState(0.35);
  const gpsSigmaRef = useRef(gpsSigma);
  const processNoiseQRef = useRef(processNoiseQ);

  useEffect(() => {
    gpsSigmaRef.current = gpsSigma;
    processNoiseQRef.current = processNoiseQ;
  }, [gpsSigma, processNoiseQ]);

  // Non-blocking Toast Banner
  const [toastMsg, setToastMsg] = useState('');
  const toastTimerRef = useRef(null);

  const showToast = useCallback((msg) => {
    setToastMsg(msg);
    clearTimeout(toastTimerRef.current);
    toastTimerRef.current = setTimeout(() => setToastMsg(''), 2600);
  }, []);

  // Attempt initial sync with Express + MongoDB API (/api/recordings & /api/calibrations)
  useEffect(() => {
    let cancelled = false;
    (async () => {
      try {
        const [recRes, calRes] = await Promise.all([
          fetch('/api/recordings', { signal: AbortSignal.timeout(1200) }),
          fetch('/api/calibrations', { signal: AbortSignal.timeout(1200) }),
        ]);
        if (!cancelled && recRes.ok && calRes.ok) {
          const recData = await recRes.json();
          const calData = await calRes.json();
          setMongoConnected(true);
          if (Array.isArray(recData) && recData.length > 0) setRecordings(recData);
          if (Array.isArray(calData) && calData.length > 0) setCalibrationProfiles(calData);
        }
      } catch {
        // Standalone browser mode: seamlessly backed by localStorage
        if (!cancelled) setMongoConnected(false);
      }
    })();
    return () => {
      cancelled = true;
    };
  }, []);

  // Persist recordings & calibrations to localStorage whenever updated
  useEffect(() => {
    try {
      localStorage.setItem(STORAGE_KEYS.RECORDINGS, JSON.stringify(recordings));
    } catch {
      // Browser storage can be unavailable in private or restricted contexts.
    }
  }, [recordings]);

  useEffect(() => {
    try {
      localStorage.setItem(STORAGE_KEYS.CALIBRATIONS, JSON.stringify(calibrationProfiles));
    } catch {
      // Browser storage can be unavailable in private or restricted contexts.
    }
  }, [calibrationProfiles]);

  // Helper to ingest a canonical 9-DOF sample into the ring buffer, EKF, and active recorder
  const ingestSample = useCallback((rawSample, measuredLatencyMs = 4.5) => {
    const calQ = quatNormalize(
      quatMultiply(quatInvert(tareQuatRef.current), rawSample.quaternion)
    );
    const calEuler = quatToEulerZYX(calQ);

    const enriched = {
      ...rawSample,
      calQuat: calQ,
      calEuler,
    };

    const buf = ringBufferRef.current;
    const prevSample = buf.length > 0 ? buf[buf.length - 1] : null;
    const dt = prevSample ? Math.max(0.005, rawSample.t - prevSample.t) : 0.02;

    buf.push(enriched);
    if (buf.length > 3600) {
      buf.shift(); // Bounded ring buffer (60s @ 60Hz)
    }

    // Advance 2D Heading-Frame EKF directly on every incoming sample
    stepHeadingEKF(
      ekfRef.current,
      enriched,
      dt,
      gpsSigmaRef.current,
      processNoiseQRef.current
    );

    // Append to active recording if recording
    if (recordingStartRef.current > 0) {
      recordingBufferRef.current.push({
        t: Number(((performance.now() - recordingStartRef.current) / 1000).toFixed(4)),
        accel: rawSample.accel,
        linear_accel: rawSample.linear_accel,
        gravity: rawSample.gravity,
        gyro: rawSample.gyro,
        orientation: rawSample.orientation,
        quaternion: calQ,
      });
    }

    setLatestSample(enriched);
    setLatencyMs(measuredLatencyMs);
  }, []);

  // Phyphox Wi-Fi Connect / Poll Handler
  const connectPhyphox = useCallback(async () => {
    const normalized = normalizePhyphoxUrl(phyphoxIp);
    setPhyphoxIp(normalized);
    try {
      localStorage.setItem(STORAGE_KEYS.PHYPHOX_IP, normalized);
    } catch {
      // Continue with the local IP configuration if storage is unavailable.
    }

    setConnectionState('connecting');
    setPhyphoxBanner('');

    try {
      // Try Express backend proxy first, then direct Phyphox HTTP endpoint
      const query = 'accX&accY&accZ&gyrX&gyrY&gyrZ&linX&linY&linZ&graX&graY&graZ&acc_time';
      let res;
      try {
        res = await fetch(`/api/phyphox/poll?url=${encodeURIComponent(normalized)}`, {
          signal: AbortSignal.timeout(1500),
        });
      } catch {
        res = await fetch(`${normalized}/get?${query}`, {
          signal: AbortSignal.timeout(1500),
        });
      }

      if (!res.ok) throw new Error('HTTP ' + res.status);
      setConnectionState('connected');
      setPhyphoxBanner('');
      showToast(`Connected to Phyphox at ${normalized}`);
    } catch {
      setConnectionState('offline');
      setPhyphoxBanner(
        `Waiting for sensor at ${normalized} — check that Phyphox Remote Access is ON and on the same Wi-Fi network.`
      );
    }
  }, [phyphoxIp, showToast]);

  // 50 Hz Telemetry Acquisition Loop (Physics Simulator / CSV Replay / Phyphox Wi-Fi)
  useEffect(() => {
    if (paused) return;

    let simTime = ringBufferRef.current.length
      ? ringBufferRef.current[ringBufferRef.current.length - 1].t
      : 0;
    let lastPhyphoxSensorT = '';
    let cancelled = false;

    const intervalMs = 20; // 50 Hz
    const timer = setInterval(async () => {
      if (cancelled) return;

      if (source === 'Physics Simulator') {
        setConnectionState('connected');
        setPhyphoxBanner('');
        simTime += 0.02;
        const smp = evaluateSimulatedKinematics(simTime, 'figure8');
        ingestSample(smp, 2.4 + Math.random() * 1.4);
        setSampleRateHz(50.0);
      } else if (source === 'CSV Replay') {
        setConnectionState('connected');
        setPhyphoxBanner('');
        const list = replayRecording?.samples || [];
        if (list.length > 0) {
          const idx = replayIndexRef.current % list.length;
          replayIndexRef.current += 1;
          simTime += 0.02;
          const template = list[idx];
          ingestSample(
            {
              ...template,
              t: simTime,
            },
            1.1
          );
          setSampleRateHz(replayRecording.sampleRateHz || 50.0);
        }
      } else if (source === 'Phyphox (Wi-Fi)') {
        if (connectionState === 'offline') return;
        const normalized = normalizePhyphoxUrl(phyphoxIp);
        const tSend = performance.now();
        try {
          const sinceParam = lastPhyphoxSensorT ? `=${lastPhyphoxSensorT}` : '=full';
          const q = `accX${sinceParam}&accY${sinceParam}&accZ${sinceParam}&gyrX${sinceParam}&gyrY${sinceParam}&gyrZ${sinceParam}&linX${sinceParam}&linY${sinceParam}&linZ${sinceParam}&graX${sinceParam}&graY${sinceParam}&graZ${sinceParam}&acc_time${sinceParam}`;
          let res;
          try {
            res = await fetch(
              `/api/phyphox/poll?url=${encodeURIComponent(normalized)}&since=${encodeURIComponent(lastPhyphoxSensorT)}`,
              { signal: AbortSignal.timeout(900) }
            );
          } catch {
            res = await fetch(`${normalized}/get?${q}`, {
              signal: AbortSignal.timeout(900),
            });
          }

          if (!res.ok) throw new Error('Poll failed');
          const json = await res.json();
          const b = json.buffer || {};
          const times = b.acc_time?.buffer || [];
          if (times.length > 0) {
            setConnectionState('connected');
            setPhyphoxBanner('');
            const rtt = Math.max(2, (performance.now() - tSend) * 0.5);
            for (let i = 0; i < times.length; i++) {
              const sTime = times[i];
              lastPhyphoxSensorT = String(sTime);
              const ax = b.accX?.buffer?.[i] ?? 0;
              const ay = b.accY?.buffer?.[i] ?? 0;
              const az = b.accZ?.buffer?.[i] ?? GRAVITY_MS2;
              const gx = b.gyrX?.buffer?.[i] ?? 0;
              const gy = b.gyrY?.buffer?.[i] ?? 0;
              const gz = b.gyrZ?.buffer?.[i] ?? 0;
              const lx = b.linX?.buffer?.[i] ?? 0;
              const ly = b.linY?.buffer?.[i] ?? 0;
              const lz = b.linZ?.buffer?.[i] ?? 0;
              const grx = b.graX?.buffer?.[i] ?? 0;
              const gry = b.graY?.buffer?.[i] ?? 0;
              const grz = b.graZ?.buffer?.[i] ?? -GRAVITY_MS2;

              const roll = Math.atan2(ay, az);
              const pitch = Math.atan2(-ax, Math.hypot(ay, az));
              const yaw = 0;
              const qEst = eulerToQuat(roll, pitch, yaw);

              ingestSample(
                {
                  t: Number(sTime),
                  accel: [ax, ay, az],
                  linear_accel: [lx, ly, lz],
                  gravity: [grx, gry, grz],
                  gyro: [gx, gy, gz],
                  orientation: { roll, pitch, yaw },
                  quaternion: qEst,
                },
                rtt
              );
            }
          }
        } catch {
          setConnectionState('offline');
          setPhyphoxBanner(
            `Waiting for sensor at ${normalized} — check that Phyphox Remote Access is ON and on the same Wi-Fi network.`
          );
        }
      }
    }, intervalMs);

    return () => {
      cancelled = true;
      clearInterval(timer);
    };
  }, [source, paused, phyphoxIp, connectionState, replayRecording, ingestSample]);

  // Update Recording Elapsed Timer UI
  useEffect(() => {
    if (!isRecording) return;
    const t = setInterval(() => {
      setRecordElapsedSec((performance.now() - recordingStartRef.current) / 1000);
      setRecordSampleCount(recordingBufferRef.current.length);
    }, 100);
    return () => clearInterval(t);
  }, [isRecording]);

  // Start / Stop Recording Handler (saves to MongoDB API + local state)
  const handleToggleRecord = useCallback(async () => {
    if (!isRecording) {
      recordingBufferRef.current = [];
      recordingStartRef.current = performance.now();
      setRecordElapsedSec(0);
      setRecordSampleCount(0);
      setIsRecording(true);
      showToast('Recording started — capturing 9-DOF telemetry');
    } else {
      setIsRecording(false);
      const elapsed = Math.max(0.1, (performance.now() - recordingStartRef.current) / 1000);
      recordingStartRef.current = 0;
      const samples = recordingBufferRef.current;

      const autoName =
        sessionNameInput.trim() ||
        `IMU_Session_${new Date().toISOString().replace(/[:.]/g, '-').slice(0, 19)}`;

      const newRec = {
        _id: `rec_${Date.now()}`,
        name: autoName,
        source,
        createdAt: new Date().toISOString(),
        durationSec: Number(elapsed.toFixed(1)),
        sampleRateHz: Number((samples.length / elapsed).toFixed(1)) || 50,
        sampleCount: samples.length,
        channels: [...selectedChannels],
        calibrationOffset: [...tareQuatRef.current],
        samples,
      };

      setRecordings((prev) => [newRec, ...prev]);
      setSessionNameInput('');

      // Persist to Express + MongoDB API if available
      try {
        const res = await fetch('/api/recordings', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify(newRec),
        });
        if (res.ok) {
          const saved = await res.json();
          setRecordings((prev) => prev.map((r) => (r._id === newRec._id ? saved : r)));
          setMongoConnected(true);
        }
      } catch {
        // The recording remains available through local state.
      }

      showToast(`Saved "${newRec.name}" (${samples.length} samples)`);
    }
  }, [isRecording, sessionNameInput, source, selectedChannels, showToast]);

  // Global Keyboard Shortcuts (1–5 Tabs, Space Pause, R Record)
  useEffect(() => {
    const onKeyDown = (e) => {
      const tag = e.target?.tagName;
      if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return;

      if (e.key >= '1' && e.key <= '5') {
        e.preventDefault();
        setActiveTab(Number(e.key) - 1);
      } else if (e.code === 'Space') {
        e.preventDefault();
        setPaused((p) => !p);
      } else if (e.key === 'r' || e.key === 'R') {
        e.preventDefault();
        handleToggleRecord();
      }
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, [handleToggleRecord]);

  const handleToggleUnit = (key) => {
    setUnits((prev) => ({
      ...prev,
      [key]:
        key === 'angle'
          ? prev.angle === 'deg'
            ? 'rad'
            : 'deg'
          : key === 'gyro'
          ? prev.gyro === 'deg/s'
            ? 'rad/s'
            : 'deg/s'
          : prev.accel === 'm/s²'
          ? 'g'
          : 'm/s²',
    }));
  };

  const handleSaveCalibrationProfile = async (profile) => {
    const optimistic = { _id: `cal_${Date.now()}`, ...profile };
    setCalibrationProfiles((prev) => [optimistic, ...prev]);
    try {
      const res = await fetch('/api/calibrations', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(profile),
      });
      if (res.ok) {
        const saved = await res.json();
        setCalibrationProfiles((prev) =>
          prev.map((c) => (c._id === optimistic._id ? saved : c))
        );
        setMongoConnected(true);
      }
    } catch {
      // The profile remains available through local state.
    }
    showToast(`Saved calibration profile "${profile.name}"`);
  };

  const handleDeleteCalibrationProfile = async (id) => {
    setCalibrationProfiles((prev) => prev.filter((c) => c._id !== id));
    try {
      await fetch(`/api/calibrations/${id}`, { method: 'DELETE' });
    } catch {
      // Continue without a backend deletion response.
    }
    showToast('Calibration profile removed');
  };

  const handleDeleteRecording = async (id) => {
    setRecordings((prev) => prev.filter((r) => r._id !== id));
    try {
      await fetch(`/api/recordings/${id}`, { method: 'DELETE' });
    } catch {
      // Continue without a backend deletion response.
    }
    showToast('Recording deleted');
  };

  const handleLoadIntoReplay = (rec) => {
    setReplayRecording(rec);
    replayIndexRef.current = 0;
    ringBufferRef.current = [];
    if (rec.calibrationOffset && rec.calibrationOffset.length === 4) {
      setTareQuat(rec.calibrationOffset);
    }
    setSource('CSV Replay');
    setPaused(false);
    setActiveTab(0);
    showToast(`Loaded "${rec.name}" into Replay`);
  };

  const calibratedQuat = useMemo(
    () => quatNormalize(quatMultiply(quatInvert(tareQuat), latestSample.quaternion)),
    [tareQuat, latestSample.quaternion]
  );
  const calibratedEuler = useMemo(() => quatToEulerZYX(calibratedQuat), [calibratedQuat]);

  const TABS = [
    { id: 0, label: 'Live Telemetry', shortcut: '1', icon: Activity },
    { id: 1, label: '3D Alignment Studio', shortcut: '2', icon: Compass },
    { id: 2, label: 'Kalman Lab (EKF)', shortcut: '3', icon: Crosshair },
    { id: 3, label: 'MongoDB Recordings', shortcut: '4', icon: Database },
    { id: 4, label: 'MERN & Phyphox Setup', shortcut: '5', icon: Server },
  ];

  return (
    <div className="min-h-screen w-full bg-[#0f1117] text-slate-200 flex flex-col font-sans antialiased">
      {/* Top Status & Connection Header */}
      <TopHeader
        source={source}
        onSourceChange={(nextSrc) => {
          setSource(nextSrc);
          ringBufferRef.current = [];
          if (nextSrc === 'Phyphox (Wi-Fi)') {
            connectPhyphox();
          } else {
            setConnectionState('connected');
            setPhyphoxBanner('');
          }
        }}
        phyphoxIp={phyphoxIp}
        onPhyphoxIpChange={setPhyphoxIp}
        connectionState={connectionState}
        onToggleConnect={() => {
          if (connectionState === 'connected') {
            setConnectionState('offline');
            showToast('Disconnected from Phyphox');
          } else {
            connectPhyphox();
          }
        }}
        sampleRateHz={sampleRateHz}
        latencyMs={latencyMs}
        isRecording={isRecording}
        recordElapsedSec={recordElapsedSec}
        recordSampleCount={recordSampleCount}
        onToggleRecord={handleToggleRecord}
        units={units}
        onToggleUnit={handleToggleUnit}
        mongoConnected={mongoConnected}
      />

      {/* Secondary Navigation Tab Bar */}
      <nav className="w-full bg-[#11151f] border-b border-white/10 px-3 sm:px-5 flex items-center gap-1.5 overflow-x-auto shrink-0">
        {TABS.map((tab) => {
          const Icon = tab.icon;
          const active = activeTab === tab.id;
          return (
            <button
              key={tab.id}
              type="button"
              onClick={() => setActiveTab(tab.id)}
              className={`flex items-center gap-2 px-3.5 py-2.5 text-xs font-medium border-b-2 transition whitespace-nowrap ${
                active
                  ? 'border-emerald-400 text-white bg-white/[0.03]'
                  : 'border-transparent text-slate-400 hover:text-slate-200 hover:bg-white/[0.02]'
              }`}
            >
              <Icon className={`w-3.5 h-3.5 ${active ? 'text-emerald-400' : 'text-slate-500'}`} />
              <span>{tab.label}</span>
              <kbd className="hidden sm:inline-block px-1.5 py-0.2 rounded bg-white/5 text-[10px] font-mono text-slate-500">
                {tab.shortcut}
              </kbd>
            </button>
          );
        })}
      </nav>

      {/* Main Active Tab View */}
      <main className="flex-1 w-full">
        {activeTab === 0 && (
          <DashboardTab
            latestSample={latestSample}
            calibratedQuat={calibratedQuat}
            calibratedEuler={calibratedEuler}
            bufferRef={ringBufferRef}
            units={units}
            onToggleUnit={handleToggleUnit}
            paused={paused}
            onTogglePause={() => setPaused((p) => !p)}
            phyphoxBanner={phyphoxBanner}
            onSwitchToSimulator={() => {
              setSource('Physics Simulator');
              setPhyphoxBanner('');
              setConnectionState('connected');
            }}
          />
        )}

        {activeTab === 1 && (
          <AlignmentStudioTab
            rawQuat={latestSample.quaternion}
            tareQuat={tareQuat}
            onSetTare={(q) => {
              setTareQuat(quatNormalize(q));
              showToast('Tare / Zero Offset applied (q_cal = q_offset⁻¹ · q_raw)');
            }}
            onClearTare={() => {
              setTareQuat([1, 0, 0, 0]);
              showToast('Tare offset cleared to Identity');
            }}
            calibrationProfiles={calibrationProfiles}
            onSaveProfile={handleSaveCalibrationProfile}
            onApplyProfile={(prof) => {
              setTareQuat(quatNormalize(prof.q_offset_wxyz));
              showToast(`Applied calibration profile "${prof.name}"`);
            }}
            onDeleteProfile={handleDeleteCalibrationProfile}
            showToast={showToast}
          />
        )}

        {activeTab === 2 && (
          <KalmanLabTab
            ekfRef={ekfRef}
            gpsSigma={gpsSigma}
            onGpsSigmaChange={setGpsSigma}
            processNoiseQ={processNoiseQ}
            onProcessNoiseQChange={setProcessNoiseQ}
            onResetEkf={() => {
              ekfRef.current = createInitialEKF();
              showToast('Extended Kalman Filter reset');
            }}
          />
        )}

        {activeTab === 3 && (
          <RecordingsTab
            recordings={recordings}
            isRecording={isRecording}
            recordElapsedSec={recordElapsedSec}
            recordSampleCount={recordSampleCount}
            sessionNameInput={sessionNameInput}
            onSessionNameChange={setSessionNameInput}
            selectedChannels={selectedChannels}
            onToggleChannel={(chId) =>
              setSelectedChannels((prev) =>
                prev.includes(chId) ? prev.filter((c) => c !== chId) : [...prev, chId]
              )
            }
            onToggleRecord={handleToggleRecord}
            onLoadIntoReplay={handleLoadIntoReplay}
            onDeleteRecording={handleDeleteRecording}
            mongoConnected={mongoConnected}
            showToast={showToast}
          />
        )}

        {activeTab === 4 && <SetupGuideTab showToast={showToast} />}
      </main>

      {/* Non-Blocking Toast Notification */}
      {toastMsg && (
        <div className="fixed bottom-4 right-4 z-50 flex items-center gap-2 px-4 py-2.5 rounded-xl bg-emerald-500/95 text-slate-950 font-medium text-xs shadow-2xl">
          <CheckCircle2 className="w-4 h-4 shrink-0" />
          <span>{toastMsg}</span>
        </div>
      )}
    </div>
  );
}