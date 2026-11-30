# IMU Studio

IMU Studio is a browser-based inertial measurement unit (IMU) telemetry dashboard. It can display live sensor data from a phone running Phyphox, generate simulated motion, replay saved recordings, visualize orientation, and experiment with a heading-frame Extended Kalman Filter (EKF).

The project is split into a React/Vite frontend and an optional Express/MongoDB backend. The frontend works in demo mode without MongoDB; database persistence requires a reachable MongoDB instance and a configured backend.

## Features

- **Live telemetry dashboard:** Shows accelerometer, linear acceleration, gravity, gyroscope, Euler orientation, and quaternion data. Includes multi-axis time-series charts and sample-rate/latency readouts.
- **Multiple data sources:** Choose Phyphox over Wi-Fi, the built-in physics simulator, or replay a saved recording.
- **Orientation and calibration tools:** Inspect the sensor pose in a 3D alignment studio, tare/zero the orientation, and save or apply calibration profiles.
- **EKF lab:** Explore heading-frame position and velocity estimates with adjustable GPS measurement uncertainty and process noise.
- **Recordings:** Record selected channels, browse and search recordings, replay a session, and download CSV or JSON data.
- **Local fallback:** The frontend keeps recordings and calibration profiles in browser storage when MongoDB is not available.
- **Keyboard shortcuts:** `1`–`5` switch tabs, `Space` pauses/resumes the charts, and `R` toggles recording.

## Project structure

```text
.
├── backend/
│   ├── .env.example
│   ├── package.json
│   └── server.js
├── frontend/
│   ├── public/
│   ├── src/
│   │   ├── App.jsx
│   │   ├── App.css
│   │   ├── index.css
│   │   └── main.jsx
│   ├── package.json
│   └── vite.config.js
└── package.json
```

## Requirements

- Node.js 20 or newer and npm.
- A modern browser. WebGL is needed for the 3D orientation view.
- Optional: a MongoDB database (local or MongoDB Atlas) for server-side persistence.
- Optional: a phone with Phyphox for live Wi-Fi sensor data.

## Install

From the project root:

```bash
npm --prefix frontend install
npm --prefix backend install
```

## Run the project

Start the backend in one terminal:

```bash
npm run backend
```

Start the frontend in another terminal:

```bash
npm run frontend
```

Open the local address printed by Vite, usually `http://localhost:5173`.

The Vite development server proxies `/api` requests to `http://localhost:5000`. The backend listens on port `5000` by default; change it with `PORT` in `backend/.env`.

### Optional MongoDB configuration

Create a backend environment file from the example:

```bash
cp backend/.env.example backend/.env
```

Set `MONGO_URI` in `backend/.env` to your own MongoDB connection string:

```env
MONGO_URI=mongodb+srv://USERNAME:PASSWORD@CLUSTER.mongodb.net/imu_studio
PORT=5000
```

For Atlas, create a database user and allow the backend machine's IP address in the Atlas network access settings. URL-encode special characters in the username or password as needed.

Keep `.env` private and never put `MONGO_URI` in frontend code or a `VITE_` variable. The URI contains credentials and must only be read by the backend. If the URI is absent or MongoDB is unavailable, the backend reports that MongoDB is disconnected and the frontend can continue using its local browser cache.

Check backend status at `http://localhost:5000/api/health`. Its response includes `mongoConnected`.

## Connect Phyphox over Wi-Fi

1. Connect the phone and computer running the backend to the same Wi-Fi network.
2. Open Phyphox and select an experiment that exposes the accelerometer, gyroscope, linear acceleration, gravity, and `acc_time` buffers (for example, **Acceleration + Gyroscope** or a compatible custom experiment).
3. In Phyphox, enable **Allow remote access** and start the experiment.
4. In IMU Studio, choose **Phyphox (Wi-Fi)**.
5. Enter the phone's displayed IP address. The app supplies HTTP and port `8080` when omitted; for example, `192.168.1.24` becomes `http://192.168.1.24:8080`.
6. Select **Connect**. The frontend polls through the backend proxy at `/api/phyphox/poll`, avoiding browser CORS restrictions when the backend can reach the phone.

The phone must remain on the same reachable network, and its remote-access experiment must keep running. A firewall, guest Wi-Fi client isolation, or an incompatible set of Phyphox buffer names can prevent a connection.

To open the Vite frontend from another device on the local network, run:

```bash
npm --prefix frontend run dev -- --host 0.0.0.0
```

Use the LAN address printed by Vite. Ensure port `5000` is reachable from that device too, because the development proxy runs on the computer hosting Vite.

## Main interface

The application has five tabs:

1. **Live Telemetry** — live charts, sensor values, source selection, and recording controls.
2. **3D Alignment Studio** — 3D sensor orientation, quaternion/Euler readouts, tare, and calibration profiles.
3. **Kalman Lab (EKF)** — heading-frame filter visualization and filter parameter controls.
4. **MongoDB Recordings** — browse, search, replay, delete, and export recordings.
5. **MERN & Phyphox Setup** — connection instructions and backend reference information.

Select **Physics Simulator** to explore the dashboard without a phone. Choose **CSV Replay** or load an existing session to inspect recorded data.

## Main code areas

- [`frontend/src/App.jsx`](./frontend/src/App.jsx) contains the application and its main features:
  - Quaternion, Euler-angle, and angle-wrapping utilities.
  - Synthetic 9-DOF motion and example recordings.
  - The heading-frame EKF and its matrix operations.
  - Canvas-based strip charts and dashboard components.
  - The 3D alignment studio, telemetry acquisition loop, recording controls, and tab shell.
- [`frontend/src/main.jsx`](./frontend/src/main.jsx) mounts the React application.
- [`frontend/src/index.css`](./frontend/src/index.css) loads Tailwind CSS and sets global page styles.
- [`frontend/vite.config.js`](./frontend/vite.config.js) configures Vite, React, Tailwind, and the development API proxy.
- [`backend/server.js`](./backend/server.js) defines Express middleware, MongoDB models, the health endpoint, the Phyphox proxy, and recording/calibration API routes.
- [`backend/.env.example`](./backend/.env.example) lists backend environment variables without containing credentials.

## Libraries and UI tools

### Frontend

- **React 19** builds the dashboard from components and manages UI state.
- **Vite 8** provides the development server and production bundler.
- **Tailwind CSS 4** supplies utility classes for the responsive dark interface; `@tailwindcss/vite` integrates it with Vite.
- **Lucide React** provides the interface icons.
- **HTML Canvas** draws the scrolling multi-axis charts without a charting library.
- **Three.js r128** is loaded by the 3D alignment component from cdnjs at runtime and renders the orientation scene with WebGL. The 3D scene therefore needs network access to that CDN unless Three.js loading is changed to use a locally installed package.

### Backend

- **Node.js** runs the API server.
- **Express 5** provides HTTP routes and JSON middleware.
- **Mongoose 8** defines MongoDB recording and calibration models and persists data.
- **dotenv** loads backend-only environment variables from `backend/.env`.
- **cors** enables cross-origin API access when the frontend and backend are served separately. In local development, Vite proxies `/api` to the backend.

### Development and quality tools

- **ESLint** checks frontend code with the React Hooks and React Refresh plugins.
- **npm scripts** provide commands to run, lint, and build the frontend and start the backend.

## Sensors, signals, and units

An IMU (inertial measurement unit) combines motion sensors. The app groups data into three-axis vectors, where X, Y, and Z are the sensor/device axes. Axis direction depends on the phone's physical orientation and the sensor coordinate convention.

| Signal | What it represents | Typical units | How this project uses it |
|---|---|---|---|
| **Accelerometer (`accel`)** | Specific force measured along X, Y, and Z. When stationary, its magnitude is roughly one gravity (`g`), though the sign/direction depends on the coordinate convention. | m/s² or g | Raw acceleration charts and an approximate roll/pitch calculation. |
| **Linear acceleration (`linear_accel`)** | Estimated device acceleration with gravity removed by the phone's sensor fusion or Phyphox experiment. | m/s² | Linear acceleration charts and the EKF's body-frame acceleration input. |
| **Gravity vector (`gravity`)** | Estimated direction and magnitude of gravity in device coordinates. | m/s² | Gravity charts and understanding device tilt. It is not the same as linear acceleration. |
| **Gyroscope (`gyro`)** | Angular velocity around each device axis: X, Y, and Z. It measures how quickly the device rotates, not its absolute angle. | rad/s or deg/s | Rotation charts and the EKF's yaw-rate input. Integration can estimate angle over short periods but accumulates bias/drift. |
| **Euler orientation (`orientation`)** | Three angles: roll about X, pitch about Y, and yaw about Z. | radians internally; display may show degrees | Dashboard, plots, and conversion to a quaternion. Euler angles are intuitive but can wrap at ±180° and have singularities near pitch ±90°. |
| **Quaternion (`quaternion`)** | Four-number rotation representation `[w, x, y, z]`, which avoids Euler-angle singularities and is well suited to 3D rotation interpolation. | unitless | 3D pose, calibration/tare, and smooth orientation transitions. |

### Important live-data limitation

The Phyphox polling route currently requests accelerometer, gyroscope, linear-acceleration, gravity, and timestamp buffers. It estimates roll and pitch from accelerometer readings, but assigns **yaw = 0**. It does not currently request a magnetometer/compass buffer or integrate gyroscope yaw to get absolute heading. As a result, live yaw and the derived live quaternion are only partial orientation estimates; they should not be treated as full 9-DOF absolute orientation. Actual yaw requires a heading reference (commonly a magnetometer) or a documented gyro integration/fusion method.

The UI can change displayed units, but check the units configured by the Phyphox experiment before interpreting incoming values. Internally, the simulator and most orientation calculations use SI acceleration (m/s²), angular rates in rad/s, and angles in radians.

## Important concepts and formulas

The formulas below describe the current implementation and its conventions. Here, `g = 9.80665 m/s²`, vectors use three device/world axes, and quaternions use `[w, x, y, z]`.

### 1. Accelerometer tilt estimate

When linear motion is small, gravity dominates the accelerometer reading. The app uses these tilt approximations for Phyphox samples:

```text
roll  = atan2(accel_y, accel_z)
pitch = atan2(-accel_x, sqrt(accel_y² + accel_z²))
yaw   = 0
```

These are not a full orientation solution: acceleration from movement can distort tilt, and an accelerometer alone cannot determine yaw around the gravity axis.

### 2. Euler angles and quaternions

The app uses intrinsic ZYX aerospace ordering (yaw Z, pitch Y, roll X) and converts angles to a normalized quaternion:

```text
q = q_z(yaw) * q_y(pitch) * q_x(roll)
```

Writing half-angle sine/cosine as `sr`, `cr`, `sp`, `cp`, `sy`, and `cy`, the implementation is:

```text
w = cr*cp*cy + sr*sp*sy
x = sr*cp*cy - cr*sp*sy
y = cr*sp*cy + sr*cp*sy
z = cr*cp*sy - sr*sp*cy
```

The quaternion is normalized by dividing all four components by `sqrt(w² + x² + y² + z²)`. A vector is rotated with `q * [0, v] * q⁻¹`. The inverse of a unit quaternion is its conjugate `[w, -x, -y, -z]`.

For smooth 3D alignment changes, the app uses spherical linear interpolation (SLERP) between quaternions. It chooses the shorter path (negating one endpoint if their dot product is negative), then interpolates along the unit sphere; nearly identical orientations use normalized linear interpolation for numerical stability.

### 3. Gravity and linear acceleration in the simulator

The simulator starts with a world gravity vector in a Z-up coordinate frame:

```text
gravity_world = [0, 0, -g]
gravity_body  = q⁻¹ * gravity_world * q
linear_body   = q⁻¹ * linear_world * q
accel_body    = linear_body - gravity_body + noise
```

This generates internally consistent synthetic accelerometer, gravity, and linear-acceleration signals for dashboard and replay demonstrations. A small random term represents sensor noise.

### 4. Gyroscope angular rate in the simulator

The simulator computes a nearby future orientation using a small timestep `dt = 0.005 s`, forms the relative quaternion `dq = q⁻¹ * q_next`, and approximates body angular rate from its vector part:

```text
gyro ≈ 2 * sign(dq.w) * [dq.x, dq.y, dq.z] / dt
```

This is a small-angle approximation used by the synthetic signal generator. Real phone gyroscope values come from the Phyphox buffers rather than this simulator formula.

### 5. Tare / calibration

Tare stores a reference orientation `q_offset`. A sample's calibrated orientation is:

```text
q_cal = normalize(q_offset⁻¹ * q_raw)
```

This makes the stored reference pose the new zero pose. Calibration profiles store the offset quaternion and its associated Euler-angle display values.

### 6. Heading-frame Extended Kalman Filter

The Kalman Lab demonstrates a **two-dimensional** nonlinear motion filter. Its state is:

```text
x = [p_x, p_y, v_x, v_y, ψ]
```

where `p` is planar position, `v` is planar velocity, and `ψ` is heading. The filter predicts between position measurements using acceleration and yaw rate, then corrects position from a noisy GPS-like measurement.

**Important scope note:** This lab does not currently consume a real GPS receiver. It generates a synthetic ground-truth path and synthetic GPS observations at about 5 Hz. The incoming IMU sample contributes a small excitation term to the synthetic motion; the demonstration is not a validated real-world navigation solution.

The prediction rotates measured body acceleration into the world/heading frame:

```text
a_x = a_forward*cos(ψ) - a_lateral*sin(ψ)
a_y = a_forward*sin(ψ) + a_lateral*cos(ψ)
```

For timestep `Δt`, the constant-acceleration position and velocity update is:

```text
p_x ← p_x + v_x*Δt + 0.5*a_x*Δt²
p_y ← p_y + v_y*Δt + 0.5*a_y*Δt²
v_x ← v_x + a_x*Δt
v_y ← v_y + a_y*Δt
ψ   ← wrap(ψ + ω_z*Δt)
```

`wrap` keeps an angle in `[-π, π)`. The code reads yaw rate from gyro Z, with differentiated orientation yaw as a fallback when gyro Z is effectively zero. For the EKF demo's prediction, however, it blends that value with the synthetic trajectory: `ω_meas = truthOmega + 0.08*gyroZ + GaussianNoise(0, 0.02)`. Thus, the filter is an educational hybrid simulation, not a pure IMU-driven estimator. The timestep is clamped to `[0.001, 0.25]` seconds to limit unstable jumps.

The EKF covariance prediction uses the state-transition Jacobian `F` and process-noise matrix `Q`:

```text
P⁻ = F * P * Fᵀ + Q
```

`F` is the derivative of the state prediction with respect to the state; its yaw derivatives account for rotating body acceleration. The process-noise control in the UI scales diagonal uncertainty added to position, velocity, and yaw.

For a GPS-like position measurement `z = [gps_x, gps_y]`, the measurement model selects the first two state values:

```text
H = [ I₂ | 0₂×₃ ]
R = σ² * I₂
y = z - H*x⁻                         (innovation/residual)
S = H*P⁻*Hᵀ + R
K = P⁻*Hᵀ*S⁻¹                       (Kalman gain)
x = x⁻ + K*y
```

`σ` is the GPS standard deviation control; increasing it makes the filter trust the position measurement less. The covariance update uses Joseph form:

```text
P = (I - K*H) * P⁻ * (I - K*H)ᵀ + K*R*Kᵀ
```

Joseph form is used because it better preserves a symmetric, non-negative covariance under floating-point rounding than the shorter covariance update.

### 7. Sampling, buffering, and charts

- The app requests telemetry on an approximately 20 ms interval (nominally 50 Hz). Actual phone sensor rate, network timing, and browser scheduling can differ.
- Phyphox polling uses the `acc_time` timestamps and requests incremental samples after the latest timestamp to avoid repeatedly processing the same buffer.
- A bounded in-memory ring buffer stores recent samples for charts and the live display; Canvas rendering is decoupled from React's UI state updates.
- For a sequence of wrapped angles, the chart helper unwraps jumps larger than π by adding or subtracting `2π`, preventing apparent discontinuities at the ±π boundary. This changes visualization continuity, not the underlying physical orientation.

## API routes

| Method | Route | Purpose |
|---|---|---|
| `GET` | `/api/health` | Check API availability and MongoDB connection status |
| `GET` | `/api/phyphox/poll?url=...&since=...` | Proxy a Phyphox buffer request |
| `GET` | `/api/recordings` | List recordings (MongoDB required) |
| `POST` | `/api/recordings` | Save a recording (MongoDB required) |
| `DELETE` | `/api/recordings/:id` | Delete a recording (MongoDB required) |
| `GET` | `/api/calibrations` | List calibration profiles (MongoDB required) |
| `POST` | `/api/calibrations` | Save a calibration profile (MongoDB required) |
| `DELETE` | `/api/calibrations/:id` | Delete a calibration profile (MongoDB required) |

## Build and lint

```bash
npm run frontend:build
npm --prefix frontend run lint
```

The production frontend output is generated in `frontend/dist/`.
