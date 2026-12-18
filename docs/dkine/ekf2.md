# EKF2: The PX4 Navigation Filter

**Architecture, error-state formulation, round-earth mechanisation and symbolic code generation with SymForce**

---

## Abstract

EKF2 is the inertial navigation filter at the core of the PX4 autopilot. It fuses a strapdown
inertial solution with GNSS, barometric, magnetic, air-data, optical-flow, range-finder,
external-vision and other aiding sources to estimate attitude, velocity, position, sensor biases,
the Earth magnetic field, wind and terrain height. This paper describes the current
implementation in detail. It covers the software architecture and the delayed-fusion-horizon
timing scheme, the 24-dimensional error-state formulation on $SO(3)\times\mathbb{R}^{21}$, the
round-earth (WGS-84) strapdown mechanisation with latitude-dependent gravity, the discrete-time
covariance propagation, the Joseph-stabilised sequential scalar measurement update and its use for
*partial* (Schmidt-type) updates, the observation models, and the fusion-control logic that
manages aiding sources. The paper also explains how the filter equations are derived symbolically
and compiled to embedded C++ with SymForce, and uses the terrain state to show how a new state is
added. The structure follows the talk *A Tour of the New EKF2* by M. Bresciani (PX4 Developer
Summit 2026) [1]. All implementation detail is taken from the PX4 source code [10].

> **Sources and scope.** Statements attributed to the talk come from its YouTube auto-generated
> English captions and chapter markers [1]. They are cited as **[1, mm:ss]**, so each one can be
> checked against the video. Captions paraphrase speech and contain recognition errors, so the
> paper reports the speaker's points rather than quoting at length. Every equation and
> implementation claim is taken from the PX4 source tree (branch `dkine`, commit `85a0868acb`),
> with file paths so that each can be checked. Where the talk and the code differ, for example
> because a roadmap item has since been merged, the paper says so.

---

## Contents

1. [Introduction](#1-introduction)
2. [Notation, frames and conventions](#2-notation-frames-and-conventions)
3. [Software architecture](#3-software-architecture)
4. [State definition](#4-state-definition)
5. [Error-state formulation](#5-error-state-formulation)
6. [Nominal-state propagation on a round Earth](#6-nominal-state-propagation-on-a-round-earth)
7. [Error-covariance propagation](#7-error-covariance-propagation)
8. [Measurement update](#8-measurement-update)
9. [Observation models](#9-observation-models)
10. [Case study: the terrain state](#10-case-study-the-terrain-state)
11. [Fusion control](#11-fusion-control)
12. [Robustness and fault handling](#12-robustness-and-fault-handling)
13. [The output predictor](#13-the-output-predictor)
14. [SymForce: symbolic derivation and code generation](#14-symforce-symbolic-derivation-and-code-generation)
15. [Computational considerations](#15-computational-considerations)
16. [Outlook](#16-outlook)
17. [References](#references)

[Appendix A: Implementation milestones](#appendix-a-implementation-milestones) ·
[Appendix B: Source map](#appendix-b-source-map)

---

## 1. Introduction

A small UAV navigation filter must meet several competing requirements:

- **Sensor timing.** Sensors run at very different rates and with different, often large,
  latencies. GNSS, for example, may arrive 100–200 ms after the epoch it describes.
- **Fault tolerance.** Any aiding source may be unavailable, degraded or faulty.
- **Embedded cost.** The filter runs at 100 Hz or faster on a microcontroller in single-precision
  floating point.
- **Observability.** Observability changes with the flight regime: heading is unobservable in
  hover without a magnetometer, terrain is unobservable without a range sensor, and so on.

EKF2 addresses these as follows:

1. It runs the Kalman filter on a **delayed time horizon**, where all measurements are
   available, and recovers a low-latency output with a separate **output predictor** (§3.3,
   §13).
2. It is a **multiplicative / error-state EKF (ESKF)**, so that the attitude covariance is
   minimal (3×3) and the error dynamics stay close to linear (§5).
3. It uses a **round-earth** strapdown mechanisation in geodetic coordinates with double-precision
   position storage. This removes the flat-earth approximation for long-range and high-latitude
   (though not polar) flight (§6).
4. It processes every observation as a sequence of **scalar updates** with a
   **Joseph-stabilised** covariance update. The Joseph form stays valid for deliberately
   sub-optimal gains, which enables **partial updates** (§8).
5. It derives every Jacobian and covariance expression **symbolically** with SymForce and
   **generates** the C++ code automatically. Adding a state or a measurement therefore becomes a
   change to a Python model, not a hand derivation (§14).

### 1.1 The talk

The talk [1] was given at the PX4 Developer Summit, part of Open Source Summit Europe 2026 in
Prague, by the EKF2 maintainer (Auterion). It lasts about 20 minutes, followed by 15 minutes of
questions. Its stated aim is to summarise the large changes made to EKF2 over the preceding two
to three years "and give you a good reason to upgrade" [1, 00:32]. The speaker also notes that the
estimator has changed so much that the name "EKF2" is now historical [1, 00:01].

| Chapter [1] | Start | Content | Section here |
|---|---|---|---|
| Introduction to EKF2 | 00:00 | Motivation, scope | §1 |
| Navigation and filtering | 01:22 | GNC; the EKF as IMU-driven predictor with aiding; fault detection is the hard part | §1, §12 |
| IMU pipeline and processing | 04:26 | Two IMU paths, coning compensation, delayed horizon, output predictor | §3.3–3.5, §13 |
| Global vs local navigation | 07:27 | Flat-earth local frame replaced by geodetic position; latitude-dependent gravity | §6 |
| Total vs error states | 10:32 | Additive quaternion EKF replaced by a left-error ESKF | §5 |
| States and covariance | 14:22 | 25 states; terrain state; consider states and the Joseph form | §4, §8.3–8.4, §10 |
| Symbolic Jacobian derivation | 16:50 | SymForce; airspeed example; full regeneration in seconds | §14 |
| Sensor aid sources | 17:59 | New sources; per-sensor enable switches | §9, §11 |
| Roadmap and future work | 18:37 | GNSS pipeline, order-invariant fusion, square-root filtering, multi-EKF | §16 |
| Q&A | 19:45 | Equivariant filters, poles, flat-earth symptoms, multi-EKF, gyro spoofing | §6.5, §16 |

The talk dates the main changes by PX4 release:

| Release | Change [1] |
|---|---|
| up to v1.14 | Total-state ("additive") EKF with a 4-parameter quaternion attitude state [1, 10:32] |
| v1.15 | Error-state formulation with a left (earth-frame) attitude error [1, 10:32–13:31] |
| v1.16 (2025) | Global navigation: position as latitude, longitude, altitude; terrain height moved into the main state [1, 07:30–10:00, 15:30] |
| v1.18 | Latitude-dependent gravity model; most aiding sources can be switched on and off [1, 10:00, 18:31] |

The talk names the delayed-fusion architecture, the error-state formulation, the round-earth
mechanisation, the terrain state, the Joseph form and SymForce as the main improvements. The
remaining sections take these in the order of the filter's data flow rather than the order of
the talk.

A remark from the talk frames the whole design: the extended Kalman filter itself is decades old
and well understood; "the hardest part is usually to detect faults", because every sensor fails
in its own way: airspeed tubes clog, GNSS receivers are jammed or spoofed, and magnetometers sit
next to power cables [1, 02:30–03:01]. Much of the code described in §11 and §12 exists for that
reason.

## 2. Notation, frames and conventions

| Symbol | Meaning |
|---|---|
| $\mathcal{B}$ | Body frame, FRD (forward-right-down), fixed to the IMU |
| $\mathcal{N}$ | Local navigation frame, NED (north-east-down), at the vehicle position |
| $\mathcal{E}$ | Earth-centred Earth-fixed (ECEF) frame |
| $\mathcal{I}$ | Inertial frame |
| $\mathbf{q}$ | Unit quaternion, body $\to$ NED, Hamilton convention, stored $[w,x,y,z]$ |
| $\mathbf{R}=\mathbf{R}(\mathbf{q})$ | Rotation matrix $\mathcal{B}\to\mathcal{N}$ (`_R_to_earth`) |
| $\otimes$ | Quaternion product |
| $\mathrm{Exp}(\boldsymbol\theta)$ | Quaternion of the rotation vector $\boldsymbol\theta$ (axis-angle) |
| $[\mathbf{a}]_\times$ | Skew-symmetric matrix with $[\mathbf{a}]_\times\mathbf{b}=\mathbf{a}\times\mathbf{b}$ |
| $\varphi,\lambda,h$ | Geodetic latitude, longitude, altitude (WGS-84) |
| $\Delta\boldsymbol\theta,\ \Delta\mathbf{v}$ | IMU delta-angle and delta-velocity over $\Delta t$ |
| $\mathbf{P}$ | Error-state covariance, $24\times 24$ |
| $\mathbf{H}$ | Observation Jacobian with respect to the error state (a row vector for a scalar observation) |
| $y$ | Innovation, **predicted minus measured** (PX4 convention) |
| $S$ | Innovation variance |

Terminology follows the PX4 navigation terminology guide [11]. *Heading* and *yaw* are synonyms:
both mean the direction of the body $x$-axis projected onto the horizontal plane, measured
clockwise from true north. *Course* means the direction of the ground velocity, and is distinct
from heading.

**Innovation sign.** Throughout the code the innovation is $y = h(\hat{\mathbf{x}}) - z$, so the
error-state correction is $\delta\hat{\mathbf{x}} = -\mathbf{K}y$. Many textbooks use the opposite
sign, and the equations below follow the code.

## 3. Software architecture

### 3.1 Module layer

EKF2 is a PX4 module (`src/modules/ekf2/EKF2.cpp`). It runs as a `ScheduledWorkItem` that is
triggered by new IMU data on uORB: `sensor_combined` in single-instance mode, or `vehicle_imu` in
multi-instance mode. Each run reads the latest samples of all subscribed sensors, pushes them into
the estimator library, calls `Ekf::update()`, and publishes the results and diagnostics.

With `EKF2_MULTI_IMU` and `EKF2_MULTI_MAG` set, PX4 runs one EKF2 instance per (IMU,
magnetometer) pair, up to `EKF2_MAX_INSTANCES` (9 on most targets, 2 on memory-constrained ones). Each instance publishes on its
own `estimator_*` topics. An `EKF2Selector` chooses the primary instance and republishes its
outputs on the vehicle-level topics that the controllers consume.

```mermaid
flowchart LR
    subgraph Sensors
        IMU0[IMU 0]:::s
        IMU1[IMU 1]:::s
        MAG[Magnetometers]:::s
        GNSS[GNSS]:::s
        BARO[Barometers]:::s
        AUX["Airspeed / Flow / Range /<br/>Vision / Beacons"]:::s
    end
    subgraph EKF2_module["ekf2 module (one work item per instance)"]
        E0["EKF2 instance 0<br/>(IMU 0, MAG 0)"]
        E1["EKF2 instance 1<br/>(IMU 1, MAG 0)"]
        En["EKF2 instance N"]
    end
    SEL["EKF2Selector<br/>error scores, switching"]
    OUT["vehicle_attitude<br/>vehicle_local_position<br/>vehicle_global_position<br/>vehicle_odometry<br/>wind"]
    CTRL["Controllers, navigator,<br/>commander, MAVLink"]

    IMU0 --> E0
    IMU1 --> E1
    IMU0 --> En
    MAG & GNSS & BARO & AUX --> E0 & E1 & En
    E0 -- "estimator_status,<br/>estimator_*" --> SEL
    E1 --> SEL
    En --> SEL
    SEL --> OUT --> CTRL
    classDef s fill:#eef,stroke:#88a
```

*Figure 1: Module-level data flow.*

**Instance selection.** Let $r_v$, $r_p$ and $r_h$ be the velocity, horizontal-position and
height innovation test ratios that an instance reports (§8.1). The selector
(`EKF2Selector.cpp`) computes a combined score for each instance $i$:

$$
c_i = \max\!\Big(\tfrac12\,(r_{v,i}+r_{p,i}),\ r_{h,i}\Big),
$$

It also accumulates a relative score against the currently selected instance $s$:

$$
\rho_i \leftarrow \mathrm{sat}_{[-L,L]}\!\big(\rho_i + (c_i - c_s)\big)
\quad\text{if } c_i - c_s > 0 \ \text{or}\ c_i - c_s < -\epsilon_{\text{sel}},
$$

where $\epsilon_\text{sel}$ is `EKF2_SEL_ERR_RED`, default 0.2. The threshold is set to zero when
an IMU fault has been detected but not attributed to a device. The selector switches to instance
$i$ in two cases:

- the instance is healthy, $\rho_i$ is at or below a negative threshold, and it has not been
  selected in the last 10 s; or
- the current primary is unhealthy. In that case the selector prefers instances without a
  sustained warning and instances that use a different IMU.

A gyro or accelerometer fault reported by the sensor voter marks every instance that uses that
device as unhealthy immediately.

### 3.2 Library layer

The estimator library (`src/modules/ekf2/EKF/`) has no uORB dependencies, so it can run in unit
tests and in log replay. Its main classes are:

| Class | Role |
|---|---|
| `EstimatorInterface` | Sensor ingest: down-samples the IMU, holds the ring buffers, compensates measurement delays, stores parameters and status flags |
| `Ekf` (derives from `EstimatorInterface`) | Nominal state, covariance, prediction, fusion control, all aiding-source logic, resets |
| `OutputPredictor` | Propagates the state at full IMU rate on the *current* time horizon and tracks the delayed EKF state (§13) |
| `EKFGSF_yaw` | Gaussian-sum bank of small yaw filters used to recover heading (§12.1) |
| `BiasEstimator` / `HeightBiasEstimator` / `PositionBiasEstimator` | Scalar or 2-D Kalman filters that estimate the offsets of non-reference height and position sources (§11.3) |
| `sym::*` (generated) | SymForce-generated covariance-prediction and observation functions (§14) |

```mermaid
flowchart TB
    subgraph Ingest["EstimatorInterface: current time horizon"]
        IMUin["setIMUData()"] --> DS["ImuDownSampler<br/>(to EKF2_PREDICT_US)"]
        DS --> IMUBUF[("IMU ring buffer<br/>length about delay_max / dt")]
        SENSin["setGpsData(), setMagData(), setBaroData(), ...<br/>timestamp minus sensor delay"] --> OBSBUF[("Observation ring buffers")]
        IMUin --> OP_PRED["OutputPredictor::calculateOutputStates()<br/>full-rate strapdown"]
    end
    subgraph Core["Ekf::update(): delayed time horizon"]
        POP["pop oldest IMU sample<br/>t_delayed"] --> INIT{"filter<br/>initialised?"}
        INIT -- no --> TILT["initialiseTilt() from accel,<br/>initialiseCovariance()"]
        INIT -- yes --> BI["updateIMUBiasInhibit()"]
        BI --> PC["predictCovariance()<br/>sym::PredictCovariance + Q"]
        PC --> PS["predictState()<br/>round-earth strapdown"]
        PS --> CF["controlFusionModes()<br/>pop observations older than t_delayed,<br/>run each aid-source state machine"]
        CF --> FUSE["sequential scalar updates<br/>Joseph-form P update<br/>accumulated error-state correction"]
    end
    IMUBUF --> POP
    OBSBUF --> CF
    FUSE --> OP_CORR["OutputPredictor::correctOutputStates()"]
    OP_CORR --> OP_PRED
    OP_PRED --> PUB["published estimate<br/>(current time)"]
```

*Figure 2: Library-level architecture and per-cycle control flow (`ekf.cpp: Ekf::update`).*

### 3.3 The delayed fusion time horizon

Each sensor sample is time-stamped at its measurement epoch. `EstimatorInterface` subtracts the
configured sensor delay (for example `EKF2_BARO_DELAY` and `EKF2_MAG_DELAY`) and half an average
EKF period before pushing the sample into a per-sensor ring buffer.

The IMU buffer has length

$$
N_\text{IMU} = \max\!\Big(2,\ \Big\lceil \frac{\texttt{EKF2\_DELAY\_MAX}}{\texttt{EKF2\_PREDICT\_US}} \Big\rceil\Big),
$$

which is 20 with the defaults of 200 ms and 10 ms. The oldest IMU sample in that buffer defines
the **delayed time horizon** $t_d$, and the EKF predicts and fuses at $t_d$. During fusion control,
each observation buffer is popped for the first sample older than the current delayed IMU sample
(`pop_first_older_than`). Each measurement is therefore fused against the state at (almost) its
own epoch, with no state augmentation and no re-propagation.

The observation buffers have length
$N_\text{obs}=\min\big(\mathrm{round}(1.5\,\texttt{EKF2\_DELAY\_MAX}/\texttt{EKF2\_PREDICT\_US}),\,N_\text{IMU}\big)$.
Samples that arrive faster than the minimum interval
$(t_\text{now}-t_d)/(N_\text{obs}-1)$ are dropped, so that no sample is overwritten before it
reaches the fusion horizon.

```
time ─────────────────────────────────────────────────────────────────────────▶
       t_d (fusion horizon)                                         t_now
        │◀───────────────── up to EKF2_DELAY_MAX ──────────────────▶│
IMU buf ●──●──●──●──●──●──●──●──●──●──●──●──●──●──●──●──●──●──●──●  (down-sampled)
        ▲ EKF predicts here, fuses all observations with t_obs <= t_d
GNSS         ○(t_meas)                     ○                      ← arrives ~100–200 ms late
Baro    ○  ○  ○  ○  ○  ○  ○  ○  ○  ○  ○  ○  ○  ○  ○  ○  ○  ○  ○
Output predictor: full-rate IMU strapdown from t_d to t_now, corrected toward the EKF at t_d ──▶ ★
```

*Figure 3: Delayed-horizon timing. ★ is the published, low-latency estimate.*

The talk gives the reason for the delayed horizon in one example. GNSS typically arrives about
100 ms after its epoch, so the other sensor data is buffered until the GNSS sample reaches the
fusion horizon, and "everything agrees together" [1, 06:31–07:00]. The alternative is to fuse
each measurement on arrival, against a state that has moved on since the measurement epoch. That
introduces a delay-dependent bias that the filter cannot model.

### 3.4 Upstream IMU pipeline: two paths and coning compensation

The talk stresses that the IMU data takes **two separate paths** from the driver
[1, 04:32–05:31]:

```mermaid
flowchart LR
    DRV["IMU driver<br/>(FIFO up to 32 kHz,<br/>typically published at ~800 Hz)"] --> CAL["calibration<br/>(offset, scale, rotation)"]
    CAL --> VI["vehicle_imu<br/>trapezoidal integration +<br/>coning correction<br/>(IMU_INTEG_RATE, default 200 Hz)"]
    CAL --> VAV["vehicle_angular_velocity<br/>low-pass + notch / dynamic notch<br/>(IMU_GYRO_CUTOFF, IMU_GYRO_DNF_EN)"]
    VI -- "Δθ, Δv<br/>no low-pass filtering" --> EKF["ekf2<br/>down-sample to EKF2_PREDICT_US<br/>(default 100 Hz)"]
    VAV -- "filtered ω, ω̇<br/>up to ~1 kHz" --> RC["rate controller"]
    EKF --> OPP["output predictor<br/>→ vehicle_attitude,<br/>local / global position"]
```

*Figure 3b: The two IMU paths (`src/modules/sensors/vehicle_imu`, `vehicle_angular_velocity`).*

- **Control path.** The rate controller runs at up to about 1 kHz. It needs low noise and low
  latency, so the gyro signal goes through low-pass and (dynamic) notch filters.
- **Estimation path.** The EKF must *not* see a filtered signal. In the Q&A the speaker explains
  that "vibration is still motion": a correctly integrated vibration is real kinematics. Only
  for the controller does vibration cause harm, because it feeds back through the motors
  [1, 34:00–34:31]. The estimation path therefore integrates and down-samples only.

**Coning compensation.** If the body rotates about two axes at once, as under vibration, the
delta angle cannot be obtained by integrating each gyro axis independently. Rotations do not
commute, and naive integration produces a *rectified* error, which acts as a bias
[1, 05:31–06:31]. `sensors::IntegratorConing` (`src/modules/sensors/Integrator.hpp`) applies the
Savage [13] second-order correction. For trapezoidal sub-interval increments $\Delta\boldsymbol\alpha_k$
accumulated into $\boldsymbol\alpha_{k-1}=\sum_{j<k}\Delta\boldsymbol\alpha_j$, the correction is

$$
\boldsymbol\beta \leftarrow \boldsymbol\beta + \tfrac12\Big(\boldsymbol\alpha_{k-1}+\tfrac16\Delta\boldsymbol\alpha_{k-1}\Big)\times\Delta\boldsymbol\alpha_k,
\qquad
\Delta\boldsymbol\theta = \boldsymbol\alpha_N + \boldsymbol\beta .
$$

The cross product is the first non-commutativity term in the Bortz rotation-vector equation,
$\dot{\boldsymbol\phi}\approx\boldsymbol\omega+\tfrac12\boldsymbol\phi\times\boldsymbol\omega$.
Under pure coning motion, where two axes oscillate in quadrature, its mean is non-zero and
proportional to the coning amplitude squared times frequency. That mean is the pseudo-bias that
an uncompensated integrator would feed into the gyro-bias states.

### 3.5 IMU down-sampling

Raw IMU deltas, typically at 200 Hz to several kHz, are accumulated to the EKF period
$\Delta t_\text{EKF}\approx$ `EKF2_PREDICT_US` (default 10 ms) by `ImuDownSampler`. For the
$i$-th raw sample with $\mathbf{C}_i = \mathbf{R}(\mathrm{Exp}(\Delta\boldsymbol\theta_i))$, the
accumulators update as

$$
\mathbf{q}_\text{acc} \leftarrow \mathbf{q}_\text{acc}\otimes \mathrm{Exp}(\Delta\boldsymbol\theta_i),
\qquad
\Delta\mathbf{v}_\text{acc} \leftarrow \mathbf{C}_i^\top \Delta\mathbf{v}_\text{acc}
+ \tfrac12\big(\Delta\mathbf{v}_i + \mathbf{C}_i^\top \Delta\mathbf{v}_i\big).
$$

The accumulated delta-velocity is thus always resolved in the body frame at the *end* of the
accumulation interval. Each new increment is taken at the mid-point of its own sub-interval, which
is a trapezoidal treatment of rotation during the interval. The accumulated rotation is returned
as $\Delta\boldsymbol\theta = \mathrm{Log}(\mathbf{q}_\text{acc})$. Accelerometer clipping flags
are OR-ed per axis.

## 4. State definition

The state is defined in a single place: the SymForce `Values` object in
`EKF/python/ekf_derivation/derivation.py`. From it, the code generator produces the C++
`StateSample` struct and the tangent-space index table `State::*` in `generated/state.h`.

| # | State | Symbol | Storage dim | Tangent (error) dim | Tangent index | Unit |
|---|---|---|---|---|---|---|
| 1 | Attitude (body→NED) | $\mathbf{q}$ | 4 | 3 ($\delta\boldsymbol\theta$) | 0–2 | – |
| 2 | Velocity, NED | $\mathbf{v}$ | 3 | 3 | 3–5 | m/s |
| 3 | Position | $\mathbf{p}$ (see below) | 3 | 3 | 6–8 | m |
| 4 | Gyro bias | $\mathbf{b}_g$ | 3 | 3 | 9–11 | rad/s |
| 5 | Accelerometer bias | $\mathbf{b}_a$ | 3 | 3 | 12–14 | m/s² |
| 6 | Earth magnetic field, NED | $\mathbf{m}_I$ | 3 | 3 | 15–17 | gauss |
| 7 | Body magnetic bias | $\mathbf{m}_B$ | 3 | 3 | 18–20 | gauss |
| 8 | Horizontal wind, NE | $\mathbf{w}$ | 2 | 2 | 21–22 | m/s |
| 9 | Terrain vertical position (down) | $t$ | 1 | 1 | 23 | m |
| | **Total** | | **25** | **24** | | |

The talk counts the same 25 states, nine of which are sensor biases (gyro, accelerometer and
magnetometer) [1, 16:01]. Apart from the position representation and the terrain state, the set
has hardly changed in about a decade [1, 14:31]. The speaker gives the reasons for the bias states:

- An unmodelled bias keeps pulling the solution in one direction.
- Biases drift with temperature.
- Estimating them on-line removes the need for very accurate calibration and temperature
  compensation [1, 15:00].

Wind is mostly useful on fixed-wing vehicles [1, 15:30].

The magnetic and wind states can be removed at build time (`CONFIG_EKF2_MAGNETOMETER`,
`CONFIG_EKF2_WIND`). The derivation is then rerun with `--disable_mag` / `--disable_wind`, and all
indices and generated functions shrink to match (§14.4).

**Position representation.** The *nominal* horizontal position is not held in the state vector.
It is held in a double-precision geodetic object `LatLonAlt _gpos` $=(\varphi,\lambda,h)$. Float32
cannot represent metre-level positions over continental distances. The *error* state
$\delta\mathbf{p}$ is a 3-vector in local NED metres. The nominal `_state.pos` is kept at
$[0,0,-h]^\top$: horizontal components are zero, and the down component mirrors the altitude
because the optical-flow and height-above-ground models need it.

The talk highlights this split between the nominal position and its error [1, 14:31]. The nominal
position is geodetic, but its uncertainty "we still kept in meters in the north-east-down frame".
A variance in metres² is directly interpretable and well scaled for float32. A variance of
latitude in degrees² ("milli-degrees", in the speaker's words) is neither.

## 5. Error-state formulation

### 5.1 Nominal, true and error states

Following Solà [2], the true state $\mathbf{x}_t$ is the composition of a nominal state
$\mathbf{x}$, propagated with the full nonlinear kinematics, and a small error state
$\delta\mathbf{x}\in\mathbb{R}^{24}$, which the filter estimates through its covariance
$\mathbf{P}=\mathbb{E}[\delta\mathbf{x}\,\delta\mathbf{x}^\top]$:

$$
\mathbf{x}_t = \mathbf{x}\boxplus\delta\mathbf{x},
\qquad
\begin{cases}
\mathbf{q}_t = \mathrm{Exp}(\delta\boldsymbol\theta)\otimes\mathbf{q}
\;\approx\; \begin{bmatrix}1\\ \tfrac12\delta\boldsymbol\theta\end{bmatrix}\otimes\mathbf{q},\\[4pt]
(\varphi,\lambda,h)_t = (\varphi,\lambda,h)\boxplus\delta\mathbf{p}\quad(\S 6.4),\\[2pt]
\mathbf{z}_t = \mathbf{z}+\delta\mathbf{z}\quad\text{for every other (Euclidean) block } \mathbf{z}.
\end{cases}
$$

**The attitude error is a left (global) perturbation.** $\delta\boldsymbol\theta$ is a small
rotation resolved in the NED frame, not in the body frame. Two consequences follow:

- The variances `P[0:3,0:3]` are directly the NED roll-, pitch- and heading-axis uncertainties
  (`getRotVarNed()`). The heading error is simply component 2, which makes it easy to decorrelate
  or inhibit heading in isolation (§11.4).
- The discrete error-state transition for attitude does not depend on the measured angular rate
  (§7.1).

### 5.2 Why an error-state filter

**What it replaced.** Up to v1.14, EKF2 was a *total-state* or *additive* EKF [1, 10:32–12:00].
The four quaternion parameters were ordinary state elements, and the update applied
$\mathbf{q}^+=\mathbf{q}^-+\mathbf{K}_q\,y$ followed by normalisation. The talk explains the
problem with an analogy: adding a small matrix to a rotation matrix generally does not give a
rotation matrix. Adding a small vector to a unit quaternion likewise leaves the unit sphere
$S^3$. Normalisation projects the result back, but that projection is not the correction the
Kalman update computed. The uncertainty model is also wrong. The $4\times4$ covariance assigns
variance to individual quaternion components, "and that's kind of meaningless because the
parameters are not representing themselves the rotation" [1, 12:00]. That covariance is also
singular in the direction normal to $S^3$.

The talk then gives the group-theoretic view [1, 12:00–12:30]. The rotation error is a
3-vector, and it is composed with the nominal rotation by the group product, so the corrected
attitude is again a rotation. Its covariance is $3\times3$ and has a geometric meaning: it splits
directly into tilt uncertainty and heading uncertainty [1, 12:30–13:03].

**Why the left (earth-frame) error.** The quaternion product does not commute, so the error can
multiply the nominal state on the left or on the right. EKF2 chose the left side
[1, 13:03]. With $\mathbf{q}_t=\mathrm{Exp}(\delta\boldsymbol\theta)\otimes\mathbf{q}$, the error
$\delta\boldsymbol\theta$ is resolved in NED, so heading uncertainty is $P_{\theta_z\theta_z}$
alone, independent of the current attitude. The speaker's reason was heading. With a left error,
a large heading uncertainty is a large variance in one well-defined coordinate. It does not
spread across all three body axes as the vehicle rotates, and the filter "can still navigate
without having issues" [1, 13:31]. The talk reports the effect on vehicles with no magnetometer
or a poor one [1, 13:31–14:00]:

- With the ESKF, an initial heading error of 90° to 100° converges "super quickly" once the
  vehicle moves.
- With the total-state filter, an initial error of 10° to 20° caused noticeable wobbling for
  about 30 s.

Mathematically, the improvement follows from the linearisation. In the total-state filter the
quaternion Jacobians are evaluated at a wrong attitude, and the error grows with the attitude
error. In the left-error ESKF the attitude block of $\mathbf{F}$ does not depend on the measured
rate (§7.1). The velocity block couples to $\delta\boldsymbol\theta$ only through
$[\mathbf{R}\tilde{\mathbf{a}}]_\times$, which for heading is the horizontal specific force. So a
large heading error enters the linearisation in a structured way. (Strictly, a 90° error is well
outside any small-angle regime. Convergence from there relies on the GSF heading estimator and
its emergency reset (§12.1), as well as on the ESKF itself.)

The general advantages of an error-state filter are:

1. **Minimal attitude parameterisation.** The quaternion has 4 parameters but 3 degrees of
   freedom. A full-state EKF on $\mathbf{q}$ carries a rank-deficient $4\times4$ block and needs ad
   hoc normalisation. In the ESKF the covariance lives in the 3-D tangent space, and the nominal
   quaternion is renormalised exactly after each step.
2. **Near-linear error dynamics.** The error state stays close to zero. Second-order terms are
   negligible, and the Jacobians are evaluated at the origin of the error space.
3. **Separation of concerns.** The nominal state can be propagated with high-fidelity kinematics
   (round earth, Coriolis, transport rate) while the covariance uses a simpler linearised model.
   EKF2 exploits this (§7.4).

### 5.3 Injection and reset

After an update produces an error estimate $\delta\hat{\mathbf{x}}$, it is injected into the
nominal state by `Ekf::fuse()`:

$$
\mathbf{q}\leftarrow \mathrm{normalise}\big(\mathrm{Exp}(\delta\hat{\boldsymbol\theta})\otimes\mathbf{q}\big),\quad
(\varphi,\lambda,h)\leftarrow(\varphi,\lambda,h)\boxplus\delta\hat{\mathbf{p}},\quad
\mathbf{z}\leftarrow \mathrm{sat}(\mathbf{z}+\delta\hat{\mathbf{z}}),
$$

after which the error mean is implicitly reset to zero. Each block is saturated to a physical
range: velocity to ±1000 m/s, biases to their parameterised limits, $\mathbf{m}_I$ to ±1 G, wind
to ±100 m/s and terrain to ±10 km.

The rigorous ESKF reset would also transform the covariance,
$\mathbf{P}\leftarrow\mathbf{G}\mathbf{P}\mathbf{G}^\top$, with
$\mathbf{G}=\mathrm{blkdiag}(\mathbf{I}-[\tfrac12\delta\hat{\boldsymbol\theta}]_\times,\mathbf{I})$.
EKF2 omits this step, which is the common $\mathbf{G}\approx\mathbf{I}$ approximation [2]:
the correction is second order for the small corrections a well-tuned filter produces.

## 6. Nominal-state propagation on a round Earth

**What it replaced.** Before v1.16, EKF2 navigated in a *local-level* frame. At start-up the
filter fixed an origin, and all global measurements were projected onto a flat-earth tangent
plane about it. Gravity was a single constant [1, 07:30–09:02]. The talk gives three reasons for
replacing this:

1. **Range.** The approximation is adequate near the origin and degrades at 50 to 100 km.
   Moving and resetting the origin is "always just approximations" [1, 07:30–08:02].
2. **Sensor quality.** Users fit better inertial sensors, up to ring-laser gyros, and expect
   better results. "You can have the best sensor in the world" and still get an inaccurate
   result if the mechanisation is approximate [1, 08:02–08:31].
3. **Gravity.** A constant gravity is "in general good enough" for MEMS accelerometers whose
   scale-factor error is similar in size, but it is one more approximation [1, 08:31–09:02].

Since v1.16 the position state is geodetic latitude, longitude and altitude, in a frame fixed to
the rotating Earth (ECEF) [1, 09:02–09:30]. Consequently:

- There is no origin to move.
- The filter "doesn't care about the linearization point" of a local frame.
- The local frame becomes a pure output projection: "the EKF itself doesn't even know that there
  is a local frame afterwards" [1, 09:30–10:00].
- A latitude-dependent gravity model follows in v1.18 [1, 10:00].

`Ekf::predictState()` integrates the strapdown equations in the local-level (NED) frame on a
WGS-84 ellipsoid [7, ch. 5]. Let $\Delta t_\theta$ and $\Delta t_v$ be the down-sampled IMU
intervals.

### 6.1 Earth-rate, transport-rate and gravity

The Earth rotation rate $\Omega=7.292115\times10^{-5}$ rad/s resolved in NED is

$$
\boldsymbol\omega_{ie}^{n}=\Omega\begin{bmatrix}\cos\varphi\\0\\-\sin\varphi\end{bmatrix}.
$$

The transport rate, which is the rotation of the NED frame caused by motion over the curved
Earth, is (`LatLonAlt::computeAngularRateNavFrame`)

$$
\boldsymbol\omega_{en}^{n}=\begin{bmatrix}
\dfrac{v_E}{R_E+h}\\[8pt]
-\dfrac{v_N}{R_N+h}\\[8pt]
-\dfrac{v_E\tan\varphi}{R_E+h}
\end{bmatrix},
\qquad
R_N=\frac{a(1-e^2)}{(1-e^2\sin^2\varphi)^{3/2}},\quad
R_E=\frac{a}{\sqrt{1-e^2\sin^2\varphi}},
$$

with $a=6\,378\,137$ m and $e=0.0818191908425$. $R_N$ and $R_E$ are the meridian and transverse
radii of curvature.

Normal gravity on the ellipsoid follows the Somigliana formula [8]
(`LatLonAlt::Wgs84::gravity`):

$$
g(\varphi)=g_e\,\frac{1+k\sin^2\varphi}{\sqrt{1-e^2\sin^2\varphi}},
\qquad g_e=9.7803253359\ \text{m/s}^2,\ k=0.001931851353.
$$

This captures the variation from 9.780 m/s² at the equator to 9.832 m/s² at the poles. A constant
$g_0=9.80665$ m/s² would introduce a vertical specific-force error of up to
$\approx 0.026$ m/s², which the vertical accelerometer bias would otherwise have to absorb.
$\boldsymbol\omega_{ie}^n$ and $g$ are recomputed whenever latitude changes by more than 1°.

### 6.2 Attitude

The bias-corrected delta angle is compensated for the rotation of the navigation frame:

$$
\Delta\boldsymbol\theta_c=\Delta\boldsymbol\theta-\mathbf{b}_g\,\Delta t_\theta
-\mathbf{R}^\top\big(\boldsymbol\omega_{ie}^n+\boldsymbol\omega_{en}^n\big)\Delta t_\theta,
\qquad
\mathbf{q}_{k+1}=\mathrm{normalise}\big(\mathbf{q}_k\otimes\mathrm{Exp}(\Delta\boldsymbol\theta_c)\big).
$$

### 6.3 Velocity

$$
\mathbf{v}_{k+1}=\mathbf{v}_k
+\mathbf{R}_{k+1}\big(\Delta\mathbf{v}-\mathbf{b}_a\Delta t_v\big)
+\Big(\mathbf{g}^n-\big(2\boldsymbol\omega_{ie}^n+\boldsymbol\omega_{en}^n\big)\times\mathbf{v}_k\Big)\Delta t_v,
\qquad \mathbf{g}^n=[0,0,g(\varphi)]^\top.
$$

The Coriolis term $-2\boldsymbol\omega_{ie}\times\mathbf{v}$ is about $1.5\times10^{-3}$ m/s² at
10 m/s. That is small, but it is systematic, and over long GNSS-denied segments it produces
position drift of the same order as a mid-grade accelerometer bias. The result is clamped to
±`EKF2_VEL_LIM`.

### 6.4 Position and the geodetic retraction

Position is integrated trapezoidally:

$$
(\varphi,\lambda,h)_{k+1}=(\varphi,\lambda,h)_k\boxplus\tfrac12(\mathbf{v}_k+\mathbf{v}_{k+1})\Delta t_v,
$$

where, for a small NED displacement $\delta\mathbf{p}=[\delta n,\delta e,\delta d]^\top$, the
retraction $\boxplus$ and its inverse $\boxminus$ are the first-order curvilinear maps implemented
by `LatLonAlt::operator+` and `operator-`:

$$
(\varphi,\lambda,h)\boxplus\delta\mathbf{p}=
\Big(\varphi+\frac{\delta n}{R_N+h},\ \ \lambda+\frac{\delta e}{(R_E+h)\cos\varphi},\ \ h-\delta d\Big),
$$

$$
(\varphi_1,\lambda_1,h_1)\boxminus(\varphi_2,\lambda_2,h_2)=
\big[(\varphi_1-\varphi_2)(R_N+h_1),\ (\lambda_1-\lambda_2)(R_E+h_1)\cos\varphi_1,\ -(h_1-h_2)\big]^\top.
$$

The same $\boxplus$ injects the position correction (§5.3). The same $\boxminus$ forms the
horizontal position innovation against a geodetic measurement, for example GNSS:
$\mathbf{y}_{p}=(\hat\varphi,\hat\lambda,\cdot)\boxminus(\varphi_m,\lambda_m,\cdot)$
(`fuseHorizontalPositionCore`). There is no tangent-plane projection about a fixed origin inside
the filter. The local NED position published in `vehicle_local_position` is an output-side
projection about the local origin (`MapProjection`). As a result the filter works for long-range
flight, where an azimuthal-equidistant projection about a distant origin degrades.

### 6.5 Limits of the geodetic representation

**Poles.** Latitude and longitude are a chart on the ellipsoid, not a global parameterisation.
The east component of the retraction divides by $(R_E+h)\cos\varphi$
(`LatLonAlt::deltaLatLonToDeltaXY`), and the transport rate contains $\tan\varphi$. Both are
singular at $\varphi=\pm90^\circ$, and longitude itself is undefined at the poles. The filter
therefore does **not** support flight over the poles. In the Q&A the speaker agrees ("of course
it has a singularity"). A non-singular alternative would be an $n$-vector-type representation
[16], the analogue of moving from Euler angles to quaternions. It is more complicated and has not
been needed so far [1, 23:30–24:30]. Near, but not at, the poles the mechanisation remains
correct. The east increments are well conditioned as long as $\cos\varphi$ is not small compared
with the step size divided by $R_E$.

**What the old flat-earth filter got wrong.** Asked what a user would observe beyond 100 km with
the pre-v1.16 filter, the speaker describes subtle effects [1, 25:00–26:00]:

- GNSS observations increasingly correct heading in the wrong direction, because the flat-earth
  geometry no longer matches the measurement geometry.
- Extended dead reckoning does not follow the Earth's curvature.
- With continuous aiding, most of the error is absorbed by the bias states and the generous
  tuning. The symptom is then a slowly degrading accuracy in which aiding sources "start to
  fight more and more", not an outright failure.

In estimation terms, a model error is aliased into the bias states and inflates the innovation
statistics. That is hard to diagnose from logs, and it motivates removing the approximation
rather than tuning around it.

## 7. Error-covariance propagation

### 7.1 Discrete-time error dynamics

`derivation.py` derives the error dynamics directly in discrete time. It writes the true and
nominal one-step propagations symbolically, subtracts them, and differentiates with respect to
the error state and the noise at $\delta\mathbf{x}=\mathbf{0}$, $\mathbf{n}=\mathbf{0}$. The model
used for the Jacobians is

$$
\begin{aligned}
\mathbf{q}_t' &= \mathbf{q}_t\otimes \mathrm{Exp}\big((\boldsymbol\omega_m-\mathbf{b}_{g,t}-\mathbf{n}_g)\Delta t\big),\\
\mathbf{v}_t' &= \mathbf{v}_t+\big(\mathbf{R}_t(\mathbf{a}_m-\mathbf{b}_{a,t}-\mathbf{n}_a)+\mathbf{g}\big)\Delta t,\\
\mathbf{p}_t' &= \mathbf{p}_t+\mathbf{v}_t\Delta t,
\end{aligned}
$$

where $\boldsymbol\omega_m=\Delta\boldsymbol\theta/\Delta t$ and $\mathbf{a}_m=\Delta\mathbf{v}/\Delta t$.
All other states follow a random walk.

**Attitude.** With $\mathbf{q}_t=\mathrm{Exp}(\delta\boldsymbol\theta)\otimes\mathbf{q}$ and the
error defined by $\mathrm{Exp}(\delta\boldsymbol\theta')=\mathbf{q}_t'\otimes\mathbf{q}'^{*}$,
dropping $O(\Delta t^2)$ terms:

$$
\mathrm{Exp}(\delta\boldsymbol\theta')
=\mathrm{Exp}(\delta\boldsymbol\theta)\otimes\mathbf{q}\otimes
\mathrm{Exp}\!\big(-(\delta\mathbf{b}_g+\mathbf{n}_g)\Delta t\big)\otimes\mathbf{q}^{*}
\;\Rightarrow\;
\boxed{\delta\boldsymbol\theta'=\delta\boldsymbol\theta-\mathbf{R}\,\delta\mathbf{b}_g\,\Delta t-\mathbf{R}\,\mathbf{n}_g\,\Delta t.}
$$

The measured rate cancels exactly, which is a property of the left-perturbation convention. In the
generated `PredictCovariance` the `gyro` argument is in fact unused (`(void)gyro;`).

**Velocity.** With $\mathbf{R}_t\approx(\mathbf{I}+[\delta\boldsymbol\theta]_\times)\mathbf{R}$ and
$\tilde{\mathbf{a}}=\mathbf{a}_m-\mathbf{b}_a$:

$$
\delta\mathbf{v}'=\delta\mathbf{v}-[\mathbf{R}\tilde{\mathbf{a}}]_\times\,\delta\boldsymbol\theta\,\Delta t
-\mathbf{R}\,\delta\mathbf{b}_a\,\Delta t-\mathbf{R}\,\mathbf{n}_a\,\Delta t.
$$

**Position.** $\delta\mathbf{p}'=\delta\mathbf{p}+\delta\mathbf{v}\,\Delta t$.

### 7.2 Transition and noise-input matrices

Ordering the error state as
$[\delta\boldsymbol\theta,\delta\mathbf{v},\delta\mathbf{p},\delta\mathbf{b}_g,\delta\mathbf{b}_a,\delta\mathbf{m}_I,\delta\mathbf{m}_B,\delta\mathbf{w},\delta t]$:

$$
\mathbf{F}=\begin{bmatrix}
\mathbf{I}_3 & \mathbf{0} & \mathbf{0} & -\mathbf{R}\Delta t & \mathbf{0} & \mathbf{0}\\
-[\mathbf{R}\tilde{\mathbf{a}}]_\times\Delta t & \mathbf{I}_3 & \mathbf{0} & \mathbf{0} & -\mathbf{R}\Delta t & \mathbf{0}\\
\mathbf{0} & \mathbf{I}_3\Delta t & \mathbf{I}_3 & \mathbf{0} & \mathbf{0} & \mathbf{0}\\
\mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{I}_3 & \mathbf{0} & \mathbf{0}\\
\mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{I}_3 & \mathbf{0}\\
\mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{I}_{9}
\end{bmatrix},
\qquad
\mathbf{G}=\begin{bmatrix}
\mathbf{0} & -\mathbf{R}\Delta t\\
-\mathbf{R}\Delta t & \mathbf{0}\\
\mathbf{0}_{18\times3} & \mathbf{0}_{18\times3}
\end{bmatrix},
$$

with noise vector $[\mathbf{n}_a;\mathbf{n}_g]$ and

$$
\mathbf{P}^- = \mathbf{F}\mathbf{P}\mathbf{F}^\top+\mathbf{G}\,\mathrm{diag}(\sigma_{a,x}^2,\sigma_{a,y}^2,\sigma_{a,z}^2,\sigma_g^2,\sigma_g^2,\sigma_g^2)\,\mathbf{G}^\top+\mathbf{Q}_\text{rw}.
$$

Here $\sigma_g$ is `EKF2_GYR_NOISE` (default 0.015 rad/s) and $\sigma_a$ is `EKF2_ACC_NOISE`
(default 0.35 m/s²). On any axis that is clipping, or when bad vertical accelerometer data has
been detected, $\sigma_{a}$ is raised to a large value (`BADACC_BIAS_PNOISE`).

These matrices are written here for exposition; the implementation never forms them. SymForce
computes $\mathbf{F}\mathbf{P}\mathbf{F}^\top+\mathbf{G}\mathbf{Q}_u\mathbf{G}^\top$ symbolically,
eliminates common subexpressions, and emits straight-line code (§14).

### 7.3 Random-walk process noise $\mathbf{Q}_\text{rw}$

The non-kinematic states have identity dynamics. `Ekf::predictCovariance` adds their process
noise directly to the diagonal:

| State | Increment to $P_{ii}$ per step | Gate |
|---|---|---|
| $\mathbf{b}_g$ | $(\Delta t\,\sigma_{b_g})^2$ | only while $P_{ii}<\sigma_g^2$ |
| $\mathbf{b}_a$ | $(\Delta t\,\sigma_{b_a})^2$ | only while $P_{ii}<\sigma_{a,i}^2$ |
| $\mathbf{m}_I$, $\mathbf{m}_B$ | $(\Delta t\,\sigma_{m_I})^2$, $(\Delta t\,\sigma_{m_B})^2$ | only while $P_{ii}<\sigma_{mag}^2$ |
| $\mathbf{w}$ | $\big(\sigma_w(1+k_w\lvert\dot h\rvert)\big)^2\Delta t$ | only while $P_{ii}<\sigma_{w,0}^2$; $\dot h$ low-pass filtered |
| $t$ | $(\Delta t\,\sigma_t)^2+(\Delta t\,\sigma_{\nabla t})^2\lVert\mathbf{v}_{NE}\rVert^2$ | unless range finder is the height reference |

The gates bound the variance growth of weakly observable states. The terrain term grows with
ground speed, which models an unknown terrain gradient $\sigma_{\nabla t}$ (`EKF2_TERR_GRAD`).
The wind noise is scaled with climb rate, because wind shear is encountered mostly during altitude
changes.

### 7.4 Implementation details

- **Block-sparse prediction.** States after position have $\mathbf{F}_{ii}=\mathbf{I}$ and no IMU
  noise. Their rows of the upper triangle of $\mathbf{P}^-$ equal those of $\mathbf{P}$.
  `predict_covariance()` therefore returns only the first 9 rows (attitude, velocity, position) of
  the upper triangle, as a $9\times24$ block. The C++ copies them into both triangles to enforce
  exact symmetry. The generated function costs about 1800 floating-point operations.
- **Mismatch between Jacobian model and propagation model.** The nominal propagation includes
  Earth rate, transport rate, Coriolis and latitude-dependent gravity. The Jacobian model in §7.1
  is flat-earth and non-rotating with constant $g$. The omitted terms enter $\mathbf{F}$ at about
  $10^{-4}$ rad/s × $\Delta t$ or less, below the IMU noise floor of the target sensors. This is
  standard practice for low-cost INS [7].
- **Heading decorrelation.** If heading is not observable (§11.4), the heading row and column of
  $\mathbf{P}$ are zeroed and the variance is capped at `EKF2_HEAD_NOISE`² after each prediction.
  This prevents spurious heading corrections through cross-covariances.
- **Variance limits without distorting correlations.** `constrainStateVariances()` applies
  physical bounds to the diagonal. Clipping an upper bound would *increase* the correlation
  coefficients and can destabilise the filter. EKF2 instead fuses a pseudo-measurement of the
  single state with zero innovation and $R=10\,P_{ii}$. This shrinks $P_{ii}$ by a factor
  $10/11$ and scales the cross-covariances consistently.

## 8. Measurement update

### 8.1 Sequential scalar fusion and gating

Every observation, scalar or vector, is processed as a sequence of scalar updates. The
measurement-noise matrix is diagonal by construction, so this is exact for the linearised
problem and avoids any matrix inversion. For a scalar observation $z$ with model
$h(\mathbf{x})$ and noise variance $R$:

$$
y=h(\hat{\mathbf{x}})-z,\qquad
\mathbf{H}=\frac{\partial h(\hat{\mathbf{x}}\boxplus\delta\mathbf{x})}{\partial\delta\mathbf{x}}\Big|_{\delta\mathbf{x}=0},\qquad
S=\mathbf{H}\mathbf{P}\mathbf{H}^\top+R,\qquad
\mathbf{K}=\mathbf{P}\mathbf{H}^\top/S.
$$

Before fusion each aid source computes the normalised innovation test ratio

$$
r=\frac{y^2}{\gamma^2 S},
$$

with gate $\gamma$ in standard deviations (for example `EKF2_GPS_P_GATE`). The measurement is
rejected if $r>1$ on any axis, or if any quantity is non-finite (`updateAidSourceStatus`). The
filtered test ratios and innovations are published per source in `estimator_aid_src_*` messages,
and the selector uses them (§3.1).

As a numerical-health check, the code tests $S<R$. That condition means
$\mathbf{H}\mathbf{P}\mathbf{H}^\top<0$, so $\mathbf{P}$ has lost positive semi-definiteness. When
it happens, the update is aborted and the relevant covariance blocks are reinitialised.

### 8.2 Jacobians with respect to the error state

Observation models are written as functions of the nominal (storage) state. SymForce first
differentiates with respect to the 25 storage parameters. The chain rule then maps the result to
the 24-D error space (`jacobian_chain_rule` in `derivation.py`):

$$
\mathbf{H}=\frac{\partial h}{\partial\mathbf{x}}\;\frac{\partial\mathbf{x}}{\partial\delta\mathbf{x}},
\qquad
\frac{\partial\mathbf{q}}{\partial\delta\boldsymbol\theta}=\tfrac12\,[\mathbf{q}]_R\begin{bmatrix}\mathbf{0}_{1\times3}\\ \mathbf{I}_3\end{bmatrix},
$$

where $[\mathbf{q}]_R$ is the right quaternion-product matrix
($\mathbf{p}\otimes\mathbf{q}=[\mathbf{q}]_R\,\mathbf{p}$). The right product appears because the
error multiplies on the left, $\mathbf{q}_t=\delta\mathbf{q}\otimes\mathbf{q}$. All other blocks of
$\partial\mathbf{x}/\partial\delta\mathbf{x}$ are identities.

### 8.3 The Joseph-stabilised covariance update

For *any* gain $\mathbf{K}$, the posterior error is
$\delta\mathbf{x}^+=(\mathbf{I}-\mathbf{K}\mathbf{H})\delta\mathbf{x}^- -\mathbf{K}\nu$, where
$\nu\sim\mathcal{N}(0,R)$ is independent of $\delta\mathbf{x}^-$. Its covariance is therefore

$$
\boxed{\mathbf{P}^+=(\mathbf{I}-\mathbf{K}\mathbf{H})\mathbf{P}(\mathbf{I}-\mathbf{K}\mathbf{H})^\top+\mathbf{K}R\mathbf{K}^\top}
\qquad\text{(Joseph form [5])}.
$$

Expanding gives

$$
\mathbf{P}^+=(\mathbf{I}-\mathbf{K}\mathbf{H})\mathbf{P}
+\big(\mathbf{K}S-\mathbf{P}\mathbf{H}^\top\big)\mathbf{K}^\top.
$$

The familiar short form $(\mathbf{I}-\mathbf{K}\mathbf{H})\mathbf{P}$ is therefore correct
**only** for the optimal gain $\mathbf{K}=\mathbf{P}\mathbf{H}^\top/S$. The Joseph form has two
advantages:

1. **Numerical robustness.** It is a sum of a congruence transform and a PSD term, so it
   preserves symmetry and positive semi-definiteness in the presence of round-off. This matters in
   float32. The short form subtracts two nearly equal matrices and can lose definiteness when
   $R\ll\mathbf{H}\mathbf{P}\mathbf{H}^\top$.
2. **Validity for sub-optimal gains.** It gives the true posterior covariance when gain entries
   have been altered deliberately. This is what makes partial updates possible (§8.4).

**Efficient $O(n^2)$ evaluation.** Forming $(\mathbf{I}-\mathbf{K}\mathbf{H})\mathbf{P}(\cdot)^\top$
explicitly costs $O(n^3)$. Following Bierman [4], `accumulateMeasurementUpdate()` evaluates

$$
\mathbf{P}_\text{tmp}=\mathbf{P}-\mathbf{K}(\mathbf{P}\mathbf{H}^\top)^\top,\qquad
\mathbf{P}^+=\mathbf{P}_\text{tmp}-(\mathbf{P}_\text{tmp}\mathbf{H}^\top)\mathbf{K}^\top+\mathbf{K}R\mathbf{K}^\top
$$

element-wise on the lower triangle, then mirrors it. $\mathbf{P}_\text{tmp}$ is never stored. The
product $\mathbf{P}\mathbf{H}^\top$ is computed with a sparse kernel over the non-zero entries of
$\mathbf{H}$; most observations touch only a handful of states, as in
$\mathbf{H}_\text{HAGL}=[\ldots,-1_{(p_D)},\ldots,+1_{(t)}]$. The summation order is preserved, so
the result is bit-identical to the dense product. For a direct observation of state $j$
(GNSS velocity and position, baro height), `accumulateDirectStateMeasurement()` uses
$\mathbf{P}\mathbf{H}^\top=\mathbf{P}_{:,j}$.

### 8.4 Partial updates (Schmidt–Kalman "consider" states)

A **partial update** fuses a measurement but deliberately leaves a subset of states unchanged.
The gain is replaced by $\mathbf{K}'=\mathbf{D}\mathbf{K}$, where $\mathbf{D}$ is a diagonal
selection matrix with $D_{ii}\in\{0,1\}$. This is the Schmidt–Kalman, or "consider state",
filter [6].

The talk presents this as the ability to "lock" a state on demand [1, 16:01–16:31]. The Kalman
gain for that state is changed so that the state is frozen. Its value and uncertainty are still
used in the computation, but it is not updated. This matters for unobservable or weakly
observable states, which "otherwise ... will just start to wander around". The speaker states
that supporting this required the switch to the Joseph form, which is "a bit more complicated",
"also much more stable numerically", and "led to pretty good results" [1, 16:31]. The algebra
below shows why the switch is necessary. Using $\mathbf{K}'$ in the Joseph form gives:

- **Unchanged marginal variance.** If $K'_i=0$, row $i$ of $\mathbf{I}-\mathbf{K}'\mathbf{H}$ is
  $\mathbf{e}_i^\top$, so $P^+_{ii}=\mathbf{e}_i^\top\mathbf{P}\mathbf{e}_i=P_{ii}$. A state that is
  not corrected does not gain spurious confidence.
- **Consistent cross-covariances.** $\mathbf{P}^+_{ij}$ between a considered state $i$ and an
  updated state $j$ is updated correctly, so the uncertainty of the considered state still
  propagates into the confidence of the updated states.
- **The short form fails.**
  $(\mathbf{I}-\mathbf{D}\mathbf{K}\mathbf{H})\mathbf{P}=\mathbf{P}-\mathbf{D}\mathbf{P}\mathbf{H}^\top\mathbf{H}\mathbf{P}/S$
  is not symmetric unless $\mathbf{D}$ commutes with $\mathbf{P}\mathbf{H}^\top\mathbf{H}\mathbf{P}$,
  and it underestimates the posterior covariance. A March 2024 commit, "fix joseph covariance
  update for Schmidt-Kalman filter" (Appendix A), fixed the implementation for exactly this
  non-symmetric $\mathbf{P}_\text{tmp}$ case: both indices of $\mathbf{P}_\text{tmp}$ are evaluated
  explicitly, not assumed symmetric.

EKF2 uses partial updates in many places:

| Where | Gains forced to zero | Purpose |
|---|---|---|
| `clearInhibitedStateKalmanGains()`: every update | $\delta\theta_z$ if heading not observable; $\delta\mathbf{b}_{g,i}$, $\delta\mathbf{b}_{a,i}$ if inhibited; $\mathbf{m}_I,\mathbf{m}_B$ if mag not in use | Avoid corrupting unobservable or inhibited states |
| `fuseMag()` in heading mode (`update_tilt = false`) | $\delta\theta_x,\delta\theta_y,\delta b_{g,x},\delta b_{g,y}$ | The magnetometer corrects heading only, not tilt; magnetic disturbances cannot tilt the attitude |
| `fuseMag()`, `fuseDeclination()` with `update_all_states = false` | all except $\mathbf{m}_I,\mathbf{m}_B$ | Learn the field and bias while another source (GNSS yaw, vision) owns heading |
| `fuseOptFlow()` (`update_terrain = false`) | $\delta t$ | Flow corrects velocity without moving terrain, when terrain is not observable (range finder is the height reference) |
| `fuseHaglRng()` | $\delta t$ (`update_terrain = false`) or all except $\delta t$ (`update_height = false`) | Use the range finder as a height source, a terrain source, or both |
| `fuseMag()`, heading-rate limit | all gains scaled by a common factor | Limit the heading change to 1°/s × $\Delta t$ when heading variance is large |

The table's last row scales $\mathbf{K}$ rather than zeroing entries. The Joseph form is just as
necessary there, because a scaled gain is sub-optimal.

### 8.5 Vector observations with deferred correction

For an $m$-axis observation (3-axis magnetometer, 2-axis flow, NE velocity, gravity direction) the
components are fused one at a time. The covariance is updated after each component, but the
**error-state correction is accumulated** and applied once, by `applyStateCorrection`, after the
last component. Component $j$ then uses:

- **The prior linearisation point.** $\mathbf{H}_j$ is evaluated at the *prior* state; the
  generated `Compute*YInnovVarAndH` / `Compute*ZInnovVarAndH` functions are called with the saved
  state vector.
- **The updated covariance.** $S_j=\mathbf{H}_j\mathbf{P}^{(j-1)}\mathbf{H}_j^\top+R_j$ uses the
  covariance left by the previous components.
- **A corrected innovation.** The innovation is corrected to first order for the accumulated
  correction:
  $$
  y_j\leftarrow y_j+\mathbf{H}_j\,\delta\hat{\mathbf{x}}_\text{acc},\qquad
  \delta\hat{\mathbf{x}}_\text{acc}\leftarrow\delta\hat{\mathbf{x}}_\text{acc}-\mathbf{K}_j\,y_j.
  $$

For a linear model with diagonal $\mathbf{R}$ this is algebraically identical to the batch update
$\mathbf{K}=\mathbf{P}\mathbf{H}^\top(\mathbf{H}\mathbf{P}\mathbf{H}^\top+\mathbf{R})^{-1}$. For a
nonlinear model it is the batch EKF update, linearised once at the prior. It also avoids
re-normalising the quaternion and re-projecting geodetic position between components. If a
numerical fault aborts the sequence part-way, the correction accumulated so far is applied before
the covariance reset, which keeps state and covariance consistent.

**Order invariance.** This deferred correction was listed in the talk as work in progress. The
speaker describes a pull request by M. Hauswirth that makes sequential fusion "truly order
invariant": it should not matter whether the $y$ axis is fused before the $x$ axis. At the time
of the talk the filter was "almost good, but there is still like some tiny things"
[1, 18:31–19:30]. The change has since been merged into the tree examined here (Appendix A). The
commits cite "NASA Whitepaper 2025, Algorithm 4.1" as their basis.

The problem the change solves is as follows. In the previous implementation each scalar update
was applied to the nominal state immediately, and the next component was relinearised *and
gated* at the moved state. A component that passes its gate at the prior can then fail it after
an earlier component has moved the state, or the reverse. Which components are accepted then
depends on the processing order. The commit message gives a concrete case, now a unit test
(`EkfFlowFusionOrderTest`): two optical-flow axes with $2.5\sigma$ innovations and a prior with
correlated velocity, attitude and terrain. In the old implementation the second axis was rejected
after the first had been fused (test ratio 3.0), and the state ended far from the batch solution.
The current implementation therefore does three things:

- it computes and **gates all innovations at the a priori state** ("edit residuals at the
  a priori state");
- it accumulates the correction as above;
- it applies the correction once.

The sequential result then equals the batch vector update at the linearisation point, as the
test in commit `14ca6d176e` checks.

```mermaid
flowchart LR
    A["aid source sample<br/>at t_delayed"] --> B["predict h(x), H, S<br/>(sym::Compute*)"]
    B --> C{"test ratio<br/>y² / (γ² S) ≤ 1 ?"}
    C -- no --> R["reject, log<br/>(timeout leads to reset)"]
    C -- yes --> D["K = P H^T / S<br/>(sparse P H^T)"]
    D --> E["zero / scale gains<br/>(partial update)"]
    E --> F["Joseph update of P<br/>O(n^2), symmetric"]
    F --> G["constrainStateVariances()"]
    G --> H["dx_acc -= K (y + H dx_acc)"]
    H --> I{"more<br/>axes?"}
    I -- yes --> B
    I -- no --> J["inject dx_acc into<br/>nominal state (fuse)"]
```

*Figure 4: One aid-source fusion step.*

## 9. Observation models

Each model below is written in `derivation.py`. SymForce generates its innovation variance and
Jacobian (and, where needed, the prediction); `wrap_pi` is applied to angular innovations. Direct
state observations need no generated code: $\mathbf{H}=\mathbf{e}_j^\top$.

| Source | Model $h(\mathbf{x})$ | Notes |
|---|---|---|
| GNSS / aux. velocity | $\mathbf{v}$ | Direct; antenna lever arm (`EKF2_GPS_POS_*`) compensated using $\boldsymbol\omega\times\mathbf{r}$ before fusion |
| GNSS / aux. global position | $(\hat\varphi,\hat\lambda)\boxminus(\varphi_m,\lambda_m)$ | Direct on $\delta p_N,\delta p_E$ |
| Height (baro, GNSS, vision) | $-h$ (down position) | Direct on $\delta p_D$; non-reference sources go through bias estimators (§11.3) |
| Magnetometer (3-axis) | $\mathbf{R}^\top\mathbf{m}_I+\mathbf{m}_B$ | Optional synthetic $z$ when tilt makes $z$ unreliable |
| Declination | $\operatorname{atan2}(m_{I,E},m_{I,N})$ | Fused against WMM or saved declination |
| Heading (mag heading, vision, external) | $2\,\big[\mathbf{q}\otimes\mathbf{r}^*\big]_z$ at $\mathbf{r}=\mathbf{q}$ | Small-angle heading error, independent of Euler sequence |
| Dual-antenna GNSS heading | $\operatorname{atan2}\big((\mathbf{R}\mathbf{a})_E,(\mathbf{R}\mathbf{a})_N\big)$, $\mathbf{a}=[\cos\psi_a,\sin\psi_a,0]^\top$ | $\psi_a$ = antenna baseline offset |
| Optical flow | $\displaystyle\frac{R_{33}}{\lvert t-p_D\rvert}\begin{bmatrix}v^b_y\\-v^b_x\end{bmatrix}$, $\mathbf{v}^b=\mathbf{R}^\top\mathbf{v}$ | LOS rate in a non-rotating sensor frame; flow is compensated with the flow gyro before fusion |
| Range finder (HAGL) | $t-p_D$ | $\mathbf{H}$ is constant: $-1$ at index 8, $+1$ at index 23 |
| True airspeed | $\big\lVert\mathbf{v}-[w_N,w_E,0]^\top\big\rVert$ | $\epsilon$-protected norm |
| Synthetic sideslip | $\operatorname{atan2}(v^b_{r,y},v^b_{r,x})=0$, $\mathbf{v}^b_r=\mathbf{R}^\top(\mathbf{v}-\mathbf{w})$ | Fixed-wing; makes wind observable without airspeed |
| Multirotor drag | $-\tfrac12\rho C_d\,\mathbf{v}^b_{r,xy}\lVert\mathbf{v}^b_r\rVert-C_m\mathbf{v}^b_{r,xy}$ | Bluff-body plus momentum drag; makes wind observable on multirotors |
| Gravity direction | $\mathbf{R}^\top[0,0,-1]^\top$ vs. $(\mathbf{a}_m-\mathbf{b}_a)/\lVert\cdot\rVert$ | Tilt aiding when not accelerating and without horizontal aiding |
| Body-frame velocity (vision) | $\mathbf{R}^\top\mathbf{v}$ | |
| Ranging beacon | $\lVert\mathbf{p}_b-\mathbf{p}\rVert$ | |

The talk's inventory of aid sources [1, 18:01–18:31] includes real sensors and pseudo-measurements
such as zero velocity, fake position and synthetic sideslip. It highlights three recent additions:

- **Auxiliary global position** (`aid_sources/aux_global_position/`): an alternative to GNSS,
  typically a vision-based global localiser. It is fused through the same geodetic $\boxminus$
  as GNSS (§6.4), with per-source bias estimation.
- **Ranging beacons** (`aid_sources/ranging_beacon/`): ranges to surveyed beacons.
- **Manual updates.** The operator or a companion computer can inject an external estimate through
  MAVLink commands handled in `EKF2.cpp`:
  - `VEHICLE_CMD_EXTERNAL_POSITION_ESTIMATE` →
    `Ekf::resetGlobalPosToExternalObservation()`. The external position is propagated to the
    delayed horizon with $\mathbf{v}\,\Delta t$, gated at $10\sigma$, and then fused or used for
    a reset;
  - `VEHICLE_CMD_EXTERNAL_ATTITUDE_ESTIMATE` → `resetHeadingToExternalObservation()`, which sets
    `yaw_manual` and declares heading observable;
  - `VEHICLE_CMD_EXTERNAL_WIND_ESTIMATE` → wind reset.

Since v1.18, most sources can also be switched on and off at run time [1, 18:31]. The mechanism
is the `VEHICLE_CMD_ESTIMATOR_SENSOR_ENABLE` command (`EKF2::handleSensorFusionCommand`), which
covers GNSS, optical flow, external vision, each auxiliary-global-position instance, barometer,
range finder, magnetometer, airspeed and ranging beacons. Each source is a `FusionSensor` with
two flags:

- **available**: its `EKF2_*_CTRL` parameter is not disabled;
- **enabled**: switched at run time by the command.

The source is fused only if it is *intended*, that is available ∧ enabled. The parameter
therefore acts as the reference configuration, and the command acts on top of it.

**Singularity handling.** Expressions with removable singularities, such as the norm at zero
airspeed, `atan2` at the origin, or $1/\text{HAGL}$, are written with SymForce's
$\epsilon$-aware primitives: `norm(epsilon=)`, `atan2(..., epsilon)`, and
`add_epsilon_sign(expr, var, eps)`, which substitutes $x\to x+\epsilon\,\mathrm{sgn}(x)$ with
$\mathrm{sgn}(0)=1$. Because `symforce.set_epsilon_to_symbol()` is called, $\epsilon$ becomes a
run-time argument of the generated functions: `FLT_EPSILON` for most models, `1e-3` for optical
flow. The derivatives therefore remain correct away from the singularity and bounded at it.

**Magnetometer model in detail.** The innovation $\mathbf{y}=\mathbf{R}^\top\mathbf{m}_I+\mathbf{m}_B-\mathbf{z}$
couples to attitude through

$$
\frac{\partial(\mathbf{R}^\top\mathbf{m}_I)}{\partial\delta\boldsymbol\theta}
=\mathbf{R}^\top[\mathbf{m}_I]_\times,
$$

which follows from $\mathbf{R}_t^\top\approx\mathbf{R}^\top(\mathbf{I}-[\delta\boldsymbol\theta]_\times)$.
The horizontal components of $\mathbf{m}_I$ observe heading, and the vertical component, combined
with the horizontal ones, observes tilt. In heading-only mode the tilt rows of $\mathbf{K}$ are
zeroed (§8.4). This keeps local magnetic disturbances, which mostly distort inclination, from
tilting the attitude solution.

## 10. Case study: the terrain state

Before May 2024, EKF2 estimated terrain height in a separate single-state filter that was
decoupled from the main covariance. The commit "ekf2: add terrain state" made the terrain
vertical position $t$ (down-positive, the same datum as $p_D$) the 24th error state. The steps
show the workflow that the symbolic pipeline enables:

1. **Add the state** to the `State` `Values` (`terrain = sf.V1()`) and its error symbol to the
   error-state `Values`.
2. **Write the models** that depend on it:
   - `predict_hagl(state) = state["terrain"][0] - state["pos"][2]`
   - the optical-flow model divides by $|t-p_D|$.
3. **Regenerate.** `state.h` gains `float terrain` and `State::terrain{23,1}`, and every
   generated function gains the extra row and column. Index constants in the hand-written C++
   follow automatically.
4. **Add the hand-written parts.** These are process noise (§7.3), initialisation
   ($t = p_D + \texttt{EKF2\_MIN\_RNG}$, $\sigma_t = \texttt{EKF2\_MIN\_RNG}$), reset logic, and
   the partial-update flags of §8.4.

The talk calls the earlier separate terrain estimator "a bit weird", and says that moving terrain
into the main state in v1.16 "led to good improvement for optical flow fusion and the range
sensor" [1, 15:30–16:01]. The talk also uses terrain as its example of the SymForce workflow: the
derivation is regenerated in seconds before a new state is added (§14.3). Making terrain part of
the joint state has three effects:

- **Correlation between HAGL and vertical position.** A range measurement now corrects the
  vehicle height and the terrain jointly, in proportion to their uncertainties.
- **Flow and range share one consistent HAGL.** Optical flow also observes HAGL through the
  $1/|t-p_D|$ scaling, so flow and range-finder measurements inform the same estimate with
  consistent cross-covariances to velocity.
- **Validity from the joint covariance.** Terrain validity is decided from the joint HAGL variance
  $\mathbf{H}_\text{HAGL}\mathbf{P}\mathbf{H}_\text{HAGL}^\top
  = P_{tt}+P_{p_Dp_D}-2P_{t\,p_D}$, which must stay below $\max(0.1\,\text{HAGL},\,0.5\,\text{m})^2$
  (`updateTerrainValidity`).

## 11. Fusion control

### 11.1 Aid-source state machines

`controlFusionModes()` runs, at each delayed-horizon step, a state machine for each aiding source.
The order is fixed: magnetometer, optical flow, GNSS, ranging beacons, auxiliary global position,
air data, sideslip, drag, height sources, gravity, external vision, auxiliary velocity, terrain,
zero-velocity and zero-rate updates, then fake position and fake height. Each source follows the
same pattern:

```mermaid
stateDiagram-v2
    [*] --> Inactive
    Inactive --> Starting: starting conditions pass
    Starting --> Fusing: fuse, or reset state to measurement
    Fusing --> Fusing: gate passed, fuse (rejected, skip)
    Fusing --> Reset: no fusion for reset_timeout_max
    Reset --> Fusing: states reset, covariance decorrelated
    Fusing --> Inactive: continuing conditions fail, timeout or fault
```

*Figure 5: Generic aid-source life cycle.*

Every reset is propagated to the output predictor (§13) and recorded in `state_reset_status`
counters and deltas. Downstream controllers use these to remove the step from their setpoints.

### 11.2 Initial alignment

The filter starts once a low-pass-filtered specific force lies within
$[0.8,1.2]\,g$ and the angular rate is below 15°/s. Tilt is initialised from the accelerometer:
$\mathbf{q}$ is the rotation that takes $\bar{\mathbf{a}}$ to $[0,0,-1]^\top$. Tilt alignment is
declared complete when the tilt standard deviation falls below 3°. Heading alignment comes from
the magnetometer, GNSS heading, external vision, a user-supplied heading, or the GSF estimator
(§12.1).

### 11.3 Height reference and bias estimators

Exactly one height source is the **reference**, set by `EKF2_HGT_REF` with a fixed fallback order.
Its measurements are fused directly into $\delta p_D$. Every other active height source $k$ is
modelled as $z_k = -h + b_k + \nu_k$. Its offset $b_k$ is tracked by a separate scalar Kalman
filter (`BiasEstimator`) that is not part of the main state. That filter uses the EKF altitude as
its measurement reference, with measurement variance
$\sigma_k^2+P_{p_Dp_D}$, and fuses $z_k-(-h)$ with gating. When the sign or magnitude of the
filtered innovation sequence indicates a persistent offset, the process noise is boosted. The
source is then fused in the EKF with measurement $z_k-\hat b_k$ and variance
$\sigma_k^2+\sigma_{b_k}^2$.

External-vision horizontal position uses the same pattern in two dimensions
(`PositionBiasEstimator`). This keeps the main filter small and lets the system switch reference
source without a height step.

### 11.4 Heading observability

Heading is declared observable when a heading-aiding source is active (magnetometer heading or
3-D, external vision, GNSS heading), or when north/east aiding is active and the vehicle is not at
rest. NE velocity or position aiding observes heading through the
$-[\mathbf{R}\tilde{\mathbf{a}}]_\times$ coupling in $\mathbf{F}$, but only under horizontal
acceleration. When heading is not observable, the $\delta\theta_z$ gain is zeroed in every update
and the heading covariance is decorrelated and capped (§7.4). This prevents slow, spurious heading
"learning" from noise correlations, for example while a multirotor hovers on GNSS without a
magnetometer.

### 11.5 Magnetometer modes

`EKF2_MAG_TYPE` and run-time checks select one of three modes:

- **3-D fusion** of all three axes, which updates tilt and heading. It is allowed only after
  in-flight field alignment.
- **Heading-only fusion**, which is a partial update (§8.4).
- **Field learning only** (`update_all_states = false`).

When no inertial-frame NE aiding is available, declination is also fused, against the World
Magnetic Model or a saved value. Otherwise $\mathbf{m}_I$ and the heading could rotate together
unobservably. Further checks cover:

- field-strength and inclination consistency with the WMM;
- disturbance detection;
- a heading-consistency check against NE-aided heading;
- in-flight realignment, which resets $\mathbf{m}_I,\mathbf{m}_B$ after take-off away from
  ground-level disturbances.

## 12. Robustness and fault handling

### 12.1 EKF-GSF heading estimator

Heading is the state most likely to be wrong after take-off: magnetometers suffer interference,
and without them heading is unobservable until the vehicle accelerates. EKF2 therefore runs an
independent **Gaussian-sum filter** [15] (`EKFGSF_yaw`). It has $N=5$ models, and each model $i$
has:

- its own complementary-filter AHRS for tilt (accelerometer-corrected, with centripetal
  compensation from airspeed on fixed-wing);
- a 3-state EKF on $[v_N,v_E,\psi]$, propagated with the horizontal delta-velocity rotated by its
  heading hypothesis and updated with GNSS horizontal velocity.

The yaw-estimator equations are also derived with SymForce, using a `Rot2` heading so that angle
wrapping is handled by the group structure (`yaw_estimator/derivation/derivation_yaw_estimator.py`).
After each update the weights are re-scored by the Gaussian likelihood of the innovation and
normalised:

$$
w_i\leftarrow\frac{w_i\,\mathcal{N}(\mathbf{y}_i;\mathbf{0},\mathbf{S}_i)}{\sum_j w_j\,\mathcal{N}(\mathbf{y}_j;\mathbf{0},\mathbf{S}_j)},
\qquad
\bar\psi=\operatorname{atan2}\Big(\sum_i w_i\sin\psi_i,\ \sum_i w_i\cos\psi_i\Big),
\qquad
\sigma_{\bar\psi}^2=\sum_i w_i\big(P_{\psi\psi,i}+(\psi_i-\bar\psi)^2\big).
$$

If the main filter's heading differs from $\bar\psi$ by more than 25° while the GNSS velocity
innovations fail persistently, `tryYawEmergencyReset()` takes four steps:

1. It resets the main heading to $\bar\psi$ with variance $\sigma_{\bar\psi}^2$.
2. It rotates the horizontal velocity to match.
3. It inflates the $z$-gyro-bias variance.
4. It marks the magnetometer, GNSS-heading or vision-heading source that caused the error as
   faulty.

The same estimator provides the initial in-air heading for vehicles that fly without a
magnetometer.

### 12.2 Other mechanisms

- **Accelerometer clipping and vibration.** Clipping counters per axis, and a likelihood that the
  inertial solution is "falling" (persistent positive vertical innovations), raise accelerometer
  process noise and inhibit accelerometer-bias learning. Vertical innovations are then limited
  rather than rejected.
- **Bias-learning inhibition.** Accelerometer-bias gains are zeroed during high manoeuvre levels,
  measured by peak-hold-filtered rate and acceleration against `EKF2_ABL_GYRLIM` and
  `EKF2_ABL_ACCLIM`. On ground and with gravity or fake-position aiding, an axis is only
  considered observable when it is within 15° of vertical.
- **Zero-velocity and zero-rate updates** while the vehicle is at rest, and **fake position and
  height** fusion when no aiding is available. Together they bound drift and keep $\mathbf{P}$
  well conditioned before take-off.
- **Numerical guards.** These are the $S<R$ checks (§8.1), saturation of all states (§5.3),
  pseudo-measurement variance limiting (§7.4), the variance ratio limit within a state group, and
  full covariance reinitialisation as a last resort.

## 13. The output predictor

The EKF state lags real time by up to `EKF2_DELAY_MAX`, which is unacceptable for control. The
`OutputPredictor` runs a second, lightweight strapdown at full IMU rate on the *current* time
horizon. It is corrected continuously towards the EKF solution at the delayed horizon by a
complementary filter (`output_predictor.cpp`; see also the original description in
`EKF/documentation/Output Predictor.pdf`).

**Propagation**, at every incoming IMU sample (the `vehicle_imu` deltas, `IMU_INTEG_RATE`, default 200 Hz):

$$
\mathbf{q}_o\leftarrow\mathbf{q}_o\otimes\mathrm{Exp}\big(\Delta\boldsymbol\theta-\mathbf{b}_g\Delta t+\mathbf{R}_o^\top\boldsymbol\delta_\theta^n\big),\quad
\mathbf{v}_o\leftarrow\mathbf{v}_o+\mathbf{R}_o(\Delta\mathbf{v}-\mathbf{b}_a\Delta t)+\mathbf{g}^n\Delta t,\quad
\mathbf{p}_o\leftarrow\mathbf{p}_o+\tfrac12(\mathbf{v}_o^-+\mathbf{v}_o)\Delta t .
$$

Each output sample is pushed into a ring buffer aligned with the IMU buffer. The oldest output
sample is therefore at $t_d$, the EKF fusion horizon.

**Correction**, after each EKF update at $t_d$:

- **Attitude.** The earth-frame error between EKF and output at $t_d$ is
  $\delta\boldsymbol\theta_e=2\,\mathrm{vec}\big(\mathbf{q}_\text{EKF}\otimes\mathbf{q}_o(t_d)^{-1}\big)$.
  A correction rate
  $$
  \boldsymbol\delta_\theta^n=k_\theta\,\delta\boldsymbol\theta_e,\qquad
  k_\theta=\frac{\Delta t_\text{IMU}}{2\,\max(t_\text{now}-t_d,\ \Delta t_\text{IMU})}
  $$
  is applied to every subsequent delta angle. Two attitudes integrated from the same gyro keep a
  constant earth-frame error, so the correction computed at $t_d$ is valid at $t_\text{now}$. The
  gain is scaled with the actual delay, which keeps the damping near 0.7.
- **Velocity and position.** A PI correction is applied to **every element of the buffer**, which
  removes the delay from the correction loop and permits high gain:
  $$
  \Delta\mathbf{v}_c=k_v\,\mathbf{e}_v+0.1\,k_v^2\!\sum\mathbf{e}_v,\qquad
  \Delta\mathbf{p}_c=k_p\,\mathbf{e}_p+0.1\,k_p^2\!\sum\mathbf{e}_p,\qquad
  k_{v,p}=\frac{\Delta t_\text{EKF}}{\tau_{v,p}},
  $$
  where $\mathbf{e}_v=\mathbf{v}_\text{EKF}-\mathbf{v}_o(t_d)$, $\mathbf{e}_p$ is defined likewise,
  and $\tau_{v,p}$ are `EKF2_TAU_VEL` and `EKF2_TAU_POS` (default 0.25 s).
- **Vertical channel.** A separate vertical channel, a PD loop tuned for about 5 % overshoot,
  provides a vertical velocity that is kinematically consistent with the vertical position, which
  the altitude controller needs.
- **Geodetic reference.** Output positions are held relative to a geodetic reference that is
  moved to the EKF position at each correction. Output position is therefore also round-earth
  and double-precision at its base.

Output position is reported at the body origin, not the IMU, by removing the rotated lever arm
`EKF2_IMU_POS_*`. Velocity is corrected for $\boldsymbol\omega\times\mathbf{r}_\text{IMU}$.

## 14. SymForce: symbolic derivation and code generation

### 14.1 What SymForce is

**SymForce** [3] is an open-source (Apache-2.0) Python/C++ library for symbolic computation and
code generation in robotics, developed at Skydio and published at RSS 2022. It has three parts:

1. **Symbolic toolkit** built on SymEngine (default, for speed) or SymPy. It adds
   first-class geometry types (`Rot2`, `Rot3`, `Pose3`, ...) that implement **Lie-group
   operations**: `compose`, `inverse`, `to_tangent` / `from_tangent`, `retract` / `local_coordinates`,
   `storage_dim()` / `tangent_dim()`, and Jacobians taken in the tangent space. It also provides
   structured containers (`Values`) for heterogeneous states.
2. **Code generator** that turns a symbolic Python function into flattened, branch-free C++ (or
   Python, CUDA and others). It applies global **common-subexpression elimination**, exploits
   sparsity of outputs, and emits templated functions with no dynamic memory.
3. **Optimisation library** for nonlinear least squares and factor graphs. PX4 does **not** use
   this part.

SymForce also has a systematic treatment of singularities through an $\epsilon$ symbol. Functions
such as `atan2`, `norm` and `sign` take an `epsilon` argument, so generated code is
singularity-free without hand-placed guards.

**SymForce in the talk** [1, 16:31–18:01]. The talk introduces SymForce as "a Python tool that
was developed by Skydio", open source, and used in EKF2 for two kinds of linearisation: the
observation Jacobians and the covariance prediction. The speaker makes four points:

1. **Model in, Jacobian out.** The slide shows the airspeed model. The developer writes the
   norm of the relative velocity, calls the Jacobian helper, and returns the result (§14.5).
2. **Speed.** Re-deriving the whole estimator takes about **5 seconds**, so a change of
   formulation can be tried immediately.
3. **It enabled the large changes.** The ESKF switch and the terrain state were done this way,
   "because then you can regenerate it super easily".
4. **Before SymForce.** A re-derivation "took like a couple of hours". It "was all done in
   MATLAB and manually copy-pasting. It was a mess."

The repository history fills in the steps between. Per the talk, the original equations came
from MATLAB symbolic scripts, whose output was pasted into C++ by hand. Those scripts lived in the
former ECL library, a separate repository, and are not in this repository's history. Around 2020
the derivation was ported to a SymPy script (`1191a0efe6`, "SymPy covariance") that printed C code
with CSE but still required manual integration. The migration to SymForce began in September 2022 with the
airspeed fusion (`29ebef1f74`, "ekf2: migrate fuse_airspeed to SymForce"). During the migration,
unit tests compared the SymPy and SymForce outputs numerically (`299e6058e3`, `df084d65e3`). The
5-second figure is the speaker's. SymForce is not installed in the environment used to write this
paper, so the figure was not measured here.

### 14.2 How PX4 uses it

```mermaid
flowchart LR
    subgraph Python["Offline / build time (Python, SymForce)"]
        M["derivation.py<br/>State = Values(quat_nominal = Rot3, vel = V3, ...)<br/>process model, observation models"]
        U["utils/derivation_utils.py<br/>generate_px4_function()<br/>generate_px4_state()"]
        M -- "symbolic Jacobians,<br/>P_new = A P A^T + G Q G^T,<br/>H = dh/dx dx/d(dx)" --> CG["symforce.codegen<br/>Codegen.function(..., CppConfig)<br/>CSE, sparsity"]
        U --> CG
        CG --> PP["post-process:<br/>Eigen to matrix::,<br/>std::min/max to math::,<br/>reserved identifiers"]
    end
    PP --> GEN[("generated/*.h<br/>state.h<br/>predict_covariance.h<br/>compute_*_innov_var_and_h.h")]
    subgraph Cpp["Firmware (C++)"]
        GEN --> EKF["Ekf::predictCovariance()<br/>fuseMag(), fuseOptFlow(), ...<br/>sym::PredictCovariance(state.vector(), P, ...)"]
    end
    K["Kconfig:<br/>CONFIG_EKF2_MAGNETOMETER,<br/>CONFIG_EKF2_WIND"] -. "disabled: --disable_mag / --disable_wind,<br/>regenerate into build dir" .-> M
```

*Figure 6: The SymForce pipeline in PX4.*

The EKF2 derivation uses SymForce as follows (`derivation.py`):

- **State as a Lie-group product.** The state is a `Values` container with
  `quat_nominal = sf.Rot3()`, which has storage dimension 4 and tangent dimension 3, together with
  `sf.V3`, `sf.V2` and `sf.V1` blocks. `State.storage_dim()` = 25 and `State.tangent_dim()` = 24
  are obtained automatically, as is the tangent index of each block (`BuildTangentStateIndex`).
  These generate `StateSample` and `State::{idx,dof}` in `state.h`, with a `static_assert` that
  the struct is layout-compatible with `matrix::Vector<float,25>`.
- **Discrete-time error-state derivation.** As in §7.1, the true state is built as
  `Rot3(Quaternion(xyz = δθ/2, w = 1)) * q` plus Euclidean errors. Both true and nominal states are
  propagated, the error is formed as `2 * vec(q_t q^*)`, and `sympy` simplifications drop
  $\Delta t^2$ terms and substitute $\lVert\mathbf{q}\rVert^2=1$. The Jacobians
  `A = jacobian(state_error)` and `G = jacobian(noise)` are evaluated at zero error and zero noise.
  The derivation is written in discrete time, so the discretisation is chosen per term at
  modelling time; no continuous-time model is discretised block-wise afterwards.
- **Covariance prediction as one expression.** `P_new = A*P*A.T + G*var_u*G.T` is formed
  symbolically. The lower triangle is zeroed so that no code is generated for it, and only the
  rows up to the last kinematic state are returned (§7.4). After CSE the result is about 1800
  operations of straight-line code: 144 intermediate terms plus the output assignments.
- **Observation functions.** Each `compute_*` function returns the innovation variance
  $S=\mathbf{H}\mathbf{P}\mathbf{H}^\top+R$ and $\mathbf{H}^\top$, and sometimes the prediction or
  innovation. $\mathbf{H}$ comes from `jacobian_chain_rule` (§8.2). For vector observations, a
  first function computes axis $x$ (and the innovations of all axes), and separate `*_y_*` and
  `*_z_*` functions recompute $S$ and $\mathbf{H}$ with the updated $\mathbf{P}$ during sequential
  fusion (§8.5). Generating $S$ jointly with $\mathbf{H}$ lets CSE share terms between
  $\mathbf{H}$ and $\mathbf{H}\mathbf{P}\mathbf{H}^\top$.
- **Sparsity-aware output.** `CppConfig(zero_initialization_sparsity_threshold=1)` makes the
  generator emit `setZero()` followed by assignments of the non-zero entries only. For example,
  `ComputeHaglH` contains no arithmetic at all, just `_h(8,0) = -1; _h(23,0) = 1;`.
- **Post-processing for PX4.** `generate_px4_function` rewrites `Eigen` to PX4's `matrix`
  library and `std::min/max` to `math::min/max`, and lower-cases `_X` identifiers, which are
  reserved in C++. The generated headers are templated on `Scalar` and instantiated with `float`.

The same utilities generate the EKF-GSF yaw-estimator equations
(`yaw_estimator/derivation/derivation_yaw_estimator.py`). That derivation uses `sf.Rot2` for the
heading and a closed-form protected $2\times2$ inverse for the innovation covariance.

### 14.3 What this buys

- **Correctness.** Hand-integrated EKF Jacobians were a recurring source of subtle errors.
  Earlier EKF2 versions used MATLAB and then SymPy scripts, with the output copied into C++ by
  hand. A symbolic derivation from a single model removes that class of bug, and the model is
  readable and reviewable as code.
- **Extensibility.** Adding a state or a measurement is a local change to the Python model plus
  a regeneration. Indices, matrix sizes and all generated functions update consistently. The
  terrain state (§10) and the ranging-beacon observation were added this way.
- **Performance.** CSE and sparsity give code that matches or beats careful hand optimisation.
  The deterministic, allocation-free straight-line code suits real-time embedded targets.

### 14.4 Build integration

The generated headers are **checked into the tree** (`EKF/python/ekf_derivation/generated/`), so
ordinary builds need neither Python nor SymForce. `src/modules/ekf2/CMakeLists.txt`:

- detects whether `symforce` is importable;
- enables regeneration when `EKF2_SYMFORCE_GEN` is on, and forces it on when a board's Kconfig
  disables the magnetometer or wind states. The derivation then reruns with `--disable_mag` /
  `--disable_wind` into the build directory, and the state vector shrinks accordingly;
- provides an `ekf2_symforce_generate` target that regenerates the default in-tree files.

To change the model, edit `derivation.py` and run `python3 derivation.py` in
`EKF/python/ekf_derivation/`, or build the `ekf2_symforce_generate` target. Commit the updated
`generated/*.h` together with the hand-written fusion code that consumes them.

### 14.5 Worked example: the airspeed observation

The talk uses the true-airspeed model to show the workflow [1, 17:00]. The complete model in
`derivation.py` is:

```python
def compute_airspeed_h(state: VState, epsilon: sf.Scalar) -> (VTangent, VTangent):
    state = vstate_to_state(state)                       # flat 25-vector -> structured Values
    wind = sf.V3(state["wind_vel"][0], state["wind_vel"][1], 0.0)
    vel_rel = state["vel"] - wind
    airspeed_pred = vel_rel.norm(epsilon=epsilon)        # sqrt(|v - w|^2 + epsilon)
    H = jacobian_chain_rule(airspeed_pred, state)        # d h / d(delta x), 1 x 24
    return H.T
```

Mathematically, with $\mathbf{v}_r=\mathbf{v}-[w_N,w_E,0]^\top$ and
$h_\epsilon=\sqrt{\lVert\mathbf{v}_r\rVert^2+\epsilon}$,

$$
\frac{\partial h_\epsilon}{\partial\delta\mathbf{v}}=\frac{\mathbf{v}_r^\top}{h_\epsilon},\qquad
\frac{\partial h_\epsilon}{\partial\delta\mathbf{w}}=-\frac{[v_{r,N},\,v_{r,E}]}{h_\epsilon},\qquad
\text{all other blocks }=\mathbf{0}.
$$

The $\epsilon$ makes the Jacobian bounded at $\mathbf{v}_r=\mathbf{0}$: it vanishes there instead
of being undefined. In flight, $\epsilon=$ `FLT_EPSILON` has no measurable effect. Attitude does
not appear, because the model uses the earth-frame relative velocity and does not depend on
$\mathbf{q}$, so the chain-rule block $\partial\mathbf{q}/\partial\delta\boldsymbol\theta$
multiplies zeros. SymForce generates `compute_airspeed_h.h`:

```cpp
template <typename Scalar>
matrix::Matrix<Scalar, 24, 1> ComputeAirspeedH(const matrix::Matrix<Scalar, 25, 1>& state,
                                              const Scalar epsilon) {
  // Total ops: 14
  const Scalar _tmp0 = -state(23, 0) + state(5, 0);   // v_E - w_E   (storage indices)
  const Scalar _tmp1 = -state(22, 0) + state(4, 0);   // v_N - w_N
  const Scalar _tmp2 = std::pow(Scalar(std::pow(_tmp0, Scalar(2)) + std::pow(_tmp1, Scalar(2)) +
                                       epsilon + std::pow(state(6, 0), Scalar(2))),
                                Scalar(Scalar(-1) / Scalar(2)));   // 1 / h_eps
  const Scalar _tmp3 = _tmp1 * _tmp2;
  const Scalar _tmp4 = _tmp0 * _tmp2;
  matrix::Matrix<Scalar, 24, 1> _res;
  _res.setZero();
  _res(3, 0) = _tmp3;   _res(4, 0) = _tmp4;   _res(5, 0) = _tmp2 * state(6, 0);   // velocity
  _res(21, 0) = -_tmp3; _res(22, 0) = -_tmp4;                                     // wind
  return _res;
}
```

(Comments added here; the generated file has none.) The listing shows the features described
above:

- **Two index spaces.** Inputs use storage indices: velocity is 4–6 and wind is 22–23 in the
  25-vector. Outputs use tangent indices: velocity is 3–5 and wind is 21–22 in the 24-vector.
- **Shared subexpression.** $1/h_\epsilon$ is computed once by CSE and reused.
- **Sparse output.** The output is written sparsely after `setZero()`.
- **Cost.** The whole function costs 14 operations.

Writing the same function by hand is easy. Writing the 24-row covariance prediction or the
three-axis magnetometer Jacobian by hand, and keeping them consistent through a change of state
definition, is where the generator pays off.

## 15. Computational considerations

- **Covariance prediction:** about 1800 flops (generated) plus $O(n)$ diagonal process noise.
  Only a $9\times24$ block is computed; the remaining 15 rows are unchanged.
- **Scalar update:** sparse $\mathbf{P}\mathbf{H}^\top$ costs $O(n\cdot\mathrm{nnz}(\mathbf{H}))$,
  and the Joseph update is $O(n^2)$: 300 lower-triangle entries for $n=24$, a few
  multiply-adds each. There is no matrix inversion anywhere in the main filter.
- **Precision:** float32 throughout, except geodetic position (double) and the timestamps. The
  Joseph form, enforced symmetry, variance limits and the $S<R$ checks are what make float32
  viable.
- **Rate:** the EKF runs at `EKF2_PREDICT_US` (default 100 Hz). Only the output predictor runs at
  the rate of the incoming IMU deltas (`IMU_INTEG_RATE`, default 200 Hz).

## 16. Outlook

### 16.1 Roadmap presented in the talk

The talk closes with four work items [1, 18:31–19:30]. The table gives their status in the tree
examined here (commit `85a0868acb`).

| Item [1] | Description | Status in this tree |
|---|---|---|
| **GNSS pipeline refactor** | Split GNSS velocity/position from GNSS heading; improve the receiver selector so that GNSS fallback behaves better | Partly merged: GNSS heading now has its own topic and buffer (`eb8f2f9b42`, #27102), receivers are checked individually (`4ad48205df`, #28520), and the receiver is re-selected on failure (`4964fa5995`, #28798) |
| **Truly order-invariant sequential fusion** | Result independent of the order in which the axes of a vector observation are fused | Merged (`a3f3b861e3`, `ee0b7c6976`, `5510811f66`, `14ca6d176e`); see §8.5 |
| **Square-root filtering** | Propagate a factor $\mathbf{S}$ with $\mathbf{P}=\mathbf{S}\mathbf{S}^\top$ (or a $\mathbf{U}\mathbf{D}\mathbf{U}^\top$ factorisation) for better numerical conditioning | Not started in this tree |
| **Multi-EKF configuration** | Per-instance choice of IMU, magnetometer, GNSS and noise parameters | Not started in this tree |

**Square-root filtering.** In float32 the conditioning of $\mathbf{P}$ is the limiting factor.
The numerical dynamic range a factorised form must represent is $\sqrt{\kappa(\mathbf{P})}$, not
$\kappa(\mathbf{P})$. That margin is substantial in EKF2, whose variances range over many orders
of magnitude (position in m² against gyro bias in (rad/s)²). Bierman's $\mathbf{U}\mathbf{D}$
scalar update [4] processes scalar measurements sequentially, and Thornton's modified
weighted Gram–Schmidt time update does the same for prediction. Both fit EKF2's sequential scalar
structure (§8.1). The open questions are cost and how partial updates (§8.4) map onto a factored
form. Zeroing entries of the gain is natural in $\mathbf{P}$ form, but needs care in factored form.

**Multi-EKF.** The current scheme (§3.1) is described in the Q&A [1, 27:00–28:31]. It builds a
matrix of IMUs × magnetometers. All instances share the same GNSS and the *same noise
parameters*, which is wrong when, for example, one IMU has lower noise but larger bias than the
other. The goal is per-instance configuration of sensors and selected tuning parameters. Audience
members reported selector problems [1, 28:31–31:00]:

- the selector hops between instances under high vibration;
- combined with a barometer fault, this causes altitude steps;
- a 10 s re-selection lock-out can, in some sequences, keep resetting.

The `EKF2_MULTI_*` parameters default to 0, but several common flight-controller boards enable
multi-EKF in their `rc.board_defaults`, for example `px4/fmu-v5`, `px4/fmu-v5x` and
`ark/fmu-v6x`. The speaker gives three reasons why multi-EKF received less attention:

- multiple instances make the number of failure modes "explode";
- replaying a multi-EKF log requires all sensors at high rate;
- IMUs are among the most reliable components, so redundancy mainly adds code.

The priority was a robust single instance. The selector's checks, based on the average innovation
test ratios (§3.1), are "quite crude". Each switch also creates a reset that must be propagated
to all controllers. In the speaker's words, the selector "needs love".

### 16.2 Directions raised in the Q&A

- **Invariant and equivariant filters.** Asked about filters that exploit Lie-group symmetry
  ([17], [18]), the speaker said these could help. They are a large change, though, and whether
  they really help is hard to show. The project's practice is to prototype a change on the side,
  demonstrate a gain, and only then migrate [1, 20:31–21:30]. The current ESKF is already one
  step in that direction. Its left error makes the attitude error dynamics independent of the
  gyro measurement (§7.1). This is the hallmark of the invariant EKF for attitude, although
  the velocity and position blocks are not group-affine in EKF2's parameterisation.
- **On-manifold pre-integration.** The speaker tried IMU pre-integration on the manifold [19]
  inside the EKF. It did not improve on the existing delta-angle/delta-velocity accumulation
  (§3.5), so it was not adopted [1, 21:00].
- **Polar navigation.** This would need a non-singular horizontal representation such as the
  $n$-vector [16]; see §6.5. Contributions are welcome [1, 24:30].
- **Model assumptions and omnidirectional vehicles.** EKF2 is IMU-driven and has no
  constant-velocity or constant-acceleration motion model: "it's predicted from the
  accelerometer itself" [1, 22:31–23:01]. It contains only two vehicle-specific assumptions:
  - zero sideslip for fixed-wing aircraft (synthetic sideslip fusion);
  - for multirotors, that the rotors produce thrust only along body $z$, which drag fusion uses
    to estimate wind.

  A fully actuated (omnidirectional) multirotor should therefore disable drag fusion, but needs
  no other change [1, 22:00–22:31].
- **Gyroscope spoofing and vibration.** Acoustic or optical injection attacks on MEMS gyros were
  raised [1, 31:00–33:01]. The speaker's view is that the gyro is critical to attitude, and there
  is no obvious software-only remedy: ignoring the gyro leaves nothing to propagate attitude with,
  and a model-based fallback would be very hard to tune. Strong vibration is more likely to bias
  the gyro (through its acceleration sensitivity), or to drive the accelerometer out of range so
  that information is lost, than to add zero-mean noise. That is "a much bigger problem" for the
  estimator than noise [1, 34:31–35:01]. Dynamic notch filtering benefits rate control but is
  deliberately not applied on the EKF path (§3.4).

### 16.3 Open items marked in the source

- Splitting the covariance prediction into separate $\mathbf{F}\mathbf{P}\mathbf{F}^\top$ and
  $\mathbf{Q}$ contributions, so that process noise can be withheld for states near their
  variance limits rather than limited afterwards (`covariance.cpp`).
- Popping IMU and output samples explicitly at the desired fusion horizon rather than taking the
  oldest buffer entry (`ekf.cpp`, `output_predictor.cpp`).
- Gyro-bias observability conditions analogous to those for the accelerometer bias
  (`ekf_helper.cpp: updateIMUBiasInhibit`).

---

## References

[1] M. Bresciani (Auterion), "A Tour of the New EKF2," *PX4 Developer Summit, part of Open Source
Summit Europe 2026*, Prague, 2026. Video: <https://youtu.be/369DQA7um7o>. Session page:
<https://osselceu2026.sched.com/event/10b39847a81a82c90d631cf2d745b6e6>. Duration 35:43,
uploaded 3 December 2026. Citations of the form [1, mm:ss] refer to positions in the video;
content is taken from YouTube's auto-generated English captions and chapter markers.

[2] J. Solà, "Quaternion kinematics for the error-state Kalman filter," arXiv:1711.02508, 2017.
<https://arxiv.org/abs/1711.02508>. (Cited in the header of `derivation.py` as the basis of the
EKF2 formulation.)

[3] H. Martiros, A. Miller, N. Bucki, et al., "SymForce: Symbolic Computation and Code
Generation for Robotics," *Robotics: Science and Systems (RSS)*, 2022.
arXiv:2204.07889. Software: <https://github.com/symforce-org/symforce>. Documentation:
<https://symforce.org>.

[4] G. J. Bierman, *Factorization Methods for Discrete Sequential Estimation*. Academic Press,
1977 (Dover reprint, 2006). (Cited in `ekf_helper.cpp` for the efficient Joseph update.)

[5] R. S. Bucy and P. D. Joseph, *Filtering for Stochastic Processes with Applications to
Guidance*. Interscience, 1968 (2nd ed., AMS Chelsea, 2005).

[6] S. F. Schmidt, "Application of state-space methods to navigation problems," in *Advances in
Control Systems*, vol. 3, C. T. Leondes, Ed. Academic Press, 1966.

[7] P. D. Groves, *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems*,
2nd ed. Artech House, 2013. (Cited in `lat_lon_alt.cpp` for the ECEF conversion; the source for
the local-navigation-frame mechanisation, radii of curvature and transport rate.)

[8] National Imagery and Mapping Agency, "Department of Defense World Geodetic System 1984: Its
Definition and Relationships with Local Geodetic Systems," NIMA TR8350.2, 3rd ed., 2000.
(WGS-84 ellipsoid constants and the Somigliana normal-gravity formula.)

[9] D. Simon, *Optimal State Estimation: Kalman, H∞, and Nonlinear Approaches*. Wiley, 2006.
(Sequential scalar processing, Joseph form, and consider/Schmidt filtering.)

[10] PX4 Autopilot source code, `src/modules/ekf2/` and `src/lib/lat_lon_alt/`, branch `dkine`,
commit `85a0868acb`. Upstream: <https://github.com/PX4/PX4-Autopilot>.

[11] PX4 User Guide, "Navigation Terminology," `docs/en/concept/navigation_terminology.md`, and
"Using the ECL EKF" / EKF2 tuning guide, `docs/en/advanced_config/tuning_the_ecl_ekf.md`.
<https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf.html>.

[12] P. Riseborough, original EKF2 design notes, "Output Predictor," "Process and Observation
Models," and "Reference List," `src/modules/ekf2/EKF/documentation/*.pdf`.

[13] P. G. Savage, "Strapdown inertial navigation integration algorithm design, Part 1: Attitude
algorithms" and "Part 2: Velocity and position algorithms," *J. Guidance, Control, and Dynamics*,
21(1–2), 1998. (Basis of the coning correction of §3.4 and background for the accumulation of §3.5.)

[14] PX4 pull request #22262, "EKF2: Error-State Kalman Filter," 2023.
<https://github.com/PX4/PX4-Autopilot/pull/22262>.

[15] D. L. Alspach and H. W. Sorenson, "Nonlinear Bayesian estimation using Gaussian sum
approximations," *IEEE Trans. Automatic Control*, 17(4):439–448, 1972. (Basis of the EKF-GSF heading
estimator.)

[16] K. Gade, "A non-singular horizontal position representation," *J. Navigation*, 63(3):395–417,
2010. (The $n$-vector.)

[17] A. Barrau and S. Bonnabel, "The invariant extended Kalman filter as a stable observer,"
*IEEE Trans. Automatic Control*, 62(4):1797–1812, 2017.

[18] P. van Goor, T. Hamel and R. Mahony, "Equivariant filter (EqF)," *IEEE Trans. Automatic
Control*, 68(6):3501–3512, 2023.

[19] C. Forster, L. Carlone, F. Dellaert and D. Scaramuzza, "On-manifold preintegration for
real-time visual-inertial odometry," *IEEE Trans. Robotics*, 33(1):1–21, 2017.

---

## Appendix A: Implementation milestones

These commits in the PX4 history [10] correspond to the topics of the talk [1]. Dates are author
dates. The release column gives the release the talk names for a feature, where it names one.

| Date | Commit | Change | Release [1] |
|---|---|---|---|
| 2023-10-09 | `fc32820e19` | Wind covariance initialisation derived with SymForce | |
| 2023-10-10 | `5352a64042` | SymForce derivation can disable mag and wind states | |
| 2023-10-31 | `0d6c2c8ce9` | **EKF2: Error-State Kalman Filter** (#22262) [14] | v1.15 |
| 2023-11-06 | `00568985c0` | Yaw estimator (GSF) uses error-state covariance prediction | |
| 2024-02-16 | `9d9766c6cf` | **Joseph-stabilised covariance update** | |
| 2024-02-23 | `d501d8e1d4` | Joseph update used for direct state observations | |
| 2024-03-06 | `421f13e4b5` | Joseph update fixed for the Schmidt–Kalman (partial update) case | |
| 2024-05-27 | `68980b59e2` | **Terrain added to the EKF state** | v1.16 |
| 2024-10-02 | `b19a6ee3b5` | **Position stored as latitude/longitude/altitude** (round earth) | v1.16 |
| 2024-11-22 | `814a2706f5` | Coriolis and transport-rate accelerations compensated | |
| 2024-11-22 | `842212df6c` | Earth rate updated also without GNSS | |
| 2026-02-13 | `0dd1640a54` | Run-time enable/disable of aid sources via MAVLink command | v1.18 |
| 2026-06-05 | `846766d0bc`, `e2d07c1381` | **Latitude-dependent (Somigliana) gravity** in state prediction | v1.18 |
| 2026-08-18 to 09-22 | `a3f3b861e3`, `ee0b7c6976`, `5510811f66`, `14ca6d176e` | **Order-invariant sequential fusion** (talk roadmap; committed 2026-11-17) | |
| 2026-09-28 | `eb8f2f9b42` | GNSS heading separated from GNSS position (talk roadmap) | |
| 2026-10-13 | `30e4a1c78e` | Transport rate added to the attitude prediction | |
| 2026-10-14 | `49b856b500` | Meridian radius of curvature corrected | |
| 2026-10-20 | `4964fa5995` | GNSS receiver re-selection on failure (talk roadmap) | |
| 2026-10-31 | `1eedf0c8e7` | Sparse $\mathbf{P}\mathbf{H}^\top$, single-pass Joseph update, kinematic-only covariance prediction | |

## Appendix B: Source map

| Topic | File |
|---|---|
| Module, uORB I/O, multi-instance | `src/modules/ekf2/EKF2.cpp`, `EKF2.hpp` |
| Instance selection | `src/modules/ekf2/EKF2Selector.cpp` |
| Main update loop, strapdown, initialisation | `src/modules/ekf2/EKF/ekf.cpp` |
| Covariance initialisation, prediction, limits | `src/modules/ekf2/EKF/covariance.cpp` |
| Joseph update, injection, gain inhibition | `src/modules/ekf2/EKF/ekf_helper.cpp` |
| Buffers, delay handling, down-sampling | `src/modules/ekf2/EKF/estimator_interface.cpp`, `imu_down_sampler/` |
| Fusion orchestration | `src/modules/ekf2/EKF/control.cpp` |
| Aid sources | `src/modules/ekf2/EKF/aid_sources/*/` |
| Terrain | `src/modules/ekf2/EKF/terrain_control.cpp` |
| Output predictor | `src/modules/ekf2/EKF/output_predictor/` |
| GSF heading estimator | `src/modules/ekf2/EKF/yaw_estimator/` |
| Height/position bias estimators | `src/modules/ekf2/EKF/bias_estimator/` |
| SymForce model and generated code | `src/modules/ekf2/EKF/python/ekf_derivation/` |
| Geodesy, WGS-84 gravity | `src/lib/lat_lon_alt/` |
