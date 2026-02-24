# PIDtoolbox Step Response: Detailed Technical Documentation

This document provides a comprehensive, step-by-step explanation of how PIDtoolbox calculates the step response on the **pitch**, **roll**, and **yaw** axes from Betaflight/INAV/Emuflight Black Box log files. It is intended as a reference guide for implementing equivalent calculations in Python, including all relevant formulas, data structures, and output graphs.

---

## Table of Contents

1. [Overview of PIDtoolbox](#1-overview-of-pidtoolbox)
2. [Black Box File Format and Parsing](#2-black-box-file-format-and-parsing)
3. [Extracting PID and Feed Forward Gains](#3-extracting-pid-and-feed-forward-gains)
4. [Handling Multiple Flight Logs from a Single Black Box File](#4-handling-multiple-flight-logs-from-a-single-black-box-file)
5. [Data Import and Signal Structures](#5-data-import-and-signal-structures)
6. [Log Rate Calculation](#6-log-rate-calculation)
7. [Signal Pre-processing](#7-signal-pre-processing)
8. [Step Response Calculation Algorithm](#8-step-response-calculation-algorithm)
9. [Interpreting the Step Response Output](#9-interpreting-the-step-response-output)
10. [Interpreting PID and Feed Forward Gains](#10-interpreting-pid-and-feed-forward-gains)
11. [Python Implementation Guide](#11-python-implementation-guide)
12. [Output Charts and Graphs](#12-output-charts-and-graphs)

---

## 1. Overview of PIDtoolbox

PIDtoolbox (PTB) is a MATLAB-based graphical analysis suite designed to help drone pilots and engineers analyze the performance of their multirotor PID tuning. It reads **Betaflight Black Box Log** (`.bbl` / `.bfl`) files, decodes them into CSV format using the `blackbox_decode` utility, and then performs signal processing analyses including:

- **Step response estimation** (the primary focus of this document)
- Frequency spectral analysis
- PID error distribution
- Time-frequency (spectrogram) analysis
- Motor output visualization

The core principle of the step response tool is to estimate how the aircraft responds to a *step input* (an instantaneous change in commanded rotation rate) by comparing the **setpoint** signal (what the pilot commanded) against the **filtered gyro** signal (what the aircraft actually did), and deconvolving the relationship between them.

---

## 2. Black Box File Format and Parsing

### 2.1 File Types

| Extension | Description |
|-----------|-------------|
| `.bbl`    | Betaflight Black Box Log (binary) |
| `.bfl`    | Betaflight Log (binary, newer) |
| `.txt`    | Some firmware variants use plain text |

### 2.2 Decoding with `blackbox_decode`

PIDtoolbox shells out to an external command-line tool (`blackbox_decode`) to convert the binary `.bbl`/`.bfl` file into one or more CSV files:

```bash
# Betaflight / Emuflight / FETTEC / QuickSilver:
./blackbox_decode your_flight.bbl

# INAV:
./blackbox_decode_INAV your_flight.bbl
```

The output is one or more CSV files named:
```
<filename>_001.csv
<filename>_002.csv
...
```

Each CSV corresponds to one **flight session** (arm/disarm cycle) recorded in the Black Box file.

### 2.3 CSV File Structure

Each decoded CSV file has the following structure:

**Row 1:** Log metadata (human-readable text header)  
**Row 2:** Column names (variable names)  
**Row 3+:** Time-series data samples

The most important columns are:

| Column Name | Description |
|-------------|-------------|
| `time (us)` | Timestamp in microseconds |
| `loopIteration` | Loop counter |
| `gyroADC[0]` | Roll gyro (deg/s, filtered by firmware) |
| `gyroADC[1]` | Pitch gyro (deg/s, filtered by firmware) |
| `gyroADC[2]` | Yaw gyro (deg/s, filtered by firmware) |
| `setpoint[0]` | Roll setpoint / commanded rate (deg/s) |
| `setpoint[1]` | Pitch setpoint / commanded rate (deg/s) |
| `setpoint[2]` | Yaw setpoint / commanded rate (deg/s) |
| `setpoint[3]` | Throttle setpoint (0–1000 range) |
| `axisP[0]` | Roll P-term output |
| `axisP[1]` | Pitch P-term output |
| `axisP[2]` | Yaw P-term output |
| `axisI[0]` | Roll I-term output |
| `axisI[1]` | Pitch I-term output |
| `axisI[2]` | Yaw I-term output |
| `axisD[0]` | Roll D-term output |
| `axisD[1]` | Pitch D-term output |
| `motor[0]`…`motor[3]` | Motor outputs (raw PWM values) |
| `debug[0]`…`debug[3]` | Debug channel outputs (content depends on `debug_mode`) |
| `axisF[0]`…`axisF[2]` | Feed-forward term output (if logged) |

> **INAV Note:** INAV logs use `axisRate[0]`, `axisRate[1]`, `axisRate[2]` for setpoints instead of `setpoint[0]`, `setpoint[1]`, `setpoint[2]`.

### 2.4 Black Box File Header Parsing

PIDtoolbox reads the **binary header** of the `.bbl`/`.bfl` file directly (not the decoded CSV) to extract the flight controller's configuration (PID gains, rates, filter settings, etc.).

The header is parsed line-by-line as text:

```
H Firmware version: Betaflight 4.3.0
H Firmware date: Jan 01 2023
H Craft name: MyQuad
H P gain: 45
H I gain: 80
H D gain: 38
H rollPID: 45,80,38
H pitchPID: 47,85,40
H yawPID: 40,0,0
H d_min: 22,22,0
H feedforward_weight: 100,100,0
...
H debug_mode: 0
```

All lines between the **Firmware version/revision** marker and the **settings end marker** (one of: `throttle_boost_cutoff`, `debug_mode`, `motor_pwm_rate`, etc.) are extracted and stored as a `SetupInfo` lookup table of `key: value` pairs.

---

## 3. Extracting PID and Feed Forward Gains

### 3.1 PID Gain Storage Format

Inside the `.bbl` header, PID gains are stored in comma-separated format per axis:

```
H rollPID: P,I,D
H pitchPID: P,I,D
H yawPID: P,I,D
```

Example:
```
H rollPID: 45,80,38
H pitchPID: 47,85,40
H yawPID: 40,0,0
```

### 3.2 D-min Gains (Optional, Betaflight 4.x+)

Betaflight 4.x introduced a `d_min` feature that sets a lower bound for the D-term. The value is stored as:

```
H d_min: roll_d_min, pitch_d_min, yaw_d_min
```

Example:
```
H d_min: 22,22,0
```

### 3.3 Feed Forward Gains

Feed forward (also called "F-term") gains are stored as:

```
H feedforward_weight: roll_ff, pitch_ff, yaw_ff
```

or in older firmware:

```
H ff_weight: roll_ff, pitch_ff, yaw_ff
```

Example:
```
H feedforward_weight: 100,100,0
```

### 3.4 Combined PIDF Table Construction

PIDtoolbox constructs a combined PIDF array for each axis by concatenating the values extracted above:

```
rollPIDF  = [P_roll,  I_roll,  D_roll,  d_min_roll,  ff_roll]
pitchPIDF = [P_pitch, I_pitch, D_pitch, d_min_pitch, ff_pitch]
yawPIDF   = [P_yaw,   I_yaw,   D_yaw,   d_min_yaw,   ff_yaw]
```

**MATLAB extraction logic** (from `PTload.m`):

```matlab
r  = SetupInfo(strcmp(SetupInfo(:,1), 'rollPID'),  2);   % "P,I,D"
p  = SetupInfo(strcmp(SetupInfo(:,1), 'pitchPID'), 2);   % "P,I,D"
y  = SetupInfo(strcmp(SetupInfo(:,1), 'yawPID'),   2);   % "P,I,D"
dm = SetupInfo(strcmp(SetupInfo(:,1), 'd_min'),    2);   % "Dmin_r,Dmin_p,Dmin_y"
ff = SetupInfo(strcmp(SetupInfo(:,1), 'feedforward_weight') | ...
               strcmp(SetupInfo(:,1), 'ff_weight'), 2);  % "ff_r,ff_p,ff_y"

% Build per-axis PIDF string
a = strfind(char(dm), ',');
b = strfind(char(ff), ',');
rollPIDF  = [char(r) ',' dm(1 : a(1)-1) ',' ff(1 : b(1)-1)];
pitchPIDF = [char(p) ',' dm(a(1)+1 : a(2)-1) ',' ff(b(1)+1 : b(2)-1)];
yawPIDF   = [char(y) ',' dm(a(2)+1 : end) ',' ff(b(2)+1 : end)];
```

**Python equivalent:**

```python
def extract_pidf(setup_info: dict) -> dict:
    """
    setup_info: dict of key->value from BBL header
    Returns dict with 'roll', 'pitch', 'yaw' keys, each a list [P, I, D, d_min, ff]
    """
    def parse_csv(s): return [float(x.strip()) for x in s.split(',')]

    roll_pid  = parse_csv(setup_info.get('rollPID',  '0,0,0'))
    pitch_pid = parse_csv(setup_info.get('pitchPID', '0,0,0'))
    yaw_pid   = parse_csv(setup_info.get('yawPID',   '0,0,0'))
    d_min     = parse_csv(setup_info.get('d_min',    '0,0,0'))
    ff_key    = 'feedforward_weight' if 'feedforward_weight' in setup_info else 'ff_weight'
    ff        = parse_csv(setup_info.get(ff_key,     '0,0,0'))

    return {
        'roll':  roll_pid  + [d_min[0], ff[0]],
        'pitch': pitch_pid + [d_min[1], ff[1]],
        'yaw':   yaw_pid   + [d_min[2], ff[2]],
    }
```

### 3.5 Debug Mode

The `debug_mode` parameter in the header controls which signals are logged in the `debug[0..3]` channels. The default mode is `6` (GYRO_SCALED) if not present:

```
H debug_mode: 6
```

This affects how the gyro data is interpreted. Refer to the [Betaflight Debug Modes wiki](https://github.com/betaflight/betaflight/wiki/Debug-Modes) for the mapping.

---

## 4. Handling Multiple Flight Logs from a Single Black Box File

### 4.1 How Multiple Logs Are Generated

A single `.bbl` or `.bfl` file may contain multiple **arm/disarm flight sessions**. Each time the flight controller is armed, it appends a new log session to the same file. When `blackbox_decode` processes the file, it produces one CSV file per session:

```
my_flight_001.csv   ← first arm session
my_flight_002.csv   ← second arm session
my_flight_003.csv   ← third arm session
```

### 4.2 Session Discovery and Filtering

After decoding, PIDtoolbox filters the CSV files:

1. **Removes non-data files:** Event files (`.event`), GPS files (`.gps.gpx`, `.gps.csv`) are deleted.
2. **Removes empty sessions:** CSV files with fewer than 2 data rows are deleted (these are typically spurious arms).
3. **User selection dialog:** If more than one valid CSV remains, a list dialog is shown with the duration of each session, and the user selects which one(s) to analyze. Unselected CSVs are deleted.

**MATLAB logic** (from `PTgetcsv.m`):

```matlab
% After decoding, find all CSVs
files = dir([filename(1:end-4) '*.csv']);

% Remove empty files
for k = 1:length(files)
    if isempty(readtable(files(k).name))
        delete(files(k).name);
    end
end

% Show selection dialog if multiple sessions
if length(files) > 1
    [fnums, tf] = listdlg('ListString', logDurStr, ...);
    % Delete all non-selected CSVs
    for k = 1:length(files)
        if ~ismember(k, fnums)
            delete(files(k).name);
        end
    end
end
```

### 4.3 Session Number Extraction

The sub-file number is embedded in the CSV filename:
```
my_flight_001.csv  → session index 1
my_flight_002.csv  → session index 2
```

PIDtoolbox extracts this index and uses it to select the correct **header block** from the original `.bbl` file, since the `.bbl` header also stores one configuration block per session.

```matlab
% Extract session number from filename (last 2 chars before .csv)
relevantLogNum = str2num(csvFname(end-5:end-4));  % e.g. "01", "02"

% Select the matching header block in the BBL
s = c{1}(logStartPoints(relevantLogNum) : logEndPoints(relevantLogNum));
```

**Python equivalent:**

```python
import re

def get_session_number(csv_fname: str) -> int:
    """Extract 1-based session index from filename like 'log_001.csv' -> 1"""
    match = re.search(r'_(\d+)\.csv$', csv_fname)
    return int(match.group(1)) if match else 1
```

### 4.4 Processing Each Session Independently

Each selected session is processed as a completely independent dataset with its own:
- Log rate
- Time epoch (timestamps reset to 0)
- PID/configuration parameters

---

## 5. Data Import and Signal Structures

### 5.1 Loading the CSV

PIDtoolbox imports the CSV (skipping the first 2 header rows):

```matlab
hdr = detectImportOptions(csvFname);
T   = readtable(csvFname, 'HeaderLines', 2);
T.Properties.VariableNames = hdr.VariableNames;
```

**Python equivalent:**

```python
import pandas as pd

def load_blackbox_csv(csv_path: str) -> pd.DataFrame:
    # Row 0: metadata, Row 1: column names, Row 2+: data
    header = pd.read_csv(csv_path, nrows=0, skiprows=1)
    df = pd.read_csv(csv_path, skiprows=2, header=None)
    df.columns = header.columns
    return df
```

### 5.2 INAV-Specific Column Mapping

For INAV firmware, setpoints are stored in `axisRate` columns:

```matlab
T.setpoint_0_ = T.axisRate_0_;   % Roll
T.setpoint_1_ = T.axisRate_1_;   % Pitch
T.setpoint_2_ = T.axisRate_2_;   % Yaw
T.setpoint_3_ = T.rcData_3_ - 1000;  % Throttle
```

### 5.3 Main Data Structure

After loading, PIDtoolbox organizes the signals into a structure (3-row matrices, one row per axis: Roll=0, Pitch=1, Yaw=2):

| Structure Field | Shape | Description |
|-----------------|-------|-------------|
| `GyroFilt`      | 3 × N | Filtered gyro (deg/s) per axis |
| `RCcommand`     | 3 × N | Setpoint / RC command (deg/s) per axis |
| `Pterm`         | 3 × N | P-term output |
| `Iterm`         | 3 × N | I-term output |
| `DtermRaw`      | 2 × N | Pre-filter D-term (roll and pitch only) |
| `DtermFilt`     | 2 × N | Post-filter D-term (roll and pitch only) |
| `Fterm`         | 3 × N | Feed-forward term |
| `PIDsum`        | 3 × N | P + I + D + F sum |
| `PIDerr`        | 3 × N | Gyro − Setpoint (tracking error) |
| `Motor`         | 4 × N | Motor outputs (0–100% after scaling) |
| `debug`         | 4 × N | Debug channels |

---

## 6. Log Rate Calculation

The **log rate** (in kHz, e.g., `1` = 1000 Hz, `2` = 2000 Hz) is computed from the median time difference between samples:

```matlab
tta = T.time_us_ - T.time_us_(1);          % elapsed time in microseconds
A_lograte = round((1000 / median(diff(tta))) * 10) / 10;  % kHz, rounded to 1 decimal
```

**Python equivalent:**

```python
import numpy as np

def compute_log_rate_khz(time_us: np.ndarray) -> float:
    """
    time_us: 1D array of timestamps in microseconds
    Returns: log rate in kHz (e.g., 1.0 = 1000 Hz)
    """
    elapsed = time_us - time_us[0]
    dt_us = np.median(np.diff(elapsed))          # median sample period in µs
    rate_hz = 1_000_000.0 / dt_us               # convert to Hz
    rate_khz = round(rate_hz / 1000.0, 1)       # convert to kHz, round to 1 decimal
    return rate_khz
```

Common log rates are `1.0` (1 kHz), `2.0` (2 kHz), and `4.0` (4 kHz).

---

## 7. Signal Pre-processing

### 7.1 Motor Output Scaling

Motor values are scaled to percentage (0–100%):

**Betaflight:**
```
motor_percent = (motor_raw / 2000) × 100
```

**INAV:**
```
motor_percent = (motor_raw - 1000) / 10
```

### 7.2 PID Error Computation

The **PID tracking error** is defined as the difference between the gyro output and the setpoint:

```
piderr[k] = gyroADC[k] - setpoint[k]
```

This is computed for each axis (Roll=0, Pitch=1, Yaw=2).

### 7.3 PID Sum

```
pidsum[k] = axisP[k] + axisI[k] + axisD[k] + axisF[k]
```

If `axisD` is not available (some firmware versions), the sum is computed without it:

```
pidsum[k] = axisP[k] + axisI[k] + axisF[k]
```

### 7.4 Pre-filtered D-term Computation and Scaling

For roll and pitch axes, PIDtoolbox estimates the **pre-filtered D-term** signal from the gyro derivative, and scales it to match the logged (post-filter) D-term magnitude:

```matlab
% Step 1: numerical derivative of gyro signal (negated, as D-term acts on -derivative)
axisDpf[k] = -diff([0; gyroADC[k]])   % prepend 0 to keep length the same

% Step 2: smooth both signals with a 100-sample moving average
d1 = smooth(axisDpf[k], 100)
d2 = smooth(axisD[k],   100)

% Step 3: compute element-wise ratio and take the median (excluding inf/NaN and negatives)
ratio = d2 ./ d1
scale_factor = nanmedian(ratio(~isinf(ratio) & ratio > 0))

% Step 4: apply scale factor
axisDpf_scaled[k] = axisDpf[k] * scale_factor
```

**Python equivalent:**

```python
import numpy as np
from scipy.ndimage import uniform_filter1d

def compute_prefiltered_dterm(gyro: np.ndarray, dterm_filt: np.ndarray) -> np.ndarray:
    """
    Estimate the pre-filter D-term signal, scaled to match the logged filtered D-term.
    gyro:        1D array of gyro readings (deg/s)
    dterm_filt:  1D array of logged (post-filter) D-term values
    Returns: scaled pre-filter D-term estimate
    """
    # Numerical derivative (pre-pend 0 to maintain length)
    dterm_raw = -np.diff(gyro, prepend=gyro[0])

    # Smooth both signals with 100-sample moving average
    dterm_raw_smooth = uniform_filter1d(dterm_raw,  size=100, mode='nearest')
    dterm_filt_smooth = uniform_filter1d(dterm_filt, size=100, mode='nearest')

    # Compute scaling factor (median of valid ratios)
    ratio = np.where(dterm_raw_smooth != 0, dterm_filt_smooth / dterm_raw_smooth, np.nan)
    valid = np.isfinite(ratio) & (ratio > 0)
    scale_factor = np.nanmedian(ratio[valid])

    return dterm_raw * scale_factor
```

### 7.5 PT1 Low-pass Filter

PIDtoolbox implements a **first-order IIR (PT1) filter** used internally for analysis:

```
filtCut = (2π × cutoffHz) / samplingFrequencyHz
GyroFilt[i] = GyroFilt[i-1] + filtCut × (GyroRaw[i] − GyroFilt[i-1])
```

This is the discrete-time approximation of a first-order RC low-pass filter.

**MATLAB implementation** (`pt1.m`):
```matlab
function [GyroFilt] = pt1(GyroUnfilt, cutoffHz, sfreqHz)
    filtCut = (2*pi * cutoffHz) / sfreqHz;
    GyroFilt = 0;
    for i = 2:length(GyroUnfilt)
        GyroFilt(i) = GyroFilt(i-1) + filtCut * (GyroUnfilt(i) - GyroFilt(i-1));
    end
end
```

**Python equivalent:**

```python
import numpy as np

def pt1_filter(signal: np.ndarray, cutoff_hz: float, sample_freq_hz: float) -> np.ndarray:
    """
    First-order IIR (PT1) low-pass filter.
    signal:         1D input signal
    cutoff_hz:      cutoff frequency in Hz
    sample_freq_hz: sampling frequency in Hz
    Returns: filtered signal
    """
    filt_cut = (2 * np.pi * cutoff_hz) / sample_freq_hz
    output = np.zeros_like(signal, dtype=float)
    for i in range(1, len(signal)):
        output[i] = output[i-1] + filt_cut * (signal[i] - output[i-1])
    return output
```

---

## 8. Step Response Calculation Algorithm

The step response is estimated using a **deconvolution** approach implemented in `PTstepcalc.m`. The core idea is:

> *Given the setpoint (input signal) and the filtered gyro response (output signal), estimate the system's impulse response function, then convert it to a step response.*

### 8.1 Function Signature

```matlab
function [stepresponse, t] = PTstepcalc(SP, GY, lograte, Ycorrection, smoothFactor)
```

| Parameter | Type | Description |
|-----------|------|-------------|
| `SP` | vector | Setpoint signal (deg/s) for one axis |
| `GY` | vector | Filtered gyro signal (deg/s) for one axis |
| `lograte` | scalar | Log rate in kHz (e.g., `1` = 1000 Hz) |
| `Ycorrection` | boolean | Whether to apply Y-axis offset correction |
| `smoothFactor` | integer (1–4) | Gyro smoothing level (1=off, 2=low, 3=med, 4=high) |

### 8.2 Step 1: Gyro Smoothing

Before deconvolution, the gyro signal is optionally smoothed using a **LOWESS** (Locally Weighted Scatterplot Smoothing) filter to reduce noise:

```matlab
smoothVals = [1, 20, 40, 60];   % sample spans for each smoothing level
GY = smooth(GY, smoothVals(smoothFactor), 'lowess');
```

| `smoothFactor` | Smoothing | Window Size |
|----------------|-----------|-------------|
| 1 | Off | 1 sample (no smoothing) |
| 2 | Low | 20 samples |
| 3 | Medium | 40 samples |
| 4 | High | 60 samples |

**Python equivalent using scipy:**

```python
from statsmodels.nonparametric.smoothers_lowess import lowess
import numpy as np

SMOOTH_VALS = [0, 20, 40, 60]  # index 0 = off

def smooth_gyro(gy: np.ndarray, smooth_factor: int) -> np.ndarray:
    """
    smooth_factor: 1=off, 2=low(20), 3=medium(40), 4=high(60)
    """
    n = SMOOTH_VALS[smooth_factor - 1]
    if n <= 1:
        return gy.copy()
    frac = n / len(gy)  # LOWESS fraction
    t = np.arange(len(gy))
    smoothed = lowess(gy, t, frac=frac, return_sorted=False)
    return smoothed
```

### 8.3 Step 2: Determine Key Parameters

```matlab
minInput          = 20;                        % minimum stick input (deg/s)
segment_length    = lograte * 2000;            % samples per 2-second segment
wnd               = lograte * 1000 * 0.5;      % 500 ms window for step response
StepRespDuration_ms = 500;                     % display window: 500 ms
t = 0 : 1/lograte : StepRespDuration_ms;       % time axis in ms
```

**Python equivalent:**

```python
def compute_parameters(lograte: float):
    """
    lograte: in kHz (e.g., 1.0 = 1000 Hz)
    Returns key parameters as a dict
    """
    min_input = 20                               # minimum stick input deg/s
    segment_length = int(lograte * 2000)         # 2-second segment in samples
    wnd = int(lograte * 1000 * 0.5)             # 500 ms window in samples
    step_resp_duration_ms = 500
    # time axis in ms (one point per ms of the 500 ms window)
    t_ms = np.arange(0, step_resp_duration_ms + 1/lograte, 1/lograte)
    return {
        'min_input': min_input,
        'segment_length': segment_length,
        'wnd': wnd,
        'step_resp_duration_ms': step_resp_duration_ms,
        't_ms': t_ms,
    }
```

### 8.4 Step 3: Adaptive Sub-sampling

To improve performance on long flights, the data is **sub-sampled** (decimated) before processing:

```matlab
fileDurSec = length(SP) / (lograte * 1000);
if fileDurSec <= 20
    subsampleFactor = 10;
elseif fileDurSec <= 60
    subsampleFactor = 7;
else
    subsampleFactor = 3;
end
```

| Flight Duration | Sub-sample Factor | Effective Rate |
|-----------------|-------------------|----------------|
| ≤ 20 seconds    | 10 | lograte / 10 |
| 20–60 seconds   | 7 | lograte / 7 |
| > 60 seconds    | 3 | lograte / 3 |

**Python equivalent:**

```python
def get_subsample_factor(signal_length: int, lograte_khz: float) -> int:
    file_dur_sec = signal_length / (lograte_khz * 1000)
    if file_dur_sec <= 20:
        return 10
    elif file_dur_sec <= 60:
        return 7
    else:
        return 3
```

### 8.5 Step 4: Segmentation and Step Detection

The data is divided into **2-second non-overlapping segments**. Within each segment, the algorithm checks whether the setpoint (stick input) exceeds the minimum threshold:

```
valid_segment = max(|SP_segment|) >= minInput   (20 deg/s default)
```

Only segments containing valid stick inputs are used. This ensures the step response is computed only when the pilot was actually commanding a maneuver.

**Python:**

```python
def find_valid_segments(sp: np.ndarray, gy: np.ndarray,
                        segment_length: int, min_input: float = 20.0):
    """
    Returns list of (sp_segment, gy_segment) tuples for segments
    where max absolute stick input exceeds min_input.
    """
    n_segments = len(sp) // segment_length
    valid = []
    for i in range(n_segments):
        s = slice(i * segment_length, (i + 1) * segment_length)
        sp_seg = sp[s]
        gy_seg = gy[s]
        if np.max(np.abs(sp_seg)) >= min_input:
            valid.append((sp_seg, gy_seg))
    return valid
```

### 8.6 Step 5: Deconvolution

This is the **core mathematical step**. For each valid segment, the **impulse response** (transfer function from setpoint to gyro) is estimated using deconvolution in the frequency domain:

#### Theory

A linear time-invariant (LTI) system satisfies:

```
GY(t) = SP(t) * h(t)
```

where `*` denotes convolution and `h(t)` is the system's impulse response. In the frequency domain:

```
GY(f) = SP(f) × H(f)
```

Solving for the transfer function:

```
H(f) = GY(f) / SP(f)
```

The impulse response is then recovered via the inverse FFT:

```
h(t) = IFFT(H(f)) = IFFT(GY(f) / SP(f))
```

#### From Impulse to Step Response

The step response is the **cumulative integral** (running sum) of the impulse response:

```
step_resp(t) = cumsum(h(t))
```

Normalized so that the steady-state value approaches 1.0 (a perfectly tuned system):

```
step_resp_normalized(t) = cumsum(h(t)) / max(cumsum(h(t)))
```

#### Practical Deconvolution

In practice, direct division `GY(f) / SP(f)` is numerically unstable where `SP(f)` is near zero. PIDtoolbox addresses this using a **Wiener deconvolution** or a similar regularized approach (windowed FFT with segment-wise processing).

**Python implementation of the deconvolution:**

```python
import numpy as np
from scipy.signal import fftconvolve

def deconvolve_step_response(sp: np.ndarray, gy: np.ndarray,
                              wnd: int, lograte_khz: float,
                              step_resp_duration_ms: int = 500) -> np.ndarray:
    """
    Estimate step response from a single segment using frequency-domain deconvolution.

    sp:          setpoint signal segment (1D)
    gy:          filtered gyro signal segment (1D)
    wnd:         number of samples in step response window (500 ms worth)
    lograte_khz: log rate in kHz
    Returns: step response array of length wnd+1
    """
    n = len(sp)
    # Zero-pad to next power of 2 for FFT efficiency
    nfft = 2 ** int(np.ceil(np.log2(n + wnd)))

    SP_f = np.fft.rfft(sp, n=nfft)
    GY_f = np.fft.rfft(gy, n=nfft)

    # Regularized deconvolution (add small noise floor to denominator magnitude)
    noise_floor = 1e-6 * (np.max(np.abs(SP_f)) or 1.0)
    H_f = GY_f / (SP_f + noise_floor)

    # Impulse response
    h = np.fft.irfft(H_f, n=nfft)

    # Take only the first `wnd` samples (the causal part)
    impulse = h[:wnd]

    # Convert impulse response to step response
    step = np.cumsum(impulse)

    # Normalize to steady-state value of 1.0
    steady_state = np.max(np.abs(step))
    if steady_state > 0:
        step /= steady_state

    return step
```

### 8.7 Step 6: Averaging Across Segments

The step response is computed for each valid segment and then **averaged** across all valid segments to reduce noise and improve statistical reliability:

```python
def compute_step_response(sp: np.ndarray, gy: np.ndarray,
                           lograte_khz: float,
                           smooth_factor: int = 1,
                           y_correction: bool = False,
                           min_input: float = 20.0) -> tuple:
    """
    Full step response pipeline for one axis.

    Returns: (step_response_mean, t_ms)
    """
    params = compute_parameters(lograte_khz)
    subsample = get_subsample_factor(len(sp), lograte_khz)

    # Sub-sample
    sp_ds = sp[::subsample]
    gy_ds = gy[::subsample]
    lograte_ds = lograte_khz / subsample

    # Smooth the gyro
    gy_smooth = smooth_gyro(gy_ds, smooth_factor)

    # Recalculate segment parameters at sub-sampled rate
    params_ds = compute_parameters(lograte_ds)
    seg_len   = params_ds['segment_length']
    wnd       = params_ds['wnd']

    # Find valid segments and compute step response for each
    segments = find_valid_segments(sp_ds, gy_smooth, seg_len, min_input)

    stack = []
    for sp_seg, gy_seg in segments:
        sr = deconvolve_step_response(sp_seg, gy_seg, wnd, lograte_ds)
        if len(sr) > 0:
            stack.append(sr)

    if not stack:
        return None, params_ds['t_ms']

    # Pad to same length and average
    max_len = max(len(s) for s in stack)
    padded = [np.pad(s, (0, max_len - len(s)), constant_values=np.nan) for s in stack]
    mean_sr = np.nanmean(padded, axis=0)

    # Optional Y-axis offset correction
    if y_correction and mean_sr[0] != 0:
        mean_sr -= mean_sr[0]

    t_ms = np.arange(len(mean_sr)) / lograte_ds  # time in ms
    return mean_sr, t_ms
```

### 8.8 Processing All Three Axes

The step response is computed **independently for each axis**:

```python
def compute_all_axes_step_response(df: pd.DataFrame,
                                   lograte_khz: float,
                                   smooth_factor: int = 1,
                                   y_correction: bool = False) -> dict:
    """
    df: loaded BlackBox DataFrame
    Returns: dict with keys 'roll', 'pitch', 'yaw'
             each containing (step_response, t_ms)
    """
    axis_map = {
        'roll':  (df['setpoint[0]'].values, df['gyroADC[0]'].values),
        'pitch': (df['setpoint[1]'].values, df['gyroADC[1]'].values),
        'yaw':   (df['setpoint[2]'].values, df['gyroADC[2]'].values),
    }

    results = {}
    for axis, (sp, gy) in axis_map.items():
        sr, t = compute_step_response(sp, gy, lograte_khz, smooth_factor, y_correction)
        results[axis] = {'step_response': sr, 't_ms': t}
    return results
```

---

## 9. Interpreting the Step Response Output

### 9.1 What the Step Response Represents

The step response shows **how quickly and accurately** the aircraft reaches a commanded rate of rotation when a step input is applied. The Y-axis represents the **normalized response amplitude** (0 = no response, 1.0 = perfectly matched to the setpoint), and the X-axis is **time in milliseconds** after the step input.

### 9.2 Ideal vs. Non-ideal Responses

| Response Shape | Description | Likely Cause |
|----------------|-------------|--------------|
| **Clean rise to ~1.0, no overshoot** | Near-perfect tracking | Well-tuned PID |
| **Rise to >1.0 then oscillates** | Overshoot / ringing | P-gain too high; D-gain too low |
| **Slow rise, never reaches 1.0** | Sluggish / under-damped | P-gain too low |
| **Rise to 1.0 with noisy oscillations** | Noise / propwash | Filter tuning issue |
| **Rise plateau below 1.0** | Steady-state error | I-gain too low |
| **Spike at t=0, then drops** | D-kick | D-gain too high |

### 9.3 Key Metrics

**Rise time (t_rise):** Time for the step response to first reach 0.63 (1/e of steady-state). Shorter = more responsive.

**Overshoot (%):** `(max(step_response) - 1.0) × 100`. Values > 5% indicate overshooting.

**Settling time (t_settle):** Time for the response to stay within ±5% of 1.0.

**Steady-state value:** The normalized value at the end of the 500 ms window. Should be close to 1.0.

```python
def analyze_step_response(sr: np.ndarray, t_ms: np.ndarray) -> dict:
    """Compute key step response metrics."""
    ss_value = np.mean(sr[-50:])  # average of last 50 samples as steady-state
    overshoot_pct = (np.max(sr) - 1.0) * 100 if np.max(sr) > 1.0 else 0.0

    # Rise time: first sample >= 0.63
    rise_idx = np.argmax(sr >= 0.63)
    rise_time_ms = t_ms[rise_idx] if rise_idx > 0 else np.nan

    # Settling time: last crossing of ±5% band
    in_band = np.abs(sr - 1.0) <= 0.05
    settle_idx = len(sr) - 1 - np.argmax(in_band[::-1]) if np.any(in_band) else len(sr) - 1
    settling_time_ms = t_ms[settle_idx]

    return {
        'steady_state_value': ss_value,
        'overshoot_pct': overshoot_pct,
        'rise_time_ms': rise_time_ms,
        'settling_time_ms': settling_time_ms,
    }
```

---

## 10. Interpreting PID and Feed Forward Gains

### 10.1 Understanding the PID Controller Roles

In a multirotor flight controller, the PID controller computes a motor correction for each axis based on the **error** between the commanded rate (setpoint) and the actual rotation rate (gyro):

```
error[t] = setpoint[t] - gyro[t]

P_term[t] = P_gain × error[t]
I_term[t] = I_gain × integral(error[t])
D_term[t] = D_gain × -derivative(gyro[t])    (acts on gyro, not error)
F_term[t] = FF_gain × derivative(setpoint[t]) (feed forward, acts on setpoint)

motor_correction[t] = P_term[t] + I_term[t] + D_term[t] + F_term[t]
```

### 10.2 P Gain (Proportional)

**What it does:** Directly amplifies the rate error. A larger P pushes the aircraft harder toward the setpoint.

**Effect on step response:**
- **Too low P:** Slow rise time, under-damped response (step response rises slowly toward 1.0)
- **Too high P:** Fast rise but significant overshoot and oscillation
- **Well-tuned P:** Fast rise with minimal overshoot

**Typical values (Betaflight 4.x):**
- Roll/Pitch: 40–55
- Yaw: 30–50

### 10.3 I Gain (Integral)

**What it does:** Eliminates steady-state error by accumulating the error over time. Also handles disturbances (wind gusts, motor imbalance).

**Effect on step response:**
- **Too low I:** Step response has steady-state value < 1.0 (the aircraft doesn't fully reach the setpoint)
- **Too high I:** Step response exhibits slow oscillations (I-term wind-up/wind-down)
- **Well-tuned I:** Step response reaches 1.0 with no low-frequency drift

**Typical values (Betaflight 4.x):**
- Roll/Pitch: 60–100
- Yaw: 45–80

### 10.4 D Gain (Derivative)

**What it does:** Damps oscillations by reacting to the rate of change of the gyro output. Opposes rapid angular acceleration.

**Effect on step response:**
- **Too low D:** Significant overshoot and ringing after the initial rise
- **Too high D:** Amplifies high-frequency noise, "muddy" response with excessive filtering lag
- **Well-tuned D:** Smooth rise with minimal overshoot

**Typical values (Betaflight 4.x):**
- Roll/Pitch: 25–45
- Yaw: 0 (yaw rarely uses D)

### 10.5 D-min (Betaflight 4.1+)

`d_min` sets the **minimum D value** when the quad is not moving fast (at low gyro rates). At high gyro rates, D scales up toward the configured `D` gain. This reduces noise at hover.

```
effective_D = d_min + (D_gain - d_min) × boost_factor(gyro_rate)
```

**In the PIDF array extracted by PIDtoolbox:**
```
rollPIDF  = [P, I, D, d_min, feedforward]
pitchPIDF = [P, I, D, d_min, feedforward]
yawPIDF   = [P, I, D, d_min, feedforward]
```

### 10.6 Feed Forward (F) Gain

**What it does:** Provides proactive correction *before* any error develops by reacting directly to changes in the setpoint (stick movement). This makes the aircraft feel more "responsive" and reduces tracking latency.

```
F_term[t] = FF_gain × Δsetpoint[t]    (where Δ = derivative of setpoint)
```

**Effect on step response:**
- **Too low FF:** Initial response is slow; the aircraft follows the stick with lag
- **Too high FF:** Step response has an early spike (overshoot at t=0 due to derivative of the step)
- **Well-tuned FF:** The step response rises quickly with little overshoot, particularly on the first 20–50 ms

**Typical values (Betaflight 4.x):**
- Roll/Pitch: 80–150
- Yaw: 0 (usually not used on yaw)

### 10.7 Yaw Axis Differences

The yaw axis typically:
- Uses lower P gain (due to single motor coupling)
- Does **not** use D gain (yaw gyro derivative is too noisy)
- Does **not** use feed forward
- Has `d_min = 0`

The yaw step response is generally noisier and slower than roll/pitch due to these limitations.

---

## 11. Python Implementation Guide

### 11.1 Required Dependencies

```bash
pip install numpy scipy pandas matplotlib statsmodels
```

### 11.2 Complete Pipeline

```python
import subprocess
import os
import re
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from scipy.ndimage import uniform_filter1d
from statsmodels.nonparametric.smoothers_lowess import lowess


# ── Step 1: Decode Black Box file ──────────────────────────────────────────────

def decode_blackbox(bbl_path: str, decoder_path: str = './blackbox_decode') -> list[str]:
    """
    Run blackbox_decode and return list of generated CSV filenames.
    bbl_path:     path to .bbl or .bfl file
    decoder_path: path to blackbox_decode binary
    """
    result = subprocess.run([decoder_path, bbl_path], capture_output=True, text=True)
    base = os.path.splitext(bbl_path)[0]
    csvs = sorted(f for f in os.listdir(os.path.dirname(bbl_path) or '.')
                  if re.match(re.escape(os.path.basename(base)) + r'_\d+\.csv$', f))
    return csvs


# ── Step 2: Parse BBL header for setup info ────────────────────────────────────

def parse_bbl_header(bbl_path: str, session_index: int = 1) -> dict:
    """
    Parse the BBL header and return the setup parameters for the given session.
    session_index: 1-based index of the flight session (from CSV filename _001 = 1)
    Returns: dict of parameter_name -> value_string
    """
    with open(bbl_path, 'r', errors='replace') as f:
        lines = f.readlines()

    # Find firmware version markers (session start points)
    start_markers = [i for i, l in enumerate(lines)
                     if 'Firmware version' in l or 'Firmware revision' in l]

    # Find end markers (any of the common end strings)
    end_strings = ['throttle_boost_cutoff', 'debug_mode', 'motor_pwm_rate',
                   'use_unsynced_pwm', 'gyro_hardware_lpf', 'yaw_deadband',
                   'deadband', 'pidsum_limit', 'energyCumulative', 'looptime']
    end_markers = [i for i, l in enumerate(lines)
                   if any(s in l for s in end_strings)]

    if session_index > len(start_markers):
        session_index = len(start_markers)

    start = start_markers[session_index - 1]
    # Find the nearest end marker after start
    later_ends = [e for e in end_markers if e > start]
    end = later_ends[0] if later_ends else len(lines) - 1

    setup = {}
    for line in lines[start:end + 1]:
        if ':' in line:
            parts = line.strip().split(':', 1)
            if len(parts) == 2:
                key = parts[0].strip().lstrip('H ').strip()
                val = parts[1].strip()
                setup[key] = val
    return setup


# ── Step 3: Extract PIDF gains ─────────────────────────────────────────────────

def extract_pidf(setup_info: dict) -> dict:
    def parse_csv(s):
        try:
            return [float(x.strip()) for x in s.split(',')]
        except Exception:
            return [0.0, 0.0, 0.0]

    roll_pid  = parse_csv(setup_info.get('rollPID',  '0,0,0'))
    pitch_pid = parse_csv(setup_info.get('pitchPID', '0,0,0'))
    yaw_pid   = parse_csv(setup_info.get('yawPID',   '0,0,0'))
    d_min     = parse_csv(setup_info.get('d_min',    '0,0,0'))
    ff_key    = 'feedforward_weight' if 'feedforward_weight' in setup_info else 'ff_weight'
    ff        = parse_csv(setup_info.get(ff_key,     '0,0,0'))

    return {
        'roll':  {'P': roll_pid[0],  'I': roll_pid[1],  'D': roll_pid[2],
                  'd_min': d_min[0], 'FF': ff[0]},
        'pitch': {'P': pitch_pid[0], 'I': pitch_pid[1], 'D': pitch_pid[2],
                  'd_min': d_min[1], 'FF': ff[1]},
        'yaw':   {'P': yaw_pid[0],   'I': yaw_pid[1],   'D': yaw_pid[2],
                  'd_min': d_min[2], 'FF': ff[2]},
    }


# ── Step 4: Load CSV ───────────────────────────────────────────────────────────

def load_blackbox_csv(csv_path: str) -> pd.DataFrame:
    header_row = pd.read_csv(csv_path, skiprows=1, nrows=0)
    df = pd.read_csv(csv_path, skiprows=2, header=None)
    df.columns = header_row.columns
    return df


def compute_log_rate_khz(time_us: np.ndarray) -> float:
    elapsed = time_us - time_us[0]
    dt_us = np.median(np.diff(elapsed))
    return round((1_000_000.0 / dt_us) / 1000.0, 1)


# ── Step 5: Step Response Calculation ─────────────────────────────────────────

def smooth_gyro_lowess(gy: np.ndarray, window: int) -> np.ndarray:
    if window <= 1:
        return gy.copy()
    frac = min(window / len(gy), 1.0)
    t = np.arange(len(gy))
    return lowess(gy, t, frac=frac, return_sorted=False)


def deconvolve_impulse(sp: np.ndarray, gy: np.ndarray, wnd: int) -> np.ndarray:
    n = len(sp)
    nfft = 2 ** int(np.ceil(np.log2(n + wnd)))
    SP_f = np.fft.rfft(sp, n=nfft)
    GY_f = np.fft.rfft(gy, n=nfft)
    eps = 1e-6 * (np.max(np.abs(SP_f)) or 1.0)
    H_f = GY_f / (SP_f + eps)
    h = np.fft.irfft(H_f, n=nfft)
    return h[:wnd]


def compute_step_response_axis(sp: np.ndarray, gy: np.ndarray,
                                lograte_khz: float,
                                smooth_factor: int = 1,
                                y_correction: bool = False,
                                min_input: float = 20.0) -> tuple:
    SMOOTH_WINDOWS = [1, 20, 40, 60]
    smooth_win = SMOOTH_WINDOWS[min(smooth_factor - 1, 3)]

    # Sub-sample factor
    dur_sec = len(sp) / (lograte_khz * 1000)
    if dur_sec <= 20:
        sub = 10
    elif dur_sec <= 60:
        sub = 7
    else:
        sub = 3

    sp_ds = sp[::sub]
    gy_ds = gy[::sub]
    lr_ds = lograte_khz / sub

    # Smooth gyro
    gy_smooth = smooth_gyro_lowess(gy_ds, smooth_win)

    # Segment parameters
    seg_len = int(lr_ds * 2000)   # 2 seconds
    wnd     = int(lr_ds * 500)    # 500 ms

    n_seg = len(sp_ds) // seg_len
    stack = []
    for i in range(n_seg):
        s = slice(i * seg_len, (i + 1) * seg_len)
        sp_seg = sp_ds[s]
        gy_seg = gy_smooth[s]
        if np.max(np.abs(sp_seg)) < min_input:
            continue
        impulse = deconvolve_impulse(sp_seg, gy_seg, wnd)
        step = np.cumsum(impulse)
        ss = np.max(np.abs(step))
        if ss > 0:
            step /= ss
        stack.append(step)

    if not stack:
        t_ms = np.arange(wnd) / lr_ds
        return np.zeros(wnd), t_ms

    max_len = max(len(s) for s in stack)
    padded = np.array([np.pad(s, (0, max_len - len(s)), constant_values=np.nan)
                       for s in stack])
    mean_sr = np.nanmean(padded, axis=0)

    if y_correction:
        mean_sr -= mean_sr[0]

    t_ms = np.arange(len(mean_sr)) / lr_ds
    return mean_sr, t_ms


# ── Step 6: Plot ───────────────────────────────────────────────────────────────

def plot_step_responses(results: dict, pidf: dict, title: str = 'Step Response'):
    """
    results: dict with keys 'roll', 'pitch', 'yaw'
             each containing {'step_response': array, 't_ms': array}
    pidf:    dict with keys 'roll', 'pitch', 'yaw' -> {'P','I','D','d_min','FF'}
    """
    fig, axes = plt.subplots(1, 3, figsize=(15, 5), sharey=True)
    colors = {'roll': 'tab:blue', 'pitch': 'tab:orange', 'yaw': 'tab:green'}

    for ax, axis_name in zip(axes, ['roll', 'pitch', 'yaw']):
        sr = results[axis_name]['step_response']
        t  = results[axis_name]['t_ms']
        g  = pidf[axis_name]

        ax.plot(t, sr, color=colors[axis_name], linewidth=2)
        ax.axhline(1.0, color='gray', linestyle='--', linewidth=0.8)
        ax.axhline(0.0, color='black', linestyle='-', linewidth=0.5)
        ax.set_xlim(0, 500)
        ax.set_ylim(-0.2, 1.75)
        ax.set_xlabel('Time (ms)')
        ax.set_ylabel('Normalized Response')
        ax.set_title(f'{axis_name.capitalize()} — P={g["P"]} I={g["I"]} D={g["D"]} FF={g["FF"]}')
        ax.grid(True, alpha=0.3)

    fig.suptitle(title)
    plt.tight_layout()
    return fig
```

### 11.3 Complete Usage Example

```python
# Full pipeline example
BBL_FILE   = 'my_flight.bbl'
DECODER    = './blackbox_decode'

# Decode the BBL file
csv_files = decode_blackbox(BBL_FILE, DECODER)
print(f"Found {len(csv_files)} flight session(s): {csv_files}")

# Process each session
for csv_file in csv_files:
    session_num = int(re.search(r'_(\d+)\.csv$', csv_file).group(1))
    print(f"\n=== Session {session_num}: {csv_file} ===")

    # Load data
    df = load_blackbox_csv(csv_file)
    time_us   = df['time (us)'].values
    lograte   = compute_log_rate_khz(time_us)
    print(f"Log rate: {lograte} kHz  ({len(df)} samples, {len(df)/(lograte*1000):.1f} sec)")

    # Parse setup info and extract PIDF gains
    setup  = parse_bbl_header(BBL_FILE, session_num)
    pidf   = extract_pidf(setup)
    print(f"Roll  PIDF: {pidf['roll']}")
    print(f"Pitch PIDF: {pidf['pitch']}")
    print(f"Yaw   PIDF: {pidf['yaw']}")

    # Compute step response for each axis
    axes = {
        'roll':  ('setpoint[0]', 'gyroADC[0]'),
        'pitch': ('setpoint[1]', 'gyroADC[1]'),
        'yaw':   ('setpoint[2]', 'gyroADC[2]'),
    }
    results = {}
    for axis_name, (sp_col, gy_col) in axes.items():
        sp = df[sp_col].values.astype(float)
        gy = df[gy_col].values.astype(float)
        sr, t = compute_step_response_axis(sp, gy, lograte,
                                           smooth_factor=2,
                                           y_correction=False)
        results[axis_name] = {'step_response': sr, 't_ms': t}

    # Plot
    fig = plot_step_responses(results, pidf, title=f'Step Response — Session {session_num}')
    fig.savefig(f'step_response_session_{session_num:02d}.png', dpi=150)
    plt.close(fig)
    print(f"Saved: step_response_session_{session_num:02d}.png")
```

---

## 12. Output Charts and Graphs

### 12.1 Step Response Plot Layout

The standard PIDtoolbox step response plot shows:

- **X-axis:** Time in milliseconds (0 to 500 ms)
- **Y-axis:** Normalized step response amplitude (0 = no response, 1.0 = perfect tracking)
- **Dashed horizontal line at Y=1.0:** Target steady-state
- **Colored traces:** One per axis (Roll=blue, Pitch=orange, Yaw=green in Python; in PTB: user-configurable colors)
- **Multiple overlaid traces:** If multiple flight files or sessions are compared

### 12.2 Recommended Additional Charts

Beyond the core step response, the following charts are useful for complete analysis:

#### 12.2.1 Raw Signal Overview

```python
def plot_raw_signals(df: pd.DataFrame, time_sec: np.ndarray,
                     axis_name: str = 'roll', axis_idx: int = 0):
    fig, axes = plt.subplots(4, 1, figsize=(14, 10), sharex=True)
    axes[0].plot(time_sec, df[f'setpoint[{axis_idx}]'], label='Setpoint', alpha=0.7)
    axes[0].plot(time_sec, df[f'gyroADC[{axis_idx}]'], label='Gyro', alpha=0.7)
    axes[0].set_ylabel('deg/s')
    axes[0].legend()
    axes[0].set_title(f'{axis_name.capitalize()} — Setpoint vs Gyro')

    axes[1].plot(time_sec, df[f'axisP[{axis_idx}]'], label='P-term')
    axes[1].plot(time_sec, df[f'axisI[{axis_idx}]'], label='I-term')
    if f'axisD[{axis_idx}]' in df.columns:
        axes[1].plot(time_sec, df[f'axisD[{axis_idx}]'], label='D-term')
    if f'axisF[{axis_idx}]' in df.columns:
        axes[1].plot(time_sec, df[f'axisF[{axis_idx}]'], label='FF-term')
    axes[1].set_ylabel('PID Output')
    axes[1].legend()

    pidsum = (df[f'axisP[{axis_idx}]'] +
              df.get(f'axisI[{axis_idx}]', 0) +
              df.get(f'axisD[{axis_idx}]', 0) +
              df.get(f'axisF[{axis_idx}]', 0))
    axes[2].plot(time_sec, pidsum, color='purple', label='PID Sum')
    axes[2].set_ylabel('PID Sum')
    axes[2].legend()

    axes[3].plot(time_sec, df['motor[0]'] / 20, label='Motor 1', alpha=0.7)
    axes[3].plot(time_sec, df['motor[1]'] / 20, label='Motor 2', alpha=0.7)
    axes[3].set_ylabel('Motor %')
    axes[3].set_xlabel('Time (s)')
    axes[3].legend()

    plt.tight_layout()
    return fig
```

#### 12.2.2 Multi-session Comparison

```python
def plot_multi_session_comparison(all_results: list[dict], labels: list[str]):
    """
    all_results: list of result dicts (one per session), each with 'roll','pitch','yaw'
    labels:      list of label strings for the legend
    """
    fig, axes = plt.subplots(1, 3, figsize=(15, 5), sharey=True)
    for ax, axis_name in zip(axes, ['roll', 'pitch', 'yaw']):
        for res, label in zip(all_results, labels):
            sr = res[axis_name]['step_response']
            t  = res[axis_name]['t_ms']
            ax.plot(t, sr, label=label, linewidth=1.5)
        ax.axhline(1.0, color='gray', linestyle='--', linewidth=0.8)
        ax.set_xlim(0, 500)
        ax.set_ylim(-0.2, 1.75)
        ax.set_xlabel('Time (ms)')
        ax.set_title(axis_name.capitalize())
        ax.legend(fontsize=8)
        ax.grid(True, alpha=0.3)
    plt.suptitle('Multi-Session Step Response Comparison')
    plt.tight_layout()
    return fig
```

### 12.3 Interpreting Multiple Overlaid Traces

When comparing step responses from different files or sessions:

| Pattern | Interpretation |
|---------|---------------|
| Traces closely overlap | Consistent, repeatable response |
| Wide spread between traces | Variable conditions (wind, battery level, temperature) |
| One trace clearly above others | That session had higher effective P / less damping |
| All traces fail to reach 1.0 | Systematic under-tuning; increase P or I |
| All traces overshoot consistently | Systematic over-tuning; reduce P or increase D |

---

## Summary Reference Card

| Parameter | MATLAB Field | CSV Column | Axis Index |
|-----------|-------------|------------|------------|
| Roll setpoint | `DATmainA.RCcommand(1,:)` | `setpoint[0]` | 0 |
| Pitch setpoint | `DATmainA.RCcommand(2,:)` | `setpoint[1]` | 1 |
| Yaw setpoint | `DATmainA.RCcommand(3,:)` | `setpoint[2]` | 2 |
| Roll gyro | `DATmainA.GyroFilt(1,:)` | `gyroADC[0]` | 0 |
| Pitch gyro | `DATmainA.GyroFilt(2,:)` | `gyroADC[1]` | 1 |
| Yaw gyro | `DATmainA.GyroFilt(3,:)` | `gyroADC[2]` | 2 |
| Step response function | `PTstepcalc.m` | — | per axis |
| PIDF gains | `rollPIDF`, `pitchPIDF`, `yawPIDF` | BBL header | per axis |

### Quick Formula Reference

| Formula | Description |
|---------|-------------|
| `lograte_khz = round((1_000_000 / median(diff(time_us))) / 1000, 1)` | Log rate in kHz (time_us in µs) |
| `segment_length = lograte_khz * 2000` | Samples per 2-second segment |
| `wnd = lograte_khz * 1000 * 0.5` | Samples in 500 ms step response window |
| `GY_smooth = lowess(GY, span)` | LOWESS smoothing of gyro |
| `H(f) = FFT(GY) / FFT(SP)` | Frequency-domain deconvolution |
| `step_resp = cumsum(IFFT(H(f))[:wnd])` | Cumulative sum = step from impulse |
| `step_resp_norm = step_resp / max(step_resp)` | Normalize to [0, 1] |
| `piderr = gyroADC - setpoint` | PID tracking error |
| `pidsum = P_term + I_term + D_term + F_term` | Total PID output |
| `PT1_out[i] = PT1_out[i-1] + (2π×fc/fs) × (in[i] - PT1_out[i-1])` | PT1 filter |
