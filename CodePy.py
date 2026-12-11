import sys
from collections import deque
import serial
import numpy as np
from scipy.signal import firwin, lfilter, find_peaks
from scipy.fft import rfft, rfftfreq
import matplotlib.pyplot as plt

# ==============================================================================
# 1. SYSTEM & DSP CONFIGURATION PARAMETERS
# ==============================================================================
SERIAL_PORT = 'COM5'                 # Change to your ESP32 port (e.g., 'COM3' or '/dev/ttyUSB0')
BAUD_RATE = 115200                   # Must match Serial.begin(115200) on ESP32

FS = 100.0                           # Sampling frequency in Hz (ESP32: 400Hz / 4 avg = 100Hz)
WINDOW_SECONDS = 5                   # Observation window length in seconds
BUFFER_SIZE = int(FS * WINDOW_SECONDS)  # Total samples in sliding window (N = 500)

IR_FINGER_THRESHOLD = 30000          # Minimum IR ADC value to confirm finger presence

# FIR Band-Pass Filter Specifications
FILTER_ORDER = 100                   # Filter order M (resulting in M + 1 = 101 taps)
NUMTAPS = FILTER_ORDER + 1           # Number of filter coefficients h[k]
LOW_CUTOFF_HZ = 0.5                  # Lower cutoff frequency (removes baseline wander < 0.5 Hz)
HIGH_CUTOFF_HZ = 3.0                 # Upper cutoff frequency (removes high-freq & 50Hz noise)

# Peak Detection Constraints
MIN_PEAK_DISTANCE_SEC = 0.35         # Minimum time between heartbeats (0.35s => max ~171 BPM)
MIN_PEAK_DISTANCE_SAMPLES = int(MIN_PEAK_DISTANCE_SEC * FS)


# ==============================================================================
# 2. FILTER DESIGN & HARDWARE INITIALIZATION
# ==============================================================================
def design_bandpass_fir(numtaps: int, lowcut: float, highcut: float, fs: float) -> np.ndarray:
    """
    Designs a linear-phase FIR band-pass filter using the Hamming window method.
    
    Args:
        numtaps: Number of filter taps (filter order + 1).
        lowcut: Lower cutoff frequency in Hz.
        highcut: Upper cutoff frequency in Hz.
        fs: Sampling frequency in Hz.
        
    Returns:
        Impulse response array h[n] of the FIR filter.
    """
    h_n = firwin(
        numtaps=numtaps,
        cutoff=[lowcut, highcut],
        pass_zero=False,
        window='hamming',
        fs=fs
    )
    return h_n


def init_serial_connection(port: str, baudrate: int) -> serial.Serial:
    """Initializes and flushes the UART serial connection to the ESP32."""
    try:
        ser = serial.Serial(port, baudrate, timeout=1)
        ser.reset_input_buffer()
        print(f"[INFO] Successfully connected to ESP32 on {port} at {baudrate} baud.")
        return ser
    except serial.SerialException as err:
        print(f"[ERROR] Could not open serial port {port}: {err}")
        sys.exit(1)


# ==============================================================================
# 3. MAIN REAL-TIME EDGE PROCESSING LOOP
# ==============================================================================
def main():
    # Compute FIR filter impulse response h[n]
    h_n = design_bandpass_fir(NUMTAPS, LOW_CUTOFF_HZ, HIGH_CUTOFF_HZ, FS)

    # Initialize circular sliding window buffer with zeros
    raw_buffer = deque([0.0] * BUFFER_SIZE, maxlen=BUFFER_SIZE)

    # Open UART connection
    ser = init_serial_connection(SERIAL_PORT, BAUD_RATE)

    # Precompute time and frequency axes for plotting
    time_axis = np.linspace(0, WINDOW_SECONDS, BUFFER_SIZE)
    freq_axis = rfftfreq(BUFFER_SIZE, d=1.0 / FS)

    # Setup interactive Matplotlib dashboard
    plt.ion()
    fig, (ax_raw, ax_filt, ax_fft) = plt.subplots(3, 1, figsize=(11, 8.5))
    fig.canvas.manager.set_window_title("PPG Edge DSP Monitor")
    plt.subplots_adjust(hspace=0.45)

    # Subplot 1: Raw PPG Signal x[n]
    line_raw, = ax_raw.plot(time_axis, np.zeros(BUFFER_SIZE), color='dimgray', linewidth=1.2)
    ax_raw.set_title("1. Raw PPG Signal x[n] (Includes DC Offset, Baseline Wander & High-Freq Noise)")
    ax_raw.set_ylabel("ADC Amplitude")
    ax_raw.grid(True, linestyle='--', alpha=0.5)

    # Subplot 2: Filtered PPG Signal y[n] & Detected Peaks
    line_filt, = ax_filt.plot(time_axis, np.zeros(BUFFER_SIZE), color='crimson', linewidth=1.6, label="Filtered y[n]")
    scatter_peaks, = ax_filt.plot([], [], "bo", markersize=6, label="Detected Systolic Peaks")
    ax_filt.set_title("2. Band-Pass Filtered Signal y[n] = x_ac[n] * h[n] (0.5 - 3.0 Hz)")
    ax_filt.set_ylabel("AC Amplitude")
    ax_filt.legend(loc="upper right")
    ax_filt.grid(True, linestyle='--', alpha=0.5)

    # Subplot 3: Single-Sided Magnitude Spectrum |Y(f)|
    line_fft, = ax_fft.plot(freq_axis, np.zeros(len(freq_axis)), color='teal', linewidth=1.5)
    ax_fft.axvline(LOW_CUTOFF_HZ, color='orange', linestyle='--', alpha=0.8, label="Cutoff Frequencies (0.5 & 3.0 Hz)")
    ax_fft.axvline(HIGH_CUTOFF_HZ, color='orange', linestyle='--', alpha=0.8)
    ax_fft.set_xlim(0, 15)  # Focus on 0 - 15 Hz band
    ax_fft.set_title("3. Magnitude Spectrum |Y(f)| via Fast Fourier Transform (FFT)")
    ax_fft.set_xlabel("Frequency [Hz]")
    ax_fft.set_ylabel("Magnitude |Y(f)|")
    ax_fft.legend(loc="upper right")
    ax_fft.grid(True, linestyle='--', alpha=0.5)

    print("[INFO] Streaming started. Place your finger gently on the MAX30102 sensor...")
    print("[INFO] Press Ctrl+C in the terminal or close the plot window to exit.")

    try:
        while plt.fignum_exists(fig.number):
            # Read all available samples in the UART buffer to prevent lag
            while ser.in_waiting > 0:
                raw_line = ser.readline().decode('utf-8', errors='ignore').strip()
                if raw_line.isdigit():
                    raw_buffer.append(float(raw_line))

            # Convert deque buffer to NumPy array for vectorized DSP operations
            x_n = np.array(raw_buffer, dtype=np.float64)

            # Check if a finger is placed on the optical sensor
            if np.mean(x_n) < IR_FINGER_THRESHOLD:
                ax_filt.set_title("2. Status: Waiting for finger (IR < 30,000)...")
                line_raw.set_ydata(x_n)
                ax_raw.set_ylim(max(0, np.min(x_n) - 100), np.max(x_n) + 100)
                plt.pause(0.05)
                continue

            # Step A: DC Removal (Subtract window mean to isolate AC pulsatile component)
            x_ac = x_n - np.mean(x_n)

            # Step B: Digital FIR Filtering (Discrete convolution y[n] = x_ac[n] * h[n])
            y_n = lfilter(h_n, 1.0, x_ac)

            # Discard the initial transient samples (first NUMTAPS samples) for accurate peak analysis
            valid_y = y_n[NUMTAPS:]

            # Step C: Adaptive Peak Detection on clean PPG waveform
            dynamic_prominence = np.std(valid_y) * 0.5
            peaks, _ = find_peaks(
                valid_y,
                distance=MIN_PEAK_DISTANCE_SAMPLES,
                prominence=dynamic_prominence
            )

            # Step D: Compute Heart Rate (BPM) from Inter-Beat (R-R) Intervals
            if len(peaks) >= 2:
                rr_intervals_sec = np.diff(peaks) / FS
                mean_rr_sec = np.mean(rr_intervals_sec)
                bpm = 60.0 / mean_rr_sec
            else:
                bpm = 0.0

            # Step E: Frequency Spectrum Analysis via Real FFT
            spectrum_mag = np.abs(rfft(y_n))

            # Update Raw Signal Plot
            line_raw.set_ydata(x_n)
            ax_raw.set_ylim(np.min(x_n) - 50, np.max(x_n) + 50)

            # Update Filtered Signal Plot & Peak Markers
            line_filt.set_ydata(y_n)
            y_min, y_max = np.min(valid_y), np.max(valid_y)
            margin = max(10.0, (y_max - y_min) * 0.15)
            ax_filt.set_ylim(y_min - margin, y_max + margin)
            ax_filt.set_title(f"2. Filtered PPG Signal y[n] — Edge Calculated Heart Rate: {bpm:.1f} BPM")

            # Shift peak indices back by NUMTAPS to align with the full time_axis
            peak_times = time_axis[peaks + NUMTAPS]
            peak_amplitudes = valid_y[peaks]
            scatter_peaks.set_data(peak_times, peak_amplitudes)

            # Update FFT Spectrum Plot
            line_fft.set_ydata(spectrum_mag)
            ax_fft.set_ylim(0, np.max(spectrum_mag) * 1.15 + 1.0)

            # Refresh GUI canvas
            plt.pause(0.03)

    except KeyboardInterrupt:
        print("\n[INFO] Interrupted by user. Shutting down...")
    finally:
        if ser.is_open:
            ser.close()
            print("[INFO] Serial port closed.")
        plt.ioff()
        plt.close('all')


if __name__ == "__main__":
    main()