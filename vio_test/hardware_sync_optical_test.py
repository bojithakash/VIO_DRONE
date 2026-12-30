
import pyrealsense2 as rs
import numpy as np
import threading
import time
import csv
import statistics

# ==========================================
# CONFIGURATION
# ==========================================

MASTER_SERIAL = "261222076604"  # D435i
SLAVE_SERIAL  = "830112070107"  # D435

WIDTH = 640
HEIGHT = 480
FPS = 30

RECORD_SECONDS = 60

# ROI containing the visible IR LED.
# Adjust these coordinates to match the LED position.
ROI_X = 250
ROI_Y = 180
ROI_W = 140
ROI_H = 140

master_frames = []
slave_frames = []

stop_event = threading.Event()


# ==========================================
# CONFIGURE SYNC MODES
# ==========================================

def configure_mode(serial, mode):

    ctx = rs.context()

    for dev in ctx.query_devices():

        if dev.get_info(rs.camera_info.serial_number) == serial:

            for sensor in dev.query_sensors():

                if sensor.is_depth_sensor():

                    sensor.set_option(
                        rs.option.inter_cam_sync_mode,
                        mode
                    )

                    actual = sensor.get_option(
                        rs.option.inter_cam_sync_mode
                    )

                    print(
                        serial,
                        "Sync mode:",
                        actual
                    )

                    if int(actual) != mode:
                        raise RuntimeError(
                            "Failed to set sync mode"
                        )

                    return

    raise RuntimeError("Camera not detected: " + serial)


# ==========================================
# CAMERA CAPTURE
# ==========================================

def capture_camera(serial, output, label):

    pipeline = rs.pipeline()
    config = rs.config()

    config.enable_device(serial)

    config.enable_stream(
        rs.stream.infrared,
        1,
        WIDTH,
        HEIGHT,
        rs.format.y8,
        FPS
    )

    profile = pipeline.start(config)

    print(label, "stream started")

    try:

        while not stop_event.is_set():

            try:

                frames = pipeline.wait_for_frames(5000)

                ir = frames.get_infrared_frame(1)

                if not ir:
                    continue

                image = np.asanyarray(ir.get_data())

                roi = image[
                    ROI_Y:ROI_Y + ROI_H,
                    ROI_X:ROI_X + ROI_W
                ]

                brightness = float(np.mean(roi))

                frame_number = ir.get_frame_number()
                timestamp = ir.get_timestamp()

                output.append({
                    "frame": frame_number,
                    "timestamp": timestamp,
                    "host_time": time.monotonic(),
                    "brightness": brightness
                })

            except Exception as error:

                if not stop_event.is_set():
                    print(label, "capture error:", error)

    finally:
        pipeline.stop()
        print(label, "stopped")


# ==========================================
# ANALYSE LED STATES
# ==========================================

def get_states(frames):

    brightness = np.array(
        [f["brightness"] for f in frames]
    )

    low = np.percentile(brightness, 10)
    high = np.percentile(brightness, 90)

    if high - low < 8:
        raise RuntimeError(
            "LED brightness variation too small. "
            "Check LED visibility and ROI coordinates."
        )

    threshold = (low + high) / 2

    states = (brightness > threshold).astype(int)

    return states, threshold


# ==========================================
# FIND BEST FRAME ALIGNMENT
# ==========================================

def find_best_lag(a, b, max_lag=30):

    results = []

    for lag in range(-max_lag, max_lag + 1):

        if lag >= 0:
            x = a[lag:]
            y = b[:len(b) - lag if lag else len(b)]

        else:
            x = a[:len(a) + lag]
            y = b[-lag:]

        n = min(len(x), len(y))

        if n < 100:
            continue

        x = x[:n]
        y = y[:n]

        score = np.mean(x == y)

        results.append((score, lag))

    results.sort(reverse=True)

    return results


# ==========================================
# MAIN ANALYSIS
# ==========================================

def analyse():

    if len(master_frames) < 100 or len(slave_frames) < 100:
        print("Not enough frames received.")
        return

    m, mt = get_states(master_frames)
    s, st = get_states(slave_frames)

    print("\n========== LED ANALYSIS ==========")

    print("Master frames:", len(m))
    print("Slave frames:", len(s))

    print("Master LED threshold:", mt)
    print("Slave LED threshold:", st)

    results = find_best_lag(m, s)

    if not results:
        print("Insufficient matching frames.")
        return

    print("\nBest frame alignment:")

    for score, lag in results[:5]:
        print(
            f"Lag: {lag:+d} frames | "
            f"Matching LED states: {score * 100:.2f}%"
        )

    best_score, best_lag = results[0]

    print("\n========== 10-SECOND WINDOWS ==========")

    window = FPS * 10

    count = min(len(m), len(s))

    for start in range(0, count - window + 1, window):

        end = start + window

        chunk_results = find_best_lag(
            m[start:end],
            s[start:end],
            max_lag=15
        )

        if chunk_results:
            score, lag = chunk_results[0]

            print(
                f"{start/FPS:5.1f}s - "
                f"{end/FPS:5.1f}s | "
                f"Lag {lag:+3d} | "
                f"Match {score*100:.1f}%"
            )

    print("\n========== INTERPRETATION ==========")

    if best_score > 0.95:
        print("Strong optical pattern agreement.")
        print("Check whether the best lag stays constant.")
    elif best_score > 0.80:
        print("Moderate optical pattern agreement.")
        print("Synchronization is not yet established.")
    else:
        print("Poor optical pattern agreement.")
        print("Check LED visibility, wiring and sync configuration.")

    print(
        "\nIMPORTANT: A high matching score alone does not "
        "prove hardware synchronization. Compare the "
        "10-second window lags and use a non-periodic "
        "or precisely timed optical signal for confirmation."
    )


# ==========================================
# SAVE RAW DATA
# ==========================================

def save_csv():

    for filename, frames in [
        ("d435i_master.csv", master_frames),
        ("d435_slave.csv", slave_frames)
    ]:

        with open(filename, "w", newline="") as f:

            writer = csv.DictWriter(
                f,
                fieldnames=[
                    "frame",
                    "timestamp",
                    "host_time",
                    "brightness"
                ]
            )

            writer.writeheader()
            writer.writerows(frames)

        print("Saved:", filename)


# ==========================================
# RUN TEST
# ==========================================

def main():

    print("Configuring D435i MASTER...")

    configure_mode(MASTER_SERIAL, 1)

    print("Configuring D435 SLAVE...")

    configure_mode(SLAVE_SERIAL, 2)

    master_thread = threading.Thread(
        target=capture_camera,
        args=(
            MASTER_SERIAL,
            master_frames,
            "D435i MASTER"
        )
    )

    slave_thread = threading.Thread(
        target=capture_camera,
        args=(
            SLAVE_SERIAL,
            slave_frames,
            "D435 SLAVE"
        )
    )

    print("\nStarting D435i MASTER first...")

    master_thread.start()

    time.sleep(2)

    print("Starting D435 SLAVE...")

    slave_thread.start()

    try:

        print(
            f"\nRecording for {RECORD_SECONDS} seconds."
        )

        time.sleep(RECORD_SECONDS)

    except KeyboardInterrupt:
        print("\nStopping test...")

    finally:

        stop_event.set()

        master_thread.join()
        slave_thread.join()

        save_csv()

        analyse()


if __name__ == "__main__":
    main()
