
#!/usr/bin/env python3

import pyrealsense2 as rs
import threading
import time
import csv
import statistics
import os

# =====================================================
# CAMERA CONFIGURATION
# =====================================================

CAMERAS = {
    "D435i": "261222076604",
    "D435":  "830112070107"
}

WIDTH = 640
HEIGHT = 480
FPS = 30
DURATION = 60

OUTPUT_DIR = "sync_comparison_results"

os.makedirs(OUTPUT_DIR, exist_ok=True)


# =====================================================
# TEST CONFIGURATIONS
# =====================================================

TESTS = [
    {
        "name": "D435i_MASTER",
        "master": "D435i",
        "slave": "D435"
    },
    {
        "name": "D435_MASTER",
        "master": "D435",
        "slave": "D435i"
    }
]


# =====================================================
# SET CAMERA SYNC MODE
# =====================================================

def set_sync_mode(camera_name, mode):

    serial = CAMERAS[camera_name]
    ctx = rs.context()

    for dev in ctx.query_devices():

        if dev.get_info(
            rs.camera_info.serial_number
        ) != serial:
            continue

        depth_sensor = None

        for sensor in dev.query_sensors():

            if sensor.is_depth_sensor():
                depth_sensor = sensor
                break

        if depth_sensor is None:
            raise RuntimeError(
                f"{camera_name}: Depth sensor not found"
            )

        if not depth_sensor.supports(
            rs.option.inter_cam_sync_mode
        ):
            raise RuntimeError(
                f"{camera_name}: Sync mode unsupported"
            )

        depth_sensor.set_option(
            rs.option.inter_cam_sync_mode,
            mode
        )

        actual = depth_sensor.get_option(
            rs.option.inter_cam_sync_mode
        )

        print(
            f"{camera_name}: "
            f"Requested={mode}, Actual={actual}"
        )

        if int(actual) != mode:
            raise RuntimeError(
                f"{camera_name}: Failed to set sync mode"
            )

        return

    raise RuntimeError(
        f"{camera_name}: Camera not detected"
    )


# =====================================================
# VERIFY CAMERA USB SPEED
# =====================================================

def verify_cameras():

    ctx = rs.context()

    print("\n========== USB VERIFICATION ==========")

    for dev in ctx.query_devices():

        serial = dev.get_info(
            rs.camera_info.serial_number
        )

        for name, expected_serial in CAMERAS.items():

            if serial == expected_serial:

                usb = dev.get_info(
                    rs.camera_info.usb_type_descriptor
                )

                print(name, "| USB:", usb)

                if not usb.startswith("3"):
                    print(
                        "WARNING: This camera is not "
                        "connected through USB 3.x"
                    )


# =====================================================
# START CAMERA PIPELINE
# =====================================================

def start_camera(camera_name):

    serial = CAMERAS[camera_name]

    pipeline = rs.pipeline()
    config = rs.config()

    config.enable_device(serial)

    config.enable_stream(
        rs.stream.depth,
        WIDTH,
        HEIGHT,
        rs.format.z16,
        FPS
    )

    profile = pipeline.start(config)

    sensor = profile.get_device().first_depth_sensor()

    active_mode = sensor.get_option(
        rs.option.inter_cam_sync_mode
    )

    print(
        f"{camera_name} started | "
        f"Active sync mode: {active_mode}"
    )

    return pipeline


# =====================================================
# CAPTURE FRAMES
# =====================================================

def capture_worker(
    camera_name,
    pipeline,
    records,
    errors,
    stop_event
):

    consecutive_errors = 0

    while not stop_event.is_set():

        try:

            frames = pipeline.wait_for_frames(1000)

            depth = frames.get_depth_frame()

            if not depth:
                continue

            record = {
                "frame_number": depth.get_frame_number(),
                "camera_timestamp_ms": depth.get_timestamp(),
                "timestamp_domain": str(
                    depth.get_frame_timestamp_domain()
                ),
                "host_time_s": time.monotonic()
            }

            records.append(record)
            consecutive_errors = 0

        except Exception as error:

            if not stop_event.is_set():

                errors.append(str(error))
                consecutive_errors += 1

                if consecutive_errors <= 5:
                    print(
                        f"{camera_name} capture error: {error}"
                    )

                if consecutive_errors >= 10:
                    print(
                        f"{camera_name}: "
                        "Too many consecutive capture errors"
                    )
                    break


# =====================================================
# SAVE CSV
# =====================================================

def save_csv(filename, records):

    if not records:
        print("No records to save:", filename)
        return

    with open(filename, "w", newline="") as file:

        writer = csv.DictWriter(
            file,
            fieldnames=list(records[0].keys())
        )

        writer.writeheader()
        writer.writerows(records)

    print("Saved:", filename)


# =====================================================
# ANALYSE CAMERA
# =====================================================

def analyse_camera(name, records, errors):

    print(f"\n========== {name} STATISTICS ==========")

    count = len(records)

    print("Frames received:", count)
    print("Capture errors:", len(errors))

    if count < 2:
        print("Insufficient frames")
        return

    frame_numbers = [
        r["frame_number"] for r in records
    ]

    host_times = [
        r["host_time_s"] for r in records
    ]

    camera_times = [
        r["camera_timestamp_ms"] for r in records
    ]

    duration = host_times[-1] - host_times[0]

    fps_actual = (count - 1) / duration

    print(f"Measured FPS: {fps_actual:.2f}")
    print(f"Recording duration: {duration:.2f} seconds")

    gaps = 0
    resets = 0

    for previous, current in zip(
        frame_numbers[:-1],
        frame_numbers[1:]
    ):

        if current < previous:
            resets += 1

        elif current > previous + 1:
            gaps += current - previous - 1

    print("Frame-number gaps:", gaps)
    print("Frame-number resets:", resets)

    intervals = [
        b - a
        for a, b in zip(
            camera_times[:-1],
            camera_times[1:]
        )
        if b > a
    ]

    if intervals:

        print(
            "Median camera timestamp interval:",
            f"{statistics.median(intervals):.3f} ms"
        )

    host_intervals = [
        b - a
        for a, b in zip(
            host_times[:-1],
            host_times[1:]
        )
    ]

    if host_intervals:

        print(
            "Median host arrival interval:",
            f"{statistics.median(host_intervals)*1000:.3f} ms"
        )


# =====================================================
# RUN ONE SYNC TEST
# =====================================================

def run_test(test):

    name = test["name"]
    master = test["master"]
    slave = test["slave"]

    print("\n")
    print("=" * 55)
    print("STARTING TEST:", name)
    print("MASTER:", master)
    print("SLAVE:", slave)
    print("=" * 55)

    # Reset and configure both cameras before streaming.
    print("\nConfiguring sync modes...")

    set_sync_mode(master, 1)
    set_sync_mode(slave, 2)

    master_records = []
    slave_records = []

    master_errors = []
    slave_errors = []

    stop_event = threading.Event()

    master_pipeline = None
    slave_pipeline = None

    master_thread = None
    slave_thread = None

    try:

        print("\nStarting MASTER first...")

        master_pipeline = start_camera(master)

        master_thread = threading.Thread(
            target=capture_worker,
            args=(
                master,
                master_pipeline,
                master_records,
                master_errors,
                stop_event
            )
        )

        master_thread.start()

        # Allow master to begin generating triggers.
        time.sleep(2)

        print("\nStarting SLAVE...")

        slave_pipeline = start_camera(slave)

        slave_thread = threading.Thread(
            target=capture_worker,
            args=(
                slave,
                slave_pipeline,
                slave_records,
                slave_errors,
                stop_event
            )
        )

        slave_thread.start()

        print(
            f"\nRecording {DURATION} seconds..."
        )

        time.sleep(DURATION)

    except KeyboardInterrupt:

        print("\nTest interrupted.")

    finally:

        stop_event.set()

        if master_pipeline:
            master_pipeline.stop()

        if slave_pipeline:
            slave_pipeline.stop()

        if master_thread:
            master_thread.join(timeout=5)

        if slave_thread:
            slave_thread.join(timeout=5)

    # Save individual results.

    master_file = os.path.join(
        OUTPUT_DIR,
        name + "_master.csv"
    )

    slave_file = os.path.join(
        OUTPUT_DIR,
        name + "_slave.csv"
    )

    save_csv(master_file, master_records)
    save_csv(slave_file, slave_records)

    # Analyse both cameras.

    analyse_camera(
        master,
        master_records,
        master_errors
    )

    analyse_camera(
        slave,
        slave_records,
        slave_errors
    )

    print("\n========== TEST FINISHED ==========")

    print("Master frames:", len(master_records))
    print("Slave frames:", len(slave_records))

    return {
        "test": name,
        "master": master,
        "slave": slave,
        "master_frames": len(master_records),
        "slave_frames": len(slave_records),
        "master_errors": len(master_errors),
        "slave_errors": len(slave_errors)
    }


# =====================================================
# MAIN
# =====================================================

def main():

    print("DUAL REALSENSE HARDWARE SYNC COMPARISON")

    verify_cameras()

    results = []

    for test in TESTS:

        result = run_test(test)
        results.append(result)

        print("\nAllowing cameras to settle...")
        time.sleep(3)

    print("\n")
    print("=" * 55)
    print("FINAL COMPARISON")
    print("=" * 55)

    for result in results:

        print("\nTest:", result["test"])
        print("Master:", result["master"])
        print("Slave:", result["slave"])
        print("Master frames:", result["master_frames"])
        print("Slave frames:", result["slave_frames"])
        print("Master errors:", result["master_errors"])
        print("Slave errors:", result["slave_errors"])

    print("\nResults folder:", OUTPUT_DIR)

    print(
        "\nNOTE: Frame rates and delivery statistics "
        "do not prove exposure synchronization."
    )


if __name__ == "__main__":
    main()
