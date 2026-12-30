
#!/usr/bin/env python3

import pyrealsense2 as rs
import threading
import queue
import time
import statistics
import sys

# =====================================================
# CONFIGURATION
# =====================================================

WIDTH = 640
HEIGHT = 480
FPS = 15                 # Safe starting point for USB 2.0
TEST_FRAMES = 300

MASTER_NAME = "D435I"
SLAVE_NAME = "D435"

# D435i = Master (1)
# D435  = Slave  (2)

master_queue = queue.Queue(maxsize=500)
slave_queue = queue.Queue(maxsize=500)

running = True


# =====================================================
# FIND CAMERAS
# =====================================================

def find_cameras():

    ctx = rs.context()
    devices = ctx.query_devices()

    master = None
    slave = None

    print("\n========== CONNECTED CAMERAS ==========\n")

    for dev in devices:

        name = dev.get_info(rs.camera_info.name)
        serial = dev.get_info(rs.camera_info.serial_number)
        usb = dev.get_info(rs.camera_info.usb_type_descriptor)

        print("Camera:", name)
        print("Serial:", serial)
        print("USB:", usb)
        print("---------------------------------------")

        upper_name = name.upper()

        if MASTER_NAME in upper_name:
            master = (dev, serial, name, usb)

        elif SLAVE_NAME in upper_name:
            slave = (dev, serial, name, usb)

    if master is None:
        raise RuntimeError("D435i master not detected!")

    if slave is None:
        raise RuntimeError("D435 slave not detected!")

    return master, slave


# =====================================================
# CONFIGURE HARDWARE SYNC
# =====================================================

def configure_sync(dev, serial, mode):

    depth_sensor = None

    for sensor in dev.query_sensors():

        if sensor.is_depth_sensor():
            depth_sensor = sensor
            break

    if depth_sensor is None:
        raise RuntimeError(f"Depth sensor missing: {serial}")

    if not depth_sensor.supports(
        rs.option.inter_cam_sync_mode
    ):
        raise RuntimeError(
            f"Hardware sync option unavailable: {serial}"
        )

    depth_sensor.set_option(
        rs.option.inter_cam_sync_mode,
        mode
    )

    actual_mode = depth_sensor.get_option(
        rs.option.inter_cam_sync_mode
    )

    print(
        f"Camera {serial}: "
        f"Requested mode={mode}, active mode={actual_mode}"
    )

    if int(actual_mode) != mode:
        raise RuntimeError("Sync mode configuration failed!")


# =====================================================
# START CAMERA
# =====================================================

def start_camera(serial, output_queue):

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
        f"\nStarted camera {serial} "
        f"| Active sync mode: {active_mode}"
    )

    if int(active_mode) not in (1, 2):
        raise RuntimeError(
            f"Unexpected sync mode for camera {serial}"
        )

    def capture():

        while running:

            try:

                frames = pipeline.wait_for_frames(3000)

                depth = frames.get_depth_frame()

                if not depth:
                    continue

                timestamp = depth.get_timestamp()

                timestamp_domain = str(
                    depth.get_frame_timestamp_domain()
                )

                frame_number = depth.get_frame_number()

                host_time = time.monotonic()

                item = (
                    timestamp,
                    frame_number,
                    host_time,
                    timestamp_domain
                )

                try:
                    output_queue.put_nowait(item)

                except queue.Full:
                    output_queue.get_nowait()
                    output_queue.put_nowait(item)

            except Exception as error:

                if running:
                    print(
                        f"Capture error {serial}: {error}"
                    )

    thread = threading.Thread(
        target=capture,
        daemon=True
    )

    thread.start()

    return pipeline


# =====================================================
# FRAME STATISTICS
# =====================================================

def calculate_stats(frames, label):

    if len(frames) < 2:
        print(f"Not enough frames for {label}")
        return

    timestamps = [f[0] for f in frames]
    numbers = [f[1] for f in frames]

    intervals = [
        timestamps[i] - timestamps[i - 1]
        for i in range(1, len(timestamps))
    ]

    dropped = sum(
        max(0, numbers[i] - numbers[i - 1] - 1)
        for i in range(1, len(numbers))
    )

    avg_interval = statistics.mean(intervals)

    actual_fps = 1000.0 / avg_interval

    print(f"\n{label} STATISTICS")
    print("-----------------------------")
    print(f"Frames received: {len(frames)}")
    print(f"Frame number gaps: {dropped}")
    print(f"Average frame interval: {avg_interval:.3f} ms")
    print(f"Estimated FPS: {actual_fps:.2f}")


# =====================================================
# MAIN TEST
# =====================================================

def main():

    global running

    master, slave = find_cameras()

    master_dev, master_serial, _, _ = master
    slave_dev, slave_serial, _, _ = slave

    print("\n========== HARDWARE SYNC SETUP ==========")

    # Configure D435i as MASTER
    configure_sync(
        master_dev,
        master_serial,
        1
    )

    # Configure D435 as SLAVE
    configure_sync(
        slave_dev,
        slave_serial,
        2
    )

    print("\n========== STARTING STREAMS ==========")

    master_pipeline = None
    slave_pipeline = None

    try:

        # Start master first
        master_pipeline = start_camera(
            master_serial,
            master_queue
        )

        time.sleep(2)

        # Start slave
        slave_pipeline = start_camera(
            slave_serial,
            slave_queue
        )

        print("\n========== COLLECTING FRAMES ==========")

        master_frames = []
        slave_frames = []

        differences = []

        for i in range(TEST_FRAMES):

            m = master_queue.get(timeout=10)
            s = slave_queue.get(timeout=10)

            mt, mn, mh, md = m
            st, sn, sh, sd = s

            master_frames.append(m)
            slave_frames.append(s)

            # Diagnostic only: timestamps may use
            # independent camera clock domains.
            if md == sd:
                delta = st - mt
                differences.append(delta)

                print(
                    f"{i+1:03d} | "
                    f"M frame={mn:6d} | "
                    f"S frame={sn:6d} | "
                    f"Timestamp delta={delta:9.3f} ms"
                )

            else:
                print(
                    f"{i+1:03d} | "
                    f"M frame={mn:6d} | "
                    f"S frame={sn:6d} | "
                    f"Different timestamp domains"
                )

        print("\n========== CAMERA RESULTS ==========")

        calculate_stats(
            master_frames,
            "D435i MASTER"
        )

        calculate_stats(
            slave_frames,
            "D435 SLAVE"
        )

        if differences:

            median_delta = statistics.median(differences)

            deviations = [
                abs(x - median_delta)
                for x in differences
            ]

            print("\nTIMESTAMP DIAGNOSTICS")
            print("-----------------------------")
            print(f"Median offset: {median_delta:.3f} ms")
            print(
                "Median offset variation: "
                f"{statistics.median(deviations):.3f} ms"
            )
            print(
                "Maximum offset variation: "
                f"{max(deviations):.3f} ms"
            )

        else:

            print(
                "\nTimestamp domains differ. "
                "Cross-camera timestamp comparison skipped."
            )

        print("\n========== TEST COMPLETED ==========")

        print(
            "This test checks streaming and sync configuration. "
            "It does not independently prove exposure synchronization."
        )

    except Exception as error:

        print("\nTEST ERROR:", error)

    finally:

        running = False

        if master_pipeline is not None:
            master_pipeline.stop()

        if slave_pipeline is not None:
            slave_pipeline.stop()

        print("\nBoth cameras stopped.")


if __name__ == "__main__":

    try:
        main()

    except KeyboardInterrupt:
        running = False
        print("\nTest interrupted by user.")

    except Exception as error:
        print("\nFatal error:", error)
        sys.exit(1)
