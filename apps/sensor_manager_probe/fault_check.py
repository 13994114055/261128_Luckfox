"""Host-only PTY fault injection; never opens hardware or network devices."""

import csv
import io
import os
from pathlib import Path
import pty
import select
import struct
import subprocess
import tempfile
import time


FLOW_FRAME = bytes.fromhex(
    "ef0f0051a21454ca000088000000ff6401fff6ff28009c01ffffc6"
)


def reply(command):
    payload = (
        struct.pack("<hhh", -5, -27, 219)
        if command == 108
        else bytes(6) + struct.pack("<hhh", 10, -20, 0) + bytes(6)
    )
    checksum = len(payload) ^ command
    for value in payload:
        checksum ^= value
    return b"$M>" + bytes([len(payload), command]) + payload + bytes([checksum])


def check(source, pause_ms=100, reply_delay_ms=0):
    flow_master, flow_slave = pty.openpty()
    fc_master, fc_slave = pty.openpty()
    process = None
    # Fast diagnostics can exceed pipe capacity. Keep logging out of the
    # emulator's response loop so pipe backpressure cannot deadlock the test.
    log = tempfile.TemporaryFile(mode="w+t")
    try:
        binary = Path(__file__).resolve().parent / "build/sensor_manager_probe-host"
        process = subprocess.Popen(
            [str(binary), os.ttyname(flow_slave), os.ttyname(fc_slave), "2", str(pause_ms)],
            stdout=log, stderr=subprocess.PIPE, text=True,
        )
        pending = b""
        commands = []
        started = None
        deadline = time.monotonic() + 6
        next_flow = 0
        while process.poll() is None:
            now = time.monotonic()
            assert now < deadline, "probe failed to terminate"
            elapsed = now - started if started is not None else 0
            dropping = 0.4 <= elapsed < 1.2
            if now >= next_flow:
                if not (source == "flow" and dropping):
                    os.write(flow_master, FLOW_FRAME)
                next_flow = now + 0.02
            if not select.select([fc_master], [], [], 0.005)[0]:
                continue
            pending += os.read(fc_master, 1024)
            while len(pending) >= 6:
                request, pending = pending[:6], pending[6:]
                command = request[4]
                assert command in (108, 102), request
                assert request == b"$M<\0" + bytes([command, command]), request
                assert command == (108 if len(commands) % 2 == 0 else 102)
                commands.append(command)
                if started is None:
                    started = time.monotonic()
                elapsed = time.monotonic() - started
                if 0.4 <= elapsed < 1.2 and (
                    (source == "attitude" and command == 108)
                    or (source == "gyro" and command == 102)
                ):
                    continue
                if reply_delay_ms:
                    time.sleep(reply_delay_ms / 1000)
                os.write(fc_master, reply(command))

        _, error = process.communicate(timeout=1)
        log.seek(0)
        output = log.read()
        assert not error, error
        # Dropped FC replies intentionally make the diagnostic command fail.
        assert process.returncode == (0 if source == "flow" else 1), output
        lines = output.splitlines()
        header = next(line for line in lines if line.startswith("now_us,"))
        rows = list(csv.DictReader(io.StringIO(
            header + "\n" + "\n".join(line for line in lines if line[:1].isdigit())
        )))
        assert rows and commands, output
        assert all(None not in row for row in rows), "CSV column count mismatch"
        previous_gyro_rx = None
        for row in rows:
            now = int(row["now_us"])
            assert int(row["snapshot_elapsed_us"]) == now - int(row["snapshot_start_us"])
            for source_name in ("att", "gyro", "flow", "range"):
                stamp = int(row[f"{source_name}_rx_us"])
                expected_age = now - stamp if stamp and now >= stamp else -1
                assert int(row[f"{source_name}_rx_age_us"]) == expected_age
            gyro_stamp, flow_stamp = int(row["gyro_rx_us"]), int(row["flow_rx_us"])
            if row["gyro_diag_valid"] == "1":
                begin = int(row["gyro_request_start_us"])
                assert int(row["snapshot_start_us"]) <= begin <= gyro_stamp <= now
                assert int(row["gyro_request_elapsed_us"]) == gyro_stamp - begin
                if previous_gyro_rx is None:
                    assert row["gyro_rx_interval_us"] == ""
                else:
                    assert int(row["gyro_rx_interval_us"]) == gyro_stamp - previous_gyro_rx
                previous_gyro_rx = gyro_stamp
            else:
                assert all(row[field] == "" for field in (
                    "gyro_request_start_us", "gyro_request_elapsed_us", "gyro_rx_interval_us"))
            if gyro_stamp and flow_stamp:
                assert int(row["gyro_flow_rx_delta_us"]) == gyro_stamp - flow_stamp
            else:
                assert row["gyro_flow_rx_delta_us"] == ""
            if int(row["flow_valid"]):
                assert int(row["flow_x"]) == -10 and int(row["flow_y"]) == 40
                assert abs(float(row["flow_x_rad_s"]) + 0.1) < 1e-6
                assert abs(float(row["flow_y_rad_s"]) - 0.4) < 1e-6
                assert int(row["flow_delta_us"]) > 0
                assert row["flow_quality"] == "156" and row["range_quality"] == "255"
                assert row["micolink"] == row["flow_status"] == row["tof_status"] == "1"
        origin = int(rows[0]["snapshot_start_us"])

        def elapsed(row):
            return (int(row["now_us"]) - origin) / 1e6

        middle = [row for row in rows if 0.7 <= elapsed(row) <= 1.15]
        recovered = [row for row in rows if elapsed(row) >= 1.5]
        assert middle and recovered, output
        fields = ["att_valid", "gyro_diag_valid", "flow_valid", "range_valid"]
        lost = {"flow": {"flow_valid", "range_valid"},
                "attitude": {"att_valid"}, "gyro": {"gyro_diag_valid"}}[source]
        for row in middle:
            for field in fields:
                assert int(row[field]) == (0 if field in lost else 1), (source, row)
        for row in recovered:
            assert all(int(row[field]) == 1 for field in fields), (source, row)
        if source == "gyro":
            # A loss must remain visible in the successful-receipt cadence.
            intervals = [int(row["gyro_rx_interval_us"]) for row in rows
                         if row["gyro_rx_interval_us"]]
            assert max(intervals) >= 700000, intervals
        stamp = {"flow": "flow_rx_us", "attitude": "att_rx_us",
                 "gyro": "gyro_rx_us"}[source]
        assert int(recovered[0][stamp]) > max(int(row[stamp]) for row in middle)
        assert all(row["control_gyro_valid"] == "0" for row in rows)
        summary = next(line for line in lines if line.startswith("SUMMARY"))
        counters = dict(item.split("=") for item in summary.split()[1:])
        for field in ("control_violations", "checksum_errors",
                      "mtf_checksum_errors", "mtf_io_errors"):
            assert int(counters[field]) == 0, summary
        timeouts = int(counters["timeouts"])
        assert (timeouts == 0 if source == "flow" else timeouts > 0), summary
        assert int(counters["tx"]) == len(commands), summary
        assert int(counters["rx"]) + timeouts == len(commands), summary
        intervals = [int(row["gyro_rx_interval_us"]) for row in rows
                     if row["gyro_rx_interval_us"]]
        # The post-query sleep is a lower bound, not a guaranteed sample rate.
        assert intervals and min(intervals) >= pause_ms * 1000, intervals
        if reply_delay_ms:
            assert min(intervals) >= (pause_ms + 2 * reply_delay_ms) * 1000, intervals
            assert all(int(row["gyro_request_elapsed_us"]) >= reply_delay_ms * 1000
                       for row in rows if row["gyro_diag_valid"] == "1")
        if pause_ms == 5:
            assert len(rows) > 30, "fast mock polling did not exceed default cadence"
        print(f"{source} pause={pause_ms}ms reply_delay={reply_delay_ms}ms: "
              "independent invalidation and recovery PASS; "
              f"gyro receive intervals={min(intervals)}..{max(intervals)}us")
        print(summary)
    finally:
        if process is not None:
            if process.poll() is None:
                process.kill()
            process.communicate()
        for descriptor in (flow_master, flow_slave, fc_master, fc_slave):
            os.close(descriptor)
        log.close()


def check_arguments():
    binary = Path(__file__).resolve().parent / "build/sensor_manager_probe-host"
    for pause in ("0", "4", "101", "-1", "nan", "5ms", ""):
        result = subprocess.run([str(binary), "/missing-flow", "/missing-fc", "1", pause],
                                capture_output=True, text=True, timeout=2)
        assert result.returncode == 2, (pause, result)
    print("invalid diagnostic pause arguments rejected PASS")


if __name__ == "__main__":
    check_arguments()
    for pause_ms in (100, 5):
        for source in ("flow", "attitude", "gyro"):
            check(source, pause_ms)
    check("flow", pause_ms=5, reply_delay_ms=10)
