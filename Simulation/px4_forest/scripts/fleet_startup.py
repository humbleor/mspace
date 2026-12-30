"""Startup timing and tracked fleet windows."""

from contextlib import contextmanager
import json
import time


class StartupStages:
    def __init__(self, output):
        self.output = output
        self.started = time.monotonic()
        self.records = []

    @contextmanager
    def stage(self, name):
        started = time.monotonic()
        print("[startup +%.1fs] %s ..." % (started - self.started, name), flush=True)
        status = "failed"
        try:
            yield
            status = "ok"
        finally:
            elapsed = time.monotonic() - started
            self.records.append(
                {
                    "stage": name,
                    "status": status,
                    "wall_s": elapsed,
                    "elapsed_s": time.monotonic() - self.started,
                }
            )
            (self.output / "startup_timing.json").write_text(
                json.dumps(self.records, indent=2) + "\n"
            )
            print(
                "[startup +%.1fs] %s: %s (%.2fs)"
                % (time.monotonic() - self.started, name, status, elapsed),
                flush=True,
            )


def open_windows(mode, rviz_config, launch):
    windows = []
    if mode in ("both", "rviz"):
        windows.append(launch(["rviz", "-d", rviz_config], "rviz.log", critical=False))
    if mode in ("both", "gazebo"):
        windows.append(launch(["gzclient"], "gazebo_gui.log", critical=False))
    return windows


def contact_message(name, contact):
    return "%s: physical contact at %.3fs: %s <-> %s" % (
        name,
        contact["sim_time_s"],
        contact["collision1"],
        contact["collision2"],
    )
