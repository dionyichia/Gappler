"""The one place a simulation test starts nav/robot_sim (T0.25o). A start that hangs is stopped and tried again.

Now and then a ROS 2 service reply is lost during start-up (Fast DDS gives the caller's reply reader 100 ms to appear, then
drops the answer) and whoever asked waits for ever. The launch log says so. Only the start-up is retried: once start()
returns, the test has the simulation and nothing here runs again. Every failed start is printed, kept and counted.
"""
from pathlib import Path
import os
import re
import shutil
import subprocess
import time

REPO = Path(__file__).resolve().parents[2]
COUNT = REPO / "log/robot_sim_failed_starts.log"  # one line per failed start; bench/robot_sim.sh prints the total
ACTIVE = "Managed nodes are active"  # Nav2's lifecycle manager: every node is up
STOPPING = re.compile(r"user interrupted with ctrl-c|signal_handler\(SIGINT")
# The starts these lines were seen in never became ready. Other lost replies (controller_manager/list_controllers) are harmless.
HANGS = re.compile(r"failed to send response to (?:/robot_state_publisher/get_parameters|\S+/change_state) \(timeout\)"
                   r"|Failed to bring up all requested nodes")


def failure(log_text: str) -> str | None:
    """The line that shows this start will never be ready, or None. After the stop signal a warning means nothing."""
    found = HANGS.search(STOPPING.split(log_text)[0])
    return found.group(0) if found else None


def held_locks(domain: int, shm: Path = Path("/dev/shm")) -> list:
    """Fast DDS port locks of this ROS domain that are held (POSIX semaphore value 0). Read only."""
    held = []
    for path in shm.glob("sem.fastrtps_port*_mutex"):
        port = int(re.search(r"port(\d+)", path.name).group(1))
        try:
            if (port - 7400) // 250 == domain and path.read_bytes()[:4] == bytes(4):  # 7400 + 250 * domain + offset
                held.append(path.name)
        except OSError:  # another user's file, or gone since the listing
            pass
    return held


def launch(command: list, log) -> subprocess.Popen:
    return subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def start(make_probe, arguments: list, log_path: Path, ready, wall_limit: float, *, then=None, helpers=None, spawn=launch, stop=None,
          settings=None, say=lambda text: print(text, flush=True), count: Path = COUNT):
    """Launch robot_sim and wait until it is ready. Returns (process, probe); the caller stops the process.

    make_probe() gives a fresh ROS probe for each try, so nothing from a dead simulation carries over. ready(probe) is the
    test's own condition, waited for up to wall_limit seconds. With nav2:=true, Nav2 must also be active.
    then() runs once per try, after ready(probe) is true and before the Nav2 wait (the FAST-LIVO2 stand-in: Nav2 cannot
    become active without it). The processes it appends to the helpers list are stopped and removed if the try fails.
    """
    if settings is None:
        import yaml  # here so that the L0 test needs the standard library only
        settings = yaml.safe_load((REPO / "nav/robot_sim/config/sim_config.yaml").read_text())["start_up"]
    if stop is None:
        from test_robot_sim_drive import stop_process as stop
    nav2 = "nav2:=true" in arguments
    if nav2:
        wall_limit = max(wall_limit, settings["nav2_active_s"])
    domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
    command = ["ros2", "launch", "robot_sim", "robot_sim.launch.py", *arguments]
    tries = 1 + settings["retries"]
    log_path.parent.mkdir(exist_ok=True)
    for attempt in range(1, tries + 1):
        locks = held_locks(domain)
        if locks:  # a warning only: that such a lock stops a start is not proven
            say(f"WARNING: ROS domain {domain} has a held Fast DDS port lock ({', '.join(locks)} in /dev/shm). "
                "If starts keep failing, use another ROS domain.")
        probe = make_probe()
        process = None
        try:
            with log_path.open("w") as log:
                process = spawn(command, log)
            probe.launch = process

            read = [float("-inf"), ""]  # when the log was last read, and what it said

            up = []  # not empty once ready(probe) has been true

            def done() -> bool:
                if time.monotonic() - read[0] >= 0.5:  # the probe calls this on every spin; reading twice a second is enough
                    read[:] = [time.monotonic(), log_path.read_text(errors="replace")]
                text = read[1]
                lost = failure(text)
                assert not lost, f"the start cannot finish: {lost}"
                if not up:
                    if not ready(probe):
                        return False
                    up.append(True)
                    if then:
                        then()
                        read[0] = float("-inf")
                return not nav2 or ACTIVE in text

            probe.wait_until(done, wall_limit, f"the simulation to be ready (launch log: {log_path})")
            return process, probe
        except BaseException as error:
            for helper in helpers or []:
                stop(helper)
            if helpers is not None:
                helpers.clear()
            if process is not None:
                stop(process)
            probe.node.destroy_node()
            if not isinstance(error, AssertionError):  # Ctrl-C and bugs are not failed starts
                raise
            kept = log_path.with_name(f"{log_path.name}.start{attempt}")
            shutil.copy(log_path, kept)
            count.parent.mkdir(exist_ok=True)
            with count.open("a") as file:
                file.write(f"{log_path.name} start {attempt} of {tries}: {error}\n")
            say(f"FAILED START {attempt} of {tries}: {error} (log kept: {kept})")
            if attempt == tries:
                raise AssertionError(f"the simulation failed to start {tries} times, last: {error}") from error
