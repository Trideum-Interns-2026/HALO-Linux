"""handoff argument handling, release/status bookkeeping, the fail-closed airborne check, and
the launch command it builds. Never starts Movement and never signals a process it did not
create: every test uses its own pid file in tmp_path."""
import os
import subprocess
import sys

import pytest

SCRIPT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "handoff")


def run(*args, pidfile, timeout=60, **env):
    full_env = dict(os.environ, HALO_HANDOFF_PIDFILE=str(pidfile), **env)
    return subprocess.run([SCRIPT, *args], capture_output=True, text=True, env=full_env,
                          timeout=timeout)


@pytest.fixture
def pidfile(tmp_path):
    return tmp_path / "handoff.pid"


@pytest.mark.parametrize("args", [["bogus"], ["release", "extra"], ["status", "x"],
                                  ["orbit:=true", "oops"], ["--force", "oops"]])
def test_bad_arguments_print_usage_and_exit_2(args, pidfile):
    result = run(*args, pidfile=pidfile)
    assert result.returncode == 2
    assert "usage: handoff" in result.stdout


def test_help_exits_0(pidfile):
    result = run("--help", pidfile=pidfile)
    assert result.returncode == 0
    assert "handoff release" in result.stdout


def test_release_with_nothing_engaged_is_a_no_op(pidfile):
    result = run("release", pidfile=pidfile)
    assert result.returncode == 0
    assert "not engaged" in result.stdout


def test_status_reports_released_when_nothing_runs(pidfile):
    result = run("status", pidfile=pidfile)
    assert result.returncode == 0
    assert result.stdout.strip() == "released"


def test_stale_pid_file_is_released_and_removed(pidfile):
    pidfile.write_text("999999")  # no such process
    assert run("status", pidfile=pidfile).stdout.strip() == "released"
    result = run("release", pidfile=pidfile)
    assert result.returncode == 0 and "not engaged" in result.stdout
    assert not pidfile.exists()


def test_a_live_pid_that_is_not_movement_is_never_signalled(pidfile):
    # A reused pid: alive, but not a Movement launch. It must not count as engaged or be killed.
    sleeper = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"])
    try:
        pidfile.write_text(str(sleeper.pid))
        assert run("status", pidfile=pidfile).stdout.strip() == "released"
        assert "not engaged" in run("release", pidfile=pidfile).stdout
        assert sleeper.poll() is None
    finally:
        sleeper.kill()
        sleeper.wait()


def test_engage_launches_movement_with_pursuit_settings_and_altitude_follow(pidfile):
    result = run(pidfile=pidfile, HALO_HANDOFF_DRY_RUN="1")
    assert result.returncode == 0
    cmd = result.stdout.strip()
    assert cmd.startswith("ros2 launch movement movement.launch.py")
    assert "altitude_follow_enabled:=true" in cmd
    assert cmd.split("params_file:=")[1].split()[0].endswith(
        "/share/movement/config/pursuit.yaml")
    assert not pidfile.exists()  # a dry run engages nothing


def test_extra_launch_args_pass_through_last_so_they_win(pidfile):
    result = run("--force", "orbit:=true", pidfile=pidfile, HALO_HANDOFF_DRY_RUN="1")
    assert result.returncode == 0
    assert result.stdout.strip().endswith("orbit:=true")
    assert "--force" not in result.stdout


def test_engage_fails_closed_when_airborne_cannot_be_confirmed(pidfile):
    # No such landed topic (with ROS), or no ROS at all (CI): either way it must not engage.
    result = run(pidfile=pidfile, timeout=90, HALO_LANDED_TOPIC="/halo_test/no_such_topic")
    assert result.returncode == 1
    assert "ENGAGED" not in result.stdout
    assert not pidfile.exists()


def test_the_script_never_arms_or_takes_off():
    with open(SCRIPT) as f:
        code = "\n".join(line for line in f if not line.lstrip().startswith("#"))
    for word in ("arm", "takeoff", "auto_arm_takeoff"):
        assert f" {word} " not in code and f"{word}:=" not in code
