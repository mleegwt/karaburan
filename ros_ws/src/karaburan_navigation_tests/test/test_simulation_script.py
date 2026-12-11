import os
from pathlib import Path
import shutil
import signal
import subprocess
import time


def test_colcon_execution_error_cannot_be_hidden_by_old_passing_xml(tmp_path):
    workspace = tmp_path / 'repo' / 'ros_ws'
    prefix = workspace / 'install' / 'karaburan_simulation'
    prefix.mkdir(parents=True)
    for package in ('navigation', 'karaburan_simulation', 'karaburan_navigation_tests'):
        build = workspace / 'build' / package
        build.mkdir(parents=True)
        (build / 'pytest.xml').write_text('<testsuite tests="0"/>')
    scripts = tmp_path / 'scripts'
    scripts.mkdir()
    source = Path(__file__).parents[1] / 'scripts' / 'run_simulation_tests.sh'
    shutil.copyfile(source, scripts / source.name)
    (scripts / 'run_maneuver_tests.sh').write_text(
        '#!/bin/bash\nmkdir -p "$1"\necho \'<testsuite tests="0"/>\' > "$1/junit.xml"\n')
    bin_dir = tmp_path / 'bin'
    bin_dir.mkdir()
    ros2 = bin_dir / 'ros2'
    ros2.write_text(
        '#!/bin/bash\n'
        'if [[ "$1 $2" == "pkg prefix" ]]; then echo "$TEST_PREFIX"; fi\n'
        'exit 0\n')
    colcon = bin_dir / 'colcon'
    colcon.write_text('#!/bin/bash\n[[ "$1" == "test" ]] && exit 1\nexit 0\n')
    ros2.chmod(0o755)
    colcon.chmod(0o755)
    environment = dict(os.environ, PATH=str(bin_dir) + os.pathsep + os.environ['PATH'],
                       TEST_PREFIX=str(prefix))
    result = subprocess.run(
        ['bash', str(scripts / source.name), str(tmp_path / 'results')],
        env=environment, capture_output=True, text=True, timeout=15)
    assert result.returncode == 1, result.stdout + result.stderr


def test_teardown_kills_a_gazebo_child_after_its_launch_parent_exits(tmp_path):
    source = (Path(__file__).parents[1] / 'scripts' / 'run_maneuver_tests.sh').read_text()
    cleanup = source[source.index('stop_group() {'):source.index('\nstop_simulation() {')]
    pid_file = tmp_path / 'child.pid'
    # Model Gazebo ignoring TERM while its launch parent exits promptly.
    launch = subprocess.Popen([
        'bash', '-c',
        'trap "exit 0" TERM\n'
        'bash -c \'trap "" TERM; echo $$ > "$1"; exec sleep 60\' child "$1" &\n'
        'wait\n', 'launch', str(pid_file),
    ], start_new_session=True)
    try:
        deadline = time.monotonic() + 3.0
        while not pid_file.exists() and time.monotonic() < deadline:
            time.sleep(0.01)
        child_pid = int(pid_file.read_text())
        result = subprocess.run(
            ['bash', '-c', cleanup + '\nstop_group "$1"', 'cleanup', str(launch.pid)],
            capture_output=True, text=True, timeout=15)
        assert result.returncode == 0, result.stdout + result.stderr
        launch.wait(timeout=2.0)
        child_status = Path(f'/proc/{child_pid}/stat')
        assert not child_status.exists() or child_status.read_text().split()[2] == 'Z'
    finally:
        try:
            os.killpg(launch.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        launch.wait(timeout=2.0)
