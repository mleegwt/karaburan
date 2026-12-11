import os
from pathlib import Path
import shutil
import subprocess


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
