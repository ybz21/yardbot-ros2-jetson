#!/usr/bin/env python3
"""
2. Real 2D LiDAR ROS 2 Driver Launcher / Adapter (RPLIDAR / YDLIDAR / Custom Serial -> /scan)
Features:
  - Pre-flight serial port existence & read/write permission checks with Chinese fix hints
  - ROS 2 driver package availability check (rplidar_ros / ydlidar_ros2_driver)
  - Subprocess crash backoff restart supervisor (up to 5 consecutive restarts)
  - Graceful SIGINT / SIGTERM forwarding and child process cleanup

Usage:
  python3 lidar_driver.py --brand rplidar --port /dev/ttyUSB0 --baudrate 115200
"""
import argparse
import os
import shutil
import signal
import subprocess
import sys
import time
from typing import Callable, List, Optional, Tuple


BRAND_PACKAGES = {
    'rplidar': 'rplidar_ros',
    'lds01': 'hls_lfcd_lds_driver',
    'hokuyo': 'urg_node',
    'ldlidar': 'ldlidar_stl_ros2',
    'ydlidar': 'ydlidar_ros2_driver',
    'custom': None,
}

BRAND_INSTALL_HINTS = {
    'rplidar': '请安装思岚 ROS 2 驱动包: sudo apt install -y ros-foxy-rplidar-ros',
    'lds01': '请安装小米/LDS-01 驱动包: sudo apt install -y ros-foxy-hls-lfcd-lds-driver',
    'hokuyo': '请安装北阳 Hokuyo 驱动包: sudo apt install -y ros-foxy-urg-node',
    'ldlidar': '请编译安装乐动 LD19/LD06 驱动包 ldlidar_stl_ros2 到工作空间并 source install/setup.bash',
    'ydlidar': '请编译安装 YDLIDAR ROS 2 驱动包 ydlidar_ros2_driver 到工作空间并 source install/setup.bash',
}


def check_serial_port(port: str) -> Tuple[bool, str]:
    """Verify serial device exists and has read/write permissions."""
    if not port or not os.path.exists(port):
        return (
            False,
            f'雷达串口设备不存在: {port}。请检查雷达 USB 接线与供电，可执行 `ls -l /dev/ttyUSB* /dev/rplidar*` 排查。',
        )
    if not os.access(port, os.R_OK | os.W_OK):
        return (
            False,
            f'雷达串口无读写权限: {port}。临时修复: `sudo chmod 666 {port}`；'
            f'永久修复: `sudo usermod -aG dialout $USER` 后重新登录。',
        )
    return True, f'串口就绪: {port}'


def check_ros2_package(
    brand: str,
    which_fn: Callable[[str], Optional[str]] = shutil.which,
    run_fn: Callable = subprocess.run,
) -> Tuple[bool, str]:
    """Verify the corresponding ROS 2 LiDAR driver package is installed."""
    pkg = BRAND_PACKAGES.get(brand)
    if pkg is None:
        return True, '自定义雷达模式无需校验 ROS 2 驱动包'

    if not which_fn('ros2'):
        return (
            False,
            '未检测到 `ros2` 命令。请先执行 `source /opt/ros/foxy/setup.bash` 加载 ROS 2 环境。',
        )

    try:
        res = run_fn(
            ['ros2', 'pkg', 'prefix', pkg],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=5,
        )
    except Exception as e:
        return (
            False,
            f'检查 ROS 2 驱动包 `{pkg}` 失败 ({e})。{BRAND_INSTALL_HINTS.get(brand, "")}',
        )

    if res.returncode != 0:
        return (
            False,
            f'未安装 ROS 2 雷达驱动包 `{pkg}`。{BRAND_INSTALL_HINTS.get(brand, "")}',
        )
    return True, f'ROS 2 驱动包 `{pkg}` 已安装'


def build_lidar_command(brand: str, port: str, baudrate: int, frame_id: str) -> List[str]:
    """Build the ROS 2 launch command for the selected LiDAR brand."""
    if brand == 'rplidar':
        return [
            'ros2', 'run', 'rplidar_ros', 'rplidar_composition',
            '--ros-args',
            '-p', f'serial_port:={port}',
            '-p', f'serial_baudrate:={baudrate}',
            '-p', f'frame_id:={frame_id}',
            '-p', 'angle_compensate:=true',
        ]
    if brand == 'lds01':
        return [
            'ros2', 'run', 'hls_lfcd_lds_driver', 'hlds_laser_publisher',
            '--ros-args',
            '-p', f'port:={port}',
            '-p', f'frame_id:={frame_id}',
        ]
    if brand == 'hokuyo':
        return [
            'ros2', 'run', 'urg_node', 'urg_node_driver',
            '--ros-args',
            '-p', f'serial_port:={port}',
            '-p', f'serial_baud:={baudrate}',
            '-p', f'laser_frame_id:={frame_id}',
        ]
    if brand == 'ldlidar':
        return [
            'ros2', 'run', 'ldlidar_stl_ros2', 'ldlidar_stl_ros2_node',
            '--ros-args',
            '-p', 'product_name:=LDLiDAR_LD19',
            '-p', f'port_name:={port}',
            '-p', f'port_baudrate:={baudrate}',
            '-p', f'frame_id:={frame_id}',
        ]
    if brand == 'ydlidar':
        return [
            'ros2', 'run', 'ydlidar_ros2_driver', 'ydlidar_ros2_driver_node',
            '--ros-args',
            '-p', f'port:={port}',
            '-p', f'baudrate:={baudrate}',
            '-p', f'frame_id:={frame_id}',
        ]
    return []


def compute_restart_backoff(attempt: int, base: float = 1.0, max_backoff: float = 10.0) -> float:
    """Compute exponential backoff delay between LiDAR subprocess restarts."""
    if attempt <= 0:
        return base
    return min(max_backoff, base * (2 ** (attempt - 1)))


def terminate_process(proc, sig: int = signal.SIGTERM, timeout: float = 3.0) -> None:
    """Forward termination signal to child process (or process group) and ensure cleanup."""
    if proc is None:
        return
    try:
        if proc.poll() is not None:
            return
    except Exception:
        return

    try:
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, sig)
    except Exception:
        try:
            proc.send_signal(sig)
        except Exception:
            try:
                proc.terminate()
            except Exception:
                pass

    try:
        proc.wait(timeout=timeout)
    except Exception:
        try:
            pgid = os.getpgid(proc.pid)
            os.killpg(pgid, signal.SIGKILL)
        except Exception:
            try:
                proc.kill()
            except Exception:
                pass
        try:
            proc.wait(timeout=1.0)
        except Exception:
            pass


def run_with_restart(
    cmd: List[str],
    max_restarts: int = 5,
    base_backoff: float = 1.0,
    max_backoff: float = 10.0,
    stable_reset_sec: float = 30.0,
    popen_fn: Callable = subprocess.Popen,
    sleep_fn: Callable[[float], None] = time.sleep,
    monotonic_fn: Callable[[], float] = time.monotonic,
    install_signal_handlers: bool = True,
) -> int:
    """Run LiDAR subprocess with backoff restart (up to max_restarts consecutive crashes)."""
    state = {'stop': False, 'proc': None, 'signal': None}

    def _on_signal(signum, _frame):
        state['stop'] = True
        state['signal'] = signum
        print(f'[LiDAR Driver] 收到信号 ({signum})，正在透传并清理雷达子进程...', flush=True)
        terminate_process(state['proc'], sig=signum)

    prev_sigint = None
    prev_sigterm = None
    if install_signal_handlers:
        prev_sigint = signal.signal(signal.SIGINT, _on_signal)
        prev_sigterm = signal.signal(signal.SIGTERM, _on_signal)

    consecutive_crashes = 0
    try:
        while not state['stop']:
            start_t = monotonic_fn()
            print(f'[LiDAR Driver] Launching: {" ".join(cmd)}', flush=True)
            try:
                proc = popen_fn(cmd, start_new_session=True)
            except Exception as e:
                print(f'[LiDAR Driver] 启动子进程失败: {e}', flush=True)
                consecutive_crashes += 1
                if consecutive_crashes > max_restarts:
                    print(f'[LiDAR Driver] 连续启动失败超过 {max_restarts} 次，退出守护进程。', flush=True)
                    return 1
                delay = compute_restart_backoff(consecutive_crashes, base_backoff, max_backoff)
                print(f'[LiDAR Driver] 将在 {delay:.1f}s 后进行第 {consecutive_crashes}/{max_restarts} 次重启...', flush=True)
                sleep_fn(delay)
                continue

            state['proc'] = proc
            rc = proc.wait()
            state['proc'] = None

            if state['stop']:
                return 0

            run_duration = monotonic_fn() - start_t
            if run_duration >= stable_reset_sec:
                consecutive_crashes = 0

            consecutive_crashes += 1
            if consecutive_crashes > max_restarts:
                print(
                    f'[LiDAR Driver] 雷达子进程异常退出 (code={rc})，已连续崩溃超过 {max_restarts} 次，停止重启。',
                    flush=True,
                )
                return rc if rc != 0 else 1

            delay = compute_restart_backoff(consecutive_crashes, base_backoff, max_backoff)
            print(
                f'[LiDAR Driver] 雷达子进程异常退出 (code={rc})，'
                f'{delay:.1f}s 后第 {consecutive_crashes}/{max_restarts} 次退避重启...',
                flush=True,
            )
            sleep_fn(delay)
    finally:
        terminate_process(state['proc'])
        if install_signal_handlers:
            if prev_sigint is not None:
                signal.signal(signal.SIGINT, prev_sigint)
            if prev_sigterm is not None:
                signal.signal(signal.SIGTERM, prev_sigterm)

    return 0


def main():
    ap = argparse.ArgumentParser(description='YardBot Real 2D LiDAR Driver Wrapper')
    ap.add_argument('--brand', default='rplidar', choices=['rplidar', 'lds01', 'hokuyo', 'ldlidar', 'ydlidar', 'custom'])
    ap.add_argument('--port', default='/dev/ttyUSB0')
    ap.add_argument('--baudrate', type=int, default=115200)
    ap.add_argument('--frame_id', default='laser_link')
    ap.add_argument('--max-restarts', type=int, default=5)
    args = ap.parse_args()

    ok_port, port_msg = check_serial_port(args.port)
    if not ok_port:
        print(f'[LiDAR Driver] {port_msg}', flush=True)
        sys.exit(1)

    if args.brand == 'custom':
        print(
            f'[LiDAR Driver] 自定义雷达串口占位已就绪: {args.port} @ {args.baudrate} -> 请在此接入厂商 SDK 发布 /scan',
            flush=True,
        )
        sys.exit(0)

    ok_pkg, pkg_msg = check_ros2_package(args.brand)
    if not ok_pkg:
        print(f'[LiDAR Driver] {pkg_msg}', flush=True)
        sys.exit(1)

    cmd = build_lidar_command(args.brand, args.port, args.baudrate, args.frame_id)
    rc = run_with_restart(cmd, max_restarts=max(0, args.max_restarts))
    sys.exit(rc)


if __name__ == '__main__':
    main()
