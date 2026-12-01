#!/usr/bin/env python3
# -*- coding: utf-8 -*-
r"""终端接收器：连接树莓派的 WebSocket 服务端（logger.py），
把收到的内容原样打印到终端，5Hz（每 200ms 打一条，只打最新收到的）。

特点：
  - 不做任何解析/拼接，收到什么就打印什么（树莓派发来的 JSON 原样输出）；
  - 不写数据库、不存文件，只打印；
  - 自动发现树莓派（UDP 8766），连不上会自动重连。

数据流：
    STM32 → 树莓派 logger.py --ws-serve-port 8765
          → 本脚本（WebSocket 客户端）→ 终端

--------------------------------------------------------------------------
收到的 JSON 各字段含义（树莓派把 STM32 的 34 字节二进制帧转成 JSON）
--------------------------------------------------------------------------
  type             "sample" = 一帧数据；其它（如 hello）= 握手/杂项，原样打印
  received_at      树莓派收到该帧的时间（UTC）
  seq              STM32 帧序号，一直递增；不连续说明中间丢帧
  device_ms        STM32 的 HAL_GetTick()（上电后毫秒数）
  weight_g         当前重量，单位 g（已做死区 + 中值 + 滑动平均）
  weight_valid     1 = 重量有效（上电还没采到数据时为 0）
  weight_equal_g   一次"放料到拿走"过程中的平均重量(g)，平时为 0
  temperature_c    PT100 温度，单位 ℃；temperature_valid=1 表示有效
  piece_count      计件数
  step2_state      2 号闭环步进的流程状态（0 空闲 / 1..5 各阶段）
  step3_state      3 号闭环步进的流程状态（0 空闲 / 1..4 各阶段）
  angle1_deg       1 号编码器累计角度(度) —— 接 TIM1(PE9/PE11)
  angle2_deg       2 号编码器累计角度(度) —— 接 TIM3(PA6/PA7)
  angle3_deg       3 号编码器累计角度(度) —— 接 TIM8(PC6/PC7)
                   编码器没转的时候它就是 0.0，不代表这个字段没用
  zdt2_tx          1 = 2 号闭环步进正在转动（按 脉冲数/速度 估算的时长）
  zdt3_tx          1 = 3 号闭环步进正在转动
  label_tx         1 = 贴标机最近 1 秒内收到过命令
  out_g6/out_g8    辅助输出 PG6 / PG8 的电平，1 = 打开
  out_a15          水泵 PA15 的电平，1 = 打开
  out_c3           风机 PC3 的电平，1 = 打开

--------------------------------------------------------------------------
重点：ext_state —— 它表示"1 号脉冲步进电机在不在转"（含义已复用）
--------------------------------------------------------------------------
  ext_state = 1  →  1 号脉冲步进电机正在转。就是封膜那个轴：STM32 用 TIM5
                    从 PA1 输出 STEP 脉冲，经驱动器带动电机
  ext_state = 0  →  没有在转

  为什么是这个含义：树莓派那边的 logger.py 改不了，帧里也没有空余字节，
  所以 STM32 直接复用了原来"封膜流程状态"的那个字节，改成上报
  "脉冲步进是否在输出 PWM"（PWM 一开就是 1，PWM 一停就是 0）。
  原来 0~7 的封膜流程状态不再上报。

  一次转多久、转多少度（默认参数：2000 脉冲/s，减速比 12）：
      - 输出轴一圈 = 800 步 x 12 = 9600 个脉冲
      - 一次 180 度 = 4800 个脉冲 / 2000 Hz ≈ 2.4 秒
        （日志里实测一段 ext_state=1 约 2.1~2.3s，200ms 采样有误差）
      - 两次 180 度之间停 0.5s（stepper_times[0] = 500ms）
      - 屏幕按一次那个按钮（#STEPPER_CTRL:1,1）
        = 180 度 + 停 0.5s + 180 度 = 360 度，整段约 5.3 秒，
        表现为 [1 约2.2s] [0 约0.5s] [1 约2.2s]

  所以：数 ext_state 从 0 变 1 的"段数"，每段就是 180 度；
        段数 x 180 = 这段时间累计转过的角度；段数 / 2 = 按钮按了几次。

运行环境：  1. Python 3.9+（建议 3.10+）。
  2. 唯一第三方依赖：websockets >= 14
         Windows:   py -3 -m pip install "websockets>=14"
         Linux/Mac: python3 -m pip install "websockets>=14"
  3. 树莓派端 logger.py 需以 --ws-serve-port 8765 启动。

用法示例：
    python pc_receiver.py                          # UDP 自动发现树莓派
    python pc_receiver.py --pi 192.168.31.29       # 手动指定 IP（端口默认 8765）
    python pc_receiver.py --pi ws://192.168.31.29:8765
    python pc_receiver.py --pi 192.168.31.29 --discovery-port 0
"""

import argparse
import inspect
import json
import signal
import socket
import sys
import time
from urllib.parse import urlsplit

try:
    from websockets.exceptions import ConnectionClosed
    from websockets.sync.client import connect as ws_connect
except ImportError:
    sys.exit('缺少 websockets（需要 >= 14）：pip install -U "websockets>=14"')

# websockets 15+ 默认会自动读取系统代理（proxy=True），局域网直连必须关闭；
# websockets 14 没有 proxy 参数，这里按函数签名做兼容。
try:
    _WS_CONNECT_EXTRA = (
        {"proxy": None}
        if "proxy" in inspect.signature(ws_connect).parameters
        else {}
    )
except (TypeError, ValueError):
    _WS_CONNECT_EXTRA = {}

DEFAULT_WS_PORT = 8765          # 树莓派 logger.py 的 WebSocket 端口
DISCOVERY_PORT = 8766           # 树莓派 UDP 自动发现端口
DISCOVERY_REQUEST = b"STM32-PI-DISCOVER"
DISCOVERY_TIMEOUT = 1.5         # 每轮搜索持续时间（秒）
RECV_POLL = 0.05                # recv 超时，保证 5Hz 打印不被打断
PRINT_INTERVAL = 0.2            # 打印间隔（秒），0.2 = 5Hz
NO_DATA_WARN_SECONDS = 10.0     # 连接后多久没收到数据就提示一次


def now_text():
    return time.strftime('%H:%M:%S')


def normalize_address(text):
    """把用户输入规范成 ws://host:port[/path]；空字符串返回 None。"""
    text = (text or "").strip()
    if not text:
        return None
    if len(text) > 256:
        raise ValueError("地址太长")
    if "://" not in text:
        text = "ws://" + text
    try:
        parts = urlsplit(text)
        port = parts.port
    except ValueError as exc:
        raise ValueError(f"地址格式不正确：{exc}") from exc

    if parts.scheme not in ("ws", "wss"):
        raise ValueError("地址必须以 ws:// 或 wss:// 开头，例如 192.168.31.29:8765")
    host = parts.hostname
    if not host:
        raise ValueError("地址缺少主机名，例如 192.168.31.29:8765")
    if port is None:
        port = DEFAULT_WS_PORT
    if not 1 <= port <= 65535:
        raise ValueError("端口必须在 1–65535 之间")

    host_text = f"[{host}]" if ":" in host else host
    path = parts.path or ""
    if parts.query:
        path += "?" + parts.query
    return f"{parts.scheme}://{host_text}:{port}{path}"


def format_ws_url(host, port):
    host_text = f"[{host}]" if ":" in host else host
    return f"ws://{host_text}:{port}"


def broadcast_targets():
    """255.255.255.255 + 每个本机网卡所在 /24 的定向广播地址。"""
    targets = {"255.255.255.255"}
    try:
        _, _, ips = socket.gethostbyname_ex(socket.gethostname())
    except OSError:
        ips = []
    for ip in ips:
        if ip.startswith(("127.", "169.254.")):
            continue
        octets = ip.split(".")
        if len(octets) != 4 or not all(o.isdigit() for o in octets):
            continue
        targets.add(".".join(octets[:3] + ["255"]))
    return targets


def discover_pis(port, timeout=DISCOVERY_TIMEOUT):
    """UDP 广播搜索树莓派，返回所有回应（按名称、地址排序）。"""
    if not port:
        return []

    results = {}
    sock = None
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        sock.settimeout(0.12)
        deadline = time.monotonic() + max(0.2, timeout)
        next_probe = 0.0

        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_probe:
                for target in broadcast_targets():
                    try:
                        sock.sendto(DISCOVERY_REQUEST, (target, port))
                    except OSError:
                        pass
                next_probe = now + 0.3

            try:
                data, addr = sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break

            try:
                info = json.loads(data.decode("utf-8"))
            except (ValueError, UnicodeDecodeError):
                continue
            if not isinstance(info, dict) or info.get("type") != "stm32-pi":
                continue

            host = addr[0]
            try:
                ws_port = int(info.get("ws_port") or DEFAULT_WS_PORT)
            except (TypeError, ValueError):
                ws_port = DEFAULT_WS_PORT
            if not 1 <= ws_port <= 65535:
                continue

            name = str(info.get("name") or host)
            results[(host, ws_port)] = {
                "host": host,
                "port": ws_port,
                "name": name,
                "url": format_ws_url(host, ws_port),
            }
    finally:
        if sock is not None:
            sock.close()

    return sorted(results.values(), key=lambda item: (item["name"], item["host"]))


def describe_error(exc, target):
    if isinstance(exc, ConnectionRefusedError):
        return (f"连接被拒绝（{target}）：树莓派上的 logger.py 是否带了 "
                f"--ws-serve-port 8765 启动？")
    if isinstance(exc, TimeoutError):
        return (f"连接超时（{target}）：检查树莓派 IP、是否同一局域网、"
                f"树莓派防火墙是否放行 8765/tcp")
    if isinstance(exc, socket.gaierror):
        return f"无法解析地址（{target}），请检查 IP/主机名"
    if isinstance(exc, ConnectionResetError):
        return f"连接被重置（{target}）"
    text = str(exc).strip()
    return f"{text or exc.__class__.__name__}（{target}）"


def receive_session(target, stats):
    """连接树莓派，收到什么就攒着，每 200ms 只打印最新一条（5Hz）。"""
    pending = []
    session_count = 0
    got_data = False
    warned = False
    connected_at = time.monotonic()
    last_print = connected_at

    print(f"{now_text()} 正在连接: {target}", flush=True)
    with ws_connect(target, open_timeout=5, close_timeout=2,
                    compression=None, **_WS_CONNECT_EXTRA) as ws:
        connected_at = time.monotonic()
        last_print = connected_at
        print(f"{now_text()} 已连接: {target}（5Hz 打印，Ctrl+C 退出）", flush=True)

        try:
            while True:
                try:
                    message = ws.recv(timeout=RECV_POLL)
                except TimeoutError:
                    message = None

                if message is not None:
                    # 原样留到最后一起打，不解析、不拼串
                    pending.append(message)
                    session_count += 1
                    stats["received"] += 1
                    got_data = True

                now = time.monotonic()

                # 每 200ms 只打印这段时间里最新收到的那一条
                # 看 ext_state: 1 = 1 号脉冲步进正在转(约 2.2s 转 180 度), 0 = 没在转
                if pending and now - last_print >= PRINT_INTERVAL:
                    print(pending[-1], flush=True)
                    pending.clear()
                    last_print = now
                elif not pending and now - last_print >= PRINT_INTERVAL:
                    last_print = now

                if (not got_data and not warned
                        and now - connected_at >= NO_DATA_WARN_SECONDS):
                    print(f"{now_text()} 已连接 10 秒仍未收到数据：树莓派没有串口帧时"
                          f"不会发送任何内容，请检查 STM32 是否上电、接线是否正常",
                          flush=True)
                    warned = True
        except ConnectionClosed:
            print(f"{now_text()} 树莓派断开连接", flush=True)
        finally:
            if pending:                   # 断线前最后一条也打出来
                print(pending[-1], flush=True)
                pending.clear()
            print(f"{now_text()} 本次连接共收到 {session_count} 条", flush=True)


def install_signal_handlers():
    """Ctrl+C / SIGTERM 都走同一套退出流程。"""
    def handler(signum, frame):
        raise KeyboardInterrupt

    for name in ("SIGINT", "SIGTERM", "SIGBREAK"):
        sig = getattr(signal, name, None)
        if sig is None:
            continue
        try:
            signal.signal(sig, handler)
        except (ValueError, OSError):
            pass


def main():
    ap = argparse.ArgumentParser(
        description="连接树莓派 WebSocket 服务端，5Hz 原样打印收到的内容（不写数据库）")
    ap.add_argument("--pi", metavar="ADDRESS", default=None,
                    help="树莓派地址，如 192.168.31.29、192.168.31.29:8765 或 "
                         "ws://192.168.31.29:8765；省略时 UDP 自动发现")
    ap.add_argument("--discovery-port", type=int, default=DISCOVERY_PORT,
                    help=f"自动发现的 UDP 端口，默认 {DISCOVERY_PORT}"
                         "（0=关闭自动发现）")
    ap.add_argument("--reconnect-min", type=float, default=2.0,
                    help="断线后首次重连间隔秒数，默认 2")
    ap.add_argument("--reconnect-max", type=float, default=15.0,
                    help="最大重连间隔秒数，默认 15")
    args = ap.parse_args()

    if args.reconnect_min <= 0 or args.reconnect_max < args.reconnect_min:
        sys.exit("--reconnect-min 必须 > 0，且 --reconnect-max 不能小于 --reconnect-min")
    if not 0 <= args.discovery_port <= 65535:
        sys.exit("--discovery-port 必须在 0–65535 之间（0=关闭自动发现）")

    if args.pi:
        try:
            address = normalize_address(args.pi)
        except ValueError as exc:
            sys.exit(f"树莓派地址无效: {exc}")
    else:
        address = None
        if args.discovery_port == 0:
            sys.exit("未指定 --pi，且 --discovery-port=0：请用 --pi 指定树莓派地址")

    install_signal_handlers()

    print("=" * 56)
    print("  STM32 数据接收器（终端打印，5Hz）")
    if address:
        print(f"  树莓派: {address}")
    else:
        print(f"  树莓派: 自动发现（UDP {args.discovery_port}）")
    print("  按 Ctrl+C 退出")
    print("=" * 56)

    stats = {"received": 0}
    delay = args.reconnect_min

    try:
        while True:
            target = address
            if target is None:
                print(f"正在局域网内搜索树莓派（UDP {args.discovery_port}）...",
                      flush=True)
                found = discover_pis(args.discovery_port, timeout=DISCOVERY_TIMEOUT)
                if not found:
                    print(f"未发现树莓派，{delay:g}s 后重试", flush=True)
                    time.sleep(delay)
                    delay = min(delay * 2, args.reconnect_max)
                    continue
                if len(found) > 1:
                    print("发现多台树莓派，使用第一台（可用 --pi 指定）：", flush=True)
                    for item in found:
                        print(f"  {item['name']}  {item['url']}", flush=True)
                item = found[0]
                target = item["url"]
                print(f"发现树莓派: {item['name']}（{target}）", flush=True)
                delay = args.reconnect_min

            try:
                receive_session(target, stats)
                connected = True
            except KeyboardInterrupt:
                raise
            except Exception as exc:
                print(f"连接失败/断开: {describe_error(exc, target)}",
                      file=sys.stderr, flush=True)
                connected = False

            if connected:
                delay = args.reconnect_min
            print(f"{delay:g}s 后重连...", flush=True)
            time.sleep(delay)
            delay = min(delay * 2, args.reconnect_max)
    except KeyboardInterrupt:
        print("\n正在退出...", flush=True)
    finally:
        print(f"已退出：共收到 {stats['received']} 条", flush=True)


if __name__ == "__main__":
    main()
