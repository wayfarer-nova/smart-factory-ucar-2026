#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
小车端 TCP 客户端。

用途：
1. 可直接作为测试脚本运行
2. 可被小车主控代码 import 后调用

比赛触发接口：
  START_GAZEBO---电子 / START_GAZEBO---食品 / START_GAZEBO---日用品
"""

from __future__ import print_function

import os
import socket
import time
import argparse


DEFAULT_SIM_PC_IP = os.environ.get("SIM_PC_IP", "192.168.0.50")   # 现场仿真电脑 IP，可用环境变量覆盖
DEFAULT_SIM_PC_PORT = int(os.environ.get("SIM_PC_PORT", "8888"))
DEFAULT_CONNECT_TIMEOUT = 5.0
DEFAULT_ACK_TIMEOUT = 10.0
DEFAULT_RESULT_TIMEOUT = 900.0
VALID_TARGETS = ("食品", "日用品", "电子")
TARGET_ALIASES = {
    "food": "食品",
    "shipin": "食品",
    "daily": "日用品",
    "riyongpin": "日用品",
    "electronics": "电子",
    "electronic": "电子",
    "dianzi": "电子",
}


class GazeboSimError(Exception):
    pass


class GazeboSimTimeoutError(GazeboSimError):
    pass


def _monotonic():
    return time.monotonic()


def _to_text(data):
    if isinstance(data, bytes):
        return data.decode("utf-8", "ignore")
    return data


def normalize_target(target_text):
    target = (target_text or "").strip()
    if not target:
        return None
    target = TARGET_ALIASES.get(target.lower(), target)
    return target if target in VALID_TARGETS else None


class GazeboSimClient(object):
    def __init__(self, sim_pc_ip, port=DEFAULT_SIM_PC_PORT,
                 connect_timeout=DEFAULT_CONNECT_TIMEOUT,
                 ack_timeout=DEFAULT_ACK_TIMEOUT):
        self.sim_pc_ip = sim_pc_ip
        self.port = int(port)
        self.connect_timeout = float(connect_timeout)
        self.ack_timeout = float(ack_timeout)

    def _connect(self):
        return socket.create_connection(
            (self.sim_pc_ip, self.port),
            timeout=self.connect_timeout,
        )

    def _send_line(self, sock, line):
        if not line.endswith("\n"):
            line = line + "\n"
        data = line.encode("utf-8") if not isinstance(line, bytes) else line
        sock.sendall(data)
        try:
            sock.shutdown(socket.SHUT_WR)
        except Exception:
            pass

    def _read_line(self, sock, pending, deadline):
        while True:
            if "\n" in pending:
                line, pending = pending.split("\n", 1)
                return line.strip(), pending

            if deadline is not None:
                remain = deadline - _monotonic()
                if remain <= 0:
                    raise GazeboSimTimeoutError("等待服务端回复超时")
                sock.settimeout(min(2.0, max(0.2, remain)))
            else:
                sock.settimeout(2.0)

            try:
                chunk = sock.recv(4096)
            except socket.timeout:
                # 服务端在长任务执行期间可能长时间静默，只要没到总deadline就继续等。
                continue
            if not chunk:
                if pending:
                    line = pending.strip()
                    return line, ""
                raise GazeboSimError("服务端已关闭连接")
            pending += _to_text(chunk)

    def _single_reply(self, command):
        sock = self._connect()
        try:
            pending = ""
            self._send_line(sock, command)
            reply, pending = self._read_line(
                sock, pending, _monotonic() + self.ack_timeout)
            return reply
        finally:
            try:
                sock.close()
            except Exception:
                pass

    def ping(self):
        return self._single_reply("PING")

    def status(self):
        return self._single_reply("STATUS")

    def start_gazebo(self, target_class=None, wait_result=True,
                     result_timeout=DEFAULT_RESULT_TIMEOUT):
        target = normalize_target(target_class)
        if target is None:
            raise GazeboSimError("必须指定仿真目标类别: 食品 / 日用品 / 电子")
        sock = self._connect()
        try:
            pending = ""
            self._send_line(sock, "START_GAZEBO---{}".format(target))
            ack, pending = self._read_line(
                sock, pending, _monotonic() + self.ack_timeout)

            if ack.startswith("ERROR"):
                raise GazeboSimError(ack)
            if ack.startswith("RUNNING"):
                return {
                    "ack": ack,
                    "result": None,
                    "result_text": None,
                }

            result_line = None
            if wait_result:
                deadline = _monotonic() + float(result_timeout)
                while True:
                    if pending:
                        try:
                            result_line, pending = self._read_line(sock, pending, deadline)
                        except GazeboSimTimeoutError:
                            raise
                    else:
                        result_line, pending = self._read_line(sock, "", deadline)

                    if result_line.startswith("RESULT:"):
                        break
                    if result_line.startswith("ERROR"):
                        break
                    if result_line.startswith("STATUS:"):
                        # 理论上不会出现，继续等待最终结果
                        continue
                    if result_line.startswith("ACK:") or result_line.startswith("RUNNING"):
                        # 有些情况下服务端会先回多个状态，继续等最终结果
                        continue
                    break

            if result_line is None:
                return {
                    "ack": ack,
                    "result": None,
                    "result_text": None,
                }

            if result_line.startswith("RESULT:"):
                result_text = result_line[len("RESULT:"):]
            else:
                result_text = result_line

            return {
                "ack": ack,
                "result": result_line,
                "result_text": result_text,
            }
        finally:
            try:
                sock.close()
            except Exception:
                pass


def ping_server(sim_pc_ip=DEFAULT_SIM_PC_IP, port=DEFAULT_SIM_PC_PORT):
    return GazeboSimClient(sim_pc_ip, port).ping()


def query_status(sim_pc_ip=DEFAULT_SIM_PC_IP, port=DEFAULT_SIM_PC_PORT):
    return GazeboSimClient(sim_pc_ip, port).status()


def send_start_command(sim_pc_ip=DEFAULT_SIM_PC_IP, port=DEFAULT_SIM_PC_PORT,
                       wait_result=True, result_timeout=DEFAULT_RESULT_TIMEOUT,
                       target_class=None):
    return GazeboSimClient(sim_pc_ip, port).start_gazebo(
        target_class=target_class,
        wait_result=wait_result,
        result_timeout=result_timeout,
    )


def parse_task_result(result_text):
    text = (result_text or "").strip()
    success = text.startswith("SUCCESS:")
    timed_out = text.startswith("FAIL:TIMEOUT")
    return {
        "ok": success,
        "timed_out": timed_out,
        "failed": bool(text) and not success,
        "result_text": text,
    }


def run_gazebo_task(sim_pc_ip=DEFAULT_SIM_PC_IP, port=DEFAULT_SIM_PC_PORT,
                    target_class=None, result_timeout=DEFAULT_RESULT_TIMEOUT):
    try:
        reply = send_start_command(
            sim_pc_ip=sim_pc_ip,
            port=port,
            wait_result=True,
            result_timeout=result_timeout,
            target_class=target_class,
        )
        parsed = parse_task_result(reply.get("result_text"))
        parsed.update({
            "ack": reply.get("ack"),
            "result": reply.get("result"),
            "error": None,
        })
        return parsed
    except GazeboSimTimeoutError as exc:
        return {
            "ok": False,
            "timed_out": True,
            "failed": True,
            "ack": None,
            "result": "RESULT:FAIL:TIMEOUT",
            "result_text": "FAIL:TIMEOUT",
            "error": str(exc),
        }
    except GazeboSimError as exc:
        return {
            "ok": False,
            "timed_out": False,
            "failed": True,
            "ack": None,
            "result": None,
            "result_text": "FAIL:CLIENT",
            "error": str(exc),
        }


def drive_straight_50cm():
    """保留原有测试动作，仅在手动测试时调用。"""
    try:
        import rospy
        from geometry_msgs.msg import Twist
    except Exception as exc:
        raise GazeboSimError("缺少 ROS 运行环境，无法执行直行测试: {}".format(exc))

    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
    rospy.sleep(0.5)
    twist = Twist()
    twist.linear.x = 0.3
    duration = 0.50 / 0.3
    rospy.loginfo("[小车] 直行50cm, 预计%.1fs", duration)
    t0 = rospy.Time.now()
    rate = rospy.Rate(20)
    while (rospy.Time.now() - t0).to_sec() < duration:
        pub.publish(twist)
        rate.sleep()
    pub.publish(Twist())
    rospy.sleep(0.3)
    rospy.loginfo("[小车] 直行完成")


def _log(rospy_mod, level, message, *args):
    if rospy_mod is not None:
        getattr(rospy_mod, level)(message, *args)
        return
    text = message % args if args else message
    print(text)


def main():
    parser = argparse.ArgumentParser(description="小车端仿真 TCP 触发测试")
    parser.add_argument("--ip", default=DEFAULT_SIM_PC_IP, help="Ubuntu 仿真电脑 IP")
    parser.add_argument("--port", type=int, default=DEFAULT_SIM_PC_PORT, help="TCP 端口")
    parser.add_argument("--command", choices=("start", "ping", "status"), default="start")
    parser.add_argument("--target", default=None, help="仿真目标类别: 食品 / 日用品 / 电子")
    parser.add_argument("--wait-result", dest="wait_result", action="store_true",
                        help="等待仿真任务结束并接收 RESULT（默认开启）")
    parser.add_argument("--no-wait-result", dest="wait_result", action="store_false",
                        help="只发启动指令，收到 ACK 后立即返回")
    parser.add_argument("--result-timeout", type=float, default=DEFAULT_RESULT_TIMEOUT)
    parser.add_argument("--demo-drive", action="store_true", help="先直行 50cm，再发送指令")
    parser.set_defaults(wait_result=True)
    args = parser.parse_args()

    rospy = None
    try:
        import rospy as rospy_mod
        rospy = rospy_mod
        rospy.init_node("car_test_client", anonymous=True)
    except Exception:
        rospy = None

    _log(rospy, "loginfo", "[小车] === TCP 测试开始 ===")
    _log(rospy, "loginfo", "[小车] 目标仿真电脑: %s:%d", args.ip, args.port)

    try:
        if args.demo_drive:
            drive_straight_50cm()

        client = GazeboSimClient(args.ip, args.port)
        if args.command == "ping":
            reply = client.ping()
            _log(rospy, "loginfo", "[小车] PING 回复: %s", reply)
        elif args.command == "status":
            reply = client.status()
            _log(rospy, "loginfo", "[小车] STATUS 回复: %s", reply)
        else:
            result = client.start_gazebo(
                target_class=args.target,
                wait_result=args.wait_result,
                result_timeout=args.result_timeout,
            )
            _log(rospy, "loginfo", "[小车] 仿真PC回复 ACK: %s", result.get("ack"))
            _log(rospy, "loginfo", "[小车] 仿真结果: %s", result.get("result"))

        _log(rospy, "loginfo", "[小车] === TCP 测试完成 ===")
    except GazeboSimTimeoutError as exc:
        _log(rospy, "logerr", "[小车] 等待结果超时: %s", exc)
    except GazeboSimError as exc:
        _log(rospy, "logerr", "[小车] 仿真通信失败: %s", exc)
    except Exception as exc:
        _log(rospy, "logerr", "[小车] 未知异常: %s", exc)


if __name__ == "__main__":
    main()
