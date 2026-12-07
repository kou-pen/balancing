#!/usr/bin/env python3
"""Web HTTP -> ROSサービス -> 人工CAN候補 -> 終端通知。実CANを開かない。"""
import json
import os
import socket
import struct
import subprocess
import tempfile
import time
import urllib.error
import urllib.request
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix
from can_msgs.msg import Frame
from balancing_interfaces.srv import Operate
from test_pi_ros_receive import loopback_configs, stop


def run(directory):
    port = loopback_configs(directory)
    processes, logs = [], []
    node = None

    def start(package, executable, args):
        log = (directory / (executable + str(len(processes)) + ".log")).open("w+")
        logs.append(log)
        process = subprocess.Popen(
            [str(Path(get_package_prefix(package)) / "lib" / package / executable), *args],
            stdout=log, stderr=subprocess.STDOUT)
        processes.append(process)
        return process

    def http_port():
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            return sock.getsockname()[1]

    def get(url, path="/api/operation"):
        with urllib.request.urlopen(url + path, timeout=1) as response:
            return json.load(response)

    def post(url, token, operation, source=0, expected=202, origin=None):
        headers = {"Content-Type":"application/json","X-Recording-Token":token}
        if origin:
            headers["Origin"] = origin
        req = urllib.request.Request(url+"/api/operation/submit",
              data=json.dumps({"operation":operation,"source":source}).encode(), headers=headers)
        try:
            with urllib.request.urlopen(req, timeout=1) as response:
                assert response.status == expected
                return json.load(response)
        except urllib.error.HTTPError as exc:
            assert exc.code == expected, (exc.code, exc.read())

    def until(fn, label, timeout=8):
        end = time.monotonic()+timeout
        while time.monotonic()<end:
            assert all(p.poll() is None for p in processes), label
            if node is not None:
                rclpy.spin_once(node, timeout_sec=.005)
            try:
                result = fn()
                if result:
                    return result
            except OSError:
                pass
            time.sleep(.005)
        raise AssertionError(label)

    try:
        start("rmw_zenoh_cpp","rmw_zenohd",[])
        def router_ready():
            with socket.create_connection(("127.0.0.1",port),timeout=.1):
                return True
        until(router_ready,"router")
        ns = f"/web_op_{os.getpid()}"
        args = ["--ros-args","-r",f"__ns:={ns}"]
        start("balancing_can","balancing_can_receive",args+["-p","enable_operation_test:=true",
               "-p","status_max_age_ms:=1200","-p","response_max_age_ms:=1000"])
        p0,p1=http_port(),http_port()
        url0,url=f"http://127.0.0.1:{p0}",f"http://127.0.0.1:{p1}"
        start("balancing_web","monitor",["--port",str(p0),"--bag-dir",str(directory/"bags0"),*args,
              "-r","__node:=monitor_default"])
        start("balancing_web","monitor",["--port",str(p1),"--enable-operation-test",
              "--bag-dir",str(directory/"bags1"),*args,"-r","__node:=monitor_test"])
        disabled=until(lambda:get(url0),"default web")
        assert not disabled["enabled"]
        post(url0,disabled["token"],1,expected=403)
        status=until(lambda:(s if (s:=get(url))["ready"] else None),"test service ready")
        token=status["token"]
        post(url,"invalid",1,expected=403)
        post(url,token,1,expected=403,origin="https://invalid.example")
        post(url,token,255,expected=409)
        post(url,token,True,expected=409)
        post(url,token,3,1,expected=409)
        rclpy.init()
        node=rclpy.create_node("test",namespace=ns)
        pub=node.create_publisher(Frame,"from_can_bus",10)
        candidates=[]
        sub=node.create_subscription(Frame,"operation_frame_candidate",candidates.append,10)
        until(lambda:pub.get_subscription_count()>0 and sub.get_publisher_count()>0,"CAN discovery")
        assert node.count_publishers("to_can_bus")==0
        assert node.count_publishers("cmd_vel")==0

        def send(ident,data=b""):
            m=Frame(id=ident,is_extended=True,dlc=len(data),data=list(data.ljust(8,b"\0")))
            m.header.stamp.sec,m.header.stamp.nanosec=divmod(time.time_ns(),10**9)
            pub.publish(m)

        def row(key):
            return next((r for r in get(url)["operations"] if r["id"]==key),{})
        def phase(key,name):
            return until(lambda:(r if (r:=row(key)).get("phase")==name else None),name)
        def submit(op,source=0):
            return post(url,token,op,source)["id"]
        def report(power,robot,source=1):
            send(0x0840BC03,struct.pack(">BBHHH",power,0,0,42,0))
            send(0x0CC04C01,struct.pack(">BBHHH",robot,source,0,0,0))
            until(lambda: (s:=get(url,"/api/state"))["power"]["quality"]=="fresh" and
                  s["robot"]["quality"]=="fresh" and s["power"]["values"]["state"]==power and
                  s["robot"]["values"]["state"]==robot,"fresh reports")
        def candidate(op,ident,source=0,tracked=True):
            before=len(candidates)
            key=submit(op,source)
            r=phase(key,"submitted" if tracked else "untracked")
            until(lambda:len(candidates)>before,"candidate")
            f=candidates[-1]
            assert len(candidates)==before+1 and f.id==ident
            if tracked:
                assert bytes(f.data[:2])==struct.pack(">H",r["request_id"])
            return key,r["request_id"]
        q=Operate.Request
        phase(submit(q.ARM),"rejected")
        assert not candidates
        print("PASS disabled by default / HTTP boundaries / C++ rejection",flush=True)
        report(0,0)
        key,rid=candidate(q.POWER_ON,0x0840C801)
        post(url,token,q.ARM,expected=409)
        send(0x08408C04,struct.pack(">HHBBBB",rid+1,1,0,2,0,0))
        send(0x08408C04,struct.pack(">HHBBBB",rid,1,0,2,0,0))
        result=phase(key,"completed")
        assert result["completion"]==1 and result["wire_result"]==0
        until(lambda:get(url,"/api/state")["power"]["quality"]!="fresh","state invalidated")
        print("PASS HTTP acceptance / exact terminal match / no fabricated ON",flush=True)
        report(2,0)
        arm,arid=candidate(q.ARM,0x0880C402)
        off,orid=candidate(q.POWER_OFF,0x0440C802)
        assert phase(arm,"completed")["completion"]==3
        send(0x08408C04,struct.pack(">HHBBBB",orid,2,0,0,0,0))
        assert phase(off,"completed")["completion"]==1
        candidate(q.EMERGENCY_STOP,0x0004FC01,tracked=False)
        report(2,3)
        clear,crid=candidate(q.CLEAR_FAULT,0x0880C404)
        assert phase(clear,"completed")["completion"]==2
        assert len(candidates)==5
        print("PASS stop cancels pending / untracked ESTOP / timeout / no retry",flush=True)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for p in reversed(processes):
            stop(p)
        for log in logs:
            log.seek(0)
            print(log.read()[-1500:])
            log.close()


if __name__=="__main__":
    with tempfile.TemporaryDirectory(prefix="balancing-web-op-") as directory:
        run(Path(directory))
    print("Web operation integration PASS")
