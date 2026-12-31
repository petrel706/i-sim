"""One-way JointState bridge. Run with the ROS host's Python, no Qt required."""
import argparse
import json
import math
import socket
import time

NAMES = ["L1_Joint","L2_Joint","L3_Joint","W1_Joint","H1_Joint","H2_Joint"]
for side in "RL":
    NAMES.extend(f"J{n}_{side}_Joint" if (n,side)!=(7,"R") else "J7_R__Joint" for n in range(1,8))


def payload(source,seq,names,values):
    if len(names)!=len(values):
        raise ValueError("JointState.name 和 position 长度不同")
    pairs = [(k,v) for k,v in zip(names,values) if k in NAMES or k=="J7_R_Joint"]
    if not pairs:
        raise ValueError("没有匹配的 HR705 上身关节")
    return json.dumps(dict(source=source,seq=seq,unit="rad",name=[k for k,_ in pairs],
                           position=[v for _,v in pairs]),allow_nan=False).encode()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--host", default="127.0.0.1", help="i-Sim 接收机 IP")
    p.add_argument("--port", default=18705, type=int)
    p.add_argument("--topic",default="/hrc3_bridge/joint_states")
    p.add_argument("--sample", action="store_true",help="发送 10 秒测试帧，不需要 ROS 2")
    args = p.parse_args()
    dest = (args.host,args.port)
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        if args.sample:
            for i in range(300):
                angles = [.48-.45*math.sin(i/20),1.23-.22*math.sin(i/12)]
                sock.sendto(payload("sample",i,NAMES[6:8],angles),dest)
                time.sleep(1/30)
            return
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        rclpy.init()
        node = rclpy.create_node("isim_joint_state_reader")
        seq = 0
        last_stamp = None

        def forward(msg):
            nonlocal seq,last_stamp
            stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
            if stamp and last_stamp is not None and stamp<=last_stamp:
                return
            try:
                packet = payload("ros2",seq,msg.name,msg.position)
                sock.sendto(packet,dest)
                seq += 1
                if stamp:
                    last_stamp = stamp
            except (ValueError,OSError) as exc:
                node.get_logger().warning(str(exc))
        node.create_subscription(JointState,args.topic,forward,qos_profile_sensor_data)
        node.get_logger().info(f"只读订阅 {args.topic} → i-Sim {dest}")
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__=="__main__":
    main()
