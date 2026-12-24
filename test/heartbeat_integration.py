import json, os, subprocess, sys, time
from pathlib import Path

# Run against a prebuilt bridge image; creates only an isolated Docker test network.
IMAGE=os.environ.get('BRIDGE_IMAGE', 'deos-ros-bridge:ci')
TOPIC='/test/legacy_heartbeat'

def peer():
    import socket
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.parameter_client import AsyncParameterClient
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Empty
    rclpy.init()
    node=rclpy.create_node('heartbeat_merge_test')
    client=AsyncParameterClient(node,'/deos_ros_bridge')
    best=node.create_publisher(Empty,TOPIC,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    reliable=node.create_publisher(Empty,TOPIC,QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE))
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    sock.bind(('0.0.0.0',5001))
    sock.setblocking(False)
    def collect(seconds,publisher=None):
        end=time.monotonic()+seconds
        frames=[]
        while time.monotonic()<end:
            if publisher: publisher.publish(Empty())
            rclpy.spin_once(node,timeout_sec=.005)
            while True:
                try:
                    data,addr=sock.recvfrom(2048)
                    assert addr[1]==5001
                    assert data[0]==len(data)-1
                    frames.append(data)
                except BlockingIOError: break
        return frames
    def hb(frames):
        # v2.0: dst=MAIN_STM32(1), src=ROS_BRIDGE(3), class=STATUS(3), svc=SYSTEM(0), cmd=HEARTBEAT(4)
        return [f for f in frames if f[1]==1 and f[2]==3 and f[5:8]==bytes([3,0,4])]
    assert client.wait_for_services(timeout_sec=15)
    deadline=time.monotonic()+15
    while best.get_subscription_count()<1 or reliable.get_subscription_count()<1:
        assert time.monotonic()<deadline,'No matched heartbeat subscriber'
        collect(.05)
    frames=collect(.8)
    assert not hb(frames),'Generated heartbeat without autonomy input'
    # v2.0: class=REQUEST(4), svc=SYSTEM(0), cmd=SUBSCRIBE(6)
    assert any(f[5:8]==bytes([4,0,6]) for f in frames),'IMU retry timer stopped'
    print('PASS no timer-generated heartbeat; IMU subscription timer continues',flush=True)
    for label,publisher in [('BEST_EFFORT',best),('RELIABLE',reliable)]:
        collect(.1)
        publisher.publish(Empty())
        assert len(hb(collect(.25)))==1,label
        print('PASS one UDP heartbeat for one '+label+' ROS message',flush=True)
    frames=hb(collect(.7,best))
    assert 5<=len(frames)<=15,len(frames)
    print('PASS 50 ms rate limit:',len(frames),'heartbeats during 0.7 s flood',flush=True)
    collect(.2)
    assert not hb(collect(.7)),'Heartbeat continued after publisher stopped'
    print('PASS heartbeat stops when autonomy input stops',flush=True)
    def fallback(enabled):
        future=client.set_parameters([Parameter('require_autonomy_heartbeat',value=not enabled)])
        rclpy.spin_until_future_complete(node,future,timeout_sec=5)
        assert future.done() and future.result().results[0].successful
    fallback(True)
    assert len(hb(collect(1.2)))>=2,'Explicit timer fallback not working'
    fallback(False)
    collect(.1)
    assert not hb(collect(.7)),'Fallback did not stop'
    print('PASS explicit fallback can be enabled and disabled',flush=True)
    sock.close();node.destroy_node();rclpy.shutdown()

def controller():
    network='deos-heartbeat-test-'+str(os.getpid())
    containers=[]
    def run(*args):
        return subprocess.check_output(args,text=True,timeout=45).strip()
    try:
        run('docker','network','create','--internal',network)
        peer_id=run('docker','run','-d','--network',network,'-e','ROS_DOMAIN_ID=219',
                    '--mount','type=bind,src='+str(Path(__file__).resolve())+',dst=/test.py,readonly',
                    IMAGE,'python3','-u','/test.py','--peer')
        containers.append(peer_id)
        ip=json.loads(run('docker','inspect',peer_id))[0]['NetworkSettings']['Networks'][network]['IPAddress']
        bridge=run('docker','run','-d','--network',network,'-e','ROS_DOMAIN_ID=219',IMAGE,
                   'ros2','run','deos_ros_bridge','deos_ros_bridge_node','--ros-args',
                   '-p','udp_remote_ip:='+ip,'-p','udp_interface:=eth0','-p','heartbeat_topic:='+TOPIC)
        containers.append(bridge)
        result=run('docker','wait',peer_id)
        subprocess.run(['docker','logs',peer_id],check=True)
        assert result=='0',run('docker','logs',bridge)
    finally:
        for c in reversed(containers):subprocess.run(['docker','rm','-f',c],stdout=subprocess.DEVNULL)
        subprocess.run(['docker','network','rm',network],stdout=subprocess.DEVNULL)

if __name__=='__main__':
    peer() if '--peer' in sys.argv else controller()
