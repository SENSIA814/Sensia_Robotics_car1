"""Isolated ROS integration test. Synthetic feedback, no SSH or hardware."""
from pathlib import Path
import json
import os
import sys
import tempfile
import time
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
os.environ['ROS_DOMAIN_ID']='77'
os.environ['ROS_LOCALHOST_ONLY']='1'
os.environ['ROS_LOG_DIR']='/tmp/ht_ros_software_test_logs'
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParametersAtomically
from ht_experiment.ros_support import Bridge,Monitor,TOPICS
from ht_experiment.protocol import decode
from ht_experiment.control import Controller,Limits


class FakeClient:
    def __init__(self):self.requests=[];self.initial_limits=Limits(bms_warning_test=True)
    def configure(self,**parameters):self.requests.append(parameters)


rclpy.init();fake=FakeClient();bridge=Bridge(fake);tester=Node('ht_parameter_software_test')
with tempfile.TemporaryDirectory() as directory:
    monitor=Monitor(directory);executor=SingleThreadedExecutor()
    for node in [bridge,monitor,tester]:executor.add_node(node)
    try:
        telemetry={}
        for cid in [0x10,0x11,0x14,0x15,0x16,0x30,0x40,0x41,0x42,0x43,0x50,0x51,0x52]:
            for key,val in decode(cid,bytes(8)).items():telemetry.setdefault(key,{}).update(val)
        for cid in (0x12,0x13):
            for wheel in range(1,5):
                for key,val in decode(cid,bytes([0,wheel,0,0,0,0,0,0])).items():telemetry.setdefault(key,{}).update(val)
        start=time.monotonic();n=0
        while time.monotonic()-start<2:
            n+=1
            bridge.publish_snapshot(dict(telemetry=telemetry,versions={k:n for k in telemetry},
                controller=Controller().snapshot(0),tx_count=0,frame_counts={},feedback_age={},mono=0,
                session='SIMULATED_SOFTWARE_TEST'))
            for _ in range(25):executor.spin_once(timeout_sec=.001)
            time.sleep(.025)
        parameters=tester.create_client(SetParametersAtomically,'/ht_experiment/set_parameters_atomically')
        assert parameters.wait_for_service(timeout_sec=2)
        request=SetParametersAtomically.Request()
        assert bridge.get_parameter('bms_warning_test').value is True
        assert bridge.get_parameter('smooth_motion').value is True
        assert bridge.get_parameter('ramp_up_time').value==.8
        assert bridge.get_parameter('ramp_down_time').value==.4
        assert bridge.get_parameter('yaw_ramp_up_time').value==1.2
        assert bridge.get_parameter('yaw_ramp_down_time').value==.4
        request.parameters=[Parameter('max_linear',value=.50).to_parameter_msg(),
                            Parameter('max_yaw',value=1.00).to_parameter_msg(),
                            Parameter('bms_warning_test',value=False).to_parameter_msg(),
                            Parameter('allow_turn',value=True).to_parameter_msg()]
        future=parameters.call_async(request)
        executor.spin_until_future_complete(future,timeout_sec=2)
        assert future.done() and future.result().result.successful
        assert fake.requests[-1]=={'max_linear':.50,'max_yaw':1.00,'bms_warning_test':False,'allow_turn':True}
        request.parameters=[Parameter('bms_warning_test',value=True).to_parameter_msg()]
        future=parameters.call_async(request);executor.spin_until_future_complete(future,timeout_sec=2)
        assert future.result().result.successful
        count=len(fake.requests)
        request.parameters=[Parameter('max_linear',value=.501).to_parameter_msg()]
        future=parameters.call_async(request);executor.spin_until_future_complete(future,timeout_sec=2)
        assert not future.result().result.successful and len(fake.requests)==count
        request.parameters=[Parameter('yaw_ramp_up_time',value=1.8).to_parameter_msg(),
                            Parameter('yaw_ramp_down_time',value=.6).to_parameter_msg()]
        future=parameters.call_async(request);executor.spin_until_future_complete(future,timeout_sec=2)
        assert future.result().result.successful
        assert bridge.get_parameter('ramp_up_time').value==.8
        count=len(fake.requests)
        request.parameters=[Parameter('yaw_ramp_up_time',value=.3).to_parameter_msg()]
        future=parameters.call_async(request);executor.spin_until_future_complete(future,timeout_sec=2)
        assert not future.result().result.successful and len(fake.requests)==count
        request.parameters=[Parameter('max_linear',value=.049).to_parameter_msg()]
        future=parameters.call_async(request);executor.spin_until_future_complete(future,timeout_sec=2)
        assert not future.result().result.successful and len(fake.requests)==count
        request.parameters=[Parameter('max_linear',value=.05).to_parameter_msg(),
                            Parameter('max_yaw',value=.10).to_parameter_msg()]
        future=parameters.call_async(request);executor.spin_until_future_complete(future,timeout_sec=2)
        assert future.result().result.successful
        assert fake.requests[-1]=={'max_linear':.05,'max_yaw':.10}
        request.parameters=[Parameter('ramp_up_time',value=1.2).to_parameter_msg(),
                            Parameter('ramp_down_time',value=.6).to_parameter_msg()]
        future=parameters.call_async(request);executor.spin_until_future_complete(future,timeout_sec=2)
        assert future.result().result.successful
        count=len(fake.requests)
        request.parameters=[Parameter('ramp_down_time',value=.9).to_parameter_msg()]
        future=parameters.call_async(request);executor.spin_until_future_complete(future,timeout_sec=2)
        assert not future.result().result.successful and len(fake.requests)==count
        assert not bridge.has_parameter('pulse_seconds') and not bridge.has_parameter('continuous_hold')
        assert not bridge.has_parameter('linear_accel') and not bridge.has_parameter('yaw_accel')
        assert all(monitor.counts.get(topic,0)>0 for topic,_ in TOPICS.values()),monitor.counts
        result={'kind':'SIMULATION_NO_HARDWARE','ROS_topic_counts':monitor.counts,
                'ROS_parameter_request_verified':fake.requests[-1],
                'BMS_initial_mode_and_parameter_service_caps':True,
                'operator_range_and_defaults_checked':True,'S_curve_parameters_validated':True,
                'independent_yaw_parameters_validated':True}
        (Path(__file__).resolve().parents[1]/'experiments').mkdir(exist_ok=True)
        (Path(__file__).resolve().parents[1]/'experiments/ROS软件验证.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps(result,ensure_ascii=False))
    finally:
        for node in [bridge,monitor,tester]:executor.remove_node(node)
        monitor.close();bridge.destroy_node();tester.destroy_node();executor.shutdown()
rclpy.shutdown()
