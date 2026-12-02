import json
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import String
from rosidl_runtime_py.convert import message_to_ordereddict
import robot_ros2_msgs.msg as messages
from .control import Limits

TOPICS={
 'state':('/ht/state_info','ChassisState'),
 'motion':('/ht/motion_info','FourWheelSteerMotion'),
 'battery':('/ht/battery_info','BatteryState'),
 'bms':('/ht/bms_info','Bms'),
 'speed':('/ht/speed_info','FourWheelSteerSpeed'),
 'encoder':('/ht/encoder_count_info','FourWheelSteerEncoder'),
 'angle':('/ht/angle_info','FourWheelSteerAngle'),
 'current':('/ht/current_info','FourWheelSteerCurrent'),
 'remote':('/ht/remote_control_info','RemoteControl'),
 'auto_charge':('/ht/auto_charge_info','AutoCharge'),
}


class Bridge(Node):
    def __init__(self,client):
        super().__init__('ht_experiment')
        self.client=client;self.versions={};self.publishers_by_key={}
        for key,(topic,type_name) in TOPICS.items():
            self.publishers_by_key[key]=self.create_publisher(getattr(messages,type_name),topic,30)
        self.status_pub=self.create_publisher(String,'/ht/experiment/status',30)
        self.error_pub=self.create_publisher(String,'/ht/experiment/motor_errors',30)
        for key,value in vars(getattr(client,'initial_limits',Limits())).items():self.declare_parameter(key,value)
        self.add_on_set_parameters_callback(self.parameters_changed)

    def parameters_changed(self,params):
        try:
            values={p.name:p.value for p in params}
            Limits(**{k:self.get_parameter(k).value for k in vars(Limits())}).updated(values)
            self.client.configure(**values)
            return SetParametersResult(successful=True,reason='Requested; S600 actual limits appear in experiment/status')
        except Exception as error:return SetParametersResult(successful=False,reason=str(error))

    def publish_snapshot(self,item):
        data=item['telemetry'];versions=item['versions']
        for key,(topic,type_name) in TOPICS.items():
            if key not in data or self.versions.get(key)==versions.get(key):continue
            cls=getattr(messages,type_name);value=cls()
            required=set(value.get_fields_and_field_types())
            if key=='state':required.discard('auto_charge_enable')
            if not required.issubset(data[key]):continue
            for name,content in data[key].items():
                if name in value.get_fields_and_field_types():setattr(value,name,content)
            self.publishers_by_key[key].publish(value);self.versions[key]=versions[key]
        status=dict(controller=item['controller'],tx_count=item['tx_count'],
                    frame_counts=item['frame_counts'],feedback_age=item['feedback_age'],
                    s600_mono=item['mono'],session=item['session'])
        self.status_pub.publish(String(data=json.dumps(status)))
        if 'errors' in data:self.error_pub.publish(String(data=json.dumps(data['errors'])))


class Monitor(Node):
    """Separate ROS subscriber: record what crossed ROS, not direct SDK samples."""
    def __init__(self,directory):
        super().__init__('ht_experiment_monitor')
        self.log=(Path(directory)/'ros_monitor.jsonl').open('w',buffering=1)
        self.counts={};self.subscriptions_owned=[]
        for topic,type_name in TOPICS.values():
            self.subscriptions_owned.append(self.create_subscription(getattr(messages,type_name),topic,
                lambda msg,t=topic:self.record(t,message_to_ordereddict(msg)),100))
        for topic in ('/ht/experiment/status','/ht/experiment/motor_errors'):
            self.subscriptions_owned.append(self.create_subscription(String,topic,
                lambda msg,t=topic:self.record(t,json.loads(msg.data)),100))

    def record(self,topic,data):
        self.counts[topic]=self.counts.get(topic,0)+1
        self.log.write(json.dumps(dict(pc_time=time.time(),topic=topic,data=data),ensure_ascii=False)+'\n')

    def close(self):self.log.close();self.destroy_node()
