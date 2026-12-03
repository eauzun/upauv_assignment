#!/usr/bin/env python3
"""PDF week-3 evaluator. Ground truth and world geometry stay in this node only."""
import csv
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry, Path as RosPath
from geometry_msgs.msg import PointStamped, PoseStamped
from std_msgs.msg import Bool
from ros_gz_interfaces.msg import Contacts
from rcl_interfaces.msg import ParameterEvent
from metrics import (wrap, local_pose, read_world, touches_box, target_errors, estimation_metrics, count_contact_episodes, target_visible, continuous_hold)


def stamp(m):
    return m.header.stamp.sec+m.header.stamp.nanosec*1e-9


def pose(m):
    p=m.pose.pose;q=p.orientation
    return p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


class Evaluator(Node):
    def __init__(self):
        super().__init__('week3_evaluator')
        defaults={'world_file':'','out_dir':'/tmp/week3_results','run_id':'manual','maze':'a','lighting':'normal',
                  'start_x':-5.,'start_y':-5.,'start_yaw':0.,'timeout':600.}
        for k,v in defaults.items():self.declare_parameter(k,v)
        self.origin=tuple(self.get_parameter(k).value for k in ('start_x','start_y','start_yaw'))
        self.boxes,self.target=read_world(self.get_parameter('world_file').value)
        self.out=Path(self.get_parameter('out_dir').value)/self.get_parameter('run_id').value
        self.out.mkdir(parents=True,exist_ok=True)
        self.truth=[];self.raw=[];self.filtered=[];self.vision=[];self.distance=[];self.physical_hold=[]
        self.complete_time=None;self.completion_hold=0.;self.hold_since=None;self.max_hold=0.;self.done=False
        self.collision_events=[];self.contact_episodes=0;self.contact_last=-1e9;self.geometry_episodes=0;self.in_contact=False
        self.offset=None;self.offset_time=-1e9;self.last_truth_wall=time.monotonic()
        self.dvl_events=[];self.received_truth=False;self.failure=None;self.publisher_conflict=False
        self.truth_path=RosPath();self.raw_path=RosPath()
        self.truth_pub=self.create_publisher(RosPath,'/evaluation/ground_truth_path',1)
        self.raw_pub=self.create_publisher(RosPath,'/evaluation/raw_path',1)
        self.create_subscription(Odometry,'/ground_truth/odom',self.on_truth,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odometry/raw',lambda m:self.on_estimate(m,self.raw,self.raw_path,self.raw_pub),qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odometry/filtered',lambda m:self.on_estimate(m,self.filtered),qos_profile_sensor_data)
        self.create_subscription(ParameterEvent,'/parameter_events',self.on_parameter,qos_profile_sensor_data)
        self.create_subscription(PointStamped,'/vision/target_offset',self.on_offset,10)
        self.create_subscription(Contacts,'/auv/contact',self.on_contacts,qos_profile_sensor_data)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool,'/mission/complete',self.on_complete,qos)
        self.create_timer(.1,self.tick)
        self.file=(self.out/'truth.csv').open('w',newline='');self.writer=csv.writer(self.file)
        self.writer.writerow(['sim_time','x','y','yaw','target_distance','projected_offset','detected_offset','geometry_contact'])
        self.get_logger().info('Evaluator ready: '+str(self.out))

    def on_parameter(self,m):
        if m.node.endswith('/dvl_sim'):
            for p in list(m.new_parameters)+list(m.changed_parameters):
                if p.name=='enabled':
                    self.dvl_events.append({'sim_time':m.stamp.sec+m.stamp.nanosec*1e-9,'enabled':p.value.bool_value})

    def on_offset(self,m):
        self.offset=m.point.x;self.offset_time=stamp(m)

    def on_contacts(self,m):
        if self.done:return
        if m.contacts:
            t=self.get_clock().now().nanoseconds/1e9
            if t-self.contact_last>.25:
                self.contact_episodes+=1;self.collision_events.append(t)
            self.contact_last=t

    def on_estimate(self,m,store,path=None,publisher=None):
        if self.done:return
        t=stamp(m);p=pose(m)
        if store and t<store[-1][0]:self.failure='estimator clock reset or multiple publishers';return
        if not store or t>store[-1][0]:store.append((t,*p))
        if publisher is not None and (not path.poses or t-stamp(path.poses[-1])>.2):
            point=PoseStamped();point.header=m.header;point.pose=m.pose.pose
            path.header=m.header;path.poses.append(point);publisher.publish(path)

    def on_truth(self,m):
        if self.done:return
        t=stamp(m);p=pose(m)
        if self.truth and t<=self.truth[-1][0]:
            if t<self.truth[-1][0]:self.failure='ground truth clock reset or multiple publishers'
            return
        self.last_truth_wall=time.monotonic();self.received_truth=True
        self.truth.append((t,*p))
        contact=any(touches_box(p,m.pose.pose.position.z,b) for b in self.boxes)
        if contact and not self.in_contact:
            self.geometry_episodes+=1;self.collision_events.append(t)
        self.in_contact=contact
        distance,center=target_errors(p,self.target)
        visible=0<=t-self.offset_time<=.3 and self.offset is not None and abs(self.offset)<=.1
        valid=center is not None and abs(center)<=.1 and .75<=distance<=1.25 and target_visible(p,self.target,self.boxes,m.pose.pose.position.z)
        self.physical_hold.append((t,valid))
        if valid:
            if self.hold_since is None:self.hold_since=t
            self.max_hold=max(self.max_hold,t-self.hold_since)
        else:self.hold_since=None
        self.distance.append((t,distance,center,self.offset if visible else None))
        self.writer.writerow([t,*p,distance,center,self.offset if visible else None,int(contact)])
        if len(self.truth)%30==0:self.file.flush()
        if len(self.truth)%6==0:
            x,y,a=local_pose(p,self.origin);point=PoseStamped();point.header.stamp=m.header.stamp;point.header.frame_id='odom'
            point.pose.position.x=x;point.pose.position.y=y;point.pose.orientation.z=math.sin(a/2);point.pose.orientation.w=math.cos(a/2)
            self.truth_path.header=point.header;self.truth_path.poses.append(point);self.truth_pub.publish(self.truth_path)

    def on_complete(self,m):
        if m.data and self.complete_time is None:
            self.complete_time=self.get_clock().now().nanoseconds/1e9
            self.completion_hold=self.complete_time-self.hold_since if self.hold_since is not None else 0.

    def tick(self):
        if self.done:return
        t=self.get_clock().now().nanoseconds/1e9
        for topic in ('/cmd_vel','/odometry/filtered','/odometry/raw','/ground_truth/odom'):
            if self.count_publishers(topic)>1:
                self.publisher_conflict=True;self.failure='multiple publishers: '+topic
        if self.complete_time is not None and t>=self.complete_time+.3:self.finish('complete')
        elif t>=self.get_parameter('timeout').value:self.finish('timeout')
        elif not self.received_truth and time.monotonic()-self.last_truth_wall>60:
            self.failure='no ground truth within 60 wall seconds: simulator/model startup failed';self.finish(self.failure)
        elif self.received_truth and time.monotonic()-self.last_truth_wall>30:self.finish('simulation clock/sensors stalled')
        elif self.failure:self.finish(self.failure)

    def finish(self,reason):
        if self.done:return
        self.done=True;self.file.close()
        end=self.complete_time if self.complete_time is not None else (self.truth[-1][0] if self.truth else 0)
        truth=[p for p in self.truth if p[0]<=end]
        path=sum(math.hypot(b[1]-a[1],b[2]-a[2]) for a,b in zip(truth,truth[1:]))
        filtered,fe=estimation_metrics(truth,self.filtered,self.origin,end)
        raw,re=estimation_metrics(truth,self.raw,self.origin,end)
        final=min(self.distance,key=lambda d:abs(d[0]-end)) if self.distance else None
        reported=self.complete_time is not None
        self.completion_hold=continuous_hold(self.physical_hold,end)
        success=reported and self.completion_hold>=5 and end<=600 and not self.failure
        report={'run_id':self.get_parameter('run_id').value,'maze':self.get_parameter('maze').value,
                'lighting':self.get_parameter('lighting').value,'origin':self.origin,'reason':reason,
                'evaluation_version':2,'hold_method':'continuous truth geometry with FOV/occlusion check; detector freshness reported separately',
                'reported_complete':reported,'success':success,'complete_time_sim_s':self.complete_time,
                'completion_verified_hold_s':self.completion_hold,'max_valid_hold_s':self.max_hold,'path_length_m':path,
                'collision_count':count_contact_episodes([t for t in self.collision_events if t<=end]),
                'collision_contact_episodes':self.contact_episodes,'collision_geometry_episodes':self.geometry_episodes,
                'collision_count_method':'union of contact/SAT entry timestamps, merged within 0.25 s; brief gaps may merge contacts',
                'contact_publisher_present':self.count_publishers('/auv/contact')>0,
                'filtered':filtered,'raw':raw,'failure':self.failure,
                'final_target_distance_m':final[1] if final else None,
                'final_projected_center_error':final[2] if final else None,
                'final_detected_center_error':final[3] if final else None,
                'end_time_sim_s':end,'dvl_events':self.dvl_events}
        report['dropout_windows']=[]
        disabled=None
        for event in self.dvl_events:
            if not event['enabled']:disabled=event['sim_time']
            elif disabled is not None:
                resumed=event['sim_time'];phases={}
                for source,errors in [('filtered',fe),('raw',re)]:
                    phases[source]={}
                    for label,a,b in [('before',disabled-5,disabled),('during',disabled,resumed),('after',resumed,resumed+5)]:
                        values=[e[1] for e in errors if a<=e[0]<b]
                        phases[source][label]={'samples':len(values),'position_rmse_m':math.sqrt(sum(e*e for e in values)/len(values)) if values else None}
                report['dropout_windows'].append({'start':disabled,'end':resumed,'duration_sim_s':resumed-disabled,'phases':phases})
                disabled=None
        report['criteria']={'zero_collisions':report['collision_count']==0,
            'fusion_better':filtered['position_rmse_m'] is not None and raw['position_rmse_m'] is not None and filtered['position_rmse_m']<raw['position_rmse_m'],
            'final_position_below_3_percent':path>0 and filtered['final_position_error_m'] is not None and filtered['final_position_error_m']<.03*path}
        for name,values in [('filtered',self.filtered),('raw',self.raw),('truth',self.truth)]:
            with (self.out/(name+'_poses.json')).open('w') as f:json.dump(values,f)
        with (self.out/'errors.csv').open('w',newline='') as f:
            writer=csv.writer(f);writer.writerow(['source','sim_time','position_error_m','yaw_error_rad'])
            for source,values in [('filtered',fe),('raw',re)]:
                for row in values:writer.writerow([source,*row])
        temporary=self.out/'result.json.tmp'
        temporary.write_text(json.dumps(report,indent=2))
        temporary.replace(self.out/'result.json')
        self.get_logger().info('Evaluation saved: '+str(self.out/'result.json'))


def main():
    rclpy.init();node=Evaluator()
    try:
        while rclpy.ok() and not node.done:rclpy.spin_once(node,timeout_sec=.1)
    except KeyboardInterrupt:pass
    finally:
        if not node.done:node.finish('interrupted')
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
