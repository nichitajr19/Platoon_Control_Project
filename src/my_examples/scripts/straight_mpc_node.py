#!/usr/bin/env python3
"""ROS 2 adapter for the open-lane centralized platooning MPC."""
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, Float32, Float32MultiArray, String

from my_examples.straight_mpc import StraightMPC, StraightMPCConfig, project_to_path
from v2v_receiver import parse_states   # one JSON object, or an array (v2v_batcher.py)


PARAMS = ('horizon','theta','latency','tau','a_acc','a_dec','v_max','v_ref','gap_ref',
          'stop_buffer','d_min','h_safe','q_v','q_g','q_dv','r_du','w_term','rho1','rho2',
          'robust_stop','rho_stop','max_fail',
          'ss_mode','ss_gamma','ss_gamma_min','ss_eps','ss_rho','ss_floor')


class StraightMPCNode(Node):
    def __init__(self):
        super().__init__('straight_mpc')
        dflt=StraightMPCConfig()
        self.declare_parameter('vehicles',[''])
        self.declare_parameter('n_vehicles',7)
        self.declare_parameter('json_topic','/team3/v2v/state_json')
        self.declare_parameter('path_points',[-2.3,-7.1,10.5,11.7,5.7,15.0,-7.3,-4.3])
        self.declare_parameter('light_pos',[1.97,-0.83,6.23,5.43])
        self.declare_parameter('light_names',['light_a','light_b'])
        self.declare_parameter('use_lights',True)
        self.declare_parameter('car_length',dflt.car_len)
        self.declare_parameter('rate',10.0)
        self.declare_parameter('max_state_age',0.5)
        self.declare_parameter('enabled',True)
        self.declare_parameter('wait_for_go',False)
        self.declare_parameter('controlled',[''])   # cars the MPC commands ([''] = all)
        for key in PARAMS:
            self.declare_parameter(key,-1.0 if key=='ss_gamma' else getattr(dflt,key))
        gp=lambda k:self.get_parameter(k).value
        names=[x for x in gp('vehicles') if x] or [f'svea_{chr(97+i)}' for i in range(int(gp('n_vehicles')))]
        self.names=names; self.idx={x:i for i,x in enumerate(names)}
        self.path=np.asarray(gp('path_points'),float).reshape(-1,2)
        if len(self.path)<2: raise ValueError('path_points needs at least two 2D points')
        self.path_length=float(np.linalg.norm(np.diff(self.path,axis=0),axis=1).sum())
        if self.path_length<=0: raise ValueError('path_points must have nonzero length')
        self.last_progress=None
        self.last_step_time=None
        self.light_names=list(gp('light_names'))
        self.use_lights=bool(gp('use_lights'))
        lights=np.asarray(gp('light_pos'),float).reshape(-1,2)
        self.light_s=[project_to_path(x,y,self.path)[0] for x,y in lights]
        self.light_state={name:'Rd' for name in self.light_names}
        self.states=[None]*len(names); self.caps=np.full(len(names),-1.0)
        sel=[c for c in gp('controlled') if c]
        assert not set(sel)-set(names), f'controlled cars not in vehicles: {sorted(set(sel)-set(names))}'
        self.selected=np.array([not sel or name in sel for name in names])
        self.max_age=float(gp('max_state_age')); self.enabled=bool(gp('enabled'))
        self.started=not bool(gp('wait_for_go')); self.running=False
        rate=float(gp('rate'))
        kw={k:type(getattr(dflt,k))(gp(k)) for k in PARAMS if k!='ss_gamma'}
        kw['ss_gamma']=float(gp('ss_gamma')) if float(gp('ss_gamma'))>0 else None
        cfg=StraightMPCConfig(dt=1/rate,car_len=float(gp('car_length')),**kw)
        self.mpc=StraightMPC(len(names),cfg)
        self.create_subscription(String,gp('json_topic'),self.on_json,50)
        for name in names:
            self.create_subscription(Float32,f'/{name}/idm/speed_cap',
                lambda m,i=self.idx[name]:self.on_cap(i,m),10)
        for name in self.light_names:
            self.create_subscription(String,f'/{name}/state',lambda m,n=name:self.on_light(n,m),10)
        self.create_subscription(Bool,'/mpc/enable',self.on_enable,10)
        self.create_subscription(Empty,'/go',self.on_go,10)
        self.cmd_pub=[self.create_publisher(Float32,f'/{name}/mpc/cmd',10) for name in names]
        self.t_pub=self.create_publisher(Float32,'/mpc/solve_time',10)
        self.slack_pub=self.create_publisher(Float32,'/mpc/max_slack',10)
        self.status_pub=self.create_publisher(String,'/mpc/status',10)
        self.gaps_pub=self.create_publisher(Float32MultiArray,'/mpc/gaps',10)
        self.cmds_pub=self.create_publisher(Float32MultiArray,'/mpc/cmds',10)
        self.create_timer(1/rate,self.step)
        light_mode='on' if self.use_lights else 'off'
        self.get_logger().info(f'Straight MPC for {", ".join(names)}; lights {light_mode}; '
                               f'projected stop lines {self.light_s}')

    def on_json(self,msg):
        try:
            states=parse_states(msg.data)
        except ValueError as e:
            self.get_logger().warn(f'bad V2V JSON: {e}',throttle_duration_sec=5.0); return
        for d in states:
            try:
                i=self.idx.get(d['vehicle_id'])
                if i is not None:
                    self.states[i]=(float(d['position_x']),float(d['position_y']),float(d['yaw']),
                                    float(d['velocity']),float(d['timestamp']),time.monotonic())
            except (ValueError,KeyError,TypeError) as e:
                self.get_logger().warn(f'bad V2V JSON: {e}',throttle_duration_sec=5.0)

    def on_cap(self,i,msg): self.caps[i]=float(msg.data)
    def on_light(self,name,msg): self.light_state[name]=msg.data
    def on_enable(self,msg):
        self.enabled=bool(msg.data)
        if not self.enabled:
            self.running=False; self.mpc.reset(); self.last_progress=None
        self.get_logger().info('MPC enabled' if self.enabled else 'MPC disabled: IDM takes over')
    def on_go(self,_msg): self.started=True; self.get_logger().info('GO')

    def stop(self,reason):
        if self.running: self.get_logger().warn(f'Straight MPC stopped: {reason}')
        self.running=False; self.mpc.reset(); self.last_progress=None

    def step(self):
        if not self.enabled or not self.started: return
        now=time.monotonic(); raw_s=[]; v=[]
        for i,st in enumerate(self.states):
            if st is None or now-st[5]>self.max_age:
                self.stop(f'stale V2V state for {self.names[i]}'); return
            x,y,yaw,speed,stamp,received=st
            age=time.time()-stamp
            if not 0.0 <= age <= self.max_age: age=now-received
            x += max(0.0,speed)*age*np.cos(yaw)
            y += max(0.0,speed)*age*np.sin(yaw)
            si,_=project_to_path(x,y,self.path)
            raw_s.append(si); v.append(max(0.0,speed))
        raw_s=np.asarray(raw_s); v=np.asarray(v)
        if self.last_progress is None:
            # Vehicle zero leads; align each follower to the preceding lap
            # interval so its initial progress is strictly behind its leader.
            s=[float(raw_s[0])]
            for value in raw_s[1:]:
                value=float(value)
                value += np.floor((s[-1]-value-1e-6)/self.path_length)*self.path_length
                s.append(value)
            s=np.asarray(s)
        else:
            elapsed=max(0.0,now-(self.last_step_time or now))
            expected=self.last_progress+v*elapsed
            s=raw_s+np.round((expected-raw_s)/self.path_length)*self.path_length
        # A speed cap marks an externally controlled vehicle; the MPC predicts
        # it at the capped speed and does not publish to that vehicle.
        caps=self.caps.copy(); controlled=(caps<0)&self.selected
        hold=np.where(caps<0,v,np.minimum(v,np.maximum(0,caps)))
        # A light repeats once per lap. Pass the nearby copies to the open
        # progress QP so a car crossing the path origin cannot acquire a stop
        # constraint from the previous lap.
        # (position, yellow going to red): the yellow flag is used by robust_stop only
        active_positions=([(pos,self.light_state.get(name,'Rd')=='YR')
                           for name,pos in zip(self.light_names,self.light_s)
                           if self.light_state.get(name,'Rd') in ('Rd','YG','YR')]
                          if self.use_lights else [])
        horizon_distance=self.mpc.cfg.horizon*self.mpc.cfg.dt*self.mpc.cfg.v_max
        lo_lap=int(np.floor((float(s.min())-self.path_length)/self.path_length))
        hi_lap=int(np.ceil((float(s.max())+horizon_distance)/self.path_length))
        stops=[(pos+lap*self.path_length,True,yellow) for pos,yellow in active_positions
               for lap in range(lo_lap,hi_lap+1)]
        result=self.mpc.solve(s,v,stops,controlled,hold)
        if not result.ok:
            self.get_logger().warn(f'OSQP solve failed: {result.status}',throttle_duration_sec=2.0)
        self.last_progress=s.copy(); self.last_step_time=now
        self.running=True
        if not result.valid:
            # robust_stop: no plan to send; the followers go back to the IDM after mpc_timeout
            self.get_logger().warn('no valid MPC plan: nothing published, the IDM drives',
                                   throttle_duration_sec=2.0)
        for i,pub in enumerate(self.cmd_pub):
            if controlled[i] and result.valid: pub.publish(Float32(data=float(result.u[i])))
        self.t_pub.publish(Float32(data=1000*result.solve_time))
        self.slack_pub.publish(Float32(data=result.max_slack))
        self.status_pub.publish(String(data=result.status))
        self.gaps_pub.publish(Float32MultiArray(data=[float(x) for x in result.g_plan[0,1:]]))
        self.cmds_pub.publish(Float32MultiArray(data=[float(x) for x in result.u]))


def main(args=None):
    rclpy.init(args=args); node=StraightMPCNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    node.destroy_node(); rclpy.shutdown()

if __name__=='__main__': main()
