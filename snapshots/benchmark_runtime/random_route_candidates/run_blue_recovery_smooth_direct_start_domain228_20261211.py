#!/usr/bin/env python3
"""Run a fixed navigation route once in an isolated ROS/Gazebo simulation."""
import argparse,csv,hashlib,json,os,re,signal,subprocess,sys,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from nav2_msgs.srv import ManageLifecycleNodes

root=Path(__file__).parent
s=root.parent/'multiscene_1245'
parser=argparse.ArgumentParser();parser.add_argument('route');parser.add_argument('--run-id',required=True);parser.add_argument('--sim-seconds',type=int,default=120);parser.add_argument('--delay-manager',action='store_true');parser.add_argument('--lean-record',action='store_true');parser.add_argument('--prior',type=Path,default=s/'project_pcd_prior_ab/bundle');parser.add_argument('--waypoints',type=Path);parser.add_argument('--waypoint-timeout',type=float,default=120.0);args=parser.parse_args()
if not re.fullmatch(r'[A-Za-z0-9_-]{1,50}',args.run_id):parser.error('invalid run-id')
if args.waypoints:
 manifest=json.loads(args.waypoints.read_text()); ordered=next(r for r in manifest['routes'] if r['id']==args.route); points=ordered['points']
 if not 2<=len(points)<=7:raise ValueError('expected 2–7 points')
 route={'route_id':args.route,'start_x_m':points[0]['x'],'start_y_m':points[0]['y'],'goal_x_m':points[-1]['x'],'goal_y_m':points[-1]['y'],'points':points}
 sys.path.insert(0,str(root.parent/'full_chain_oracle/ideal_reference'))
 import geometry
 import numpy as np
 scene=geometry.Scene();x=float(points[0]['x']);y=float(points[0]['y']);offsets=[(0,0),(.16,.16),(.16,-.16),(-.16,.16),(-.16,-.16)]
 origins=np.array([[x+dx,y+dy,2.] for dx,dy in offsets]);dist=scene.rays(origins,np.tile([0.,0.,-1.],(len(offsets),1)),max_range=5.)
 if not np.isfinite(dist).all() or np.ptp(dist)>.10:raise ValueError('spawn surface missing or uneven')
 ground=2.-float(dist[0])
 geometry.VEHICLE=root/'ideal_drive_upright/model.sdf'
 spawn_pose=np.eye(4);spawn_pose[:3,3]=[x,y,ground+.15]
 if any(part['kind']=='box' and any(abs(c['depth'])>.00017 for c in part['contacts']) for part in scene.pose_geometry(spawn_pose)):
  raise ValueError('spawn body intersects static scene')
 del scene
else:
 routes={r['route_id']:r for r in csv.DictReader((root/'seed10_20261206/routes.csv').open())};route=routes[args.route]
 surface=json.loads((root/'fixed_routes_v1/spawn_surface_probe.json').read_text());ground=next(v for v in surface['results'] if v['id']==route['start_id'])['heights_m'][0]
if ground is None:raise ValueError('No measured ground at start')
out=root/'runs'/args.run_id/args.route;out.mkdir(parents=True,exist_ok=False)
sx,sy,gx,gy=map(float,(route['start_x_m'],route['start_y_m'],route['goal_x_m'],route['goal_y_m']))
# Ground is only used to set the initial simulated position and approximate startup hint.
config={'extends':str(s/'backend_a_project_candidate.yaml'),'registration':{'voxel_resolution':0.40},'common':{'body':{'offset':{'z':-0.14}},'scan_context':{'lidar_height':0.14}},'startup_hint':{'enabled':True,'direct':True,'force_until_matched':False,'x':sx,'y':sy,'z':round(ground+.011,5),'roll_deg':0.0,'pitch_deg':0.0,'yaw_deg':0.0},'recovery':{'validate_recovery_candidate':True,'allowed_map_region':{'enabled':True,'min_x':0.,'max_x':28.,'min_y':0.,'max_y':16.2}}}
import yaml
(out/'backend.yaml').write_text(yaml.safe_dump(config,sort_keys=False))
nav=root/'goal010_accept015_20261211/nav2_goal010.yaml';front=s/'lio_sim_support13.yaml';launch=root/'lidar_down03_clear_20261211/simulation_truth_imu.launch.py' if args.delay_manager else s/'screen_1245_navigation_planner_process_delayed.launch.py';manager_launch=root/'navigation_delayed_manager.launch.py' if args.delay_manager else s/'navigation_planner_process.launch.py';model=root/'lidar_down03_clear_20261211/model.sdf';prior=args.prior;plugin=root/'ideal_drive_attitude_20261211/build';orig_plugin=s/'adapter_project_overlay/install/sentry_simulation/plugins'
files=[Path(__file__),root/'seed10_20261206/routes.csv',root/'fixed_routes_v1/spawn_surface_probe.json',out/'backend.yaml',nav,front,launch,model,prior/'map.pcd',prior/'keyframes.txt',prior/'sc_descriptors.bin',plugin/'libIdealDrive.so',orig_plugin/'libMecanumDrive2.so',root/'ideal_drive_attitude_20261211/IdealDrive.cc',root/'lidar_down03_clear_20261211/live_truth_imu.py',manager_launch,root/'lidar_down03_clear_20261211/backend_navigation_relay.py',s/'goal_when_ready.py']
files.append(Path('/home/gwood/codex_artifacts/module_repair/recovery_smooth_20261211/install/minco_planner/lib/libminco_planner.so'))
files.append(Path('/home/gwood/codex_artifacts/module_repair/recovery_smooth_20261211/backend_overlay/lib/backend/backend_node'))
if args.waypoints:files.extend([args.waypoints,Path('/home/gwood/bit_ws_mnt/tools/nav_acceptance/waypoint_benchmark.py'),root.parent/'full_chain_oracle/ideal_reference/geometry.py'])
(out/'inputs.json').write_text(json.dumps({'route':route,'ground_height_m':ground,'spawn_z_m':round(ground+.15,5),'sim_timeout_s':args.sim_seconds,'lean_record':args.lean_record,'benchmark_true_tolerance_m':0.15,'files':[{'path':str(p),'sha256':hashlib.sha256(p.read_bytes()).hexdigest()} for p in files],'note':'location-specific startup hint, spawn height and full-field gate; lidar/common fusion frame lowered by 0.03m; frontend 0.5m minimum range; 0.4 m/s candidate; original spawn hold before first command, then direct simulated velocity and bounded roll/pitch attitude stabilization on the chassis; simulator-truth-derived IMU, live lidar and actual frontend; original backend, planning, controller and command adapter'},indent=2)+'\n')
env=os.environ.copy();env.update(ROS_DOMAIN_ID='228',IGN_PARTITION='fixed_'+args.run_id+'_'+args.route,GZ_PARTITION='fixed_'+args.run_id+'_'+args.route,SENTRY_SIMULATION_SHARE='/home/gwood/bit_ws_mnt/src/simulation/sentry_simulation',EAST_ROG_NAV2_PARAMS=str(nav),SPAWN_X=str(sx),SPAWN_Y=str(sy),GOAL_X=str(gx),GOAL_Y=str(gy),GOAL_DELAY='5')
for key in ('ROG_TEST_A_BODY_TRUTH','ROG_TEST_A_GROUND_TRUTH_CSV','ROG_TEST_FINAL_LAYER_TRUTH','FASTDDS_DEFAULT_PROFILES_FILE','FASTRTPS_DEFAULT_PROFILES_FILE'):env.pop(key,None)
for key in ('IGN_GAZEBO_SYSTEM_PLUGIN_PATH','GZ_SIM_SYSTEM_PLUGIN_PATH'):env[key]=str(plugin)+':'+str(orig_plugin)+':'+env.get(key,'')
env['PATH']='/usr/bin:'+':'.join(x for x in env.get('PATH','').split(':') if 'miniconda' not in x)
env.pop('PYTHONHOME',None)
env['LD_LIBRARY_PATH']=':'.join(x for x in env.get('LD_LIBRARY_PATH','').split(':') if x and not any(y in x for y in ('/opt/MVS','/miniconda','/home/gwood/ros2_ws')))
resources='/home/gwood/bit_ws_mnt/src/simulation/sentry_simulation/resource/models'
for key in ('IGN_GAZEBO_RESOURCE_PATH','GZ_SIM_RESOURCE_PATH','SDF_PATH','IGN_FILE_PATH'):env[key]=resources+':'+env.get(key,'')
children=[];logs=[]
def start(cmd,name):
 f=(out/(name+'.log')).open('w');logs.append(f);p=subprocess.Popen(cmd,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);children.append((name,p));return p
class Watch(Node):
 def __init__(self):super().__init__('fixed_route_watch');self.t=None;self.create_subscription(Clock,'/clock',self.clock,10)
 def clock(self,m):self.t=m.clock.sec+m.clock.nanosec*1e-9
status={'status':'running','route':route};(out/'status.json').write_text(json.dumps(status,indent=2)+'\n')
try:
 os.environ['ROS_DOMAIN_ID']='228'
 topics=['/clock','/sim/ground_truth/odom','/frontend/odometry','/backend_node/localization_state','/backend_node/localization_pose','/localization/odometry','/aft_mapped_to_init','/opt_path','/plan','/cmd_vel','/cmd_vel_mpc','/sim/cmd_vel','/tf','/sim/imu','/sim/imu_raw','/sim/imu_original']
 topics += ['/frontend/frame']
 if not args.lean_record:topics += ['/sim/imu','/sim/imu_raw']
 bag=start(['ros2','bag','record','--use-sim-time','--max-cache-size','20000000','-o',str(out/'bag'),*topics],'record')
 sim=start(['ros2','launch',str(launch),'chassis_type:=omni','world:=rmuc_2027','headless:=true','rviz:=false','use_icp:=false','spawn_x:='+str(sx),'spawn_y:='+str(sy),'spawn_z:='+str(ground+.15),'spawn_yaw:=0.0','vehicle_model_path:='+str(model)],'simulation')
 backend=start(['ros2','launch','backend','backend.launch.py','config_file:='+str(out/'backend.yaml'),'mode:=localization','prior_map:='+str(prior),'use_sim_time:=true','rviz:=false'],'backend')
 relay=start(['/usr/bin/python3',str(root/'lidar_down03_clear_20261211/backend_navigation_relay.py'),str(out/'relay_metrics.json')],'relay')
 truth_imu=start(['/usr/bin/python3',str(root/'lidar_down03_clear_20261211/live_truth_imu.py')],'truth_imu')
 front_node=start(['ros2','run','frontend','zlio_node','--ros-args','-p','config_file:='+str(front),'-p','input_type:=livox','-p','lidar_topic:=/livox/lidar','-p','imu_topic:=/sim/imu','-p','imu_acceleration_scale:=1.0','-p','use_sim_time:=true','-p','publish_tf:=false','-p','coordinated_reset:=true'],'frontend')
 adapter=start(['ros2','run','sentry_simulation','sentry_sim_cmd_adapter','--ros-args','-p','use_sim_time:=true','-p','max_translation_speed:=0.4'],'adapter')
 if args.waypoints:
  goal=start(['/usr/bin/python3','/home/gwood/bit_ws_mnt/tools/nav_acceptance/waypoint_benchmark.py','execute','--manifest',str(args.waypoints),'--route',args.route,'--out',str(out/'waypoints'),'--timeout',str(args.waypoint_timeout),'--tolerance','0.15'],'goal')
 else:goal=start(['/usr/bin/python3',str(s/'goal_when_ready.py')],'goal')
 rclpy.init();watch=Watch();deadline=time.monotonic()+max(240,args.sim_seconds*4);finish_t=None;log_offset=0;log_tail='';low_memory_since=None;last_memory_check=0
 while time.monotonic()<deadline and (watch.t is None or watch.t<args.sim_seconds):
  if time.monotonic()-last_memory_check >= 2:
   last_memory_check=time.monotonic();mem=int(next(x for x in Path('/proc/meminfo').read_text().splitlines() if x.startswith('MemAvailable:')).split()[1]);
   with (out/'memory.csv').open('a') as f:f.write(f'{time.time():.0f},{mem}\n')
   low_memory_since=low_memory_since or time.monotonic() if mem<1572864 else None
   if low_memory_since and time.monotonic()-low_memory_since>=10:raise RuntimeError('low available memory')
  if any(p.poll() is not None for n,p in children if not (args.waypoints and n=='goal')):raise RuntimeError('required process exited: '+str([(n,p.poll()) for n,p in children]))
  if args.waypoints and goal.poll() is not None:break
  with (out/'simulation.log').open(errors='replace') as f:
   f.seek(log_offset);chunk=f.read();log_offset=f.tell()
  log_tail=(log_tail+chunk)[-65536:]
  if 'Failed to bring up all requested nodes' in log_tail:raise RuntimeError('navigation lifecycle startup failed')
  if re.search(r'failed to send response to /[^ ]+/change_state \(timeout\)',log_tail) and 'Managed nodes are active' not in '\n'.join(x for x in log_tail.splitlines() if 'lifecycle_manager_navigation' in x):raise RuntimeError('lifecycle change_state response timed out before activation')
  goal_text=(out/'goal.log').read_text(errors='replace');match=re.findall(r'result status (\d+)',goal_text)
  if match and finish_t is None:finish_t=watch.t
  if finish_t is not None and watch.t is not None and watch.t>=finish_t+3:break
  rclpy.spin_once(watch,timeout_sec=.1)
 if watch.t is None:raise RuntimeError('simulation clock not received')
 if time.monotonic()>=deadline:raise RuntimeError('wall time limit')
 if args.waypoints:
  waypoint_result=out/'waypoints/result.json'
  if not waypoint_result.exists():raise RuntimeError('waypoint driver exited without result')
  waypoint_data=json.loads(waypoint_result.read_text());status.update(status='completed',last_sim_s=watch.t,waypoint_status=waypoint_data['status'],goal_result=4 if waypoint_data['status']=='passed' else None)
 else:status.update(status='completed',last_sim_s=watch.t,goal_accepted='goal accepted: True' in goal_text,goal_result=int(match[-1]) if match else None)
 client=watch.create_client(ManageLifecycleNodes,'/lifecycle_manager_navigation/manage_nodes')
 if client.wait_for_service(timeout_sec=5):
  request=ManageLifecycleNodes.Request();request.command=ManageLifecycleNodes.Request.SHUTDOWN;future=client.call_async(request);rclpy.spin_until_future_complete(watch,future,timeout_sec=15);status['lifecycle_shutdown']=bool(future.done() and future.result() and future.result().success)
except BaseException as e:
 status.update(status='failed',error=str(e));print('failed:',e,flush=True)
finally:
 if rclpy.ok():
  try:watch.destroy_node()
  except NameError:pass
  rclpy.shutdown()
 for name,p in reversed(children):
  try:
   os.killpg(p.pid,signal.SIGINT)
  except ProcessLookupError:pass
 for name,p in reversed(children):
  try:p.wait(timeout=5)
  except subprocess.TimeoutExpired:
   try:os.killpg(p.pid,signal.SIGKILL)
   except ProcessLookupError:pass
 # Launchers may exit before spawned simulator processes; reap the entire isolated group.
 for name,p in children:
  try:os.killpg(p.pid,signal.SIGKILL)
  except ProcessLookupError:pass
 for f in logs:f.close()
 (out/'status.json').write_text(json.dumps(status,indent=2)+'\n');print(json.dumps(status,ensure_ascii=False),flush=True)
if status['status']!='completed' or status.get('goal_result')!=4:sys.exit(1)
