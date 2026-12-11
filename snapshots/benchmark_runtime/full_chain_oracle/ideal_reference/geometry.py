"""Offline scene-mesh reference queries. This is not Gazebo physics."""
from pathlib import Path
import os,sys,xml.etree.ElementTree as ET
os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
sys.path.insert(0,str(Path(__file__).resolve().parent/'vendor'))
import numpy as np
import trimesh
import fcl
from scipy.spatial.transform import Rotation

ROOT=Path('/media/gwood/Data/北极熊开源/pb2025_sentry_nav-main/navi_minco_bit/src/simulation/sentry_simulation/resource/models')
VEHICLE=ROOT/'sentry_omni/model.sdf'; SCENE=ROOT/'rmuc_2027/model.sdf'
WORLD=ROOT.parent/'worlds/rmuc_2027_world.sdf'

def transform(text):
 v=np.array([float(x) for x in (text or '0 0 0 0 0 0').split()]);
 if v.shape!=(6,): raise ValueError('SDF pose must have six components')
 T=np.eye(4);T[:3,:3]=Rotation.from_euler('xyz',v[3:]).as_matrix();T[:3,3]=v[:3];return T

def vehicle_geometry():
 root=ET.parse(VEHICLE).getroot();parts=[];sensors={}
 for link in root.findall('./model/link'):
  Tl=transform(link.findtext('pose'))
  for col in link.findall('collision'):
   Tc=Tl@transform(col.findtext('pose')); geom=col.find('geometry');box=geom.find('box');sphere=geom.find('sphere')
   if box is not None:
    size=[float(x) for x in box.findtext('size').split()];shape=fcl.Box(*size);description={'kind':'box','size':size}
   elif sphere is not None:
    radius=float(sphere.findtext('radius'));shape=fcl.Sphere(radius);description={'kind':'sphere','radius':radius}
   else: raise ValueError('unsupported collision geometry')
   parts.append((link.attrib['name'],Tc,shape,description))
  for s in link.findall('sensor'):
   sensors[s.attrib['name']]={'link':link.attrib['name'],'type':s.attrib['type'],'model_to_sensor':Tl@transform(s.findtext('pose'))}
 return parts,sensors

class Scene:
 def __init__(self,mesh=None,pose=None):
  if mesh is None:
   world=ET.parse(WORLD).find('./world');models=world.findall('model');includes=world.findall('include')
   if len(models)!=1 or includes or models[0].findtext('include/uri')!='model://rmuc_2027' or models[0].findtext('static')!='true' or not np.allclose(transform(models[0].findtext('pose')),np.eye(4)):
    raise ValueError('world contains additional or transformed entities; static reference needs updating')
   model=ET.parse(SCENE).find('./model');links=model.findall('link')
   if model.findtext('static')!='true' or len(links)!=1:raise ValueError('unsupported scene model')
   link=links[0];uri=link.findtext('collision/geometry/mesh/uri');prefix='model://rmuc_2027/'
   if (link.findtext('collision/geometry/mesh/scale') or '1 1 1').split()!=['1','1','1']:raise ValueError('scene mesh scale needs explicit conversion')
   if not uri.startswith(prefix):raise ValueError('unexpected scene URI')
   mesh=trimesh.load(ROOT/'rmuc_2027'/uri[len(prefix):],process=False);pose=transform(link.findtext('pose'))
  self.mesh=mesh.copy();self.mesh.apply_transform(np.eye(4) if pose is None else pose)
  self.bvh=fcl.BVHModel();self.bvh.beginModel(len(self.mesh.vertices),len(self.mesh.faces));self.bvh.addSubModel(self.mesh.vertices,self.mesh.faces);self.bvh.endModel();self.world=fcl.CollisionObject(self.bvh)
 def rays(self,origins,directions,min_range=0.,max_range=40.):
  origins=np.asarray(origins,dtype=float);directions=np.asarray(directions,dtype=float)
  if origins.ndim!=2 or origins.shape[1]!=3 or origins.shape!=directions.shape:raise ValueError('rays must be Nx3')
  norm=np.linalg.norm(directions,axis=1)
  if not np.all(np.isfinite(origins)) or not np.all(np.isfinite(directions)) or np.any(norm<1e-12):raise ValueError('invalid rays')
  if min_range<0 or max_range<=min_range:raise ValueError('invalid range')
  direction=directions/norm[:,None];d=np.full(len(origins),np.inf)
  # Bound temporary ray/triangle candidate arrays for a full MID360 snapshot.
  for start in range(0,len(origins),2048):
   stop=min(start+2048,len(origins));loc,idx,_=self.mesh.ray.intersects_location(origins[start:stop],direction[start:stop],multiple_hits=False)
   if len(idx):
    indices=idx+start;distances=np.einsum('ij,ij->i',loc-origins[indices],direction[indices]);ok=distances>=0;np.minimum.at(d,indices[ok],distances[ok])
  d[(d<min_range)|(d>max_range)]=np.inf
  return d
 def contacts(self,model_in_world,parts=None):
  parts=vehicle_geometry()[0] if parts is None else parts;T=np.asarray(model_in_world,dtype=float);result=[]
  for name,local,shape,desc in parts:
   place=T@local;obj=fcl.CollisionObject(shape,fcl.Transform(place[:3,:3],place[:3,3]));coll=fcl.CollisionResult();fcl.collide(self.world,obj,fcl.CollisionRequest(num_max_contacts=100,enable_contact=True),coll)
   for c in coll.contacts:result.append({'link':name,'position':list(map(float,c.pos)),'normal':list(map(float,c.normal)),'depth':float(c.penetration_depth)})
  return result

 def pose_geometry(self,model_in_world,parts=None):
  """Return per-link collision and separation for an arbitrary 6D pose.

  Distances are to the complete static scene mesh, including support surfaces.
  A zero distance is not by itself a classification of a safe wheel contact.
  """
  T=np.asarray(model_in_world,dtype=float)
  if T.shape!=(4,4) or not np.isfinite(T).all() or not np.allclose(T[3],[0,0,0,1]) or not np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=1e-6) or abs(np.linalg.det(T[:3,:3])-1)>1e-6:
   raise ValueError('model pose must be a finite rigid transformation')
  parts=vehicle_geometry()[0] if parts is None else parts;out=[]
  for name,local,shape,desc in parts:
   place=T@local;obj=fcl.CollisionObject(shape,fcl.Transform(place[:3,:3],place[:3,3]));result=fcl.CollisionResult()
   count=fcl.collide(self.world,obj,fcl.CollisionRequest(num_max_contacts=100,enable_contact=True),result)
   if count:
    distance=0.;contacts=[{'position':list(map(float,c.pos)),'normal':list(map(float,c.normal)),'depth':float(c.penetration_depth)} for c in result.contacts]
   else:
    distance=float(fcl.distance(self.world,obj,fcl.DistanceRequest(),fcl.DistanceResult()));contacts=[]
    if not np.isfinite(distance) or distance<0:raise ValueError('invalid scene distance')
   out.append({'link':name,'kind':desc['kind'],'colliding':bool(count),'distance_m':distance,'contacts':contacts})
  return out

def vehicle_visual_scene(exclude_link=None):
 """Build static model-frame ray geometry from the SDF active visuals."""
 model=ET.parse(VEHICLE).find('./model');meshes=[]
 for link in model.findall('link'):
  if link.attrib['name']==exclude_link:continue
  Tl=transform(link.findtext('pose'))
  for visual in link.findall('visual'):
   geom=visual.find('geometry');cyl=geom.find('cylinder');mesh=geom.find('mesh')
   if cyl is not None:
    part=trimesh.creation.cylinder(radius=float(cyl.findtext('radius')),height=float(cyl.findtext('length')),sections=64)
   elif mesh is not None:
    uri=mesh.findtext('uri');prefix='model://'
    if not uri or not uri.startswith(prefix):raise ValueError('unsupported visual mesh URI')
    part=trimesh.load(ROOT/uri[len(prefix):],force='mesh')
    scale=np.asarray([float(x) for x in (mesh.findtext('scale') or '1 1 1').split()]);part.apply_scale(scale)
   else:raise ValueError('unsupported active visual geometry')
   part.apply_transform(Tl@transform(visual.findtext('pose')));meshes.append(part)
 if not meshes:raise ValueError('vehicle has no visual geometry')
 return Scene(trimesh.util.concatenate(meshes))

def sensor_rays(scene,world_model,sensor_name,angles,min_range=.1,max_range=40.,vehicle_visual=None):
 sensors=vehicle_geometry()[1];T=np.asarray(world_model)@sensors[sensor_name]['model_to_sensor'];a=np.asarray(angles,dtype=float)
 if a.ndim!=2 or a.shape[1]!=2:raise ValueError('angles must be Nx2 azimuth/elevation radians')
 az,el=a[:,0],a[:,1];local=np.column_stack((np.cos(el)*np.cos(az),np.cos(el)*np.sin(az),np.sin(el)));world=local@T[:3,:3].T;origin=np.broadcast_to(T[:3,3],world.shape);ranges=scene.rays(origin,world,min_range,max_range)
 if vehicle_visual is not None:
  M=np.asarray(world_model);model_origin=(origin-M[:3,3])@M[:3,:3];model_direction=world@M[:3,:3]
  ranges=np.minimum(ranges,vehicle_visual.rays(model_origin,model_direction,min_range,max_range))
 hits=np.full(world.shape,np.nan);valid=np.isfinite(ranges);hits[valid]=origin[valid]+world[valid]*ranges[valid,None];return ranges,hits
