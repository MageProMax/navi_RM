#!/usr/bin/env python3
"""Build a paired PCD/occupancy map from PGO patches and their final poses.

Only observed rays establish free cells; unknown background stays unknown.
HBA seven-column poses can replace the PGO poses without mixing map frames.
"""
import argparse
import math
import subprocess
import tempfile
from pathlib import Path
import numpy as np
import open3d as o3d
from PIL import Image
import yaml


def read_poses(folder, override=None):
    lines=[line.split() for line in (folder/'poses.txt').read_text().splitlines() if line.strip()]
    if not lines or any(len(row)!=8 for row in lines):raise ValueError('PGO poses.txt must contain filename tx ty tz qw qx qy qz')
    names=[row[0] for row in lines]
    values=np.asarray([[float(v) for v in row[1:]] for row in lines])
    if override:
        values=np.loadtxt(override,ndmin=2)
        if values.shape!=(len(names),7):raise ValueError('Refined poses must have one seven-column row per PGO patch')
    if not np.isfinite(values).all():raise ValueError('Non-finite pose')
    for value in values:
        norm=np.linalg.norm(value[3:])
        if norm<1e-8:raise ValueError('Invalid pose quaternion')
        value[3:]/=norm
    root=(folder/'patches').resolve()
    files=[(root/name).resolve() for name in names]
    if any(not p.is_relative_to(root) or not p.is_file() for p in files):raise ValueError('Missing or invalid PGO patch path')
    return files,values


def ray_cells(start,end):
    """Supercover segment in integer XY cells, without inventing unseen rays."""
    x,y=start;ex,ey=end;dx=ex-x;dy=ey-y;nx,ny=abs(dx),abs(dy)
    sx=1 if dx>0 else -1;sy=1 if dy>0 else -1;ix=iy=0
    yield x,y
    while ix<nx or iy<ny:
        decision=(1+2*ix)*ny-(1+2*iy)*nx
        if decision==0:
            if ix<nx:yield x+sx,y
            if iy<ny:yield x,y+sy
            x+=sx;y+=sy;ix+=1;iy+=1
        elif decision<0:x+=sx;ix+=1
        else:y+=sy;iy+=1
        yield x,y


def _build(folder,output,poses=None,resolution=.05,z_min=.1,z_max=1.5,
          free_z_min=-.15,max_range=10.,voxel=.05,laser_origin=(0.,.22157,.33018)):
    if not all(math.isfinite(v) for v in (resolution,z_min,z_max,free_z_min,max_range,voxel,*laser_origin)) or resolution<=0 or voxel<=0 or max_range<=0 or not free_z_min<z_min<z_max:
        raise ValueError('Invalid resolution, range or height limits')
    files,trajectory=read_poses(Path(folder),poses)
    frames=[];origins=[];all_cloud=o3d.geometry.PointCloud()
    for file,pose in zip(files,trajectory):
        cloud=o3d.io.read_point_cloud(str(file))
        if cloud.is_empty():continue  # A fully transient observation can be empty after filtering.
        cloud=cloud.voxel_down_sample(voxel)
        rotation=o3d.geometry.get_rotation_matrix_from_quaternion(pose[3:])
        points=np.asarray(cloud.points)@rotation.T+pose[:3]
        points=points[np.isfinite(points).all(axis=1)]
        origin=np.asarray(laser_origin)@rotation.T+pose[:3]
        planar_range=np.linalg.norm(points[:,:2]-origin[:2],axis=1)
        projected=points[(points[:,2]>=free_z_min)&(points[:,2]<=z_max)&(planar_range<=max_range)]
        if len(projected):frames.append(projected);origins.append(origin)
        all_cloud+=o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
    if not frames:raise ValueError('No usable projected observations; check ground height and scan coverage')
    bounds=np.vstack([p[:,:2] for p in frames]+[np.asarray(origins)[:,:2],trajectory[:,:2]])
    low=np.floor(bounds.min(axis=0)/resolution)*resolution-.5
    high=np.ceil(bounds.max(axis=0)/resolution)*resolution+.5
    width,height=(np.ceil((high-low)/resolution).astype(int)+1)
    if width*height>25_000_000:raise ValueError('Map too large; check outlier poses or use a coarser resolution')
    observed=np.zeros((height,width),dtype=bool);occupied=np.zeros_like(observed)
    for points,origin in zip(frames,origins):
        cells=np.floor((points[:,:2]-low)/resolution).astype(int)
        obstacles=points[:,2]>=z_min
        occupied[cells[obstacles,1],cells[obstacles,0]]=True
        # Each grid-cell endpoint is an actual return. Ground returns clear to
        # their endpoint; occupied returns stop there. All obstacle evidence
        # dominates clearing from higher rays in the final 2D projection.
        start=tuple(np.floor((origin[:2]-low)/resolution).astype(int))
        for end in np.unique(cells,axis=0):
            for x,y in ray_cells(start,tuple(end)):
                if 0<=x<width and 0<=y<height:observed[y,x]=True
    traversed=np.floor((trajectory[:,:2]-low)/resolution).astype(int)
    observed[traversed[:,1],traversed[:,0]]=True
    grid=np.full((height,width),205,dtype=np.uint8);grid[observed]=254;grid[occupied]=0
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    Image.fromarray(np.flipud(grid)).save(output/'map.pgm')
    config={'image':'map.pgm','resolution':float(resolution),'origin':[float(low[0]),float(low[1]),0.],
        'negate':0,'occupied_thresh':.65,'free_thresh':.196}
    (output/'map.yaml').write_text(yaml.safe_dump(config,sort_keys=False))
    all_cloud=all_cloud.voxel_down_sample(voxel)
    all_cloud.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=.5,max_nn=30))
    if not o3d.io.write_point_cloud(str(output/'map.pcd'),all_cloud):raise OSError('Cannot write map.pcd')
    first=trajectory[0];rotation=o3d.geometry.get_rotation_matrix_from_quaternion(first[3:])
    yaw=math.atan2(rotation[1,0],rotation[0,0])
    (output/'start_pose.env').write_text(f'export NAV_INITIAL_X={first[0]:.9f}\nexport NAV_INITIAL_Y={first[1]:.9f}\nexport NAV_INITIAL_YAW={yaw:.9f}\n')
    metadata={'source':str(Path(folder).resolve()),'poses':str(Path(poses).resolve()) if poses else 'PGO poses.txt',
        'frames':len(files),'pcd_points':len(all_cloud.points),'free_cells':int(np.sum(grid==254)),
        'occupied_cells':int(np.sum(grid==0)),'unknown_cells':int(np.sum(grid==205)),
        'ground_height_band':[free_z_min,z_min],'obstacle_height_band':[z_min,z_max],
        'initial_base_pose':[float(first[0]),float(first[1]),float(first[2]),yaw]}
    (output/'metadata.yaml').write_text(yaml.safe_dump(metadata,sort_keys=False))
    print(yaml.safe_dump(metadata,sort_keys=False));print('Paired map:',output.resolve())
    if metadata['free_cells']==0:raise ValueError('No free cells; map cannot be used for navigation')
    return grid,config


def build(folder,output,poses=None,resolution=.05,z_min=.1,z_max=1.5,
          free_z_min=-.15,max_range=10.,voxel=.05,laser_origin=(0.,.22157,.33018),
          dynamic_filter=True,dynamic_filter_config=None):
    # The exact same C++ filter runs online and during PGO/HBA map export.
    # Apply it BEFORE deriving either the PCD or the 2-D map.
    if not dynamic_filter:
        return _build(folder,output,poses,resolution,z_min,z_max,free_z_min,max_range,voxel,laser_origin)
    read_poses(Path(folder),poses)  # Validate paths and override counts first.
    from ament_index_python.packages import get_package_prefix
    executable=Path(get_package_prefix('pgo'))/'lib/pgo/static_map_filter'
    if not executable.is_file():raise RuntimeError('Build pgo first: colcon build --packages-select pgo')
    with tempfile.TemporaryDirectory(prefix='static_map_filter_') as temp:
        command=[str(executable),'--maps-path',str(Path(folder).resolve()),'--save-dir',temp]
        if poses:command+=['--poses',str(Path(poses).resolve())]
        if dynamic_filter_config:command+=['--config',str(Path(dynamic_filter_config).resolve())]
        subprocess.run(command,check=True)
        result=_build(temp,output,None,resolution,z_min,z_max,free_z_min,max_range,voxel,laser_origin)
        output=Path(output)
        for name in ['dynamic_filter.yaml','filter_metadata.yaml']:
            (output/name).write_bytes((Path(temp)/name).read_bytes())
        metadata=yaml.safe_load((output/'metadata.yaml').read_text())
        metadata['source']=str(Path(folder).resolve())
        metadata['poses']=str(Path(poses).resolve()) if poses else 'PGO poses.txt'
        metadata['static_filter']=yaml.safe_load((output/'filter_metadata.yaml').read_text())
        (output/'metadata.yaml').write_text(yaml.safe_dump(metadata,sort_keys=False))
        return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--maps-path',type=Path,required=True)
    parser.add_argument('--save-dir',type=Path,required=True)
    parser.add_argument('--poses',type=Path,help='HBA refined seven-column poses, in the original patch order')
    parser.add_argument('--resolution',type=float,default=.05)
    parser.add_argument('--z-min',type=float,default=.1)
    parser.add_argument('--z-max',type=float,default=1.5)
    parser.add_argument('--free-z-min',type=float,default=-.15)
    parser.add_argument('--max-ray-range',type=float,default=10.)
    parser.add_argument('--pcd-voxel',type=float,default=.05)
    parser.add_argument('--disable-dynamic-filter',action='store_true',help='Explicitly export raw unfiltered maps for comparison')
    parser.add_argument('--dynamic-filter-config',type=Path,help='Override saved dynamic_filter.yaml or supply exploration_pgo.yaml')
    args=parser.parse_args()
    build(args.maps_path,args.save_dir,args.poses,args.resolution,args.z_min,args.z_max,args.free_z_min,args.max_ray_range,args.pcd_voxel,dynamic_filter=not args.disable_dynamic_filter,dynamic_filter_config=args.dynamic_filter_config)
