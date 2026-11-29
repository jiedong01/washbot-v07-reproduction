"""Frame selection and portable capture storage; no chassis control."""
from datetime import datetime, timezone
from pathlib import Path
import os
import numpy as np
import cv2
import yaml


def stamp_ns(message):
    return int(message.header.stamp.sec) * 1000000000 + int(message.header.stamp.nanosec)


def fresh_frames(frames, requested_ros, requested_mono, now_ros, max_age=1.0):
    return [m for received, m in frames if received >= requested_mono
            and requested_ros < stamp_ns(m) <= now_ros + 20000000
            and now_ros - stamp_ns(m) <= max_age * 1e9]


def select_pair(rgb, cloud, threshold_ms):
    if not rgb or not cloud:
        return None
    a, b = min(((a, b) for a in rgb for b in cloud),
               key=lambda pair: abs(stamp_ns(pair[0]) - stamp_ns(pair[1])))
    delta = abs(stamp_ns(a) - stamp_ns(b)) / 1e6
    return (a, b, delta) if delta <= threshold_ms else None


def cloud_arrays(message):
    """Handle organized clouds, row padding, endian and FLOAT32/UINT32 RGB."""
    endian = '>' if message.is_bigendian else '<'
    types = {1:'i1', 2:'u1', 3:'i2', 4:'u2', 5:'i4', 6:'u4', 7:'f4', 8:'f8'}
    fields = {f.name: f for f in message.fields}
    if not all(k in fields for k in ('x', 'y', 'z')):
        raise ValueError('PointCloud2 requires x/y/z')
    if message.width <= 0 or message.height <= 0:
        raise ValueError('empty point cloud')
    names, formats, offsets = [], [], []
    for name, f in fields.items():
        if f.datatype not in types or f.count != 1:
            continue
        names.append(name); formats.append(endian + types[f.datatype]); offsets.append(f.offset)
    dtype = np.dtype({'names':names,'formats':formats,'offsets':offsets,'itemsize':message.point_step})
    array = np.ndarray((message.height, message.width), dtype=dtype,
                       buffer=message.data, strides=(message.row_step, message.point_step))
    xyz = np.stack([array[k].reshape(-1) for k in ('x','y','z')], axis=1)
    valid = np.isfinite(xyz).all(axis=1)
    color_field = 'rgb' if 'rgb' in fields else 'rgba' if 'rgba' in fields else None
    colors = np.full((len(xyz),3), 180, dtype=np.uint8)
    if color_field:
        packed = np.ascontiguousarray(array[color_field]).view(endian+'u4').reshape(-1)
        colors = np.stack([(packed >> 16) & 255,(packed >> 8) & 255,packed & 255],axis=1).astype(np.uint8)
    elif all(k in fields for k in ('r','g','b')):
        colors = np.stack([array[k].reshape(-1) for k in ('r','g','b')],axis=1).astype(np.uint8)
        color_field = 'r/g/b'
    return xyz[valid], colors[valid], bool(color_field)


def atomic_yaml(path, data):
    def plain(value):
        if isinstance(value, np.generic): return value.item()
        if isinstance(value, np.ndarray): return plain(value.tolist())
        if isinstance(value, dict): return {str(k):plain(v) for k,v in value.items()}
        if isinstance(value, (list,tuple)): return [plain(v) for v in value]
        return value
    path = Path(path)
    temporary = path.with_suffix('.tmp')
    with temporary.open('w', encoding='utf-8') as f:
        yaml.safe_dump(plain(data), f, allow_unicode=True, sort_keys=False)
        f.flush(); os.fsync(f.fileno())
    temporary.replace(path)


def write_png(path, image):
    temporary = path.with_name(path.stem + '.tmp.png')
    if not cv2.imwrite(str(temporary), image):
        raise OSError('PNG write failed: '+str(path))
    temporary.replace(path)


def preview(path, xyz, colors):
    # Camera optical X/Z top view; raw cloud retains every finite point.
    image = np.full((600,800,3), 24, np.uint8)
    step = max(1, len(xyz)//80000)
    points, rgb = xyz[::step], colors[::step]
    x0,x1 = np.quantile(points[:,0], [.01,.99])
    z0,z1 = np.quantile(points[:,2], [.01,.99])
    u = np.clip((points[:,0]-x0)/max(x1-x0,.01)*759+20,0,799).astype(int)
    v = np.clip(579-(points[:,2]-z0)/max(z1-z0,.01)*539,0,599).astype(int)
    image[v,u] = rgb[:,::-1]
    cv2.putText(image,'Optical X/Z top view (m)',(15,22),cv2.FONT_HERSHEY_SIMPLEX,.55,(255,255,255),1)
    write_png(path,image)


def save_capture(session, capture_id, messages, metadata):
    from cv_bridge import CvBridge
    from washbot_sight.geometry.cloud_export import write_ply_ascii
    bridge = CvBridge()
    stem = '%04d_%s' % (capture_id,datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    files, errors = [], []
    metadata.update(capture_id=capture_id, host_save_time=datetime.now(timezone.utc).isoformat(),
                    files=files, errors=errors, point_units='m')
    for kind, message in messages.items():
        metadata[kind+'_stamp'] = stamp_ns(message)
        metadata[kind+'_frame_id'] = message.header.frame_id
        try:
            if kind == 'rgb':
                image = bridge.imgmsg_to_cv2(message,desired_encoding='bgr8')
                path=session/'rgb'/('rgb_'+stem+'.png'); write_png(path,image)
                metadata['rgb_shape'] = list(image.shape)
            elif kind == 'depth':
                image = bridge.imgmsg_to_cv2(message,desired_encoding='passthrough')
                extension = '.png' if image.dtype == np.uint16 else '.npy'
                path=session/'depth'/('depth_'+stem+extension)
                if extension == '.png': write_png(path,image)
                else:
                    with path.open('wb') as f: np.save(f,image)
                metadata['depth_encoding'] = message.encoding
            else:
                xyz, colors, colored = cloud_arrays(message)
                if not len(xyz): raise ValueError('cloud has no finite points')
                path=session/'pointcloud'/('cloud_'+stem+'.ply')
                temporary=path.with_suffix('.tmp')
                write_ply_ascii(temporary,xyz,colors); temporary.replace(path)
                metadata['point_count']=len(xyz); metadata['colored']=colored
                try:
                    thumb=path.with_name(path.stem+'_preview.png'); preview(thumb,xyz,colors)
                    files.append(str(thumb))
                except Exception as error: errors.append('preview only: '+str(error))
            files.append(str(path))
        except Exception as error:
            errors.append(kind+': '+str(error))
    metadata['success'] = all(any('/'+kind+'/' in f and not f.endswith('_preview.png') for f in files)
                              for kind in messages)
    destination=session/'metadata'/('capture_%04d.yaml'%capture_id)
    atomic_yaml(destination,metadata)
    return metadata
