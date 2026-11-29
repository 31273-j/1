from pathlib import Path
import json,re,numpy as np
root=Path(__file__).resolve().parent.parent
info=json.loads((root/'config/rect_camera_info.json').read_text())
# DepthAI rectifies both stereo views into the right camera intrinsics.
k=info['right']['K']; w=info['right']['width'];h=info['right']['height']
for i in range(2):
 (root/f'config/cam{i}.yaml').write_text(f'''%YAML:1.0
model_type: PINHOLE
camera_name: oak_rect_{i}
image_width: {w}
image_height: {h}
distortion_parameters:
   k1: 0.0
   k2: 0.0
   p1: 0.0
   p2: 0.0
projection_parameters:
   fx: {k[0]}
   fy: {k[4]}
   cx: {k[2]}
   cy: {k[5]}
''')
s=(root/'catkin_ws/src/VINS-Fusion/config/euroc/euroc_stereo_imu_config.yaml').read_text()
s=re.sub(r'^imu:.*','imu: 0',s,flags=re.M)
s=s.replace('"/cam0/image_raw"','"/oak/left/image_rect"').replace('"/cam1/image_raw"','"/oak/right/image_rect"')
s=s.replace('cam0_mei.yaml','cam0.yaml').replace('cam1_mei.yaml','cam1.yaml')
s=re.sub(r'image_width:.*',f'image_width: {w}',s);s=re.sub(r'image_height:.*',f'image_height: {h}',s)
s=s.replace('"~/output/"',f'"{root}/output/"')
cal=json.loads((root/'config/oak_calibration.json').read_text())
left=dict(cal['cameraData'])[1]
baseline=np.linalg.norm(list(left['extrinsics']['translation'].values()))/100
for i in range(2):
 t=np.eye(4);t[0,3]=baseline*i
 block=f'body_T_cam{i}: !!opencv-matrix\n   rows: 4\n   cols: 4\n   dt: d\n   data: ['+', '.join(map(str,t.flatten()))+']'
 s=re.sub(rf'body_T_cam{i}: !!opencv-matrix.*?data: \[.*?\]',block,s,flags=re.S)
(root/'output').mkdir(exist_ok=True)
(root/'config/oak_stereo.yaml').write_text(s)
print('baseline',baseline)
