#!/usr/bin/env python3
"""Use official quantized-ONNX simulation to isolate NV12 versus PTQ effects."""
import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np
from horizon_tc_ui import HB_ONNXRuntime

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from washbot_vehicle_detector.preprocessing import letterbox_bgr,bgr_to_nv12
from washbot_vehicle_detector.postprocessing import decode_heads


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--model',required=True)
    parser.add_argument('--images',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    cv2.setNumThreads(1)
    session=HB_ONNXRuntime(model_file=args.model,input_batch=1)
    print('input',session.input_names,session.input_shapes,session.input_types,flush=True)
    records=[]
    for path in sorted(args.images.glob('*.png')):
        padded,g=letterbox_bgr(cv2.imread(str(path)),640)
        packed=bgr_to_nv12(padded)
        y=packed[:640*640].reshape(640,640)
        uv=packed[640*640:].reshape(320,320,2).repeat(2,axis=0).repeat(2,axis=1)
        limited=np.concatenate([y[:,:,None],uv],axis=2).astype(np.float32)
        full=limited.copy()
        full[:,:,0]=(full[:,:,0]-16)*255/219
        full[:,:,1:]=(full[:,:,1:]-128)*255/224+128
        ideal=cv2.cvtColor(padded,cv2.COLOR_BGR2YCrCb)[:,:,[0,2,1]]
        for mode,array in [('limited_nv12',limited),('full_nv12',full),('ideal_full_444',ideal)]:
            values=(np.clip(np.rint(array),0,255).astype(np.int16)-128).astype(np.int8)[None]
            heads=session.run(None,{session.input_names[0]:values})
            heads.sort(key=lambda h:-h.shape[1])
            result=decode_heads(heads,640,g,.35,.45)
            row={'image':path.name,'input':mode,'result':result,
                'max_objectness':float(max((1/(1+np.exp(-h.reshape(-1,6)[:,4]))).max() for h in heads))}
            records.append(row)
            print(json.dumps(row),flush=True)
    args.output.write_text(json.dumps(records,indent=2)+'\n')


if __name__=='__main__':
    main()
