#!/usr/bin/env python3
"""Dedicated x86 FP32 timing/RSS comparison, separate from X5 measurements."""
import argparse
import json
import os
import platform
import resource
import sys
import time
from pathlib import Path


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--yolov5',type=Path,required=True)
    parser.add_argument('--weights',type=Path,required=True)
    parser.add_argument('--image',required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--threads',type=int,default=6)
    parser.add_argument('--repeat',type=int,default=200)
    args=parser.parse_args()
    args.output.parent.mkdir(parents=True,exist_ok=True)
    os.environ['YOLOv5_AUTOINSTALL']='false'
    os.environ['YOLOV5_CONFIG_DIR']=str(args.output.parent/'yolo_config')
    os.environ['MPLCONFIGDIR']=str(args.output.parent/'mpl_benchmark')
    sys.path.insert(0,str(args.yolov5.resolve()))
    sys.path.insert(0,str(Path(__file__).resolve().parent))
    import cv2
    import numpy as np
    import torch
    from model_pipeline import RawHeads,load_model
    from washbot_vehicle_detector.preprocessing import letterbox_bgr
    from washbot_vehicle_detector.postprocessing import decode_heads
    torch.set_num_threads(args.threads)
    cv2.setNumThreads(1)
    model,_=load_model(args.weights)
    raw=RawHeads(model.eval()).eval()
    nc=model.model[-1].nc
    image=cv2.imread(args.image)
    def once():
        t0=time.perf_counter()
        padded,g=letterbox_bgr(image,640)
        tensor=torch.from_numpy(np.ascontiguousarray(padded[:,:,::-1].transpose(2,0,1))).float()[None]/255.0
        t1=time.perf_counter()
        heads=[t.numpy() for t in raw(tensor)]
        t2=time.perf_counter()
        decode_heads(heads,640,g,.40,.45,num_classes=nc,vehicle_classes=(0,) if nc==1 else (2,5,7))
        t3=time.perf_counter()
        return [(t1-t0)*1000,(t2-t1)*1000,(t3-t2)*1000,(t3-t0)*1000]
    def rss():
        return int(Path('/proc/self/statm').read_text().split()[1])*os.sysconf('SC_PAGE_SIZE')//1024
    with torch.inference_mode():
        for _ in range(30): once()
        times=np.zeros((args.repeat,4),np.float64)
        rss0=rss();start=time.perf_counter();cpu=time.process_time()
        for i in range(args.repeat):times[i]=once()
        cpu=time.process_time()-cpu;wall=time.perf_counter()-start
    keys=['preprocess','fp32_forward','postprocess','end_to_end']
    report={'platform':platform.uname()._asdict(),'backend':'x86 CPU PyTorch FP32 (not X5)',
        'weights':str(args.weights),'threads':args.threads,'repeat':args.repeat,'input_size':640,
        'threshold':.40,'rss_after_warmup_kib':rss0,'rss_after_repeat_kib':rss(),
        'peak_rss_kib':resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        'cpu_percent_one_core':cpu/wall*100,
        'timing_ms':{k:{'mean':float(times[:,i].mean()),'p50':float(np.percentile(times[:,i],50)),
        'p95':float(np.percentile(times[:,i],95))} for i,k in enumerate(keys)}}
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2),flush=True)


if __name__=='__main__':main()
