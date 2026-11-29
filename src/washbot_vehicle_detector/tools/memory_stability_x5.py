#!/usr/bin/env python3
"""Long BPU loop with discarded results and explicit Python GC snapshots."""
import argparse
import gc
import json
import os
import time
from pathlib import Path

import cv2
from washbot_vehicle_detector.detector import VehicleDetector


def rss_kib():
    return int(Path('/proc/self/statm').read_text().split()[1])*os.sysconf('SC_PAGE_SIZE')//1024


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--model',required=True)
    parser.add_argument('--image',required=True)
    parser.add_argument('--count',type=int,default=5000)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    image=cv2.imread(args.image)
    detector=VehicleDetector(model_path=args.model)
    for _ in range(100):
        detector.detect(image)
    gc.collect()
    rows=[{'iteration':0,'rss_after_gc_kib':rss_kib()}]
    start=time.monotonic()
    for i in range(args.count):
        detector.detect(image)
        if (i+1)%1000==0:
            before=rss_kib()
            collected=gc.collect()
            row={'iteration':i+1,'rss_before_gc_kib':before,'rss_after_gc_kib':rss_kib(),'python_collected':collected}
            rows.append(row)
            print(json.dumps(row),flush=True)
    result={'count':args.count,'seconds':time.monotonic()-start,'snapshots':rows,
            'rss_growth_kib':rows[-1]['rss_after_gc_kib']-rows[0]['rss_after_gc_kib']}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    main()
