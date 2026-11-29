"""Common-floor projection replay, analytic fixtures only (not calibration)."""
import json
import math
from pathlib import Path
import sys
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
sys.path[:0]=[str(ROOT/'src/washbot_debug_control'),str(ROOT/'src/washbot_mapping')]
from washbot_debug_control.dual_bay import simulation_calibration
from washbot_debug_control.dual_bay_core import quaternion_matrix,CameraFrames


def common_floor_replay():
    config=simulation_calibration({})
    points=np.array([(x,y,0.) for x in np.arange(-1.,1.01,.2) for y in np.arange(3.,5.01,.2)])
    k=np.array([300.,300.,320.,200.]);projected={};results={}
    rng=np.random.default_rng(6)
    for name,ext in config['camera_poses'].items():
        r=quaternion_matrix(ext['quaternion']);t=np.array(ext['translation'])
        optical=(points-t)@r
        uv=np.round(optical[:,:2]/optical[:,2,None]*k[:2]+k[2:])
        assert np.all((uv[:,0]>=0)&(uv[:,0]<640)&(uv[:,1]>=0)&(uv[:,1]<400))
        z=optical[:,2]+rng.normal(0,.002,len(points))
        recovered_optical=np.column_stack([(uv[:,0]-k[2])*z/k[0],(uv[:,1]-k[3])*z/k[1],z])
        recovered=recovered_optical@r.T+t;projected[name]=recovered
        error=np.linalg.norm(recovered-points,axis=1)
        results[name]=dict(points=len(points),rmse_m=float(np.sqrt(np.mean(error**2))),max_error_m=float(error.max()),floor_height_rmse_m=float(np.sqrt(np.mean(recovered[:,2]**2))),extrinsics=ext)
        assert error.max()<.025
    pair=np.linalg.norm(projected['LEVEL']-projected['DOWN'],axis=1)
    results['between_detents']=dict(rmse_m=float(np.sqrt(np.mean(pair**2))),max_error_m=float(pair.max()))
    # A LEVEL TF applied to DOWN frames must fail the common-plane check.
    wrong=recovered_optical@quaternion_matrix(config['camera_poses']['LEVEL']['quaternion']).T+config['camera_poses']['LEVEL']['translation']
    assert np.sqrt(np.mean(wrong[:,2]**2))>.5
    results['wrong_LEVEL_TF_on_DOWN_floor_rmse_m']=float(np.sqrt(np.mean(wrong[:,2]**2)))
    gate=CameraFrames(config['camera_poses'],2.);gate.request('DOWN',1_000_000_000)
    assert gate.stable(3_000_000_000,'DOWN','ACCEPTED_UNVERIFIED')
    assert not gate.accept([2_990_000_000]*3,gate.generation,3_100_000_000)
    assert gate.accept([3_050_000_000]*3,gate.generation,3_100_000_000)
    return dict(status='SOFTWARE_ANALYTIC_REPLAY_ONLY',physical=False,source='analytic_ground_plane + quantized_pixels + seeded_2mm_depth_noise',results=results,
                missing_physical_calibration=['LEVEL','DOWN'],mechanical_arrival='NOT_MEASURED',old_queued_frame_rejected=True)


def test_common_floor_replay():
    assert common_floor_replay()['old_queued_frame_rejected']


if __name__=='__main__':
    destination=Path(sys.argv[1]);destination.parent.mkdir(parents=True,exist_ok=True)
    destination.write_text(json.dumps(common_floor_replay(),indent=2))
