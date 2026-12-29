import json, os, sys, glob
import numpy as np
from PIL import Image
import pyzed.sl as sl
DEMO = "/home/arghya/ihmc-repos/ihmc-object-pose-estimation-pipeline/object_pose_estimation/rigid_object_pose_estimation/object_pose_estimation/FoundationPose/FoundationPose/demo_data"
ROOTS = {"alex": "/opt/ihmc/LogData/UserFolders/ArghyaFolder/PoseEstimationPaperSVOs/20260415_143332_Alex001ArghyaDataset",
         "h1": "/opt/ihmc/LogData/UserFolders/ArghyaFolder/PoseEstimationPaperSVOs/20260429_160547_H1ArghyaDataset"}
H1 = {"storage_container_2", "trash_can_2", "trash_can_3"}
SZ = (192, 120)
def small(img): return np.asarray(img.convert('L').resize(SZ, Image.BILINEAR), dtype=np.float32)
seqs = sys.argv[1:] or sorted(os.listdir(DEMO))
for seq in seqs:
    imdir = os.path.join(DEMO, seq, "rgb" if os.path.isdir(os.path.join(DEMO, seq, "rgb")) else "image")
    files = sorted(os.listdir(imdir))
    refs = {k: small(Image.open(os.path.join(imdir, files[i]))) for k, i in (("first", 0), ("mid", len(files)//2), ("last", -1))}
    root = ROOTS["h1" if seq in H1 else "alex"]
    folder = seq.replace("trash_can_2", "trash_[Cc]an_2") if root == ROOTS["alex"] else seq
    cands = [p for p in sorted(glob.glob(f"{root}/{folder}/*/perception/*.svo2")) if 0 < os.path.getsize(p) < 1.5e9]
    best = []
    for p in cands:
        init = sl.InitParameters(); init.set_from_svo_file(p); init.svo_real_time_mode = False; init.depth_mode = sl.DEPTH_MODE.NONE
        cam = sl.Camera()
        if cam.open(init) != sl.ERROR_CODE.SUCCESS: continue
        n = cam.get_svo_number_of_frames()
        if n > 30000 and os.environ.get('ALLOW_LONG') != '1': cam.close(); continue
        mat = sl.Mat(); rt = sl.RuntimeParameters()
        res = {k: (1e18, -1) for k in refs}
        i = 0
        while cam.grab(rt) == sl.ERROR_CODE.SUCCESS:
            cam.retrieve_image(mat, sl.VIEW.LEFT)
            s = small(Image.fromarray(np.ascontiguousarray(mat.get_data()[:, :, 2::-1])))
            for k, r in refs.items():
                e = float(np.mean((s - r) ** 2))
                if e < res[k][0]: res[k] = (e, i)
            i += 1
            if all(v[0] < 3 for v in res.values()) and i > max(v[1] for v in res.values()) + 5: break
        cam.close()
        best.append(dict(seq=seq, svo=p, frames=n, **{f"{k}_frame": v[1] for k, v in res.items()}, **{f"{k}_mse": round(v[0], 1) for k, v in res.items()}))
        print(json.dumps(best[-1]), flush=True)
