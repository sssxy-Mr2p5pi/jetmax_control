"""Use the installed CPU runtime for two parallel YOLOv8 segmentation heads."""
from collections import OrderedDict
from types import SimpleNamespace
from pathlib import Path
import sys, json, hashlib, time, base64
from concurrent.futures import ThreadPoolExecutor
import numpy as np
import cv2
here=Path(__file__).parent.resolve()
if (here / 'ort').is_dir():
    sys.path.insert(0, str(here / 'ort'))
import onnxruntime as ort
from plugins.vision.jetmax_perception import fixed_wrist
from plugins.vision.jetmax_perception.fixed_wrist import StationDetector, PAD_LABELS, TASK_LABELS
from plugins.vision.jetmax_perception.station import observe
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
class Arr:
    def __init__(self,a):self.a=a
    def cpu(self):return self
    def numpy(self):return self.a
    def int(self):return self.a.astype(np.int32)
class Head:
    def __init__(self,k,spec,size,threads):
        f=here/'onnx'/(k+'.onnx')
        if sha(f)!=spec['sha256']:raise RuntimeError('bad ONNX model '+k)
        self.names=spec['names']
        self.size=size
        self.inverted=False
        self.k=k;self.pending=None
        options=ort.SessionOptions()
        options.intra_op_num_threads=threads;options.inter_op_num_threads=1
        for mode in ('intra','inter'):options.add_session_config_entry('session.'+mode+'_op.allow_spinning','0')
        self.rt=ort.InferenceSession(str(f),sess_options=options,providers=['CPUExecutionProvider'])
        self.last_ms=0.
    def predict(self,frame,conf,iou,**kwargs):
        if self.pending is not None:
            job=self.pending;self.pending=None
            return job.result()
        return self.run(frame,conf,iou)
    def run(self,frame,conf,iou):
        start=time.monotonic()
        h,w=frame.shape[:2]; s=self.size
        if (h,w)!=(480,640) or s%32:raise ValueError('bad frame or model shape')
        hh=int(s*.75); pad=(-hh)%32//2
        r=cv2.resize(frame,(s,hh),interpolation=cv2.INTER_LINEAR)
        if self.inverted:
            r=cv2.flip(r,-1)
        x=cv2.copyMakeBorder(r,pad,pad,0,0,cv2.BORDER_CONSTANT,value=(114,114,114))
        inp=cv2.dnn.blobFromImage(x,scalefactor=1/255.,swapRB=True)
        pred,proto=self.rt.run(None,{'images':inp})
        n=len(self.names);a=pred[0].T
        if a.shape[1]!=4+n+32 or proto.shape[1]!=32:raise ValueError('unsupported YOLO head')
        classes=a[:,4:4+n].argmax(1)
        scores=a[np.arange(len(a)),4+classes]
        ids=np.flatnonzero(scores>conf)
        xywh=a[ids,:4].copy()
        xywh[:,:2]-=xywh[:,2:]/2
        b=xywh.copy();b[:,:2]+=classes[ids,None]*7680
        keep=np.asarray(cv2.dnn.NMSBoxes(b.tolist(),scores[ids].tolist(),float(conf),float(iou)),dtype=int).reshape(-1)[:100]
        boxes=[];masks=[]
        for j in keep:
            i=ids[j]
            box=xywh[j].copy();box[2:]+=box[:2]
            box[1::2]-=pad;box*=w/s
            box[::2]=box[::2].clip(0,w);box[1::2]=box[1::2].clip(0,h)
            if box[2]<=box[0] or box[3]<=box[1]:continue
            H,W=proto.shape[-2:]
            logits=(a[i,4+n:]@proto[0].reshape(32,-1)).reshape(H,W)
            # Resize native logits after removing symmetric model letterboxing.
            top=int(round(pad/4-.1));bottom=int(round(pad/4+.1))
            mask=cv2.resize(logits[top:H-bottom],(w,h),interpolation=cv2.INTER_LINEAR)>0
            left,y,right,z=np.ceil(box).astype(int)
            mask[:y]=False;mask[z:]=False;mask[:,:left]=False;mask[:,right:]=False
            if not mask.any():continue
            if self.inverted:
                # xyxy are continuous half-open borders. Pixel centers use w-1-x/h-1-y.
                box=np.array([w-box[2],h-box[3],w-box[0],h-box[1]],dtype=box.dtype)
                mask=np.ascontiguousarray(mask[::-1,::-1])
            boxes.append(SimpleNamespace(cls=classes[i],conf=scores[i],xyxy=[Arr(box)]));masks.append(mask)
        self.last_ms=round((time.monotonic()-start)*1000,1)
        return [SimpleNamespace(boxes=boxes,names=self.names,masks=SimpleNamespace(data=Arr(np.asarray(masks))) if masks else None)]
class FastDetector(StationDetector):
    def __init__(self,p,size,threads):
        self.heads=[];self.previous={};self.cache=OrderedDict();self.device='cpu'
        self.max_track_gap_ns=p['max_frame_age_ms']*1_000_000
        self.spec=json.loads((here/'onnx/models.json').read_text())
        config=json.loads((here/'deploy/fixed_wrist/workstation.json').read_text())
        if (set(self.spec) != {'general', 'task'} or len(self.spec['task']['names']) != 7
                or set(self.spec['task']['names']) != (PAD_LABELS | TASK_LABELS)):
            raise ValueError('unexpected ONNX heads or task labels')
        # Use the weights belonging to the same plugin installation as the code.
        weights = Path(fixed_wrist.__file__).resolve().parent / 'models'
        for k in ('general','task'):
            spec=config[k];digest=sha(weights/spec['file'])
            if not digest==self.spec[k]['source']==spec['sha256']==p['model_hashes'][k]:raise RuntimeError(k+' source digest')
            self.heads.append((k,Head(k,self.spec[k],size if k=='general' else min(size,192),threads),digest,spec))
def load(p,size,threads):
    detector=FastDetector(p,size,threads)
    from plugins.vision.jetmax_perception.rgbd_health import task_camera_inverted
    # Both segmentation heads receive the same camera image. Head.run()
    # maps the upright predictions back onto the native depth pixels.
    inverted=task_camera_inverted(p)
    for _,head,_,_ in detector.heads:
        head.inverted=inverted
    pool=ThreadPoolExecutor(max_workers=2,thread_name_prefix='seg')
    def launch(frame):
        image=cv2.imdecode(np.frombuffer(base64.b64decode(frame['jpeg'],validate=True),np.uint8),cv2.IMREAD_COLOR)
        if image is None or image.shape!=(480,640,3):raise ValueError('invalid RGB')
        for k,h,_,spec in detector.heads:
            if h.pending is not None:raise RuntimeError('an inference is still pending')
            h.pending=pool.submit(h.run,image,spec['conf'],spec['iou'])
    def process(frame):
        result=detector.detect(frame)
        obs=observe(frame,result,{'fixed_wrist':p})
        obs['model_detections']=[{k:obj.get(k) for k in ('class_name','role','model','confidence','number')} for obj in result['objects']]
        obs.update(inference_backend='onnx-cpu',model_input_width=detector.heads[0][1].size,
                   onnx_sha256={k:v['sha256'] for k,v in detector.spec.items()},
                   input_widths={k:h.size for k,h,_,_ in detector.heads},
                   head_ms={k:h.last_ms for k,h,_,_ in detector.heads},detected=len(result['objects']))
        return obs
    def drain():
        for _,h,_,_ in detector.heads:
            if h.pending is not None:h.pending.result();h.pending=None
    process.detector=detector;process.launch=launch;process.drain=drain
    return process
