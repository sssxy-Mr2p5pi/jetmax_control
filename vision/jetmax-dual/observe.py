"""JetMax observation adapter. Subscriptions and local observation files only. No action clients."""
import argparse,base64,hashlib,json,os,sys,time,threading,uuid
from pathlib import Path
from collections import deque
import cv2,numpy as np,rclpy
from sensor_msgs.msg import Image

from rclpy.qos import qos_profile_sensor_data
from gemini.nano_bridge import NanoCapture,stamp
from gemini.gemini_registration import FactoryRegistration
from plugins.vision.jetmax_perception.bridge import accept,boot_id
from plugins.vision.jetmax_perception.rgbd_health import RGB_DEPTH_PAIR_NS, feedback_pair
from plugins.control.jetmax_basic_actions.motion.kinematics import JOINT_NAMES
from plugins.control.jetmax_basic_actions.motion.planner import Planner
from plugins.control.jetmax_basic_actions.motion import active_cameras


BASE=Path(__file__).resolve().parent
PROFILE=Path('data/profiles/default/jetmax_real.json')
STATUS=Path('evidence/last.json')
RGB='/camera2/color/image_raw/compressed'
DEPTH='/camera2/depth/image_raw'

def read(p):return json.loads(Path(p).read_bytes())
def write(p,v):
    tmp=p.with_suffix('.tmp')
    tmp.write_text(json.dumps(v,allow_nan=False,ensure_ascii=False))
    tmp.replace(p)
def digest(f):return hashlib.sha256(Path(f).read_bytes()).hexdigest()
def guards(p):
    if p['mode'] not in ('observe','commissioned'): raise RuntimeError('unknown_wrist_mode')
    if p['mode']=='observe':
        if p['capture_timing_verified'] is not False: raise RuntimeError('observe_only')
        try: Planner(p)
        except ValueError as e:
            if str(e)!='exposure_time_unverified':raise
        else:raise RuntimeError('unexpected planner permission')
    else:
        if p['capture_timing_verified'] is not True: raise RuntimeError('commissioned_timing_unverified')
        Planner(p)
    cfg=read('data/profiles/default/plugins_state.json')['enabled_plugins']
    if not (cfg.get('worldstate') and cfg.get('jetmax_perception')):raise RuntimeError('sensor plugins inactive')
    if read('data/plugins/vision/jetmax_perception/config.json')['source_mode']!='onboard':raise RuntimeError('wrong camera source')
    if p['mode']=='observe':
        for k in ('jetmax_joint','jetmax_basic_actions','jetmax_navigation'):
            folder=Path('data/plugins/control')/k
            config=read(folder/'config.json')
            for port in read(folder/'plugin.json')['ros2']['ports']:
                if port['direction']!='subscribe' and config['ros2']['bindings'][port['id']]['enabled']:raise RuntimeError('actuation port enabled')
        if read('data/plugins/control/jetmax_navigation/config.json')['enabled']: raise RuntimeError('navigation enabled')
        if read('data/plugins/control/jetmax_joint/config.json')['joint_control']['enabled'] or read('data/plugins/control/jetmax_basic_actions/config.json')['enabled']:
            raise RuntimeError('control configured')
class Cameras(NanoCapture):
    def __init__(self,node,p,driver):
        super().__init__(node,dict(p,base_rgb_topic=RGB,aligned_depth_topic=None),driver)
        self.native=deque(maxlen=8)
        node.create_subscription(Image,DEPTH,self.on_native,qos_profile_sensor_data)
    def on_native(self,msg):
        if (msg.encoding!='16UC1' or msg.width!=640 or msg.height!=480 or msg.step!=1280
           or msg.header.frame_id!='gemini305_depth_optical_frame' or len(msg.data)!=614400):return
        with self.lock:
            self.native.append((stamp(msg.header.stamp),msg))
            self.lock.notify_all()
    def current(self,frame,states):
        # Inference can outlive a camera restart, a new driver session or a
        # movement. Drop that result instead of publishing obsolete geometry.
        with self.lock:
            if self.epochs.get('camera1')!=frame['identity']['source_epoch']:
                return False
            for name in (*JOINT_NAMES,'gripper'):
                joint=self.latest_joint_state.get(name)
                if (joint is None or joint.phase!='idle' or joint.error
                        or joint.session_id!=frame['driver']
                        or joint.write_finished_ns!=states[name]['write_ns']):
                    return False
        return True

    def synchronized(self,last,cal):
        # Software pairing only. The original sensor timestamps are retained.
        end=time.monotonic()+60
        report=0.0
        held,since=None,0.0
        while rclpy.ok() and time.monotonic()<end:
            note=None
            with self.lock:
                if not self.native:
                    note=('no_depth_frame',dict(colors=len(self.colors.get('camera1',()))))
                else:
                    for wall,mono,jpeg,head,epoch in reversed(self.colors.get('camera1',())):
                        if wall<=last or head!='gemini305_color_optical_frame':continue
                        if not 0<=time.monotonic_ns()-mono<65_000_000:continue
                        dtime,d=min(self.native,key=lambda it:abs(it[0]-wall))
                        if dtime<=0 or abs(dtime-wall)>RGB_DEPTH_PAIR_NS:continue
                        if sum(abs(t-wall)==abs(dtime-wall) for t,_ in self.native)!=1:continue
                        # Expire the pair at its older sample, retaining the
                        # existing 20 ms margin and the original timestamps.
                        captured_ns=mono-20_000_000-max(0,wall-dtime)
                        raw,grip,unwritten=None,None,False
                        session=getattr(self.latest_joint_state.get('arm_base'),'session_id',None)
                        if not session:continue
                        states={k:dict(phase=v.phase,write_ns=v.write_finished_ns,session=v.session_id,err=v.error)
                                for k,v in self.latest_joint_state.items()}
                        if set(states)!={*JOINT_NAMES,'gripper'} or any(
                                v['session']!=session or v['phase']!='idle' or v['err'] for v in states.values()):
                            # Joints that are moving or latched in error (a servo that
                            # stopped short of its target, for example) make every frame
                            # unusable for motion. Name the reason in the journal instead
                            # of spinning silently until the timeout.
                            note=('joint_not_ready',dict(joints={k:dict(phase=v['phase'],error=v['err']) for k,v in states.items()}))
                            continue
                        ident=dict(camera_id='camera1',source_epoch=epoch,stream_id=head,frame_id=str(wall))
                        frame=dict(identity=ident,device=cal['serial'],origin='nano',boot=self.boot,
                            sha256=hashlib.sha256(jpeg).hexdigest(),jpeg=base64.b64encode(jpeg).decode(),
                            captured_ns=captured_ns,raw=raw,driver=session,exposure_pwm_deg=grip,
                            exposure_pwm_unwritten=unwritten,validated_exposure=False,intrinsics=cal['color'],
                            depth_key=ident,rgb_wall_ns=wall,depth_wall_ns=dtime)
                        return frame,d,states
                    if note is None:
                        note=('no_fresh_color_pair',dict(colors=len(self.colors.get('camera1',())),depth=len(self.native)))
                self.lock.wait(.04)
            if note is not None:
                now=time.monotonic()
                if note[0]!=held:
                    held,since=note[0],now
                # Only a wait that outlives a normal frame gap is worth a journal
                # line; a short wait between frames is ordinary operation.
                if now-since>=2.0 and now>=report:
                    report=now+5.0
                    print(json.dumps(dict(event='waiting',reason=note[0],waited_s=round(now-since,1),**note[1])),flush=True)
            else:
                held=None
        raise TimeoutError('no fresh unambiguous color/depth and idle joint feedback')
def main():
    os.chdir(BASE)
    args=argparse.ArgumentParser()
    args.add_argument('--frames',type=int,default=0)
    args.add_argument('--geometry-only',action='store_true')
    args.add_argument('--period',type=float,default=1.6)
    args.add_argument('--width',type=int,default=192)
    args.add_argument('--threads',type=int,default=2)
    args.add_argument('--bench',action='store_true')
    args=args.parse_args()
    p=read(PROFILE)['fixed_wrist']
    guards(p)
    cal=read('evidence/factory.json')
    if cal['serial']!=p['camera_serial']:
        raise ValueError('camera serial changed')
    driver=Path(os.environ['DRIVER_CONFIG'])
    dh=digest(driver)
    cv2.setNumThreads(1)
    if args.geometry_only:
        from plugins.vision.jetmax_perception.station import observe
        def process(frame):
            return observe(frame,dict(identity=frame['identity'],sha256=frame['sha256'],objects=[],models={}),{'fixed_wrist':p})
    elif args.width:
        from fast_heads import load
        process=load(p,args.width,args.threads)
        import preview_geometry
        preview_geometry.install(cal['color'])
    else:
        raise RuntimeError('use ONNX CPU for this deployment')
    reg=FactoryRegistration()
    rclpy.init()
    node=rclpy.create_node('jetmax_six_rgbd',start_parameter_services=False,enable_rosout=False)
    cap=Cameras(node,p,driver)

    thread=threading.Thread(target=rclpy.spin,args=(node,),daemon=True)
    thread.start()
    last=count=0
    try:
        while rclpy.ok() and (not args.frames or count<args.frames):
            start=time.monotonic()
            if read(PROFILE)['fixed_wrist']!=p:raise RuntimeError('profile changed')
            guards(p)
            try:
                frame,d,states=cap.synchronized(last,cal)
            except TimeoutError:
                # Joints moving or sensor gap: keep the observer alive and retry.
                time.sleep(.2)
                continue
            last=frame['rgb_wall_ns']
            if len(node.get_publishers_info_by_topic(DEPTH))!=1 or len(node.get_publishers_info_by_topic(RGB))!=1: raise RuntimeError('source ambiguity')
            if args.bench:
                for _,h,_,_ in process.detector.heads:h.size=[256,224,192,160][min(count//4,3)]
            if hasattr(process,'launch'):process.launch(frame)
            native=np.frombuffer(d.data,dtype='>u2' if d.is_bigendian else '<u2').reshape(480,640)
            z=reg(native,1.,cal['depth'],cal['color'],cal['rot'],cal['translation_mm'])
            mm=np.zeros(z.shape,np.uint16);m=np.isfinite(z)&(z>0)&(z<65)
            mm[m]=np.rint(z[m]*1000).astype(np.uint16)
            ok,png=cv2.imencode('.png',mm)
            if not ok:raise RuntimeError('png')
            frame['depth_png_mm']=base64.b64encode(png).decode()
            with cap.lock:
                raw,session=cap.pose(last)
                if raw is None:
                    cap.lock.wait_for(lambda:cap.pose(last)[0] is not None,timeout=.10)
                    raw,session=cap.pose(last)
                grip,unwritten=cap.exposure_pwm(last,session)
                if raw is None or session!=frame['driver'] or cap.epochs.get('camera1')!=frame['identity']['source_epoch']:
                    if hasattr(process,'drain'):process.drain()
                    continue
                frame.update(raw=raw,exposure_pwm_deg=grip,exposure_pwm_unwritten=unwritten)
                later=max(last,frame['depth_wall_ns'])
                cap.lock.wait_for(lambda: cap.pose(later)[0] is not None and cap.gripper
                                  and cap.gripper[-1][0]>=later,timeout=.085)
                paired=(feedback_pair(cap,frame,p) and dh==p['driver_config_sha256']
                        and abs(time.time_ns()-time.monotonic_ns()-cap.offset)<=5_000_000
                        and cap.epochs.get('camera1')==frame['identity']['source_epoch'])
            verified=bool(p.get('capture_timing_verified') is True
                and frame['identity']['stream_id']==p['base_header_frame']
                and paired
                and (len(active_cameras(p))==2 or grip is not None or unwritten))
            frame['validated_exposure']=verified
            t0=time.monotonic()
            if count==2 and args.bench:
                import cProfile,pstats
                profiler=cProfile.Profile();profiler.enable()
            reply=process(frame)
            if count==2 and args.bench:
                profiler.disable()
                with open('evidence/methods.txt','w') as log:pstats.Stats(profiler,stream=log).strip_dirs().sort_stats('tottime').print_stats(22)
            infer=round((time.monotonic()-t0)*1000,1)
            if not args.geometry_only and reply['models']!=p['model_hashes']:raise RuntimeError('model mismatch')
            age=(time.monotonic_ns()-frame['captured_ns'])/1e6
            blocked=[k for k,v in zip(JOINT_NAMES,frame['raw']) if not p['driver_limits'][k][0]<=v<=p['driver_limits'][k][1]]
            fresh=0<=age<=p['max_frame_age_ms'] and cap.current(frame,states)
            pair=dict(rgb_ns=last,depth_ns=frame['depth_wall_ns'],skew_ms=round((frame['depth_wall_ns']-last)/1e6,3),
                      pairing='software_nearest_unverified',feedback_paired=paired,
                      depth_valid_fraction=round(float(m.mean()),4))
            motion=bool(p['mode']=='commissioned' and verified and fresh and not blocked
                        and not reply.get('reasons') and not reply.get('preview_evidence')
                        and not reply.get('observation_only') and not args.geometry_only and not args.bench)
            reply.update(pair=pair,observation_only=not motion,motion_ready=motion)
            if fresh and not args.geometry_only and not args.bench:
                accept(Path('data/fixed_wrist'),frame,reply)
                age=(time.monotonic_ns()-frame['captured_ns'])/1e6
                fresh=0<=age<=p['max_frame_age_ms']
                motion=motion and fresh
            row=dict(seq=count+1,boot=frame['boot'],captured_ns=frame['captured_ns'],pair=pair,frame_id=str(last),
                age_ms=round(age,2),fresh_at_publication=fresh,max_age_ms=p['max_frame_age_ms'],compute_ms=infer,
                models=reply['models'],head_ms=reply.get('head_ms'),width=reply.get('model_input_width'),input_widths=reply.get('input_widths'),detected=reply.get('detected'),raw=frame['raw'],joint_states=states,driver_config_match=dh==p['driver_config_sha256'],
                outside_candidate_limits=blocked,validated_exposure=verified,motion_ready=motion,mode=p['mode'],
                status=('geometry_only' if args.geometry_only else 'stale' if not fresh
                        else 'unusable' if reply.get('reasons') else 'observed'),
                image_quality=reply.get('image_quality'),
                camera2_seen=bool(cap.colors.get('camera2')),reasons=reply.get('reasons',[]),
                objects=[{k:v for k,v in obj.items() if k in ('number','model','color','class_name','center_m','projected_width_m','geometry_error','confidence','bbox_xyxy','alternatives','pad_contact','height_m')} for obj in reply['objects']])
            if not fresh:row["objects"]=[]
            row['model_detections']=reply.get('model_detections',[])
            row['onnx_sha256']=reply.get('onnx_sha256',{})
            write(STATUS,row)
            if args.frames:
                with open('evidence/samples.jsonl','a') as out:out.write(json.dumps(row,allow_nan=False)+'\n')
            # Diagnostic output never advertises expired coordinates as a valid live scene.
            if not fresh or args.geometry_only:row['objects']=[]

            count+=1
            if count<=6 or count%30==0 or args.frames:
                print(json.dumps({**{k:row[k] for k in ('seq','status','age_ms','compute_ms','width','head_ms','detected','reasons')},'skew':pair['skew_ms'],'depth':pair['depth_valid_fraction'],'n':len(row['objects']),'heads':list(reply['models'])}),flush=True)
            # A diagnostic frame must not be scheduled after its own expiry.
            # Preserve the requested sampling cadence for finite benchmarks.
            period = args.period
            if not args.frames and not args.bench:
                period = min(period, p['max_frame_age_ms'] / 2000.)
            time.sleep(max(0,period-(time.monotonic()-start)))
    finally:
        if rclpy.ok():rclpy.shutdown()
        thread.join(2);node.destroy_node()
if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:pass
