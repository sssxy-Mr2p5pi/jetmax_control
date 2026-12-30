"""Pixel-exact lookup of calibrated rays and small-mask depth support in the preview process."""
import cv2,numpy as np
from plugins.vision.jetmax_perception import measure,scene
def install(calib):
    hh,ww=calib['height'],calib['width']
    v,u=np.indices((hh,ww))
    original=measure.rays
    table=original(np.column_stack((u.ravel(),v.ravel())),calib).reshape(hh,ww,3)
    def lookup(uv,k):
        if k!=calib or uv.dtype.kind not in 'iu':return original(uv,k)
        return table[uv[:,1],uv[:,0]]
    def crop(row,depth,intr,transform,profile):
        if depth.shape!=(intr['height'],intr['width']):raise ValueError('unpaired_depth')
        mask=measure.decode_mask(row,depth.shape)
        x,y,w,h=cv2.boundingRect(mask.view(np.uint8))
        if not w or not h:raise ValueError('depth_support_insufficient')
        radius=profile.get('mask_erode_px',2)
        kernel=np.ones((2*radius+1,2*radius+1),np.uint8)
        inside=cv2.erode(mask[y:y+h,x:x+w].view(np.uint8),kernel,borderType=cv2.BORDER_CONSTANT,borderValue=0).astype(bool)
        z=depth[y:y+h,x:x+w]
        v,u=np.nonzero(inside & np.isfinite(z) & (z>=.04) & (z<=1.0))
        minimum=max(12,.25*inside.sum())
        if len(u)<minimum:raise ValueError('depth_support_insufficient')
        z=z[v,u]-profile.get('depth_bias_m',0.)
        median=np.median(z);mad=np.median(np.abs(z-median))
        band=max(3*1.4826*mad,profile.get('surface_error_m') or .003)
        keep=(z>0)&(np.abs(z-median)<=band)
        if keep.sum()<minimum:raise ValueError('depth_support_insufficient')
        uv=np.column_stack((u[keep]+x,v[keep]+y))
        optical=lookup(uv,intr)*z[keep,None]
        t=measure.matrix(transform)
        return optical@t[:3,:3].T+t[:3,3],uv
    scene.rays=lookup
    scene.depth_points=crop
