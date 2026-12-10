"""Resizable camera viewport. Zoom and pan in image coordinates."""
import tkinter as tk
from PIL import Image, ImageTk


class CameraZoom(tk.Canvas):
    def __init__(self, master):
        super().__init__(master, width=800, height=480, background='#17191b', highlightthickness=0)
        self.image = None
        self.photo = None
        self.zoom = 1.
        self.cx = self.cy = .5
        self.anchor = None
        self.item = self.create_image(0, 0, anchor='nw')
        self.bind('<Configure>', lambda _: self.draw())
        self.bind('<Button-4>', lambda e: self.magnify(1.25, e.x, e.y))
        self.bind('<Button-5>', lambda e: self.magnify(.8, e.x, e.y))
        self.bind('<MouseWheel>', lambda e: self.magnify(1.25 if e.delta > 0 else .8, e.x, e.y))
        self.bind('<Double-Button-1>', lambda _: self.fit())
        self.bind('<ButtonPress-1>', self.press)
        self.bind('<B1-Motion>', self.pan)

    def set_image(self, image):
        self.image = image
        self.draw()

    def fit(self):
        self.zoom = 1.
        self.cx = self.cy = .5
        self.draw()

    def geometry_for_image(self):
        w,h = self.image.size
        cw,ch = max(1,self.winfo_width()), max(1,self.winfo_height())
        scale = min(cw/w, ch/h)*self.zoom
        visible_w, visible_h = min(w,cw/scale), min(h,ch/scale)
        left = min(max(self.cx*w-visible_w/2,0),w-visible_w)
        top = min(max(self.cy*h-visible_h/2,0),h-visible_h)
        self.cx, self.cy = (left+visible_w/2)/w,(top+visible_h/2)/h
        return scale,left,top,visible_w,visible_h,(cw-visible_w*scale)/2,(ch-visible_h*scale)/2

    def draw(self):
        if self.image is None or self.winfo_width() < 2:
            return
        scale,x,y,w,h,dx,dy = self.geometry_for_image()
        size = (max(1,round(w*scale)),max(1,round(h*scale)))
        view = self.image.resize(size, Image.Resampling.BILINEAR,
                                 box=(x,y,min(self.image.width,x+w),min(self.image.height,y+h)))
        self.photo = ImageTk.PhotoImage(view)
        self.coords(self.item,dx,dy)
        self.itemconfigure(self.item,image=self.photo)

    def magnify(self, factor, x=None, y=None):
        if self.image is None:
            return
        if x is None:
            x,y = self.winfo_width()/2,self.winfo_height()/2
        scale,left,top,_,_,dx,dy = self.geometry_for_image()
        ix,iy = left+(x-dx)/scale,top+(y-dy)/scale
        old = self.zoom
        self.zoom = min(12.,max(1.,old*factor))
        newscale = scale*self.zoom/old
        self.cx = (ix-(x-self.winfo_width()/2)/newscale)/self.image.width
        self.cy = (iy-(y-self.winfo_height()/2)/newscale)/self.image.height
        self.draw()

    def press(self,event):
        self.anchor = (event.x,event.y)

    def pan(self,event):
        if self.anchor is None or self.image is None:
            return
        scale = self.geometry_for_image()[0]
        self.cx -= (event.x-self.anchor[0])/(scale*self.image.width)
        self.cy -= (event.y-self.anchor[1])/(scale*self.image.height)
        self.anchor = (event.x,event.y)
        self.draw()


def controls(parent, view):
    bar = tk.Frame(parent)
    for label,command in [('缩小',lambda: view.magnify(.8)),('放大',lambda: view.magnify(1.25)),
                          ('适应窗口',view.fit)]:
        tk.Button(bar,text=label,command=command).pack(side='left')
    win = parent.winfo_toplevel()
    def fullscreen(*_):
        win.attributes('-fullscreen',not bool(win.attributes('-fullscreen')))
    tk.Button(bar,text='全屏 F11',command=fullscreen).pack(side='left')
    win.bind('<F11>',fullscreen)
    win.bind('<Escape>',lambda _:win.attributes('-fullscreen',False))
    return bar
