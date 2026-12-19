import cv2 as cv
import numpy as np
import tkinter as tk
from PIL import Image,ImageTk
def detect(img):
    hsv=cv.cvtColor(img,cv.COLOR_BGR2HSV)
    mask=cv.inRange(hsv,(0,110,65),(10,255,255)) | cv.inRange(hsv,(170,110,65),(179,255,255))
    contours,_=cv.findContours(mask,cv.RETR_EXTERNAL,cv.CHAIN_APPROX_SIMPLE)
    if not contours:return
    obj=max(contours,key=cv.contourArea)
    if cv.contourArea(obj)<500:return
    x,y,w,h=cv.boundingRect(obj)
    cv.rectangle(img,(x,y),(x+w,y+h),(80,255,120),2)
    return x+w//2,y+h//2

if __name__=='__main__':
    w=tk.Tk()
    w.title('红色物体定位 · 仅预览，不连接机械臂')
    camera=cv.VideoCapture(0,cv.CAP_DSHOW)
    label=tk.Label(w)
    label.pack()
    note=tk.Label(w,font=('Microsoft YaHei UI',12))
    note.pack(pady=10)
    def update():
        ok,img=camera.read()
        if not ok:
            note.config(text='没有获得画面，请检查摄像头权限和占用')
            return
        point=detect(img)
        label.img=ImageTk.PhotoImage(Image.fromarray(cv.cvtColor(img,cv.COLOR_BGR2RGB)))
        label.config(image=label.img)
        note.config(text=f'红色区域中心（像素） {point}' if point else '未发现明显红色区域')
        w.after(40,update)
    try:
        update()
        w.mainloop()
    finally:camera.release()
