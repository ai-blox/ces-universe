import cv2, numpy as np, time
h,w=480,640
a=np.random.randint(0,255,(h*2,w),np.uint8); a[:h]=cv2.GaussianBlur(a[:h],(31,31),0)
def t(f,n=50):
    f(); t0=time.perf_counter()
    for _ in range(n): f()
    return (time.perf_counter()-t0)/n*1000
def conv():
    y=np.empty((h,w,2),np.uint8); y[...,0]=a[:h]; y[...,1]=a[h:]; return cv2.cvtColor(y,cv2.COLOR_YUV2BGR_YUY2)
bgr=conv()
print("cv2 threads", cv2.getNumThreads())
print("nv16->bgr %.1f ms"%t(conv))
print("imencode q75 %.1f ms"%t(lambda: cv2.imencode(".jpg",bgr,[cv2.IMWRITE_JPEG_QUALITY,75])))
try:
    import simplejpeg; print("simplejpeg yuv? ", hasattr(simplejpeg,"encode_jpeg_yuv_planes"))
    print("simplejpeg bgr %.1f ms"%t(lambda: simplejpeg.encode_jpeg(bgr,75,"BGR")))
    y=a[:h]; uv=a[h:].reshape(h,w//2,2); u=np.ascontiguousarray(uv[...,0]); v=np.ascontiguousarray(uv[...,1])
    print("simplejpeg yuv422 planes %.1f ms"%t(lambda: simplejpeg.encode_jpeg_yuv_planes(y,u,v,75)))
except Exception as e: print("simplejpeg:", e)
try:
    import turbojpeg; print("turbojpeg present")
except Exception as e: print("turbojpeg:", e)
