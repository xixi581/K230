# bilibili搜索学不会电磁场看教程
# 第二课，摄像头这些参数都是什么意思
import time
import os
import sys

from media.sensor import *
from media.display import *
from media.media import *
from time import ticks_ms

sensor = None

try:
    print("camera_test")
    sensor = Sensor(width=1024,height=768)
    sensor.reset()

    # 鼠标悬停在函数上可以查看允许接收的参数
    sensor.set_framesize(width=1024,height=768)
    sensor.set_pixformat(Sensor.RGB565)

    Display.init(Display.LT9611, to_ide=True)
    # 初始化媒体管理器
    MediaManager.init()
    # 启动 sensor
    sensor.run()

    clock = time.clock()

    while True:
        clock.tick()
#        s = time.time()
        os.exitpoint()
        img = sensor.snapshot(chn=CAM_CHN_ID_0)

#        img.draw_string_advanced(100,100,100,"hello",color=(255,0,0))
#        img.draw_line(50,50,300,130,color=(0,0,255),thickness=20)
#        img.draw_rectangle(1000,50,300,200,color=(0,0,255),thickness=20,fill=False)
#        img.draw_keypoints([[960,540,200]],color=(255,0,255),thickness=4,fill=False,size=30)
#        img.draw_circle(640,640,50,color=(0,0,255),thickness=4,fill=False)
#        img.set_pixel(640,640,(255,255,0))
#        for i in range(1200,1250):
#            for j in range(700,750):
#                color=((i+j)%256,(i*j)%256,abs(i-j)%256)
#                img.set_pixel(i,j,color)

#        blobs = img.find_blobs([(28, 58, 4, 64, 0, 51)],False,(0,0,1024,768),\
#                               x_stride=5,y_stride=5,\
#                               pixels_threshold=3000,margin=True)
#        for blob in blobs:
#            img.draw_rectangle(blob.x(),blob.y(),blob.w(),blob.h(),color=(0,255,0),\
#                               thickness=6,fill=False)

        img_line = img.to_rgb565(copy=True)
        img_line.midpoint_pool(2,2)
        lines = img_line.find_line_segments((0,0,1024//2,768//2),15,15)
        for line in lines:
            if line.length()>200:
                img.draw_line(line.x1()*2,line.y1()*2,line.x2()*2,line.y2()*2,\
                              color=(0,255,0),thickness=4)

        img.draw_string_advanced(50,50,80,"fps:{}".format(clock.fps()),color=(255,0,0))
        img.compressed_for_ide()
        Display.show_image(img)
       # print("fps:{}".format(clock.fps()))
#        print(s)

except KeyboardInterrupt as e:
    print("用户停止: ", e)
except BaseException as e:
    print(f"异常: {e}")
finally:
    if isinstance(sensor, Sensor):
        sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()
