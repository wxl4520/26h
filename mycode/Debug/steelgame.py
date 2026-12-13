# -*- coding: utf-8 -*-
'''
Script: deploy_det_video.py
脚本名称：deploy_det_video.py

Description:
    This script runs a real-time object detection application on an embedded device.
    It uses a pipeline to capture video frames, performs inference using a pre-trained Kmodel,
    and displays the detection results (bounding boxes, class labels) on screen.

    The model configuration is loaded from the Canaan online training platform via a JSON config file.

脚本说明：
    本脚本在嵌入式设备上运行实时目标检测应用。它通过捕获视频帧，使用预训练的 Kmodel 进行推理，并在屏幕上显示检测结果（边界框、类别标签）。

    模型配置文件通过 Canaan 在线训练平台从 JSON 文件加载。

Author: Canaan Developer
作者：Canaan 开发者
'''


import os, gc
from libs.PlatTasks import DetectionApp
from libs.PipeLine import PipeLine
from libs.Utils import *
from machine import UART
from machine import FPIOA

# Set display mode: options are 'hdmi', 'lcd', 'lt9611', 'st7701', 'hx8399'
# 'hdmi' defaults to 'lt9611' (1920x1080); 'lcd' defaults to 'st7701' (800x480)
display_mode = "lcd"

# Define the input size for the RGB888P video frames
rgb888p_size = [1280, 720]

# Set root directory path for model and config
root_path = "/sdcard/mp_deployment_source/"

# Load deployment configuration
deploy_conf = read_json(root_path + "/deploy_config.json")
kmodel_path = root_path + deploy_conf["kmodel_path"]              # KModel path
labels = deploy_conf["categories"]                                # Label list
confidence_threshold = deploy_conf["confidence_threshold"]        # Confidence threshold
nms_threshold = deploy_conf["nms_threshold"]                      # NMS threshold
model_input_size = deploy_conf["img_size"]                        # Model input size
nms_option = deploy_conf["nms_option"]                            # NMS strategy
model_type = deploy_conf["model_type"]                            # Detection model type
anchors = []
if model_type == "AnchorBaseDet":
    anchors = deploy_conf["anchors"][0] + deploy_conf["anchors"][1] + deploy_conf["anchors"][2]

# Inference configuration
inference_mode = "video"                                          # Inference mode: 'video'
debug_mode = 0                                                    # Debug mode flag

# Create and initialize the video/display pipeline
pl = PipeLine(rgb888p_size=rgb888p_size, display_mode=display_mode)
pl.create()
display_size = pl.get_display_size()

# 初始化串口 UART2 (TX=引脚11, RX=引脚12, 波特率115200)
fpioa = FPIOA()
fpioa.set_function(11, FPIOA.UART2_TXD)
fpioa.set_function(12, FPIOA.UART2_RXD)
uart = UART(UART.UART2, baudrate=115200, bits=UART.EIGHTBITS, parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE)

def send_center_x(cx):
    """通过串口发送钢珠中心 x 坐标。
    帧格式(5字节)：[0xAA(帧头), cx_H, cx_L, checksum, 0xBB(帧尾)]
    cx 为显示坐标系下的像素值，大端16位。
    checksum = (cx_H + cx_L) & 0xFF
    """
    cx &= 0xFFFF
    cx_h = (cx >> 8) & 0xFF
    cx_l = cx & 0xFF
    checksum = (cx_h + cx_l) & 0xFF
    frame = bytes([0xAA, cx_h, cx_l, checksum, 0xBB])
    uart.write(frame)

# ---- 钢珠轨迹跟踪与丢失预测 ----
HISTORY_LEN = 5          # 用于预测的历史帧数
MAX_PREDICT = 10         # 连续丢失时最多预测多少帧，超过则认为目标真正消失
history = []             # 最近若干帧的中心坐标 [(cx, cy), ...]
miss_count = 0           # 连续未检测到的帧数

def predict_next(hist):
    """根据历史坐标做线性外推，预测下一帧中心坐标 (cx, cy)。
    用最近相邻帧的平均速度做匀速预测；历史不足则返回最后一个点。
    """
    if len(hist) < 2:
        return hist[-1]
    # 平均速度 = (最后一点 - 第一点) / 间隔数
    vx = (hist[-1][0] - hist[0][0]) / (len(hist) - 1)
    vy = (hist[-1][1] - hist[0][1]) / (len(hist) - 1)
    nx = int(hist[-1][0] + vx)
    ny = int(hist[-1][1] + vy)
    return (nx, ny)

# Initialize object detection application
det_app = DetectionApp(inference_mode,kmodel_path,labels,model_input_size,anchors,model_type,confidence_threshold,nms_threshold,rgb888p_size,display_size,debug_mode=debug_mode)

# Configure preprocessing for the model
det_app.config_preprocess()

# Main loop: capture, run inference, display results
while True:
    with ScopedTiming("total", 1):
        img = pl.get_frame()                          # Capture current frame
        img.lens_corr(1.8)
        res = det_app.run(img)                        # Run inference
        det_app.draw_result(pl.osd_img, res)          # Draw detection results

        # 只保留画面中间 60% (上下各裁掉 20%) 区域内的检测
        roi_top = display_size[1] * 20 // 100         # 有效区域上边界 y
        roi_bottom = display_size[1] * 80 // 100       # 有效区域下边界 y

        # boxes 坐标在模型输入坐标系(rgb888p_size)，需缩放到显示坐标系(display_size)
        scale_x = display_size[0] / rgb888p_size[0]
        scale_y = display_size[1] / rgb888p_size[1]

        # 从 ROI 内选出置信度最高的一个钢珠作为跟踪目标
        # res 结构: {'scores': [...], 'idx': [...], 'boxes': [[x1,y1,x2,y2], ...]}
        best_center = None                            # 本帧检测到的目标中心(显示坐标系) (cx, cy)
        if res and "boxes" in res and len(res["boxes"]) > 0:
            boxes = res["boxes"]
            scores = res["scores"]
            best_score = -1.0
            for i in range(len(boxes)):
                x1, y1, x2, y2 = int(boxes[i][0]), int(boxes[i][1]), int(boxes[i][2]), int(boxes[i][3])
                # 矩形中心缩放到显示坐标系
                cx = int((x1 + x2) / 2 * scale_x)
                cy = int((y1 + y2) / 2 * scale_y)
                if cy < roi_top or cy > roi_bottom:
                    continue                          # 中心不在中间 60% 区域，跳过
                if float(scores[i]) > best_score:
                    best_score = float(scores[i])
                    best_center = (cx, cy)

        if best_center is not None:
            # 检测到目标：用真实坐标，更新历史
            center_x, center_y = best_center
            miss_count = 0
            history.append(best_center)
            if len(history) > HISTORY_LEN:
                history.pop(0)
            send_center_x(center_x)
            print("center_x =", center_x, "(detected)")
            pl.osd_img.draw_circle(center_x, center_y, 5, color=(255, 0, 0), thickness=2, fill=True)
        elif history and miss_count < MAX_PREDICT:
            # 丢失目标：根据历史做预测
            miss_count += 1
            center_x, center_y = predict_next(history)
            center_x = max(0, min(center_x, display_size[0] - 1))   # 限制在画面范围内
            center_y = max(0, min(center_y, display_size[1] - 1))
            history.append((center_x, center_y))       # 预测值也入历史，保持速度连续
            if len(history) > HISTORY_LEN:
                history.pop(0)
            print("center_x =", center_x, "(prediction only, not sent)")
            # 预测点用黄色圆区分
            pl.osd_img.draw_circle(center_x, center_y, 5, color=(255, 255, 0), thickness=2, fill=True)
        else:
            # 长期丢失，认为目标消失，清空历史
            history = []
            miss_count = 0

        pl.show_image()                               # Show result on display
        gc.collect()                                  # Run garbage collection

# Cleanup: These lines will only run if the loop is interrupted (e.g., by an IDE break or external interruption)
det_app.deinit()                                      # De-initialize detection app
pl.destroy()                                          # Destroy pipeline instance



