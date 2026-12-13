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

BALL_TARGET_X = 655

def send_data(ball_x, ball_y):
    """发送钢珠坐标和相对目标点的有符号 dx。
    帧格式：[0xA5, x_H, x_L, y_H, y_L, dx_H, dx_L, 0x5B]
    x、y 和 dx 均按大端16位发送，dx 采用二进制补码。
    """
    dx = int(ball_x) - BALL_TARGET_X
    ball_x &= 0xFFFF
    ball_y &= 0xFFFF
    dx_u16 = dx & 0xFFFF
    frame = bytes([0xA5,
                   (ball_x >> 8) & 0xFF, ball_x & 0xFF,
                   (ball_y >> 8) & 0xFF, ball_y & 0xFF,
                   (dx_u16 >> 8) & 0xFF, dx_u16 & 0xFF,
                   0x5B])
    uart.write(frame)
    return dx

# 画面中心 x 坐标（显示坐标系）
screen_center_x = BALL_TARGET_X
screen_center_y = display_size[1] // 2

def draw_cross(osd, x, y, size=8, color=(255, 255, 255), thickness=1):
    """在 (x, y) 处画一个白色小十字。"""
    osd.draw_line(x - size, y, x + size, y, color=color, thickness=thickness)
    osd.draw_line(x, y - size, x, y + size, color=color, thickness=thickness)

# ---- 钢珠轨迹跟踪与滤波 ----
# 用 alpha-beta 滤波器(恒速模型)对坐标做平滑 + 速度估计：
#   - 抑制机身抖动带来的高频噪声(平滑)，让反馈给单片机的 x 更稳
#   - 短暂丢失时按估计速度外推预测，保持反馈连续
# 参数调优建议：
#   ALPHA 越大越跟手但抖动越明显；越小越平滑但滞后越大。
#   BETA  影响速度估计收敛，经验上取 ALPHA*ALPHA/(2-ALPHA) 附近较稳定。
#   若球速快、控制发飘 -> 调大 ALPHA；若抖动明显 -> 调小 ALPHA。
ALPHA = 0.45             # 位置增益 (0~1)
BETA  = 0.12             # 速度增益
MAX_PREDICT = 8          # 连续丢失时最多用预测填补多少帧
GATE_X = display_size[0] // 3   # 关联门限：检测点与预测 x 偏差超过此值视为干扰/误检
LEAD = 1.5               # 延迟补偿：输出提前量(单位=帧)。发给单片机的 x = 估计位置 + 速度*LEAD
                         #   用于抵消 曝光->推理->串口->执行 的闭环延迟。
                         #   控制滞后(总追在球后面) -> 调大；出现超调/来回震荡 -> 调小或置 0。
miss_count = 0           # 连续未检测到的帧数

class AlphaBeta:
    """一维 alpha-beta 滤波器(恒速模型)。"""
    def __init__(self, alpha, beta):
        self.alpha = alpha
        self.beta = beta
        self.x = None        # 滤波后位置
        self.v = 0.0         # 速度(像素/帧)

    def reset(self):
        self.x = None
        self.v = 0.0

    def predict(self):
        """返回下一帧的预测位置(不改变内部状态)；未初始化返回 None。"""
        if self.x is None:
            return None
        return self.x + self.v

    def output(self, lead=0.0):
        """带延迟补偿的输出：估计位置 + 速度*lead(帧)。用于发给单片机的坐标。"""
        if self.x is None:
            return None
        return self.x + self.v * lead

    def update(self, meas):
        """用测量值更新滤波器；meas 为 None 时仅按速度外推(用于丢失帧)。"""
        if self.x is None:
            if meas is not None:
                self.x = float(meas)
                self.v = 0.0
            return self.x
        px = self.x + self.v            # 先按速度预测
        if meas is None:
            self.x = px                 # 无测量，纯预测
            return self.x
        r = meas - px                   # 残差
        self.x = px + self.alpha * r
        self.v = self.v + self.beta * r
        return self.x

# x 用于反馈给单片机，y 仅用于显示/关联
fx = AlphaBeta(ALPHA, BETA)
fy = AlphaBeta(ALPHA, BETA)

# Initialize object detection application
det_app = DetectionApp(inference_mode,kmodel_path,labels,model_input_size,anchors,model_type,confidence_threshold,nms_threshold,rgb888p_size,display_size,debug_mode=debug_mode)

# Configure preprocessing for the model
det_app.config_preprocess()

# Main loop: capture, run inference, display results
while True:
    with ScopedTiming("total", 1):
        img = pl.get_frame()                          # Capture current frame
        res = det_app.run(img)                        # Run inference
        det_app.draw_result(pl.osd_img, res)          # Draw detection results

        # 只保留画面中间 60% (上下各裁掉 20%) 区域内的检测
        roi_top = display_size[1] * 20 // 100         # 有效区域上边界 y
        roi_bottom = display_size[1] * 80 // 100       # 有效区域下边界 y

        # boxes 坐标在模型输入坐标系(rgb888p_size)，需缩放到显示坐标系(display_size)
        scale_x = display_size[0] / rgb888p_size[0]
        scale_y = display_size[1] / rgb888p_size[1]

        # 从 ROI 内选出钢珠作为跟踪目标：
        #   - 跟踪未建立时按最高置信度选，快速抓住目标
        #   - 跟踪已建立时按"离预测 x 最近且在门限内"关联，抑制误检/多目标跳变
        # res 结构: {'scores': [...], 'idx': [...], 'boxes': [[x1,y1,x2,y2], ...]}
        pred_x = fx.predict()                         # 上一状态外推的 x(显示坐标系)，未初始化为 None
        best_center = None                            # 本帧关联到的目标中心(显示坐标系) (cx, cy)
        if res and "boxes" in res and len(res["boxes"]) > 0:
            boxes = res["boxes"]
            scores = res["scores"]
            best_metric = -1.0                        # 未建立跟踪时用置信度打分(越大越好)
            best_dist = None                          # 已建立跟踪时用与预测的距离打分(越小越好)
            for i in range(len(boxes)):
                x1, y1, x2, y2 = int(boxes[i][0]), int(boxes[i][1]), int(boxes[i][2]), int(boxes[i][3])
                # 矩形中心缩放到显示坐标系
                cx = int((x1 + x2) / 2 * scale_x)
                cy = int((y1 + y2) / 2 * scale_y)
                if cy < roi_top or cy > roi_bottom:
                    continue                          # 中心不在中间 60% 区域，跳过
                if pred_x is not None:
                    # 已建立跟踪：门限外的检测视为干扰
                    d = abs(cx - pred_x)
                    if d > GATE_X:
                        continue
                    if best_dist is None or d < best_dist:
                        best_dist = d
                        best_center = (cx, cy)
                else:
                    # 尚未建立跟踪：取最高置信度
                    if float(scores[i]) > best_metric:
                        best_metric = float(scores[i])
                        best_center = (cx, cy)

        if best_center is not None:
            # 关联到目标：用测量值更新滤波器
            miss_count = 0
            fy.update(best_center[1])
            filt_x = int(fx.update(best_center[0]))     # 滤波后当前位置(平滑)
            filt_y = int(fy.x)
            # 发给单片机的是带延迟补偿的提前位置
            center_x = int(fx.output(LEAD))
            center_x = max(0, min(center_x, display_size[0] - 1))
            center_y = max(0, min(int(fy.output(LEAD)), display_size[1] - 1))
            # Closed-loop control receives only the current raw detection.
            dx = send_data(best_center[0], best_center[1])
            print("ball_x =", best_center[0], "dx =", dx, "(detected, raw)")
            # 灰=原始检测点, 绿=滤波后当前位置, 红=发给单片机的提前目标点
            pl.osd_img.draw_circle(best_center[0], best_center[1], 4, color=(160, 160, 160), thickness=1)
            pl.osd_img.draw_circle(filt_x, filt_y, 4, color=(0, 255, 0), thickness=1)
            pl.osd_img.draw_circle(center_x, center_y, 5, color=(255, 0, 0), thickness=2, fill=True)
        elif fx.x is not None and miss_count < MAX_PREDICT:
            # 丢失目标：按滤波器估计速度外推填补
            miss_count += 1
            fx.update(None)
            fy.update(None)
            center_x = max(0, min(int(fx.output(LEAD)), display_size[0] - 1))
            center_y = max(0, min(int(fy.output(LEAD)), display_size[1] - 1))
            print("ball_x =", center_x, "(prediction only, not sent)")
            # 预测点用黄色圆区分
            pl.osd_img.draw_circle(center_x, center_y, 5, color=(255, 255, 0), thickness=2, fill=True)
        else:
            # 长期丢失，认为目标消失，复位滤波器
            fx.reset()
            fy.reset()
            miss_count = 0

        # 画面中心白色小十字
        draw_cross(pl.osd_img, screen_center_x, screen_center_y)

        pl.show_image()                               # Show result on display
        gc.collect()                                  # Run garbage collection

# Cleanup: These lines will only run if the loop is interrupted (e.g., by an IDE break or external interruption)
det_app.deinit()                                      # De-initialize detection app
pl.destroy()                                          # Destroy pipeline instance



