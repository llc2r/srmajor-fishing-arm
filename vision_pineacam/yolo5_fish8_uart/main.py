"""松果 CAM / MaixCAM2 八类鱼 YOLOv5 定时目标检测与 UART2 串口输出。

置信度小于 0.30 的结果不显示、不发送。
每 3 秒执行一次同步检测并输出当前周期识别结果到 UART2（类别 0..7 -> 001..008）。
"""

from maix import app, camera, display, err, image, nn, pinmap, time, uart
import os


# ----------------------------- 用户配置 -----------------------------
MODEL_FILE = "model_337629.mud"
MODEL_FALLBACK = "/root/models/maixhub/337629/model_337629.mud"
FONT_PATH = "/maixapp/share/font/SourceHanSansCN-Regular.otf"

CONF_THRESHOLD = 0.30
IOU_THRESHOLD = 0.45
DETECT_INTERVAL_MS = 3000

# 默认使用 UART2，避开 MaixVision / Maix Comm Protocol 默认占用的 UART4。
# 如外接控制器物理接在 A21/A22，可改为：
# UART_DEVICE = "/dev/ttyS4"; UART_TX_PIN = "A21"; UART_TX_FUNCTION = "UART4_TX"
# UART_RX_PIN = "A22"; UART_RX_FUNCTION = "UART4_RX"（注意：启用后会抢占默认 Maix Comm Protocol 串口）
UART_DEVICE = "/dev/ttyS2"
UART_BAUDRATE = 115200
UART_TX_PIN = "B0"
UART_TX_FUNCTION = "UART2_TX"
UART_RX_PIN = "B1"
UART_RX_FUNCTION = "UART2_RX"

CLASS_CODES = ["001", "002", "003", "004", "005", "006", "007", "008"]

# 与 model_337629.mud 类别 0..7 严格对应的 8 种专属饵料名称
CLASS_BAITS = [
    "南极磷虾活力微粒",      # 0 -> 001 小彩鱼3号
    "鲜鱼肉精华高能块饵",    # 1 -> 002 小黑鱼3号
    "胚芽健胃缓沉微粒",      # 2 -> 003 小金鱼2号
    "金鳞增色浮性颗粒",      # 3 -> 004 小金鱼1号
    "虹彩丰年虾蛋白微片",    # 4 -> 005 小彩鱼1号
    "赤虫腥香沉底颗粒",      # 5 -> 006 小黑鱼1号
    "螺旋藻多维炫彩粉饵",    # 6 -> 007 小彩鱼2号
    "墨藻免疫强化沉饵",      # 7 -> 008 小黑鱼2号
]
# -------------------------------------------------------------------


def init_font():
    """加载板上中文字体，确保中文鱼种标签正常显示。"""
    if not os.path.exists(FONT_PATH):
        return False
    try:
        image.load_font("sourcehansans", FONT_PATH, size=20)
        image.set_default_font("sourcehansans")
        return True
    except Exception as e:
        print("加载中文字体失败，回退默认字体：", e)
        return False


def find_model_path():
    """支持整包应用安装和 MaixVision 在线运行两种目录结构。"""
    candidates = []
    try:
        candidates.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), MODEL_FILE))
    except NameError:
        pass
    candidates.append(MODEL_FALLBACK)
    candidates.append(MODEL_FILE)

    for path in candidates:
        if os.path.exists(path):
            return path

    raise FileNotFoundError(
        "找不到模型文件。请将 model_337629.mud、model_337629_npu.axmodel "
        "和 model_337629_vnpu.axmodel 放入 " + MODEL_FALLBACK.rsplit("/", 1)[0]
    )


def init_uart_port():
    """配置 UART 引脚映射并初始化串口。"""
    err.check_raise(
        pinmap.set_pin_function(UART_TX_PIN, UART_TX_FUNCTION),
        "设置 UART TX 引脚失败，请核对 %s 引脚映射" % UART_TX_PIN,
    )
    err.check_raise(
        pinmap.set_pin_function(UART_RX_PIN, UART_RX_FUNCTION),
        "设置 UART RX 引脚失败，请核对 %s 引脚映射" % UART_RX_PIN,
    )
    return uart.UART(UART_DEVICE, UART_BAUDRATE)


font_ready = init_font()
model_path = find_model_path()
print("加载 YOLOv5 模型（同步模式 dual_buff=False）：", model_path)
print("中文字体就绪：", font_ready)
# 定时 3 秒检测必须使用 dual_buff=False，确保每次返回的是当前帧的推理结果
detector = nn.YOLOv5(model=model_path, dual_buff=False)

labels = detector.labels
if len(labels) != 8:
    raise RuntimeError(
        "模型标签数为 %d，程序需要 8 类。请确认使用 model-337629.maixcam2.zip。"
        % len(labels)
    )

print("模型类别顺序：")
for class_id, label in enumerate(labels):
    print("%d -> %s -> %s -> %s" % (class_id, label, CLASS_CODES[class_id], CLASS_BAITS[class_id]))

serial_port = init_uart_port()
cam = camera.Camera(
    detector.input_width(),
    detector.input_height(),
    detector.input_format(),
)
disp = display.Display()

last_detect_ms = None
last_boxes = []
last_sent_summary = "---"

print("八类鱼 YOLOv5 定时串口检测 Demo 已启动")
print("置信度阈值：>= %.2f | 检测周期：%.1f 秒" % (CONF_THRESHOLD, DETECT_INTERVAL_MS / 1000.0))
print("串口：%s，波特率：%d" % (UART_DEVICE, UART_BAUDRATE))
print("串口接收端应按行读取 001 至 008")

black = image.Color.from_rgb(0, 0, 0)

while not app.need_exit():
    img = cam.read()
    now_ms = time.ticks_ms()

    if last_detect_ms is None or (now_ms - last_detect_ms) >= DETECT_INTERVAL_MS:
        last_detect_ms = now_ms
        objs = detector.detect(img, conf_th=CONF_THRESHOLD, iou_th=IOU_THRESHOLD)

        filtered = []
        best_by_class = {}
        for obj in objs:
            class_id = int(obj.class_id)
            score = float(obj.score)
            if class_id < 0 or class_id >= len(CLASS_CODES):
                continue
            if score < CONF_THRESHOLD:
                continue
            filtered.append((obj.x, obj.y, obj.w, obj.h, class_id, score))
            if class_id not in best_by_class or score > best_by_class[class_id]:
                best_by_class[class_id] = score

        last_boxes = filtered

        if best_by_class:
            ordered = sorted(best_by_class.items(), key=lambda kv: kv[1], reverse=True)
            for class_id, best_score in ordered:
                code = CLASS_CODES[class_id]
                label = labels[class_id]
                bait = CLASS_BAITS[class_id]
                # 换行便于下位机按行读取。如果接收端固定读 3 字节，可删除 + "\\n"。
                serial_port.write_str(code + "\n")
                print("UART2 TX:", code, "label:", label, "bait:", bait, "score: %.2f" % best_score)
            top_id = ordered[0][0]
            last_sent_summary = "%s %s" % (CLASS_CODES[top_id], CLASS_BAITS[top_id])
        else:
            print("周期检测(3s): 无目标 (>= %.2f)" % CONF_THRESHOLD)

    in_w, in_h = img.width(), img.height()
    show_img = img.resize(disp.width(), disp.height(), image.Fit.FIT_CONTAIN)
    disp_w, disp_h = show_img.width(), show_img.height()
    scale = min(disp_w / float(in_w), disp_h / float(in_h))
    ox = int((disp_w - in_w * scale) / 2.0)
    oy = int((disp_h - in_h * scale) / 2.0)

    for (ox_raw, oy_raw, ow_raw, oh_raw, class_id, score) in last_boxes:
        label = labels[class_id]
        code = CLASS_CODES[class_id]

        bx = max(0, int(ox_raw * scale + ox))
        by = max(0, int(oy_raw * scale + oy))
        bw = max(1, int(ow_raw * scale))
        bh = max(1, int(oh_raw * scale))

        show_img.draw_rect(bx, by, bw, bh, color=image.COLOR_GREEN, thickness=2)

        tag = "[%s] %s %.2f" % (code, label, score)
        tag_y = max(38, by - 24)
        tag_w = min(disp_w - bx, max(120, len(tag) * 14))
        show_img.draw_rect(bx, tag_y, tag_w, 22, color=black, thickness=-1)
        show_img.draw_string(bx + 2, tag_y + 1, tag, color=image.COLOR_GREEN, scale=0.85)

    remain_sec = max(0.0, (DETECT_INTERVAL_MS - (now_ms - last_detect_ms)) / 1000.0)
    show_img.draw_rect(0, 0, disp_w, 36, color=black, thickness=-1)
    header_text = "YOLOv5 8类 | 检出: %d | 下次: %.1fs" % (len(last_boxes), remain_sec)
    show_img.draw_string(10, 7, header_text, color=image.COLOR_WHITE, scale=0.95)

    show_img.draw_rect(0, disp_h - 32, disp_w, 32, color=black, thickness=-1)
    footer_text = "UART2 %s %d | th>=%.2f | last: %s" % (
        UART_DEVICE,
        UART_BAUDRATE,
        CONF_THRESHOLD,
        last_sent_summary,
    )
    show_img.draw_string(10, disp_h - 26, footer_text, color=image.COLOR_WHITE, scale=0.78)
    disp.show(show_img)
