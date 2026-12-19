"""松果 CAM / MaixCAM2 八类鱼图像分类演示与 UART2 输出。

类 0..7 按模型标签顺序映射到 ASCII 字符串 001..008。
连续 3 帧确认同类后发送一次。持续 20 帧低于置信度阈值后重新武装。
"""

from maix import app, camera, display, err, image, nn, pinmap, uart
import os


# ----------------------------- 用户配置 -----------------------------
MODEL_FILE = "model_337575.mud"
MODEL_FALLBACK = "/root/models/maixhub/337575/model_337575.mud"
FONT_PATH = "/maixapp/share/font/SourceHanSansCN-Regular.otf"

CONFIDENCE_THRESHOLD = 0.60
STABLE_FRAMES = 3
UNKNOWN_REARM_FRAMES = 20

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
# -------------------------------------------------------------------


def init_font():
    """加载板上中文字体，避免中文标签显示异常或缺失。"""
    if not os.path.exists(FONT_PATH):
        return False
    try:
        image.load_font("sourcehansans", FONT_PATH, size=22)
        image.set_default_font("sourcehansans")
        return True
    except Exception as e:
        print("加载中文字体失败，回退默认字体：", e)
        return False


def find_model_path():
    """支持 MaixVision 在线运行和整包安装两种目录结构。"""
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
        "找不到模型文件。请把 model_337575.mud、model_337575_npu.axmodel "
        "和 model_337575_vnpu.axmodel 一起放入 " + MODEL_FALLBACK.rsplit("/", 1)[0]
    )


def init_uart_port():
    """设置串口引脚映射并初始化 UART。"""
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
print("加载分类模型：", model_path)
print("中文字体就绪：", font_ready)
classifier = nn.Classifier(model=model_path)

labels = classifier.labels
if len(labels) != 8:
    raise RuntimeError(
        "模型标签数为 %d，程序需要 8 类。请确认使用 model-337575.maixcam2.zip。"
        % len(labels)
    )

print("模型类别顺序：")
for class_id, label in enumerate(labels):
    print("%d -> %s -> %s" % (class_id, label, CLASS_CODES[class_id]))

serial_port = init_uart_port()
cam = camera.Camera(
    classifier.input_width(),
    classifier.input_height(),
    classifier.input_format(),
)
disp = display.Display()

candidate_class = None
candidate_frames = 0
low_confidence_frames = 0
last_sent_class = None
last_sent_code = "---"
status_text = "[---] 等待识别"
status_color = image.COLOR_WHITE

print("八类鱼分类串口 Demo 已启动")
print("串口：%s，波特率：%d" % (UART_DEVICE, UART_BAUDRATE))
print("串口接收端应按行读取 001 至 008")

while not app.need_exit():
    img = cam.read()
    results = classifier.classify(img)

    if not results:
        candidate_class = None
        candidate_frames = 0
        low_confidence_frames += 1
        status_text = "[---] 无分类结果"
        status_color = image.COLOR_RED
    else:
        class_id = int(results[0][0])
        confidence = float(results[0][1])

        if class_id < 0 or class_id >= len(CLASS_CODES):
            raise RuntimeError("模型返回超出 0..7 范围的类别编号：%d" % class_id)

        label = labels[class_id]

        if confidence < CONFIDENCE_THRESHOLD:
            candidate_class = None
            candidate_frames = 0
            low_confidence_frames += 1
            status_text = "[---] 低置信度 %.2f" % confidence
            status_color = image.COLOR_RED
        else:
            low_confidence_frames = 0
            if class_id == candidate_class:
                candidate_frames += 1
            else:
                candidate_class = class_id
                candidate_frames = 1

            code = CLASS_CODES[class_id]
            confirm_cnt = min(candidate_frames, STABLE_FRAMES)

            if candidate_frames >= STABLE_FRAMES and class_id != last_sent_class:
                # 换行便于下位机按行读取。如果接收端固定读 3 字节，可删除 + "\\n"。
                serial_port.write_str(code + "\n")
                last_sent_class = class_id
                last_sent_code = code
                status_text = "[%s] %s %.2f (%d/%d) SENT" % (
                    code,
                    label,
                    confidence,
                    confirm_cnt,
                    STABLE_FRAMES,
                )
                status_color = image.COLOR_GREEN
                print("UART2 TX:", code, "label:", label, "confidence:", confidence)
            elif class_id == last_sent_class:
                status_text = "[%s] %s %.2f (%d/%d) SENT" % (
                    code,
                    label,
                    confidence,
                    confirm_cnt,
                    STABLE_FRAMES,
                )
                status_color = image.COLOR_GREEN
            else:
                status_text = "[%s] %s %.2f (%d/%d)" % (
                    code,
                    label,
                    confidence,
                    confirm_cnt,
                    STABLE_FRAMES,
                )
                status_color = image.COLOR_YELLOW

    # 分类器是封闭类别集合，没有内置“画面没有鱼”类别。
    # 只有连续低置信度帧才会重新允许同一类别再次触发。
    if low_confidence_frames >= UNKNOWN_REARM_FRAMES:
        last_sent_class = None

    show_img = img.resize(disp.width(), disp.height(), image.Fit.FIT_CONTAIN)
    w, h = show_img.width(), show_img.height()
    black = image.Color.from_rgb(0, 0, 0)
    show_img.draw_rect(0, 0, w, 44, color=black, thickness=-1)
    show_img.draw_string(10, 10, status_text, color=status_color, scale=1.0)
    show_img.draw_rect(0, h - 32, w, 32, color=black, thickness=-1)
    footer_text = "UART2 %s %d | 8-class | last: %s" % (
        UART_DEVICE,
        UART_BAUDRATE,
        last_sent_code,
    )
    show_img.draw_string(10, h - 27, footer_text, color=image.COLOR_WHITE, scale=0.8)
    disp.show(show_img)
