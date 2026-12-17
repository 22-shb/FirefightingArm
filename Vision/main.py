"""MaixCAM2: live box and lid detection with a converted YOLO11 model."""
import os
import time
from maix import app, camera, display, image, nn, uart

MODEL_PATH = "/root/models/model_12249.mud"
CONFIDENCE = 0.25
IOU = 0.45
SERIAL_PORT = "/dev/ttyS0"
BAUD_RATE = 115200
CLASS_PREFIXES = ("B1", "L1")
SELECT_CLASS = {b"SEL,BOX": 0, b"SEL,LID": 1}
SEND_INTERVAL = 0.05  # At most 20 updates per second.
GRAB_REFERENCE_X = 400
BOTTOM_LINE_Y = 359
BOTTOM_TOLERANCE_PX = 30


def main():
    if not os.path.isfile(MODEL_PATH):
        raise RuntimeError("Set MODEL_PATH to your box/lid .mud file: " + MODEL_PATH)
    model = nn.YOLO11(model=MODEL_PATH, dual_buff=False)
    if list(model.labels) != ["box", "lid"]:
        raise RuntimeError("Expected model labels [box, lid], got " + str(model.labels))
    cam = camera.Camera(640, 360, model.input_format())
    screen = display.Display()
    colors = [image.COLOR_GREEN, image.COLOR_RED]
    serial = uart.UART(SERIAL_PORT, BAUD_RATE)
    next_send = 0.0
    selected = 1
    command = bytearray()
    discard = False
    while not app.need_exit():
        for byte in serial.read() or b"":
            if byte == 10:
                if not discard:
                    selected = SELECT_CLASS.get(bytes(command), selected)
                command.clear()
                discard = False
            elif len(command) < 16 and not discard:
                command.append(byte)
            else:
                discard = True
        frame = cam.read()
        target = None
        for obj in model.detect(frame, conf_th=CONFIDENCE, iou_th=IOU, fit=image.Fit.FIT_CONTAIN):
            if obj.class_id != selected:
                continue
            if target is None or obj.score > target[2]:
                target = (obj.x + obj.w // 2, obj.y + obj.h // 2, obj.score)
            color = colors[selected]
            frame.draw_rect(obj.x, obj.y, obj.w, obj.h, color, thickness=2)
            text = "%s %.0f%%" % (model.labels[selected], 100 * obj.score)
            frame.draw_string(obj.x, max(0, obj.y - 18), text, color)
        now = time.monotonic()
        if now >= next_send:
            x, y = (-1, -1) if target is None else target[:2]
            serial.write_str(f"{CLASS_PREFIXES[selected]},{x},{y}\n")
            next_send = now + SEND_INTERVAL
        # Guidance only: UART stays in the original top-left-origin pixels.
        frame.draw_rect(GRAB_REFERENCE_X, 0, 1, 360, image.COLOR_WHITE, thickness=1)
        frame.draw_rect(0, BOTTOM_LINE_Y, 640, 1, image.COLOR_WHITE, thickness=1)
        frame.draw_rect(0, BOTTOM_LINE_Y-BOTTOM_TOLERANCE_PX, 640, 1,
                        image.COLOR_WHITE, thickness=1)
        bottom_dy = "--" if target is None else str(BOTTOM_LINE_Y-target[1])
        frame.draw_string(4, 4, model.labels[selected]+" X=400 dY="+bottom_dy, image.COLOR_WHITE)
        screen.show(frame)


if __name__ == "__main__":
    main()
