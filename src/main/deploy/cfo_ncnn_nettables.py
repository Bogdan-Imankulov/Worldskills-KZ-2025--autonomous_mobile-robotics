# check-for-objects-ncnn-320.py - UDP video streaming version
import cv2
import numpy as np
import json
import os
import sys
import time
import ncnn
import socket
import struct

# === UDP socket для отправки результатов детекций ===
results_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
JAVA_HOST = 'localhost'
RESULTS_PORT = 5801

# === UDP socket для отправки видео ===
video_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
VIDEO_PORT = 5803
MAX_DGRAM = 65000  # Максимальный размер UDP пакета

# === Глобальные переменные ===
last_detections = []

# === Загрузка классов ===
CLASSES_JSON = "./classes.json"
if not os.path.exists(CLASSES_JSON):
    print(f"❌ {CLASSES_JSON} не найден!")
    sys.exit(1)

with open(CLASSES_JSON, 'r', encoding='utf-8') as f:
    data = json.load(f)
    class_names = data if isinstance(data, list) else data.get("names", [])
    NUM_CLASSES = len(class_names)

print(f"📦 Классы ({NUM_CLASSES}): {class_names}")

# === Поиск модели NCNN ===
MODEL_PATHS = [
    ('./best_comps_v4/int8/best_comps_v4_int8.param', './best_comps_v4/int8/best_comps_v4_int8.bin'),
]

MODEL_PARAM = None
MODEL_BIN = None

for param_path, bin_path in MODEL_PATHS:
    if os.path.exists(param_path) and os.path.exists(bin_path):
        MODEL_PARAM = param_path
        MODEL_BIN = bin_path
        break

if MODEL_PARAM is None or MODEL_BIN is None:
    print(f"❌ NCNN модель не найдена!")
    sys.exit(1)

print(f"✅ Загружаем модель NCNN:")
print(f"   Param: {MODEL_PARAM}")
print(f"   Bin: {MODEL_BIN}")

# Загружаем модель через NCNN
try:
    net = ncnn.Net()
    net.opt.use_vulkan_compute = False
    net.opt.num_threads = 4
    net.opt.use_int8_inference = True

    ret_param = net.load_param(MODEL_PARAM)
    ret_model = net.load_model(MODEL_BIN)

    if ret_param != 0 or ret_model != 0:
        raise Exception(f"Ошибка загрузки: param={ret_param}, model={ret_model}")

    print(f"✅ Модель загружена в NCNN (int8 квантизация)")

except Exception as e:
    print(f"❌ Ошибка загрузки модели: {e}")
    sys.exit(1)

# Параметры
CONFIDENCE_THRESHOLD = 0.4
NMS_THRESHOLD = 0.4
IMG_SIZE = 320

# === ОПТИМИЗАЦИЯ: Обработка каждого N-го кадра ===
PROCESS_EVERY_N_FRAMES = 15

# Цвета для bbox (BGR формат для OpenCV)
COLORS = [
    (255, 0, 0),      # Синий
    (255, 0, 255),    # Фиолетовый
    # (0, 255, 0),      # Зеленый
    (0, 0, 255),      # Красный
    (255, 255, 0),    # Голубой
    (0, 255, 255),    # Желтый
]

# === Инициализация камеры ===
cap = cv2.VideoCapture(0)
if not cap.isOpened():
    print("❌ Не удалось открыть камеру")
    sys.exit(1)

cap.set(cv2.CAP_PROP_FRAME_WIDTH, 320)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 320)
cap.set(cv2.CAP_PROP_FPS, 30)

print(f"\n🚀 YOLOv5 NCNN сервис запущен")
print(f"   Размер модели: {IMG_SIZE}x{IMG_SIZE}")
print(f"   Confidence: {CONFIDENCE_THRESHOLD}")
print(f"   NMS: {NMS_THRESHOLD}")
print(f"   Обработка: каждый {PROCESS_EVERY_N_FRAMES}-й кадр")
print(f"   Отправка результатов: UDP localhost:{RESULTS_PORT}")
print(f"   Отправка видео: UDP localhost:{VIDEO_PORT}")
print(f"\n   Ctrl+C для выхода\n")

# === Inference Function ===
def ncnn_inference(frame):
    """Выполняет инференс через NCNN"""
    img = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    img = cv2.resize(img, (IMG_SIZE, IMG_SIZE))

    mat_in = ncnn.Mat.from_pixels(img, ncnn.Mat.PixelType.PIXEL_RGB, IMG_SIZE, IMG_SIZE)

    mean_vals = [0.0, 0.0, 0.0]
    norm_vals = [1/255.0, 1/255.0, 1/255.0]
    mat_in.substract_mean_normalize(mean_vals, norm_vals)

    ex = net.create_extractor()
    ex.input("in0", mat_in)

    ret, mat_out = ex.extract("out0")

    if ret != 0:
        return None

    output = np.array(mat_out)
    return output

def draw_detections(frame, detections):
    """Отрисовывает детекции на кадре"""
    for i, det in enumerate(detections):
        x1, y1, x2, y2 = det['box']
        conf = det['confidence']
        cls_id = det['class_id']
        center_x, center_y = det['center']
        width, height = det['size']

        # Выбираем цвет для класса
        color = COLORS[i % len(COLORS)]

        # 1. Рисуем bbox
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 1)

        # 2. Рисуем углы
        corner_radius = 2
        cv2.circle(frame, (x1, y1), corner_radius, color, -1)
        cv2.circle(frame, (x2, y1), corner_radius, color, -1)
        cv2.circle(frame, (x1, y2), corner_radius, color, -1)
        cv2.circle(frame, (x2, y2), corner_radius, color, -1)

        # 3. Рисуем центр (желтый)
        cv2.circle(frame, (center_x, center_y), 2, (0, 255, 255), -1)

        # Крестик в центре
        cv2.line(frame, (center_x - 7, center_y), (center_x + 7, center_y), (0, 255, 255), 1)
        cv2.line(frame, (center_x, center_y - 7), (center_x, center_y + 7), (0, 255, 255), 1)

        # 4. Рисуем label
        label = f"{class_names[cls_id]}: {conf:.2f}"
        (label_w, label_h), baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.3, 1)

        y_label = max(y1, label_h + baseline + 10)

        # Фон для текста
        cv2.rectangle(frame,
                      (x1, y_label - label_h - baseline - 2),
                      (x1 + label_w + 2, y_label - 1),
                      color, -1)

        # Сам текст (белый)
        cv2.putText(frame, label, (x1 + 2, y_label - baseline),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.3, (255, 255, 255), 1)

        # 5. Рисуем размеры
        size_label = f"{width}x{height}"
        # y2 + 20,
        cv2.putText(frame, size_label, (x1, y2+10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.3, color, 1)

    return frame

def send_frame_udp(frame):
    """Отправляет кадр через UDP по частям"""
    # Сжимаем кадр в JPEG с хорошим качеством
    encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), 85]
    _, encoded = cv2.imencode('.jpg', frame, encode_param)
    data = encoded.tobytes()

    size = len(data)
    num_packets = (size + MAX_DGRAM - 1) // MAX_DGRAM

    # Отправляем каждый пакет с заголовком
    for i in range(num_packets):
        start = i * MAX_DGRAM
        end = min(start + MAX_DGRAM, size)

        # Заголовок: packet_id (4 байта) + total_packets (4 байта) + data
        header = struct.pack('!II', i, num_packets)
        packet = header + data[start:end]

        try:
            video_socket.sendto(packet, (JAVA_HOST, VIDEO_PORT))
        except Exception as e:
            print(f"Ошибка отправки видео: {e}", file=sys.stderr)
            break

# === Main Loop ===
frame_count = 0
processed_count = 0
fps_start_time = time.time()

try:
    while True:
        ret, frame = cap.read()
        if not ret or frame is None:
            print("❌ Не удалось прочитать кадр")
            time.sleep(0.1)
            continue

        frame_count += 1
        frame_height, frame_width = frame.shape[:2]

        # Копируем для отрисовки
        display_frame = frame.copy()

        # === Проверяем, нужно ли обрабатывать этот кадр ===
        should_process = (frame_count % PROCESS_EVERY_N_FRAMES == 0)

        if should_process:
            processed_count += 1

            # === Обработка кадра ===
            outputs = ncnn_inference(frame)

            if outputs is not None:
                # Постобработка
                if len(outputs.shape) == 3:
                    outputs = outputs[0]
                elif len(outputs.shape) == 1:
                    num_detections = len(outputs) // (5 + NUM_CLASSES)
                    outputs = outputs.reshape(num_detections, 5 + NUM_CLASSES)

                detections = []
                scale_x = frame_width / IMG_SIZE
                scale_y = frame_height / IMG_SIZE

                for detection in outputs:
                    objectness = detection[4]

                    if objectness > CONFIDENCE_THRESHOLD:
                        scores = detection[5:5+NUM_CLASSES]
                        class_id = np.argmax(scores)
                        class_score = scores[class_id]
                        confidence = objectness * class_score

                        if confidence > CONFIDENCE_THRESHOLD:
                            center_x = detection[0]
                            center_y = detection[1]
                            width = detection[2]
                            height = detection[3]

                            center_x = int(center_x * scale_x)
                            center_y = int(center_y * scale_y)
                            width = int(width * scale_x)
                            height = int(height * scale_y)

                            x1 = int(center_x - width / 2)
                            y1 = int(center_y - height / 2)
                            x2 = int(center_x + width / 2)
                            y2 = int(center_y + height / 2)

                            x1 = max(0, min(x1, frame_width))
                            y1 = max(0, min(y1, frame_height))
                            x2 = max(0, min(x2, frame_width))
                            y2 = max(0, min(y2, frame_height))

                            actual_width = x2 - x1
                            actual_height = y2 - y1
                            actual_center_x = (x1 + x2) // 2
                            actual_center_y = (y1 + y2) // 2

                            if actual_width > 5 and actual_height > 5:
                                detections.append({
                                    'class_id': int(class_id),
                                    'confidence': float(confidence),
                                    'box': [x1, y1, x2, y2],
                                    'center': (actual_center_x, actual_center_y),
                                    'size': (actual_width, actual_height)
                                })

                # NMS
                final_detections = []
                if len(detections) > 0:
                    boxes = [d['box'] for d in detections]
                    confidences = [d['confidence'] for d in detections]

                    indices = cv2.dnn.NMSBoxes(
                        boxes,
                        confidences,
                        CONFIDENCE_THRESHOLD,
                        NMS_THRESHOLD
                    )

                    if len(indices) > 0:
                        for i in indices.flatten():
                            det = detections[i]
                            if det['class_id'] < NUM_CLASSES:
                                final_detections.append(det)

                # === Обновляем кеш детекций ===
                last_detections = final_detections

                # === Отправляем текстовые результаты ===
                if len(final_detections) == 0:
                    message = "NO_DETECTIONS"
                    print(message)
                    sys.stdout.flush()
                    try:
                        results_socket.sendto(message.encode('utf-8'), (JAVA_HOST, RESULTS_PORT))
                    except Exception as e:
                        pass
                else:
                    output_parts = [f"FRAME:{len(final_detections)}"]

                    for det in final_detections:
                        x1, y1, x2, y2 = det['box']
                        conf = det['confidence']
                        cls_id = det['class_id']
                        center_x, center_y = det['center']
                        width, height = det['size']

                        output_parts.append(
                            f"|{class_names[cls_id]} {conf:.3f} {x1} {y1} {width} {height} {center_x} {center_y}"
                        )

                    message = " ".join(output_parts)
                    print(message)
                    sys.stdout.flush()

                    try:
                        results_socket.sendto(message.encode('utf-8'), (JAVA_HOST, RESULTS_PORT))
                    except Exception as e:
                        pass

        # === Отрисовываем последние детекции на текущем кадре ===
        if len(last_detections) > 0:
            display_frame = draw_detections(display_frame, last_detections)

        # === Отправляем кадр через UDP ===
        send_frame_udp(display_frame)

        # FPS
        elapsed = time.time() - fps_start_time
        if elapsed > 2:
            processing_fps = processed_count / elapsed
            capture_fps = frame_count / elapsed
            print(f"[FPS] Capture: {capture_fps:.1f}, Processing: {processing_fps:.1f}", file=sys.stderr)
            frame_count = 0
            processed_count = 0
            fps_start_time = time.time()

except KeyboardInterrupt:
    print("\n⚠️ Прервано пользователем")

finally:
    cap.release()
    if results_socket:
        results_socket.close()
    if video_socket:
        video_socket.close()
    print(f"\n✅ Завершено")