import os
import time
import cv2
import threading
import numpy as np

from rknnlite.api import RKNNLite

# --- Конфигурация ---
MODEL_PATH = '/home/orangepi/Projects/Depth/models/depth_anything_v2_vits_308.rknn'
RTSP_URL = 'rtsp://admin:Cam1234567@10.87.138.254' 
OUTPUT_VIDEO = 'output.mp4'        # Куда сохраняем результат
INPUT_SIZE = (308, 308)            # Входной размер для вашей модели NPU

class RTSPVideoReader:
    """Класс для чтения RTSP-потока в отдельном потоке (Thread).
    Предотвращает переполнение буфера и минимизирует задержки."""
    def __init__(self, rtsp_url):
        # Настройки OpenCV для стабильного RTSP
        os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = "rtsp_transport;tcp" # Принудительно TCP вместо UDP
        self.cap = cv2.VideoCapture(rtsp_url, cv2.CAP_FFMPEG)
        
        # Устанавливаем размер буфера в 1 кадр, чтобы всегда получать актуальное изображение
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1) 
        
        self.ret = False
        self.frame = None
        self.started = False
        self.read_lock = threading.Lock()

    def start(self):
        if self.started:
            return self
        self.started = True
        self.thread = threading.Thread(target=self.update, args=())
        self.thread.daemon = True
        self.thread.start()
        return self

    def update(self):
        while self.started:
            ret, frame = self.cap.read()
            with self.read_lock:
                self.ret = ret
                if ret:
                    self.frame = frame
            if not ret:
                time.sleep(0.01) # Защита от холостого цикла при потере связи

    def read(self):
        with self.read_lock:
            if self.frame is None:
                return False, None
            return self.ret, self.frame.copy()

    def get_meta(self):
        """Получение параметров потока"""
        w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        fps = int(self.cap.get(cv2.CAP_PROP_FPS))
        if fps <= 0 or fps > 100: fps = 25 # Фолбэк для RTSP
        return w, h, fps

    def stop(self):
        self.started = False
        if self.thread.is_alive():
            self.thread.join()
        self.cap.release()

def preprocess(frame, target_size):
    """Подготовка кадра для NPU"""
    img = cv2.resize(frame, target_size)
    img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
    img = np.expand_dims(img, axis=0)
    return img

def postprocess(frame, outputs):
    """Преобразование выхода Depth Map от NPU в цветное изображение глубины"""
    # 1. Извлекаем первый выходной тензор модели
    # rknn.inference всегда возвращает список numpy-массивов
    depth_map = outputs[0]  
    
    # 2. Убираем лишние размерности батча, если они есть (например, превращаем (1, 1, H, W) или (1, H, W) в (H, W))
    depth_map = np.squeeze(depth_map)
    
    # 3. Нормализуем данные в диапазон 0-255 для OpenCV
    depth_min = depth_map.min()
    depth_max = depth_map.max()
    
    if depth_max - depth_min > 0:
        # Линейно растягиваем значения от 0 до 255
        depth_norm = ((depth_map - depth_min) / (depth_max - depth_min) * 255).astype(np.uint8)
    else:
        depth_norm = np.zeros_like(depth_map, dtype=np.uint8)
        
    # 4. Изменяем разрешение маски глубины обратно под размер оригинального кадра из RTSP-потока
    # frame.shape[1] - ширина, frame.shape[0] - высота кадра
    depth_resized = cv2.resize(depth_norm, (frame.shape[1], frame.shape[0]))
    
    # 5. Накладываем цветовую карту. COLORMAP_INFERNO или COLORMAP_JET идеально подходят для карт глубины.
    # Ближние объекты будут яркими (белыми/желтыми/красными), дальние — темными (синими/черными)
    color_depth = cv2.applyColorMap(depth_resized, cv2.COLORMAP_INFERNO)
    
    # 6. Опционально: наносим текстовую плашку поверх карты глубины
    timestamp = time.strftime("%Y-%m-%d %H:%M:%S")
    cv2.putText(color_depth, f"Depth Anything V2 VITS | {timestamp}", (20, 40), 
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    
    # Возвращаем раскрашенную карту глубины для сохранения в .jpg
    return color_depth


def save_frame_as_jpeg(frame, filename="latest.jpg", quality=95):
    """
    Сохраняет кадр в JPG, перезаписывая предыдущий файл.
    
    :param frame: Исходный массив кадра (BGR из OpenCV)
    :param filename: Имя выходного файла
    :param quality: Качество сжатия от 0 до 100 (выше — лучше)
    """
    try:
        # Установка качества JPEG (по умолчанию в OpenCV оно равно 95)
        params = [int(cv2.IMWRITE_JPEG_QUALITY), quality]
        
        # Сохранение кадра на диск
        success = cv2.imwrite(filename, frame, params)
        
        if not success:
            print(f"Ошибка: Не удалось сохранить кадр в {filename}")
        return success
    except Exception as e:
        print(f"Исключение при сохранении кадра: {e}")
        return False

class Hikvision3DProjector:
    def __init__(self, orig_w=1920, orig_h=1080):
        """
        Класс для проекции 2D в 3D для камеры Hikvision DS-2CD2423G0-IW (4 mm).
        По умолчанию рассчитан на исходное разрешение 1920x1080.
        """
        self.orig_w = orig_w
        self.orig_h = orig_h
        
        # Базовые интринсики для 1920x1080 (рассчитаны по FOV из даташита)
        self.fx_base = 1029.46
        self.fy_base = 1272.41
        self.cx_base = 960.0
        self.cy_base = 540.0

    def get_intrinsics_for_size(self, current_w, current_h):
        """
        Масштабирует матрицу интринсиков под текущий размер изображения,
        если оно было изменено (например, сжато для нейросети).
        """
        scale_x = current_w / self.orig_w
        scale_y = current_h / self.orig_h
        
        fx = self.fx_base * scale_x
        fy = self.fy_base * scale_y
        cx = self.cx_base * scale_x
        cy = self.cy_base * scale_y
        
        return fx, fy, cx, cy

    def estimate_absolute_depth(self, depth_anything_map, min_depth_m, max_depth_m):
        """
        Переводит относительную карту DepthAnything (0.0 - 1.0 или 0 - 255) в метры.
        Использует линейное отображение (Min-Max во всей сцене).
        """
        # Приводим к диапазону 0.0 - 1.0, если карта в формате uint8 (0-255)
        if depth_anything_map.dtype == np.uint8:
            depth_norm = depth_anything_map.astype(np.float32) / 255.0
        else:
            depth_norm = depth_anything_map.astype(np.float32)
            
        # В DepthAnything яркие пиксели (1.0) обычно означают БЛИЗКИЕ объекты, 
        # а темные (0.0) — ДАЛЬНИЕ. Инвертируем, чтобы получить прямую зависимость для расстояния.
        depth_inverted = 1.0 - depth_norm
        
        # Масштабируем в метры
        depth_meters = min_depth_m + depth_inverted * (max_depth_m - min_depth_m)
        return depth_meters

    def pixel_to_3d(self, u, v, depth_meters, current_w, current_h):
        """
        Преобразует конкретный пиксель (u, v) в 3D точку (X, Y, Z) в метрах.
        """
        fx, fy, cx, cy = self.get_intrinsics_for_size(current_w, current_h)
        
        Z = depth_meters
        X = (u - cx) * Z / fx
        Y = (v - cy) * Z / fy
        
        return np.array([X, Y, Z], dtype=np.float32)

    def get_full_point_cloud(self, depth_meters):
        """
        Генерирует полноценное облако 3D-точек (Point Cloud) для всего кадра.
        Полезно для визуализации всей сцены в 3D (например, в Open3D).
        """
        h, w = depth_meters.shape
        fx, fy, cx, cy = self.get_intrinsics_for_size(w, h)
        
        # Создаем сетку координат пикселей
        u, v = np.meshgrid(np.arange(w), np.arange(h))
        
        # Формула обратной проекции в векторном виде
        X = (u - cx) * depth_meters / fx
        Y = (v - cy) * depth_meters / fy
        Z = depth_meters
        
        # Собираем в массив формы (H, W, 3)
        point_cloud = np.stack((X, Y, Z), axis=-1)
        return point_cloud


def main():
    # 1. Инициализация RKNN-Lite на RK3588
    rknn_lite = RKNNLite()
    print('--> Загрузка RKNN модели...')
    if rknn_lite.load_rknn(MODEL_PATH) != 0:
        print('Ошибка загрузки модели!')
        return

    if rknn_lite.init_runtime() != 0:
        print('Ошибка инициализации рантайма NPU!')
        return

    # 2. Запуск асинхронного чтения RTSP
    print(f"--> Подключение к RTSP: {RTSP_URL}")
    reader = RTSPVideoReader(RTSP_URL).start()
    hik = Hikvision3DProjector(orig_w=2688, orig_h=1520)
    
    # Ожидаем первого кадра для инициализации размеров
    time.sleep(1.0) 
    width, height, fps = reader.get_meta()
    
    if width == 0 or height == 0:
        print("Не удалось получить видеопоток. Проверьте URL или сеть.")
        reader.stop()
        return

    # 3. Настройка записи (кодек mp4v для Ubuntu Server)
    # fourcc = cv2.VideoWriter_fourcc(*'mp4v')
    # out = cv2.VideoWriter(OUTPUT_VIDEO, fourcc, fps, (width, height))

    print(f"--> Поток успешно захвачен ({width}x{height} @ {fps} FPS).")
    # print(f"--> Идет запись в файл: {OUTPUT_VIDEO}. Нажмите Ctrl+C для остановки.")

    frame_count = 0
    last_print = time.time()


        # 3. Калибруем глубину в метры
    # Допустим, мы знаем, что самый близкий объект в комнате в 0.5 метрах, а стена в 6 метрах
    MIN_DIST_M = 0.5 
    MAX_DIST_M = 6.0
    
    

    try:
        while True:
            ret, frame = reader.read()
            if not ret:
                # Если это RTSP, временное отсутствие кадра — норма при потере пакетов
                time.sleep(0.01)
                continue

            # Инференс
            input_data = preprocess(frame, INPUT_SIZE)
            s = time.time()
            outputs = rknn_lite.inference(inputs=[input_data])
            outputs_squeezed = outputs[0].squeeze()
            print(f'outputs:{outputs_squeezed}')
            print(f'time for inference:{(time.time()-s)*1000}ms')



            depth_in_meters = hik.estimate_absolute_depth(outputs_squeezed, MIN_DIST_M, MAX_DIST_M)
            # print(f'depth_in_meters:{depth_in_meters}')


            # Визуализация и запись
            processed_frame = postprocess(frame, outputs)
            # out.write(processed_frame)
            save_frame_as_jpeg(processed_frame)

            frame_count += 1
            # Выводим FPS обработки в консоль каждые 5 секунд
            if time.time() - last_print > 5.0:
                current_fps = frame_count / (time.time() - last_print)
                print(f"Обработано кадров: {frame_count} | Текущий FPS обработки: {current_fps:.2f}")
                frame_count = 0
                last_print = time.time()

    except KeyboardInterrupt:
        print("\n--> Обработка остановлена пользователем.")

    finally:
        # 4. Чистим ресурсы
        print('--> Сохранение видеофайла и освобождение NPU...')
        reader.stop()
        # out.release()
        rknn_lite.release()
        print(f"Готово! Результат сохранен в {OUTPUT_VIDEO}")

if __name__ == '__main__':
    main()
