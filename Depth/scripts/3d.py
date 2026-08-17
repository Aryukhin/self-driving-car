import numpy as np

# Для разрешения кадра 1920x1080
K = np.array([
    [1029.46,    0.00,  960.00],
    [   0.00, 1272.41,  540.00],
    [   0.00,    0.00,    1.00]
], dtype=np.float32)


# Пример масштабирования под размер, переданный в нейросеть
scale_x = target_width / 1920
scale_y = target_height / 1080

K_scaled = np.array([
    [1029.46 * scale_x,              0.0,  960.00 * scale_x],
    [              0.0, 1272.41 * scale_y,  540.00 * scale_y],
    [              0.0,              0.0,               1.0]
])




import numpy as np
import cv2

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

# ==========================================
# Пример использования скрипта
# ==========================================
if __name__ == "__main__":
    projector = Hikvision3DProjector(orig_w=1920, orig_h=1080)
    
    # 2. Симулируем выход от DepthAnything (размер 518x518 — стандартный для модели)
    # В реальности здесь будет: da_output = depth_anything_model(image)
    h_da, w_da = 518, 518
    mock_da_output = np.random.randint(0, 255, size=(h_da, w_da), dtype=np.uint8)
    
    # 3. Калибруем глубину в метры
    # Допустим, мы знаем, что самый близкий объект в комнате в 0.5 метрах, а стена в 6 метрах
    MIN_DIST_M = 0.5 
    MAX_DIST_M = 6.0
    
    depth_in_meters = projector.estimate_absolute_depth(mock_da_output, MIN_DIST_M, MAX_DIST_M)
    
    # 4. Находим 3D координаты конкретного объекта
    # Пусть bounding box детектора (YOLO) выдал центр объекта на пикселе (300, 250) внутри карты 518x518
    u_obj, v_obj = 300, 250
    
    # Берем значение глубины в метрах для этого пикселя
    obj_z_m = depth_in_meters[v_obj, u_obj]
    
    # Считаем 3D
    point_3d = projector.pixel_to_3d(u_obj, v_obj, obj_z_m, current_w=w_da, current_h=h_da)
    
    print("--- Результаты для одного объекта ---")
    print(f"Координаты пикселя на карте DepthAnything: ({u_obj}, {v_obj})")
    print(f"X (Влево/Вправо от центра камеры): {point_3d[0]:.2f} м")
    print(f"Y (Выше/Ниже центра камеры)     : {point_3d[1]:.2f} м")
    print(f"Z (Расстояние прямо от камеры)  : {point_3d[2]:.2f} м")
    
    # 5. Опционально: Получаем 3D облако точек для всей сцены
    cloud = projector.get_full_point_cloud(depth_in_meters)
    print("\n--- Результаты для всей сцены ---")
    print(f"Матрица облака точек сгенерирована. Форма: {cloud.shape} (X, Y, Z для каждого пикселя)")

