# Камера на запястье, ориентация и детекция лиц

CameraNode поддерживает USB/V4L2 и опциональный RealSense RGB backend. Камеру открывает только CameraNode: CV и просмотр подписываются на ROS-изображение. При подключении локальной галереи детектор подписывает лица в превью. Ограниченное слежение рукой описано в [face-tracking.md](face-tracking.md).

## Зависимости и сборка

ROS 2 Humble, colcon, зависимости `soarm_control/package.xml`. Для RealSense нужен `pyrealsense2` именно в Python-окружении ROS. Для чтения суставов нужны NumPy и `feetech-servo-sdk` в отдельном выбранном Python-окружении; ROS в этом процессе не требуется.

[Установщик](../tools/setup.bash) получает YuNet ONNX из [OpenCV Zoo](https://github.com/opencv/opencv_zoo/tree/main/models/face_detection_yunet). Для ручной установки используйте модель 2023mar с OpenCV 4.8 или новее. Соблюдайте лицензию модели. Модель и персональная база лиц в Git не включаются.

В ROS workspace с клоном в `src/neurohumanoid_ROS`:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select soarm_interfaces soarm_control
source install/setup.bash
```

Сборку выполнять без `--symlink-install`: текущая раскладка Python-пакета с `package_dir={'soarm_control': '.'}` несовместима с symlink-сборкой некоторых версий colcon.

## Запуск камеры и CV

Пути и устройства ниже задаёт оператор; значения стенда не зашиты в код. Во всех ROS-терминалах требуется одно и то же окружение workspace и DDS domain.

```bash
# V4L2, без автоматического поворота:
ros2 run soarm_control camera_node --ros-args -p backend:=v4l2 -p device:=/dev/video0

# Альтернатива: RealSense, только RGB. serial необязателен при одной камере.
ros2 run soarm_control camera_node --ros-args -p backend:=realsense

# В другом терминале, после задания FACE_MODEL пути к ONNX:
ros2 run soarm_control face_detector_node --ros-args -p model:="$FACE_MODEL"
```

Параметры камеры: `backend` (`v4l2` по умолчанию или `realsense`), `device`, `serial`, `width`=640, `height`=480, `fps`=30. Заданный FPS — профиль захвата, фактическую доставку нужно измерять. При нескольких RealSense задайте serial строкой в ROS YAML, например через parameter-файл. Глубина пока не публикуется.

Параметры детектора: `model`, `score_threshold`=0.8, `min_face_px`=30, `max_fps`=10.0, `max_frame_age`=0.5 с. YuNet выполняется локально OpenCV DNN на CPU. Крупнейшее подходящее лицо выбрано целью, другие лица показаны отдельными рамками. При потере лица старый центр не публикуется как новая цель.

Опционально общий launch:

```bash
ros2 launch soarm_control bringup.launch.py camera:=true camera_backend:=realsense \
  arm:=false tracker:=false duplex:=false main_logic:=false presentation:=false \
  cv:=true cv_package:=soarm_control cv_executable:=face_detector_node face_model:="$FACE_MODEL"
```

Для внешнего CV сохраняются `cv_package` и `cv_executable`.

## Плавное видео D415 в браузере

В общем launch добавьте `hd_preview:=true` при `camera:=true camera_backend:=realsense preview:=true`. Для рамок включите `cv:=true` и укажите модель. В локальном файле `SOARM_BRINGUP` режим задаётся строкой `"hd_preview": "true"`. Для возврата к обычному профилю передайте `hd_preview:=false` при следующем запуске.

D415 захватывает цветной кадр 1920×1080 при 30 Гц. На странице `/` поток MJPEG из `/stream.mjpg` обновляется независимо от детектора. Браузер рисует последние рамки и имена по `/status`. Пустой результат, смена ориентации или возраст результата от 0,6 с убирают старые рамки. В `/snapshot.jpg` доступен кадр Full HD без разметки. Частота в браузере зависит от нагрузки и пропускной способности сети.

В этом режиме `/camera/wrist/preview/compressed` передаёт повёрнутый JPEG полного размера. Топики `image_sensor_raw`, `image_raw`, `camera_info` и сервис `/camera/get_snapshot` работают с копией 640×360. Параметры камеры пересчитываются под этот размер. Разметка в браузере не участвует в управлении рукой.

## Два состояния изображения по положению руки

Настройка по умолчанию не требует суставов: `initial_flip`=false задаёт фиксированный поворот 0°, true — фиксированные 180°. Чтобы включить переключение, передайте CameraNode параметр `orientation_file` с путём к локальному JSON от reader. При запуске без валидных данных сохраняется `initial_flip`; при потере данных — последнее состояние.

`tools/read_arm_orientation.py` читает Present_Position моторов follower ID 1–5, не калибрует моторы, не меняет torque и не задаёт цели. Это временный диагностический reader, а не многопользовательский драйвер. Перед подключением другого контроллера остановите его и дождитесь освобождения порта. Pyserial exclusive lock не заменяет единого владельца порта в конечной архитектуре.

Скопируйте `config/wrist_mount.example.json` в личный файл за пределами репозитория и измерьте оси вашего крепления:

- `optical_axis_in_gripper`: направление взгляда камеры в координатах gripper_link.
- `sensor_up_in_gripper`: направление верха исходного изображения в тех же координатах. Оно не должно быть параллельно optical axis.
- `encoder_zero`: середина энкодера либо словарь нулей по именам суставов, соответствующий выбранной URDF и сохранённым motor homing offsets.
- `encoder_resolution`: число отсчётов на оборот; пример использует 4096.
- `initial_flip`: начальное состояние reader.

Числа осей в примере демонстрационные: универсальной ориентации камеры под запястьем нет. Базовая ось Z предполагается направленной вверх. Для повёрнутого основания или изменённой кинематики нужна соответствующая модель. Пределы суставов не используются для нормировки углов.

```bash
# Задайте ARM_PORT, MOUNT_CONFIG и ORIENTATION_FILE для своего компьютера.
# Запускайте Python с установленными numpy и feetech-servo-sdk:
python tools/read_arm_orientation.py --port "$ARM_PORT" --mount "$MOUNT_CONFIG" \
  --output "$ORIENTATION_FILE"

# В ROS-окружении, вместо ранее запущенного экземпляра CameraNode:
ros2 run soarm_control camera_node --ros-args -p backend:=realsense \
  -p orientation_file:="$ORIENTATION_FILE"
```

Reader принимает `--urdf`, `--baudrate` (1000000), `--hz` (10). По умолчанию используется `config/so101_new_calib.urdf` из [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100/blob/main/Simulation/SO101/so101_new_calib.urdf), Apache-2.0; лицензия лежит рядом. Углы вычисляются из энкодеров с учётом заданного нуля, затем применяется кинематическая цепь SO101. Изменённые оси суставов эта утилита не поддерживает.

Доступны только повороты 0°/180°. Гистерезис +/-0.25 по нормированной вертикальной проекции и выдержка 0.4 с предотвращают частые переключения. При направлении взгляда почти вертикально (проекция гравитации <0.25) состояние удерживается. CameraNode считает telemetry свежей 0.7 с; файл обновляется атомарно. Это общая локальная файловая граница между Python-окружениями, а не сетевой интерфейс.

До использования проверьте две физические позы с противоположной ориентацией изображения. Полный hand-eye calibration и проверка всех креплений не выполнены.

## Просмотр

Запустите из корня клона в ROS-окружении:

```bash
python3 tools/wrist_preview.py --ros-args -p topic:=/cv/face_preview
```

Откройте http://localhost:8090/. По умолчанию сервер слушает `127.0.0.1` на порту 8090. Для удалённого просмотра используйте SSH-туннель `ssh -N -L 8090:127.0.0.1:8090 user@robot`. При смене `host` на сетевой адрес кадры будут доступны всем, кто может подключиться к порту. `/snapshot.jpg` возвращает JPEG или 503 при возрасте кадра более секунды. `/status` содержит свежесть, число кадров, среднюю частоту и последний результат CV; результат CV актуален только при свежем изображении. Для просмотра без детектора выберите topic `/camera/wrist/image_raw`.

## Интерфейсы и координаты

- `/camera/wrist/image_sensor_raw`: исходные BGR8 кадры, публикуются при наличии подписчика.
- `/camera/wrist/image_raw`: BGR8 кадры после выбора поворота, sensor-data QoS.
- `/camera/get_snapshot`: свежий JPEG после поворота без рамок; `GetSnapshot`.
- `/camera/wrist/orientation`: JSON `fresh`, `applied_rotation` и диагностика reader; без reader сообщает `mode=fixed`.
- `/cv/face_target` содержит координаты в пикселях исходного сенсора. Поле `sensor_fault` отличает сбой ориентации от обычной потери лица. Для расчёта движения также нужен `/camera/wrist/camera_info`. Встроенный V4L2-бэкенд не публикует калибровку камеры.
- `/cv/face_preview`: изображение с рамками, confidence, выбранным центром и состоянием ориентации.
- `/cv/face_status`: bbox, confidence, выбранная цель и ориентация.
- `/cv/face_center`: PointStamped, x/y нормированы по width/height, z=0. Header взят из кадра. При устаревшей ориентации центр не публикуется.

Центр относится к **повёрнутому изображению**, frame `wrist_camera_display_rot0_optical_frame` или `wrist_camera_display_rot180_optical_frame`, а не к физической optical frame. Прежде чем управлять рукой, преобразуйте его обратно: для 180° в пикселях `x_sensor=width-1-x`, `y_sensor=height-1-y`. Динамический TF и CameraInfo для повёрнутой системы ещё не публикуются; не подавайте эти координаты напрямую в геометрический контроллер.

## Проверки и ограничения

На оборудовании проверялись RGB, JPEG snapshot, детекция лица и два положения одного крепления. Переносимость на другие устройства требует проверки. Ориентация примерного крепления не является универсальной калибровкой. Частота зависит от компьютера; аппаратное ускорение не включено. Переподключение после USB unplug реализовано с очисткой кадра и повторными попытками; см. face-tracking.md. Автозапуск пока не настроен. Физическое слежение требует отдельного операторского запуска.

Математику ориентации и гистерезис можно проверить без ROS и оборудования:

```bash
python3 -m pytest soarm_control/test/test_wrist_orientation.py
```
