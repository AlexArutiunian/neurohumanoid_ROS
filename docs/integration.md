# Интеграция ROS 2 Humble

Duplex -> MainLogic -> ArmControl. Результат возвращается обратно по Action.

## Duplex

Содержательная часть: https://github.com/SupSun13/g1-g1_keks_live

Сергей сохраняет существующие аудиопотоки, эхоподавление, GPT Live и обработку диалога.
Вместо запуска ros_wave.sh обработчик wave_hand вызывает DuplexNode.request_tool(call_id, 'wave_hand', args).
Метод возвращает Future: проверять done() и result() в существующем цикле dispatch, не блокировать аудио.
Для ROS executor нужен отдельный поток или процесс; Python-окружение голоса и Humble нужно проверить на совместимость.
Если нужен отдельный процесс, использовать тот же Action через адаптер.
В Duplex нет arm_sdk, LocoSDK, прямых вызовов /api/arm/request и запуска движений.
end_dialog остаётся локальной функцией. Для inspect_scene использовать /camera/get_snapshot напрямую (см. ниже). В репозитории Сергея этот переход ещё не сделан.

## CameraNode и CV

Только `g1_control/nodes/camera_node.py` открывает физические камеры. Остальные получают данные по ROS 2 напрямую, не через MainLogic. Никакого realsense2_camera.

- Передняя USB-вебкамера: OpenCV/V4L2, MJPEG, физический USB-порт из [репозитория Сергея](https://github.com/SupSun13/g1-g1_keks_live/blob/main/scene_camera.py).
- Нижняя RealSense D435i: pyrealsense2, захват RGB и глубины, rs.align в цветовую камеру из [cv-sorter](https://github.com/neurobiomorphic-technologies-Lab-MIPT/neurohumanoid_sensors/blob/cv-sorter/robot_camera_streamer.py).
- У каждой камеры свой поток захвата и буфер последнего кадра. Обработка у подписчиков независима. Видеотопики: BEST_EFFORT, KEEP_LAST, depth=1. При ошибке старый кадр не выдаётся как свежий.

| Интерфейс | Тип | Получатели |
|---|---|---|
| /camera/front/image_raw | sensor_msgs/Image, bgr8 | CV, LocoTracker |
| /camera/down/image_raw | sensor_msgs/Image, bgr8 | CV |
| /camera/down/depth/image_raw | sensor_msgs/Image, 16UC1 (мм) | CV |
| /camera/down/camera_info | sensor_msgs/CameraInfo | CV |
| /camera/get_snapshot | g1_interfaces/srv/GetSnapshot | Duplex |
| /camera/error | std_msgs/String | диагностика; подписка MainLogic в плане |

RGB и выровненная глубина RealSense имеют одинаковый timestamp и frame_id. Для получения координат относительно корпуса CV дополнительно нужны проверенные внешние параметры камер (TF); их пока не задаём. Нестандартные модели дисторсии RealSense сохраняются в camera_info как есть, их поддержку нужно проверить у потребителей.

Максим заменяет cv2.VideoCapture подпиской на /camera/front/image_raw (QoS sensor data). CV подписывается на нужную камеру и публикует результаты распознавания; LocoTracker и ArmControl могут читать координаты напрямую. Сами интерфейсы координат пока не утверждены.

Сергей заменяет открытие FFmpeg в inspect_scene вызовом /camera/get_snapshot. Запрос view: front, down или both; результат содержит success, status и два поля CompressedImage. Если кадр доступен, в data лежит JPEG, иначе поле пустое. status: ok, partial, camera_unavailable, invalid_view. Снимки обеих камер не аппаратно синхронизированы. Существующую склейку и base64 для GPT Live можно оставить в его проекте.

Запуск камеры отдельно, после сборки и source:

    ros2 run g1_control camera_node

Нужно установить OpenCV, NumPy и совместимый с Python ROS 2 Humble pyrealsense2. На G1 проверить USB-порт, серийный номер и режимы. Параметры front_device, down_serial, front_width, front_height, down_width, down_height, depth_width, depth_height, fps, front_enabled, down_enabled доступны через --ros-args -p. По умолчанию 640x480, 30 FPS; это стартовые параметры, не результат испытаний. Для мелких надписей можно подобрать более высокое постоянное RGB-разрешение. Не переключать профиль камеры ради отдельного запроса.

Проверка:

    ros2 topic hz /camera/front/image_raw
    ros2 service call /camera/get_snapshot g1_interfaces/srv/GetSnapshot "{view: both}"

В тестовом bringup камеры не запускаются автоматически. Перед запуском CameraNode остановить старые прямые захваты CV, трекера, FFmpeg и TCP-стример: ROS 2 сам по себе не запрещает стороннему процессу открыть USB. Реальная интеграция этих проектов ещё не выполнена.

## ArmControl

Штатный жест из ros_wave.py Сергея: /api/arm/request, API 7106, data=25 (wave_under_head).
Ответ /api/arm/response сопоставляется по ID запроса. accepted значит принят контроллером, а не физически завершён.
Повторная отправка при таймауте запрещена. Отмена пока не поддерживается.

## Приоритет

Трекинг в приоритете. MainLogic не выключает и не приостанавливает его.
Если трекер занят, жест отклоняется. Пока нет подтверждения конца штатного жеста,
на реальном роботе автоматическое приветственное махание пропускается.
Явная просьба может получить резерв только у свободного трекера.
При accepted или неопределённом результате резерв не освобождается автоматически:
оператор должен проверить состояние и вызвать /main_logic/confirm_motion_finished.
Это временное ограничение до появления достоверного сигнала завершения.

Максиму: https://github.com/Nepike/mipt-unitree-tracking

Добавить /loco/reserve_arm (g1_interfaces/srv/ReserveArm). При acquire:
- отказать, если трекинг активен или ещё удерживает arm_sdk или выполняет поворот ногами;
- иначе зарезервировать управление под reservation_id;
- повторный acquire с тем же ID идемпотентен;
- не начинать физический трекинг до release с тем же ID.
Проверка и захват должны быть атомарными с циклом управления трекера.
Не менять enabled и не останавливать текущий трекинг ради приветствия.
Обработку перезапуска, аварийного освобождения и подтверждения завершения нужно согласовать перед испытанием.
MockTrackerNode только имитирует этот контракт. Не использовать его на физическом роботе.

## Проверка без робота

В корне репозитория:

    source /opt/ros/humble/setup.bash
    colcon build
    source install/setup.bash
    ros2 launch g1_control bringup.launch.py

В другом терминале после source:

    ros2 service call /duplex/test_wave std_srvs/srv/Trigger "{}"
    ros2 service call /loco/mock_tracking std_srvs/srv/SetBool "{data: true}"
    ros2 service call /duplex/test_wave std_srvs/srv/Trigger "{}"

Первый запрос должен вернуть simulated в логе Duplex. Дождаться результата перед включением mock_tracking.
Второй запрос должен вернуть tracking_priority; трекинг остаётся активным.
Для возврата mock-трекера в idle:

    ros2 service call /loco/mock_tracking std_srvs/srv/SetBool "{data: false}"

Реальный режим ArmControl требует установленного unitree_api, настроенного DDS и настоящего
сервиса резервирования трекера. Не запускать его вместе со старым скриптом махания или mock_tracker.
Параметр dry_run должен быть согласован у MainLogic и ArmControl.
ROS 2 не является границей авторизации: резервирование защищает согласованные ноды,
но не сторонние DDS-публикаторы. Перед работой на роботе проверить все источники команд.

## Структура пакета

В `g1_control/nodes/` файлы с суффиксом `_node.py` содержат ROS 2-ноды, а не полные проекты участников. `camera_node.py` - захват камер; `duplex_node.py` - адаптер голосового проекта Сергея; `main_logic_node.py` - координатор; `arm_control_node.py` - контроллер жестов; `mock_tracker_node.py` - тестовая имитация. `g1_control/utils/` содержит вспомогательные модули `common.py` и `priority.py`. Имена ROS 2-топиков, сервисов, actions и нод сохраняются.
