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

## Приоритет и передача управления

MainLogic не отключает трекинг и не определяет безопасность по углам суставов.
LocoTracker продолжает отслеживать цель, даже когда временно уступает управление движением.

При запросе wave_hand MainLogic вызывает /loco/reserve_arm (g1_interfaces/srv/ReserveArm).
Максим реализует этот сервис в [своём трекере](https://github.com/Nepike/mipt-unitree-tracking):

- acquire=true: трекер сам оценивает возможность безопасной передачи управления. Активный трекинг цели сам по себе не причина для отказа.
- Если робот устойчив, поворот ногами завершён и arm_sdk можно безопасно освободить, трекер плавно уступает управление. Проверки и допустимые пороги определяются в контроллере Максима и проверяются на G1.
- success=true возвращается только после фактического освобождения arm_sdk, прекращения управляющих команд и резервирования движения под reservation_id. Повторный acquire с тем же ID подтверждает существующий резерв, а не инициирует новую передачу.
- Если уступить сейчас нельзя, вернуть success=false; продолжить трекинг без изменений. Не ждать неопределённое время. MainLogic ждёт ответ не более 4 секунд. Не оставлять отложенную передачу после отказа.
- После acquire=true и success=true MainLogic вызывает ArmControl. Пока резерв действует, трекер продолжает обработку координат, но не отправляет команды движения.
- acquire=false с тем же ID освобождает резерв после подтверждённого завершения жеста. Трекер возобновляет управление по актуальной цели, если это безопасно.

Проверка, передача и резервирование должны быть согласованы с циклом управления трекера, чтобы исключить повторный захват arm_sdk в момент жеста. Нельзя считать weight=0 достаточным, если робот продолжает поворот ногами.

Штатный жест Сергея подтверждает принятие команды, а не её завершение. Поэтому в текущем реальном режиме автоматическое приветственное махание пропускается; явный запрос может получить резерв через безопасную уступку. При accepted или неопределённом результате резерв не освобождается автоматически: оператор проверяет состояние и вызывает /main_logic/confirm_motion_finished. После добавления достоверного сигнала завершения можно согласовать автоматическое возвратное переключение и приветственные жесты.

MockTrackerNode только имитирует ответ трекера о возможности уступить управление. Не использовать его на физическом роботе.

## Выбор нод при запуске

Общий launch запускает только выбранные ноды. Все параметры необязательны, значения true/false.

| Параметр | По умолчанию | Что запускает |
|---|---|---|
| main_logic | true | MainLogic |
| arm | true | ArmControl в dry_run |
| duplex | true | ROS 2-адаптер Duplex |
| mock_tracker | true | тестовый трекер |
| camera | false | реальные камеры |
| tracker | false | внешний LocoTracker |
| cv | false | внешний CV |
| listen | false | внешний Listen |
| speak | false | внешний Speak |

Например, запустить только MainLogic и камеру:

    ros2 launch g1_control bringup.launch.py camera:=true arm:=false duplex:=false mock_tracker:=false

Для каждой ноды можно задать пакет и executable параметрами <имя>_package и <имя>_executable. Для tracker, cv, listen, speak их нужно указать при включении: реализации пока отсутствуют в этой репе. Пакеты должны быть установлены в доступном ROS 2 workspace и его setup.bash подключен перед запуском. Например, для будущего пакета CV (имена условные):

    ros2 launch g1_control bringup.launch.py cv:=true cv_package:=my_cv cv_executable:=cv_node

Для настоящего трекера обязательно mock_tracker:=false. Одновременно запускать их нельзя. Если включена нода без заданного пакета или executable, launch сообщает об ошибке до запуска процессов. Остальные ноды можно запускать отдельно, в том числе из других окружений, не включая их в общий launch.

MainLogic и ArmControl в этом launch остаются в dry_run. CameraNode открывает физические камеры, а внешние пакеты могут управлять реальным оборудованием в зависимости от своей реализации. Этот launch не является проверкой безопасности реального робота.

Список параметров:

    ros2 launch g1_control bringup.launch.py --show-args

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
Второй запрос должен вернуть tracking_priority: mock-трекер имитирует занятость движения.
Для возврата mock-трекера в состояние, допускающее уступку:

    ros2 service call /loco/mock_tracking std_srvs/srv/SetBool "{data: false}"

Реальный режим ArmControl требует установленного unitree_api, настроенного DDS и настоящего
сервиса резервирования трекера. Не запускать его вместе со старым скриптом махания или mock_tracker.
Параметр dry_run должен быть согласован у MainLogic и ArmControl.
ROS 2 не является границей авторизации: резервирование защищает согласованные ноды,
но не сторонние DDS-публикаторы. Перед работой на роботе проверить все источники команд.

## Структура пакета

В `g1_control/nodes/` файлы с суффиксом `_node.py` содержат ROS 2-ноды, а не полные проекты участников. `camera_node.py` - захват камер; `duplex_node.py` - адаптер голосового проекта Сергея; `main_logic_node.py` - координатор; `arm_control_node.py` - контроллер жестов; `mock_tracker_node.py` - тестовая имитация. `g1_control/utils/` содержит вспомогательные модули `common.py` и `priority.py`. Имена ROS 2-топиков, сервисов, actions и нод сохраняются.
