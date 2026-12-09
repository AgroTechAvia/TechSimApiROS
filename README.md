# TechSimApiROS

ROS 2 bridge for the sensors and telemetry of AgroTechSim. The current bridge
targets **ROS 2 Lyrical**, **agrotechsimapi 1.2.0**, **InavMSPApi 1.1.0** and
AgroTechSim 1.2 and **OpenCV 4.13.0.92**. It supports sensor data and flight control.

## Установка

Пример для Ubuntu 26.04 и ROS 2 Lyrical. Симулятор должен быть доступен по
сети из Ubuntu/WSL. В стандартном NAT-режиме WSL адресом Windows обычно
является шлюз из `ip -4 route show default`, а не `127.0.0.1`. RPC-порт
симулятора вычисляется как базовый порт 8080 + ID дрона; для дрона 0
подтверждены RPC 8080 и внешний MSP 5762. Фактические настройки могут отличаться.

```bash
sudo apt install python3-venv python3-pip python3-pytest \
  python3-colcon-common-extensions ros-lyrical-rviz2 \
  ros-lyrical-teleop-twist-keyboard
source /opt/ros/lyrical/setup.bash

# ROS-модули ОС остаются доступны из виртуального окружения.
python3 -m venv --system-site-packages ~/techsim-ros-venv
source ~/techsim-ros-venv/bin/activate
python -m pip install 'agrotechsimapi==1.2.0' 'inavmspapi==1.1.0' \
  'opencv-python==4.13.0.92' 'opencv-contrib-python==4.13.0.92'

mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/AgroTechAvia/TechSimApiROS.git
cd ~/ros2_ws

# ROS-скрипты системы могут использовать /usr/bin/python3. Укажите им зависимости
# из виртуального окружения; для Ubuntu 26.04 здесь используется Python 3.14.
export PYTHONPATH="$VIRTUAL_ENV/lib/python3.14/site-packages:${PYTHONPATH:-}"
colcon build --packages-select computer_vision_functionality
source install/setup.bash
```

В каждом новом терминале активируйте ROS, виртуальное окружение и workspace,
а также повторите `export PYTHONPATH=...`. Если используете другую версию Python,
скорректируйте каталог `python3.14` на версию интерпретатора ROS.

## Запуск

Примеры ниже запускаются по отдельности: `vision.launch.py` использует
самостоятельную камеру и не запускается одновременно с общим клиентом.

```bash
# Общий API-клиент, камера, 3D-лидар и кинематика (RPC 8080, MSP 5762).
ros2 launch computer_vision_functionality sensors.launch.py ip_address:=127.0.0.1

# При необходимости включите дополнительные узлы:
ros2 launch computer_vision_functionality sensors.launch.py \
  ip_address:=127.0.0.1 scan:=true rangefinder:=true radar:=true \
  gps:=true msp_telemetry:=true aruco:=true

ros2 launch computer_vision_functionality vision.launch.py ip_address:=127.0.0.1
ros2 launch computer_vision_functionality lidar.launch.py ip_address:=127.0.0.1 color:=true
```

Стандартные `visualization.launch.py`, `sensors.launch.py` и
`keyboard_flight.launch.py` используют один экземпляр `HighLevelSimClient`.
Нода `teleop_control` владеет подключением; остальные ноды обмениваются
данными через ROS-топики и сервисы. Эти launch-файлы требуют доступности
одновременно RPC и MSP: без MSP общая нода не подключится. Положение, скорость и цветной кадр
публикуются из кэша клиента: отдельные RPC-запросы для них не создаются.
При запуске экземпляра API отправляется сброс RC и разоружение; это относится
и к запуску визуализации. Взлёт автоматически выполняет только
`keyboard_flight.launch.py`. Не запускайте и не останавливайте ноду-владельца
во время полёта.

Кинематика внутри API запрашивается с частотой профиля (для `edu-ext`
55 Гц), в ROS она публикуется до 10 Гц. Камера запрашивается и публикуется
до 1 Гц; 3D-лидар — до 5 Гц. Публикуются только новые образцы. Фактическая
частота зависит от работы симулятора и RPC. Интервал внутреннего таймера
камеры устанавливается для зафиксированной версии TechSimApi 1.2.0;
внутренний опрос дальномера этого API также выполняется с этой частотой.

Узлы `gps` и `msp_telemetry` подключаются к MSP по TCP отдельно от RPC; порт
можно задать аргументом `msp_port` (по умолчанию 5762). Их необходимо включать
только при доступном INAV MSP. Параметры каждого узла, включая адрес, порт,
`rate_hz`, идентификаторы датчиков и имена топиков, можно задать стандартными
средствами ROS 2 через `--ros-args -p` или YAML.

Основные launch-файлы поддерживают режимы камеры через параметр
`capture_type`. Также доступна отдельная низкоуровневая нода; её следует
запускать только после остановки общего клиента и его издателя камеры.
Пример отдельного запуска тепловизионной камеры:

```bash
ros2 run computer_vision_functionality get_image_from_sim_node --ros-args \
  -p host_ip:=127.0.0.1 -p port:=8080 -p camera_id:=0 -p capture_type:=thermal
```

`capture_type` соответствует именам `CaptureType` из API: `color`,
`thermal`, `depth`, `spectrum_color`, `spectrum_NIR`, `spectrum_SWIR`,
`spectrum_RE`, `spectrum_R`, `spectrum_G`, `spectrum_B`. Формат и
разрешение изображения определяются текущей реализацией API; в частности,
`depth` является изображением API, а не гарантированной метрической картой
глубины.


## Запуск с RViz

После сборки и подключения workspace:

```bash
ros2 launch computer_vision_functionality visualization.launch.py ip_address:=<адрес_симулятора>
```

Запускаются камера, 3D-лидар, кинематика, распознавание ArUco и RViz.
В RViz настроены система координат `odom`, оси TF, цветное облако точек и изображение
с отмеченными маркерами. Цвет облака запрашивается у симулятора и передаётся
в поле `rgb`. Для отключения запроса используйте `lidar_color:=false` и
выберите в RViz для Lidar параметр Color Transformer: FlatColor. TF дрона `odom -> base_link` строится по кинематике,
а TF лидара `base_link -> lidar_0_link` — по данным о креплении из API.
Изображение и обработку ArUco можно отключить аргументами `camera:=false`
и `aruco:=false`; RViz отключается через `rviz:=false`.

Параметры камеры и маркеров хранятся в `config/visualization.yaml`. После
изменения исходного файла пересоберите пакет или передайте собственный файл:
`parameters_file:=/полный/путь/к/файлу.yaml`. Для камеры 640×480 по
умолчанию используются параметры из примера API для изображения 320×240,
масштабированные вдвое. Размер маркера установлен 0,4 м. Эти параметры
предварительные: для точных координат проверьте калибровку реальной камеры,
коэффициенты искажения и словарь маркеров. Размер чёрного квадрата задаётся
аргументом launch `marker_size` в метрах; он имеет приоритет над YAML.
Например, размер можно задать аргументом `marker_size:=0.4`.
Если ArUco-нода уже работает, передайте размер при её запуске: второй launch
переиспользует существующую ноду и не изменяет её параметры.

Симулятор не передаёт здесь положение камеры относительно корпуса.
Статическая трансформация включена по умолчанию; её положение можно задать
параметрами `camera_x`, `camera_y`, `camera_z` или отключить через
`camera_tf:=false` при использовании другого источника TF.
Ориентацию задают `camera_qx`, `camera_qy`, `camera_qz`, `camera_qw`.
Значения по умолчанию предполагают камеру в начале `base_link`, направленную
вперёд, с обычными оптическими осями ROS; это приближение, а не измеренное
положение. Без корректного TF камеры маркеры не отображаются в общей системе
координат RViz.




## Параметры основных launch-файлов

Оба файла `visualization.launch.py` и `keyboard_flight.launch.py`
принимают одинаковые основные параметры:

| Параметр | По умолчанию | Назначение |
|---|---:|---|
| `drone_preset` | `edu-ext` | PID-профиль API |
| `step_size` | 0.25 | шаг XY, м |
| `height_step` | 0.25 | шаг высоты, м |
| `yaw_step_degrees` | 10.0 | шаг поворота, градусы |
| `lidar_channels` | 16 | число каналов |
| `lidar_points` | 512 | точек на канал |
| `lidar_color` | true | запрос RGB |
| `lidar_rate_hz` | 5.0 | частота лидара, Гц |
| `camera_id` | 0 | номер камеры |
| `camera_rate_hz` | 1.0 | частота камеры, Гц |
| `capture_type` | `color` | режим камеры из `CaptureType` |
| `aruco` | true | запуск распознавания |
| `marker_size` | 0.4 | размер стороны чёрного квадрата, м |

Например:
```bash
ros2 launch computer_vision_functionality visualization.launch.py \
  ip_address:=172.27.16.1 lidar_channels:=8 lidar_points:=256 \
  lidar_color:=false lidar_rate_hz:=5.0 camera_id:=0 camera_rate_hz:=1.0 \
  capture_type:=color aruco:=true marker_size:=0.4
```

Если общая нода уже работает, её настройки камеры и управления должны
совпадать с аргументами второго launch: для изменения перезапустите ноду,
которая владеет клиентом. Уже работающие лидар и ArUco также переиспользуются;
их параметры задаются при первом запуске. `aruco:=false` не останавливает
уже запущенную ноду. При отключённом ArUco в RViz для камеры выберите топик
`/drone_vision/image_from_sim` вместо `image_with_marks`.

API 1.2.0 не имеет публичного переключателя режима для высокоуровневого
кадра, поэтому адаптер использует внутренний клиент API, зафиксированного
версией 1.2.0. Его внутренние обработчики ArUco и цветовых объектов могут
давать некорректные результаты на нецветных изображениях.

## Общий запуск с клавиатурой

В терминале WSL с активированным ROS workspace:

```bash
ros2 launch computer_vision_functionality keyboard_flight.launch.py \
  ip_address:=<адрес_симулятора>
```

Launch проверяет общую ноду `teleop_control` и издателей изображения,
CameraInfo, изображения ArUco, облака, позы и TF. При отсутствии общей ноды
он запускает её; существующий клиент переиспользуется после проверки адреса,
портов и профиля. При несовпадении настроек нужно перезапустить общий клиент
или задать совпадающие параметры. Недостающие сенсорные ноды запускаются
отдельно, повторные издатели позы и камеры не создаются. Проверка наличия
издателей не подтверждает, что данные поступают.

После подключения управление **автоматически отправляет ARM и запускает
взлёт** на высоту, заданную профилем API. Для выбора профиля используйте
`drone_preset`: встроены `edu-ext`, `edu-constructor`, `edu`;
можно указать имя собственного сохранённого профиля. По умолчанию выбран
`edu-ext`. Параметр `drone_name` (по умолчанию `EDU_EXTENDED`) в API 1.2.0
используется для высоты взлёта, но не выбирает PID. Встроенный `edu-ext`
имеет статус `needs_review`; проверьте настройки на выбранной модели. Например:
`drone_preset:=edu-ext drone_name:=EDU_EXTENDED`. Если ARM или взлёт вернул ошибку, управление не
переходит к режиму клавиатуры.

Вводите команды в терминале запуска, используя английскую раскладку:

| Клавиши | Действие |
|---|---|
| W / S | Вперёд / назад относительно дрона |
| A / D | Влево / вправо относительно дрона |
| Q / E | Поворот влево / вправо |
| Z / X | Подняться / опуститься |
| Пробел | Прервать текущий шаг |
| P | Посадка |
| Ctrl+C | Завершить запуск |

Шаги задаются параметрами `step_size` (0,25 м), `height_step` (0,25 м)
и `yaw_step_degrees` (10°); максимальная скорость XY — `max_speed`
(0,5 м/с). Перемещения выполняются по одному; нажатия во время выполнения
не ставятся в очередь. Оси XY привязаны к дрону: после поворота W
по-прежнему направляет его вперёд.

Важно: API отправляет сброс RC при подключении и разоружение при закрытии
управляющей ноды. Перед Ctrl+C выполните посадку клавишей P. При неполном
наборе топиков одной камеры или отсутствии TF при уже запущенных датчиках
launch останавливается с сообщением о конфликте вместо создания дубликата.

## Пошаговое управление с клавиатуры

`teleop.launch.py` запускает общую ноду, если её ещё нет, либо
переиспользует существующую. Подключение `HighLevelSimClient.connect()`
сбрасывает RC-состояние и отправляет разоружение; завершение общей ноды вызывает
`disconnect()`, который также разоружает дрон. Если общий клиент запущен
через визуализацию, не завершайте визуализацию во время полёта.

```bash
ros2 launch computer_vision_functionality teleop.launch.py \
  ip_address:=<адрес_симулятора> step_size:=0.25 max_speed:=0.5
```

В другом терминале после активации того же ROS workspace:

```bash
ros2 service call /teleop/arm std_srvs/srv/Trigger "{}"
ros2 service call /teleop/takeoff std_srvs/srv/Trigger "{}"
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Каждая команда с ненулевыми `linear.x/y` в `/cmd_vel` задаёт один шаг
в системе `base_link` длиной `step_size` (метры); направление берётся из
компонентов команды. Клавиши стандартного `teleop_twist_keyboard`:
`i` — +X, `,` — −X, `Shift+J` — +Y, `Shift+L` — −Y.
Для диагоналей доступны `Shift+U/O/M/>`. Нулевая команда (например,
пробел) прерывает текущий переход. Пока переход выполняется, новые команды
движения игнорируются. Это пошаговое управление через
`go_to_xy("base_link", ...)`, а не управление скоростью: численные значения
`cmd_vel` задают только направление шага. Высота изменяется клавишами `t` и `b` с шагом `height_step`
(по умолчанию 0,25 м), поворот — `j` и `l` с шагом
`yaw_step_degrees` (по умолчанию 10°). Допустимые высоты по умолчанию —
от 0,3 до 20 м: параметры `min_height` и `max_height`. Один шаг может
содержать только один тип движения: XY, высота или поворот.

Для посадки после окончания перехода:

```bash
ros2 service call /teleop/land std_srvs/srv/Trigger "{}"
```

Высота взлёта определяется `drone_name`, а PID — отдельно параметром
`drone_preset` (совместимый старый параметр `calibration`). Перед
использованием проверьте профиль на выбранной модели.

## Топики

| Топик | Тип | Данные |
|---|---|---|
| `/drone_vision/image_from_sim` | `sensor_msgs/Image` | Кадр выбранной камеры, `bgr8` или `mono8` |
| `/drone_vision/camera_info` | `sensor_msgs/CameraInfo` | Размер и переданная пользователем калибровка |
| `/drone_vision/image_with_marks` | `sensor_msgs/Image` | Изображение с найденными ArUco |
| `/drone_vision/markers_tf` | `geometry_msgs/TransformStamped` | Поза маркера при наличии калибровки |
| `/drone_sensors/point_cloud` | `sensor_msgs/PointCloud2` | Организованное облако 3D-лидара, опционально с RGB |
| `/drone_sensors/scan` | `sensor_msgs/LaserScan` | Двумерный скан вращающегося лидара |
| `/drone_sensors/range` | `sensor_msgs/Range` | Дальномер; `NaN` — нет попадания или датчик недоступен |
| `/drone_sensors/radar` | `std_msgs/Float32` | Расстояние радара в метрах; `NaN` — нет цели |
| `/drone_state/pose` | `geometry_msgs/PoseStamped` | Положение и ориентация в начальной системе координат |
| `/drone_state/velocity` | `geometry_msgs/TwistStamped` | Линейная и угловая скорости в начальной системе координат |
| `/drone_sensors/gps` | `sensor_msgs/NavSatFix` | GPS через MSP; высота `NaN`, так как её геодезическая система не подтверждена |
| `/drone_sensors/imu_raw` | `std_msgs/Int32MultiArray` | Сырые значения MSP: accel XYZ, gyro XYZ, magnetometer XYZ |
| `/drone_state/barometric_altitude` | `std_msgs/Float32` | Барометрическая высота MSP, м |
| `/drone_state/battery_voltage` | `std_msgs/Float32` | Напряжение, В |
| `/drone_state/battery_current` | `std_msgs/Float32` | Ток в соответствии со знаком MSP, А |
| `/drone_state/battery_consumed_mah` | `std_msgs/Float32` | Расход ёмкости, мА·ч |

ROS-время в заголовках — время публикации мостом данных из кэша API, а не
время получения данных на стороне симулятора. IMU публикуется в сыром виде: масштабирование
зависит от контроллера и не должно трактоваться как SI. Дальность, радиус
обзора и привязка физических датчиков к `frame_id` должны соответствовать
конфигурации выбранного дрона.

Для `LaserScan` преобразование углов учитывает реализацию 2D-лидара
симулятора 1.2, где первые два шага выполняются до первого луча и направление
углов противоположно ROS FLU. Поведение других версий симулятора следует
проверять отдельно.

3D-облако использует систему координат и двоичный формат, возвращённые API.
По умолчанию TF датчика не публикуется. Если симулятор возвращает трансформацию
крепления, её можно включить параметром `publish_sensor_tf:=true` и задать
`parent_frame_id` (по умолчанию `base_link`). Остальные TF между корпусом,
камерой и датчиками настраиваются отдельно в соответствии с моделью дрона.

## Калибровка камеры и ArUco

Узел публикует TF `camera_optical_frame → marker_<id>` при обнаружении
маркера и наличии корректных `CameraInfo`. В общем launch предварительно
настроена матрица из примера API, масштабированная на 640×480, и размер
маркера 0,4 м. Они подходят для первой проверки, но не заменяют измеренную
калибровку. Значение `CameraInfo.k[0] == 0` означает, что камера не
откалибрована и позы маркеров публиковаться не будут. Параметры находятся
в `config/visualization.yaml`; словарь должен совпадать с маркерами сцены.

TF крепления камеры по умолчанию предполагает направленную вперёд камеру
в начале `base_link`. Точное положение камеры на дроне необходимо уточнить
через `camera_x/y/z`; смещение в визуализации будет приблизительным.

## Проверка

В новом терминале подключите ROS, виртуальное окружение и собранный workspace:

```bash
source /opt/ros/lyrical/setup.bash
source ~/techsim-ros-venv/bin/activate
source ~/ros2_ws/install/setup.bash
export PYTHONPATH="$VIRTUAL_ENV/lib/python3.14/site-packages:${PYTHONPATH:-}"
cd ~/ros2_ws/src/TechSimApiROS
python3 -m pytest -q tests/test_cached_publishers.py tests/test_conversions.py
python3 tests/integration_shared_api_check.py
python3 tests/api_image_check.py
python3 tests/integration_rpc_check.py
python3 tests/integration_msp_check.py
```

Интеграционные проверки запускают локальные имитаторы RPC и MSP и не требуют
запущенного симулятора. Для проверки с работающим симулятором выполните
`python3 tests/live_probe.py --host <адрес_симулятора>`. Для проверки всех режимов камеры: `python3 tests/live_camera_check.py --host <адрес_симулятора>`. Для проверки реальных
датчиков и систем координат
необходимо отдельно подключиться к симулятору и дрону с нужными датчиками.