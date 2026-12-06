# CloverOS для Raspberry Pi 4B

CloverOS - образ Clover 4 на Ubuntu Server 24.04 LTS и ROS 2 Jazzy. Он рассчитан на Raspberry Pi 4B с 2 GB RAM и сохраняет знакомые ROS-интерфейсы Clover 0.25.

## Что изменено

- Ubuntu 24.04 LTS, ROS 2 Jazzy и Python 3.12 вместо ROS 1.
- Настройка под Raspberry Pi 4B с 2 GB RAM: CycloneDDS, zram с zstd и облегчённые сервисы.
- Камера CSI передаёт быстрый уменьшенный поток для CV и отдельный 720p поток с частотой 5 FPS.
- Локальная офлайн-панель с 3D-визуализацией (включая карту ArUco на полу), картой маркеров с осями X/Y/Z, вкладкой «Калибровка», журналами, веб-терминалом и офлайн-документацией GitBook.
- Единый файл конфигурации `~/clover.yaml` вместо разрозненных `.launch`-файлов и удобные симлинки `~/maps`, `~/examples`.
- Wi-Fi настраивается через один файл `clover-wifi.ini`; без учётных данных включается точка доступа.
- Автокалибровка компаса и уровня горизонта запускается через 30 секунд после подключения FCU, затем каждые 2 минуты при дизарме.
- Встроен совместимый с Clever Show клиент; по умолчанию его служба выключена и не расходует ресурсы в обычном полёте.

## Отличия от оригинального Clover (ROS 1)

| Назначение | Оригинал (ROS 1) | CloverOS (ROS 2 Jazzy) |
|---|---|---|
| Пользователь и пароль SSH | `pi` / `raspberry` | `clover` / `clover` |
| Воркспейс | `~/catkin_ws` | `~/clover_ws` |
| Настройки модулей (камера, ArUco, LED, дальномер, optical flow) | `~/catkin_ws/src/clover/clover/launch/*.launch` | Единый файл **`~/clover.yaml`** |
| Карты ArUco | `~/catkin_ws/src/clover/aruco_pose/map/` | **`~/maps/`** |
| Примеры кода | `~/examples/` | **`~/examples/`** |
| Перезапуск стека | `sudo systemctl restart clover` | `sudo systemctl restart clover` |

> После правки `~/clover.yaml` или файлов в `~/maps/` пересобирать `colcon build` не нужно - достаточно перезапустить `sudo systemctl restart clover`.

## Первый запуск и Wi-Fi

При пустых `ssid` и `psk` дрон создаёт сеть `clover-XXXX` с адресом `192.168.11.1`. Стандартный пароль точки доступа - `cloverwifi`. Подключитесь к ней, откройте панель в браузере по адресу `http://192.168.11.1/` и при необходимости настройте роутер в файле `/boot/firmware/clover-wifi.ini`:

```ini
[wifi]
ssid=имя_сети
psk=пароль_роутера
ap_psk=cloverwifi
```

Заполните `ssid` и `psk`, чтобы подключить дрон к роутеру. Если подключение не установится за 30 секунд, система вернётся в режим точки доступа. Значение `ap_psk` задаёт пароль точки доступа и должно содержать не менее 8 символов. После редактирования файла перезагрузите дрон.

Вход по SSH и в веб-терминал выполняется под пользователем `clover` с паролем `clover`. Чтобы сменить пароль, подключитесь и выполните:

```bash
passwd
```

## Полезные команды в терминале

В образе доступны как нативные команды ROS 2, так и обёртки совместимости (`rosrun`, `rostopic`, `rosservice`, `rosnode`) для привычных команд из документации:

- **Генерация карты ArUco** (например, сетка 10×10, размер маркера 0.33 м, шаг 1 м):
  ```bash
  genmap 0.33 10 10 1 1 0 -o ~/maps/map.txt
  # или привычным способом:
  rosrun aruco_pose genmap.py 0.33 10 10 1 1 0 -o ~/maps/map.txt
  ```
- **Диагностика дрона (selfcheck):**
  ```bash
  ros2 run clover_peripherals selfcheck
  # или:
  rosrun clover selfcheck.py
  ```
- **Быстрые CLI-утилиты:**
  ```bash
  clover-telemetry          # текущая телеметрия
  clover-land               # экстренная посадка
  clover-led fill 0 255 0   # управление светодиодной лентой
  ```
- **Примеры автономного полёта на Python (ROS 2):** находятся в папке `~/examples/` (`flight.py`, `aruco_flight.py`, `telemetry.py`, `led_demo.py`, `camera_cv.py`).

## Clever Show

Подключите дрон и ноутбук к одной сети: укажите сеть роутера в `/boot/firmware/clover-wifi.ini`, затем на дроне выполните:

```bash
sudo clover-show on
```

Запустите оригинальный Clever Show сервер на ноутбуке. Клиент дрона обнаружит сервер в локальной сети. Для возврата в обычный режим Clover выполните:

```bash
sudo clover-show off
```

Проверить состояние можно командой `clover-show status`.