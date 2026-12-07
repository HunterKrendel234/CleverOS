# CloverOS для Raspberry Pi 4B

CloverOS — образ для Clover 4 на Ubuntu Server 24.04 LTS и ROS 2 Jazzy. Он рассчитан на Raspberry Pi 4B с 2 ГБ оперативной памяти и сохраняет знакомые интерфейсы Clover 0.25.

**Простыми словами.** Raspberry Pi включает камеру, читает датчики и передаёт команды полётному контроллеру PX4. Состояние дрона можно проверить с телефона или ноутбука в локальной веб-панели. Там же доступна документация без интернета.

## Что изменено

- Ubuntu 24.04 LTS, ROS 2 Jazzy и Python 3.12 вместо ROS 1.
- Для первого полётного сценария используйте `CloverClient`. Для собственных узлов доступен нативный `rclpy`, а слой совместимости позволяет запускать поддерживаемые скрипты Clover v0.25 на `rospy` и `clover.srv`.
- Настройка под Raspberry Pi 4B с 2 GB RAM: CycloneDDS, zram с zstd и облегчённые сервисы.
- Камера CSI снимает в 800×600 (4:3) с калибровкой `fisheye_cam_800x600.yaml`. Поток `/main_camera/image_raw` (320×240, 30 кадров/с) используется для компьютерного зрения, ArUco и Optical Flow. Поток `/main_camera/image_raw_throttled` (800×600, 5 кадров/с) подходит для распознавания QR-кодов, а его JPEG-вариант `/main_camera/image_raw_throttled/compressed` — для HD в панели и просмотра с ПК.
- ArUco по умолчанию отключён в `~/clover.yaml`. Это снижает нагрузку на Raspberry Pi и позволяет использовать Optical Flow без переключения на оценку позиции по меткам (VPE).
- Локальная офлайн-панель с 3D-визуализацией (включая карту ArUco на полу), картой маркеров с осями X/Y/Z, вкладкой «Калибровка», журналами, веб-терминалом и офлайн-документацией GitBook.
- Настройки модулей собраны в `~/clover.yaml`, карты доступны в `~/maps`, примеры программ — в `~/examples`.
- Wi-Fi настраивается через один файл `clover-wifi.ini`; без учётных данных включается точка доступа.
- `clover-autocalib.service` проверяет условия через 30 секунд после подключения PX4 и затем каждые 120 секунд. Для калибровки гироскопа и уровня горизонта дрон должен стоять неподвижно, быть разоружённым и иметь свежее показание VL53L1X, подтверждающее, что он на земле. Служба посылает две команды PX4 241 (`param1=1`, затем `param5=2`). Если движение или подъём заметно меняют дистанцию либо показание пропадает, цикл прерывается с красным сигналом ленты.
- Лента WS281x показывает сигналы Clover v0.25. При загрузке она белая, при подключении PX4 с выключенным пультом показывает радугу. С активным пультом `STABILIZED` — зелёный, `ALTCTL` — жёлтый, `POSCTL` — синий, `OFFBOARD` — фиолетовый, `ACRO` — оранжевый. Красное мигание сообщает о потере связи или низком заряде. Для своего эффекта используйте `/led/set_effect` или `clover-led`.
- Встроен совместимый с Clever Show клиент; по умолчанию его служба выключена и не расходует ресурсы в обычном полёте.

## Отличия от оригинального Clover (ROS 1)

| Назначение | Оригинал (ROS 1) | CloverOS (ROS 2 Jazzy) |
|---|---|---|
| Пользователь и пароль SSH | `pi` / `raspberry` | `clover` / `clover` |
| Воркспейс | `~/catkin_ws` | `~/clover_ws` |
| Настройки модулей (камера, ArUco, LED, дальномер, optical flow) | `~/catkin_ws/src/clover/clover/launch/*.launch` | Единый файл **`~/clover.yaml`** |
| Карты ArUco | `~/catkin_ws/src/clover/aruco_pose/map/` | **`~/maps/`** (старый путь доступен по симлинку) |
| Примеры кода | `~/examples/` | **`~/examples/`** |
| Перезапуск стека | `sudo systemctl restart clover` | `sudo systemctl restart clover` |

> После правки `~/clover.yaml` или файлов в `~/maps/` пересобирать `colcon build` не нужно - достаточно перезапустить `sudo systemctl restart clover`.

## Первый запуск и Wi-Fi

1. [Запишите образ на microSD](ws/src/clover_web/www/docs-new/image.html) и включите Raspberry Pi.
2. Подключитесь к сети `clover-XXXX` с паролем `cloverwifi` и откройте в браузере `http://192.168.11.1/`. Если дрон уже подключён к роутеру, откройте `http://clover.local/` или IP-адрес дрона в этой сети.
3. На вкладке «Обзор» проверьте видео, батарею и дальномер. На вкладке «Калибровка» проверьте, что PX4 подключён, а дрон разоружён (`DISARMED`).
4. Откройте веб-терминал или подключитесь по SSH как `clover` с паролем `clover`. Для проверки на столе снимите винты. Запустите `ros2 run clover_peripherals selfcheck` и устраните ошибки перед полётом.

Если хотите подключить дрон к роутеру, отредактируйте `/boot/firmware/clover-wifi.ini`.

```ini
[wifi]
ssid=имя_сети
psk=пароль_роутера
ap_psk=cloverwifi
```

Пустые `ssid` и `psk` оставляют дрон в режиме точки доступа. Если подключение к указанной сети не установится за 30 секунд, система вернётся в этот режим. Для `ap_psk` используйте не менее восьми символов. После редактирования файла перезагрузите дрон.

Вход по SSH и в веб-терминал выполняется под пользователем `clover` с паролем `clover`. Чтобы сменить пароль, подключитесь и выполните:

```bash
passwd
```

## Первое висение над метками ArUco

Для полёта по меткам в существующей секции `features:` файла `~/clover.yaml` установите следующие значения.

```yaml
features:
  aruco: true
  aruco_detect: true
  aruco_map: true
  aruco_vpe: true
```

Сохраните файл и перезапустите стек.

```bash
sudo systemctl restart clover
```

1. Разложите на ровном полу метки, которые соответствуют файлу карты в `~/maps/`. Проверьте освещение, резкость и распознавание в потоке `aruco detect debug`.
2. В QGroundControl включите в `EKF2_EV_CTRL` флаги **Horizontal position** и **Yaw** (биты 0 и 3, значение `9`, если включены только они). Для PX4 со старым `EKF2_AID_MASK` включите флаги **vision position** и **vision yaw** (биты 3 и 4). Проверьте, что PX4 получает стабильную локальную позицию и высоту.
3. На свободной площадке над метками включите с пульта режим **Position** (`POSCTL`), взлетите вручную на небольшую высоту и проверьте, что дрон держит место при отпущенных стиках горизонтального движения. Если он дрейфует или теряет метки, посадите его и проверьте настройки перед автономным полётом.

В комплекте есть [подробная настройка ArUco](ws/src/clover_web/www/docs-new/aruco.html#first-hover). На дроне она доступна в новой документации по адресу `/docs-new/aruco.html`.

## Первый автономный взлёт и посадка

После успешного висения в Position освободите пространство вокруг дрона и держите пульт под рукой. Сохраните пример как `flight.py` и запустите в терминале дрона командой `python3 flight.py`. Дрон поднимется примерно на метр и сядет.

```python
#!/usr/bin/env python3
import rclpy
from rclpy.executors import ExternalShutdownException
from clover_peripherals.clover_client import CloverClient


def main() -> None:
    rclpy.init()
    clover = CloverClient("first_flight")
    try:
        clover.navigate_wait(z=1.0, frame_id="body", auto_arm=True)
        clover.land_wait()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        clover.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
```

`navigate_wait` ждёт достижения цели, а `land_wait` — разоружения после посадки. `get_telemetry` читает режим, позицию и батарею, `set_effect` меняет цвет и эффект ленты. Остальные примеры есть в [руководстве по Python](ws/src/clover_web/www/docs-new/programming.html) и на дроне в `~/examples/`.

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
- **Примеры автономного полёта на Python (ROS 2):** находятся в папке `~/examples/` (`flight.py`, `aruco_flight.py`, `telemetry.py`, `led_demo.py`, `camera_cv.py`). Скрипты в стиле ROS 1 из документации Clover также работают напрямую.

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
