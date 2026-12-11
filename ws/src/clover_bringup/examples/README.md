# Примеры и команды Clover (ROS 2 Jazzy)

Для скриптов с `rospy` используйте `navigate_wait` и `land_wait` из `clover.flight`.
В [legacy_flight.py](legacy_flight.py) показаны взлёт и посадка с ограниченным временем ожидания.

## Быстрые команды в терминале

* Генерация карты ArUco (поддерживаются оба синтаксиса):
  ```bash
  ros2 run aruco_pose genmap.py 0.33 4 4 1 1 0 -o ~/maps/map.txt
  rosrun aruco_pose genmap.py 0.33 4 4 1 1 0 -o ~/maps/map.txt
  genmap 0.33 4 4 1 1 0 -o ~/maps/map.txt
  ```
* Самодиагностика дрона:
  ```bash
  ros2 run clover_peripherals selfcheck
  rosrun clover selfcheck.py
  ```
* Управление LED-лентой:
  ```bash
  ros2 run clover_peripherals clover-led fill 0 255 0
  ros2 run clover_peripherals clover-led rainbow
  ros2 run clover_peripherals clover-led off
  ```
* Телеметрия и посадка из консоли:
  ```bash
  ros2 run clover_peripherals clover-telemetry
  rosservice call /get_telemetry "{}"
  rosservice call /land "{}"
  ```
* Перезапуск полётного стека после правки `~/clover.yaml` или `~/maps/map.txt`:
  ```bash
  sudo systemctl restart clover
  ```
