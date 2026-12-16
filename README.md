# fpv_course

Автономний політ БПЛА за маршрутом у лабіринті Gazebo: зліт, побудова карти (SLAM), планування шляху алгоритмом Дейкстри, обхід перешкод і посадка.

Курсовий проєкт, Данило Рачкевич, група ІР-33.

Варіант 19: маршрут R05, Dijkstra (8 сусідів, h = 0), безпечний відступ 0,8 м, швидкість до 0,5 м/с, досліджуваний параметр — згладжування маршруту.

Старт — стандартний для світу `maze`, (0, 0). За формулою `x = x0 − Δx` точка 4 маршруту R05 потрапляє на стіну x = −7, а точки 1, 2 і 5 лежать ближче 0,8 м до стін. Тому до польоту змінено їхні Δx: 4,6 → 5,0; 6,4 → 6,0; 7,0 → 8,0; 4,6 → 5,0.

## Вимоги

- Ubuntu 22.04 (у мене — контейнер distrobox), ROS 2 Humble, Gazebo Harmonic;
- зібраний робочий простір ArduPilot (`~/ros2_ws`) з пакетами `ardupilot_gz_bringup`, `ardupilot_sitl`, `ardupilot_msgs`;
- пакети SLAM і тестів:

```bash
sudo apt install ros-humble-slam-toolbox ros-humble-topic-tools python3-scipy python3-pytest-cov
```

Якщо робочий простір ArduPilot лежить не в `~/ros2_ws`, перед `source env.sh` задайте `export ARDU_WS=шлях`.

## Завантаження

```bash
mkdir -p fpv_labs/src && cd fpv_labs
git clone https://github.com/danlko/fpv_course.git src/fpv_course
```

## Складання

Команди виконуються з кореня робочого простору (каталог, у якому лежить `src/fpv_course`).

```bash
source src/fpv_course/env.sh
PYTHONNOUSERSITE=1 colcon build --symlink-install --packages-select fpv_course
```

`PYTHONNOUSERSITE=1` потрібен лише для складання: інакше colcon бере новіший `setuptools` з `~/.local`, з яким він несумісний.

## Запуск

Термінал 1 — Gazebo, ArduPilot SITL, SLAM і RViz:

```bash
source src/fpv_course/env.sh
ros2 launch fpv_course simulation.launch.py
```

Термінал 2 — місія (коли в RViz з'явилась карта):

```bash
source src/fpv_course/env.sh
ros2 launch fpv_course mission.launch.py
```

Дрон сам чекає готовності, злітає, проходить точки й сідає. Показники польоту додаються до `results.csv` у поточному каталозі.

Параметри місії — у `config/mission.yaml` (після зміни повторіть складання). Згладжування задається під час запуску: `smoothing:=0` — вимкнено, `smoothing:=1` — одна ітерація, `smoothing:=-1` — до припинення змін (типово).

## Перешкоди

Статична — у терміналі 3 до запуску місії:

```bash
source src/fpv_course/env.sh
ros2 run ros_gz_sim create -world maze -name static -file src/fpv_course/models/obstacle.sdf -x 1.0 -y 2.0 -z 1.5
```

Динамічна — під час польоту. Команду запустіть у терміналі 3 до місії: вона дочекається повідомлення `Point 2/5` і сама додасть перешкоду:

```bash
PYTHONUNBUFFERED=1 ros2 topic echo /rosout --field msg 2>/dev/null | grep -m1 "Point 2/5" && ros2 run ros_gz_sim create -world maze -name dynamic -file src/fpv_course/models/obstacle.sdf -x -6.0 -y 4.0 -z 1.5
```

Щоб додати перешкоду вручну в будь-який момент польоту, виконайте лише частину після `&&`. Якщо дрон зупинився й обійшов її, у журналі буде ще один рядок `Obstacle on the path, replanning`.

Координати — у системі Gazebo, такі самі, як на карті в RViz. Перешкода має стояти на шляху, але не на стіні, не на дроні й не в контрольній точці. Для обходу з одного боку потрібно щонайменше 1,7 м вільного місця, тому посередині вузького коридору (2,8 м) дрон її не обійде: через 20 с без шляху він сяде.

## Зупинка

`Ctrl+C` у терміналі 2, потім у терміналі 1. Якщо зупинити місію в польоті, дрон зависне: команди швидкості припиняться, посадки не буде.

## Перевірка

```bash
cd src/fpv_course
python3 -m pytest test --cov=fpv_course
```

Дані моїх польотів — у `results/`.

## Структура

| Файл | Відповідальність |
|---|---|
| `flight_test/` | стани, arm, зліт, посадка |
| `mission_node.py` | вузол ROS 2: теми, TF, команди швидкості, виклик планувальника |
| `waiting_for_data.py` | перевірка готовності даних перед стартом |
| `route_handler.py` | проходження точок, зупинка й перебудова шляху |
| `safety.py` | тайм-аути, втрата даних, критична відстань |
| `grid_map.py` | карта: клітини ↔ координати, відстань до перешкод |
| `planner.py` | алгоритм Дейкстри |
| `path_tools.py` | згладжування, швидкість, перевірка блокування шляху |
| `mission_log.py` | показники польоту і CSV |

## Запозичене

- `fpv_course/flight_test/` — приклад із методичних вказівок до лабораторної роботи №2;
- світ лабіринту, модель дрона й запуск SITL — `ardupilot_gz_bringup` (ArduPilot);
- карта — `slam_toolbox`.
