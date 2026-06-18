# WorldSkills 2025 — робот «Мобильная робототехника»

Код робота для задания *Mobile Robotics* (лабиринт) на WorldSkills 2025. Робот
ездит по арене, используя лидар, гироскоп и ультразвук/ИК‑дальномеры, оперирует
объектами сервоприводным захватом и подъёмником, а также распознаёт цветные
объекты бортовым зрением (YOLO на сопутствующем Raspberry Pi плюс «легаси»
детектор цвета на OpenCV).

Написан на Java, фреймворк **WPILib 2020 / GradleRIO** (command‑based), целевой
контроллер — **VMX‑pi**, моторная плата — **Studica TitanQuad**.

> 🇬🇧 English documentation: [README.md](README.md)

---

## Архитектура кратко

```
Main ──► Robot (TimedRobot, цикл 80 мс) ──► RobotContainer
                                              ├─ подсистемы (общие синглтоны)
                                              ├─ телеоп  = DrivePad
                                              └─ автоном = Labyrinth
```

- **`Main`** — точка входа.
- **`Robot`** — `TimedRobot`; грузит нативные библиотеки OpenCV, регистрирует
  данные на дашборде, планирует команды телеопа/автонома и крутит `CommandScheduler`.
- **`RobotContainer`** — хранит единственные экземпляры всех подсистем
  (`public static` поля), верхнеуровневые команды и статические хелперы
  (`sleepCommand`, `log`, `round2`).

### Подсистемы (`frc.robot.subsystems`)

| Подсистема | Назначение |
|---|---|
| `TitanQuadSubsystem` | Трёхколёсная omni‑база (колёса по вершинам треугольника) + мотор подъёмника. Танковые хелперы и голономная кинематика (`driveHolonomicPidRotation`). |
| `NavXSubsystem` | ИДУ NavX/VMX — угол рыскания (yaw). |
| `LidarSubsystem` | 2D‑лидар Studica — дистанция по углу. |
| `SensorsSubsystem` | 2× ультразвук + 2× ИК Sharp с медианной/EMA‑фильтрацией. |
| `ColorCameraSubsystem` | Основное зрение: приём детекций YOLO и видео по UDP с Raspberry Pi. |
| `OpenCvSubsystem` + `utils/ColorObjectDetector` | Легаси‑детекция цветных пятен по HSV прямо на контроллере (включается с дашборда). |
| `ServoSubsystem` | Сервоприводы захвата / подъёма / поворота / выдвижения / руки. |
| `DigitalInputOutputSubsystem` | Кнопка старта + светодиод статуса. |
| `ControlsSubsystem` | Панель управления на дашборде (тумблеры, ручной сервопривод, сброс энкодеров, камера). |

### Команды (`frc.robot.commands`)

- **`DrivePad`** (телеоп) — голономное вождение левым стиком, точное управление
  крестовиной/бамперами, циклическое переключение захвата/подъёмника на кнопках.
- **`Labyrinth`** (автоном) — соревновательная последовательность из переиспользуемых
  примитивов движения. Также содержит фабрики сегментов «из зоны в зону».
- **`commands/autonomous/`** — библиотека автономных приёмов:
  - `StraightDrive` — основной «драйвер»: удержание курса по **navx** или дистанции
    по **лидару**, остановка по **энкодеру** или **дистанции**, опциональный разгон
    по **S‑кривой**, опциональное **голономное** движение (один класс, много
    режимов — см. `enums/StraightDriveMode`).
  - `StandProud` — поворот/выравнивание на месте (по navx, энкодеру, боковым
    датчикам или времени).
  - `ServoMovement`, `LiftMovement`, `DropBall`, `ResetEnc`, `ResetNavx`,
    `CalibrateNavx`, `TimerCommand`, `StopDrive`, `WaitTillButton`, `LogCommand`.

### Утилиты и типы

- `utils/PIDRegulator` — PID с привязкой к времени и настройкой с дашборда.
- `utils/GeometryUtils` — расчёт ошибки курса по боковым дистанциям.
- `utils/Logger` — логирование в консоль с троттлингом.
- `utils/ObjectDetector` / `ColorObjectDetector` / `ObjectInfo` — детекция цвета по HSV.
- `enums/`, `exceptions/`, `gamepad/` (`OI`, `GamepadConstants`).

---

## Конвейер зрения

Два независимых пути зрения:

1. **YOLO (основной)** — Python‑сервис на сопутствующем Raspberry Pi
   (`src/main/deploy/cfo_ncnn_nettables.py`, запускается через `yolo_vision.service`).
   Запускает квантованную NCNN‑модель YOLO и отправляет:
   - детекции по **UDP‑порту 5801**,
   - кадры JPEG (фрагментированно) по **UDP‑порту 5803**.

   `ColorCameraSubsystem` собирает кадры, перепубликует их в CameraServer и шлёт
   детекции на дашборд. Имена классов берутся из `src/main/deploy/classes.json`
   (`blue`, `red`, `yellow`, `green`).

2. **Цветовые пятна OpenCV (легаси)** — `OpenCvSubsystem` делает HSV‑пороговую
   обработку с USB‑камеры прямо на контроллере. Включается/настраивается с дашборда.

Файлы моделей и Python‑сервис лежат в `src/main/deploy/` и деплоятся в
`/home/lvuser/deploy` на целевом устройстве.

---

## Железо

- **Контроллер:** VMX‑pi (среда, совместимая с RoboRIO), команда №8.
- **Моторы/энкодеры:** Studica TitanQuad (моторы 0/1/2 = левое/правое/заднее omni
  колесо, мотор 3 = подъёмник).
- **ИДУ:** NavX (SPI / MXP).
- **Дальномеры:** лидар Studica (USB), 2× ультразвук, 2× ИК Sharp.
- **Манипулятор:** сервоприводы захвата, подъёма, поворота, выдвижения и руки сброса.
- **Зрение:** USB‑камера + Raspberry Pi с сервисом YOLO.

Распиновка и константы настройки — в [`Constants.java`](src/main/java/frc/robot/Constants.java).

---

## Сборка и деплой

Проект использует **тулчейн WPILib 2020**. Установите WPILib 2020 (даёт JDK,
Gradle‑плагин и vendor‑maven), затем:

```bash
./gradlew build            # компиляция + сборка
./gradlew deploy           # деплой на VMX‑pi (в сети поля)
```

> Встроенный `gradlew` рассчитан на Gradle 6.0.1; собирайте JDK от WPILib 2020.

Вендорные зависимости объявлены в `vendordeps/` (WPILib New Commands, Studica,
Orbbec, NavX) и в `build.gradle` (Gson, jar NavX в `lib/`).

Для (пере)деплоя сервиса зрения скопируйте `src/main/deploy/` на Pi и включите
`yolo_vision.service` (systemd).

---

## Управление (телеоп)

| Ввод | Действие |
|---|---|
| Левый стик | Голономное движение (направление + скорость, ограничение 75%) |
| Левый бампер + крестовина | Точное перемещение (вперёд/назад/влево/вправо) на мин. скорости |
| Правый бампер + крестовина вверх/вниз | Подъёмник вверх / вниз |
| Правый бампер + крестовина влево/вправо | Поворот влево / вправо |
| B | Цикл позиции захвата |
| A | Цикл позиции подъёмника |
| X | Сброс энкодеров |
| Кнопка старта (DIO) | Активация движения |

---

## Структура репозитория

```
src/main/java/frc/robot/
  Main, Robot, RobotContainer, Constants
  subsystems/    абстракции железа
  commands/      DrivePad (телеоп), Labyrinth (автоном)
    autonomous/  библиотека автонома (StraightDrive, StandProud, …)
  utils/         PID, геометрия, логирование, детекция цвета
  enums/ exceptions/ gamepad/
src/main/deploy/ Python‑сервис YOLO + NCNN‑модели + classes.json
vendordeps/      описания вендорных зависимостей
lib/             jar NavX / прошивка VMX‑pi
```

---

## О «соревновательном» коде

Часть классов помечена как *competition‑time code* — они писались наспех во время
соревнований под конкретное задание арены и **не** входят в активную логику робота,
но сохранены для справки (например `ShakeCommand`, `TestCommand`, `BreakCommand`,
`SortBallsCommand` + `DropBall`, а также методы‑сегменты «из зоны в зону» в
`Labyrinth`). Живая автономная последовательность — конструктор `Labyrinth`,
живой телеоп — `DrivePad`.

---

## Лицензия

Распространяется под [лицензией MIT](LICENSE). © 2025 Bogdan Imankulov.
