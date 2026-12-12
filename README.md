# ESP32 4WD Stepper Motor Rover

> Автономна чотириколісна платформа на ESP32 для пошуку металу та об’їзду перешкод.

## Про проєкт

Чотириколісний ровер із кроковими двигунами використовує чотири ультразвукові датчики для вимірювання відстані до перешкод. Якщо відстань до перешкоди менша за 20 см, ровер повертає в бік із більшим просвітом і відновлює рух уперед, коли шлях звільняється. При виявленні індукційним металодетектором металу, ровер зупиняється, від’їжджає назад і повертає в бік, визначений за показами ультразвукових датчиків.

## Швидкий старт

Встановіть PlatformIO Core або розширення PlatformIO IDE для VS Code. Виконайте команди в терміналі, де доступна команда `pio`.

```bash
git clone https://github.com/Telepatrick/esp32-4wd-stepper-motor-rover.git
cd esp32-4wd-stepper-motor-rover
pio run -e esp32dev
```

Для завантаження прошивки на плату ревізії A під’єднайте USB–UART адаптер із логічними рівнями 3,3 В до J12 і подайте живлення через штатний стабілізований вхід 5 В. Утримуючи **BOOT**, натисніть і відпустіть **RESET**, потім відпустіть **BOOT**.

```bash
pio run -e esp32dev -t upload
pio device monitor -e esp32dev
```

Після завантаження натисніть **RESET** із відпущеною кнопкою **BOOT**. Швидкість монітора порту задана в [platformio.ini](platformio.ini) і становить 115200 бод. 

Збірка `esp32dev` використовується за замовчуванням і вимикає журнали застосунку. Щоб переглянути покази датчиків, калібрування й події навігації, завантажте збірку `esp32dev_debug` і відкрийте монітор порту.

```bash
pio run -e esp32dev_debug -t upload
pio device monitor -e esp32dev_debug
```

Для запуску в Wokwi після збирання відкрийте проєкт у VS Code і запустіть симуляцію з конфігурацією [wokwi.toml](wokwi.toml) та [diagram.json](diagram.json).

## Архітектура

![Блок-схема архітектури ровера](assets/Rover%20architecture.drawio.png)

| Компонент | Призначення |
| --- | --- |
| [Навігація](src/main.c) | Задачі FreeRTOS передають події від датчиків через чергу до кінцевого автомата, який обирає маневр. Поріг спрацювання для перешкоди становить 20 см. |
| [Керування двигунами](components/motor_control/motor_control.c) | Формує сигнали STEP/DIR окремо для лівої та правої пар коліс. |
| [Ультразвукові датчики](components/ultrasonic/ultrasonic.c) | Вимірює відстань за тривалістю сигналів ECHO чотирьох датчиків зі спільним сигналом TRIG. |
| [Металодетектор](components/metal_detector/metal_detector.c) | Генерує імпульси для котушки й вимірює її відгук через АЦП. Початковий базовий рівень обчислює усередненням 100 вимірювань і адаптивно оновлює його під час роботи. Виявлення підтверджує після п’яти послідовних вимірювань, у яких відхилення від базового рівня досягає порога. |

### Алгоритм роботи

![Блок-схема алгоритму навігації](assets/Operational%20flow.drawio.png)

## Документація

- [Принципова схема Revision A (PDF)](assets/4WD%20Rover%20Revision%20A%20Schematic.pdf).
- [Вихідний проєкт KiCad ревізії A](hardware/4WD-Rover-Rev-A/4WD-Rover.kicad_pro).
- Gerber-файли для виготовлення плати та перелік компонентів (BOM) для її складання будуть доступні в [релізах проєкту](https://github.com/Telepatrick/esp32-4wd-stepper-motor-rover/releases).
- [Матеріали захисту проєкту (PDF)](assets/%D0%97%D0%B0%D1%85%D0%B8%D1%81%D1%82%20%D0%BF%D1%80%D0%BE%D1%94%D0%BA%D1%82%D1%83%20-%20ESP32%204WD%20Rover.pdf).
- Технічні описи компонентів [ESP32-WROOM-32E](https://documentation.espressif.com/esp32-wroom-32e_esp32-wroom-32ue_datasheet_en.pdf), [AP7361C-33E-13](https://www.diodes.com/datasheet/download/AP7361C.pdf), [DRV8825](https://www.ti.com/lit/ds/symlink/drv8825.pdf), [Nema 17 stepper](https://www.ato.com/Content/doc/nema-17-stepper-motor-specs.pdf), [US-100](https://cdn-learn.adafruit.com/assets/assets/000/122/944/original/ultrasonic-sonar-module-us-100.pdf).

### Довідник API прошивки

[Переглянути Doxygen онлайн-довідник API](https://telepatrick.github.io/esp32-4wd-stepper-motor-rover/)

Для локального офлайн-перегляду розпакуйте `4WD-Rover-API-Docs.zip` із релізу, до якого його додано, й відкрийте `index.html`.

### Принципова схема Revision A

![Принципова схема плати Revision A](assets/4WD%20Rover%20Revision%20A%20Schematic.png)

## Технологічний стек

- **Прошивка:** C, ESP-IDF, FreeRTOS, PlatformIO.
- **Апаратна частина:** ESP32-WROOM-32E, чотири крокові двигуни NEMA 17 із драйверами DRV8825, чотири ультразвукові датчики US-100, імпульсний індукційний металодетектор.
- **Інтерфейси:** STEP/DIR для двигунів, TRIG/ECHO для датчиків відстані, аналоговий вхід ADC1 для металодетектора, UART для прошивання та журналу.
- **Проєктування та симуляція:** KiCad і Wokwi.

## Результати

### Калібрування металодетектора

![Калібрування металодетектора](assets/calibration_process.png)

### Виявлення перешкоди праворуч

![Виявлення перешкоди праворуч](assets/obstacle_right.png)

### Виявлення металу

![Виявлення металу](assets/metal_detected.png)

### Рендер друкованої плати Revision A

![Рендер друкованої плати Revision A](assets/4WD%20Rover%20Revision%20A%20PCB%20render.png)

### Відеодемонстрація (клікабельне посилання на youtube)
[![Відеодемонстрація](https://img.youtube.com/vi/D4Rpl0Xfghk/maxresdefault.jpg)](https://youtu.be/D4Rpl0Xfghk)

## Автор

[Telepatrick](https://github.com/Telepatrick)
