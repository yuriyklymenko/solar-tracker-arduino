# Симуляція

## Wokwi (рекомендовано — готовий проєкт)
1. Відкрийте https://wokwi.com/projects/new/arduino-uno
2. Замініть вміст вкладки `sketch.ino` вмістом файлу `wokwi/sketch.ino`.
3. Замініть вміст вкладки `diagram.json` вмістом файлу `wokwi/diagram.json`.
4. Створіть вкладку `libraries.txt` (Library Manager → +) і додайте бібліотеки з `wokwi/libraries.txt`.
5. Натисніть ▶ Start the simulation.

Керування під час симуляції:
- клікніть на фоторезисторний модуль і змінюйте повзунок **lux** — сервопривід повертається у бік яскравішого датчика;
- поверніть потенціометр — змінюється напруга на A2 (імітація панелі 0–15 В);
- опустіть освітленість обох датчиків нижче ~25 лк — нічний режим (NGT), панель паркується на 90°.

## Tinkercad Circuits (альтернатива)
Схему можна зібрати вручну за `docs/pinout.md`. Замість LCD I2C використайте компонент «LCD 16x2 (I2C)»,
а в коді замініть бібліотеку на `Adafruit_LiquidCrystal`.

## simavr (автоматичний тест прошивки)
Тестове оточення `simavr/harness.c` запускає скомпільовану прошивку в емуляторі ATmega328P,
подає напруги на A0–A2 за сценарієм `simavr/scenario.txt` (час_кінця, мВ A0, мВ A1, мВ A2, мітка),
вимірює імпульси сервоприводу на D9, емулює LCD (PCF8574 + HD44780) та записує UART.

```bash
sudo apt install simavr libsimavr-dev libelf-dev
gcc -O2 -o harness harness.c -I/usr/include/simavr -lsimavr -lelf -lm
./harness solar_tracker.elf scenario.txt results/uart.csv results/trace.csv > results/snaps.txt
```
Результати останнього запуску — у `simavr/results/` (стани LCD, журнал UART, кут сервоприводу кожні 100 мс).
