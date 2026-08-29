# ДЗ-18. Пристрій на двох інтерфейсах

ESP32-S3 + MPU-6050 (I²C) у Wokwi. Звіт по UART, команда `p 100` / `p 500`.

Період задає таймер, не delay у циклі. ISR тільки ставить прапорець.

## Без ESP-IDF (перевірка parse/report)

```bash
cmake --preset debug
cmake --build --preset debug --target homework18
./build/debug/homework_18/homework18
```

## Wokwi

Потрібні ESP-IDF (`idf.py`) і розширення Wokwi. Немає в devcontainer курсу.

```bash
cd homework_18/firmware
idf.py set-target esp32s3
idf.py build
```

Потім `Wokwi: Start Simulator`. У Serial Monitor: `ready`, рядки стану.
Надіслати `p 100` або `p 500`.
