# ДЗ 20. Курсова: повторна атака з health

Свій checker і програма спілкуються лише по UART. JSON зі здоров’ям читає **тільки checker**.

- У цілі поле `health`. Немає — 100.
- Урон: `100 * max(0, 1 - miss / hitRadius)`.
- Ціль виведена з ладу, коли HP **менше 30%** від початкового.
- По цілі кидаємо знову, поки вона не виведена з ладу, не набереться 8 скидів на неї, або не кінчиться боєзапас (8 скидів на місію).
- Пріоритет: більше HP важливіше, але далека ціль програє близькій: `health / (час + 1)`.

## Збірка

```bash
cmake --preset debug
cmake --build --preset debug --target homework20 homework20_checker homework20_tests
ctest --test-dir build/debug -R Homework20 --output-on-failure
```

## Запуск

Потрібен `socat`.

```bash
homework_20/scripts/run_sim.sh homework_20/data/S01
```

Усі тести ДЗ 15 (`T01`…`T10`), результат у `homework_20/out/`:

```bash
homework_20/scripts/run_all.sh
```

Якщо в `targets.json` немає `health`, checker ставить 100.

Лог checker: `RESULT ... miss=... damage=... hp=...`.
Програма пише `simulation.json` з `drops` і `metrics`.
