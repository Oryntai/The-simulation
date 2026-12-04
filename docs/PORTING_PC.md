# Перенос симулятора на ПК (Linux x86_64)

Цель — гонять симулятор на ПК владельца: Ryzen 7 PRO 7745 (8 ядер, 16 потоков), 32 ГБ DDR5,
Radeon RX 6700 XT. До этого всё собиралось и проверялось только на MacBook (M1 Pro, 16 ГБ).

## Что даст ПК (оценка, не замер)

- **Параллельность — главный выигрыш.** Прогон налива однопоточный и берёт до 1.6 ГБ памяти. На маке
  влезают три прогона разом. Полная приёмка семи путей одной раскладки шла 66 минут при трёх
  параллельно, один путь — около 5.5 минуты. На ПК 16 потоков и 32 ГБ: семь путей можно пустить
  одновременно, полная приёмка — порядка одного пути.
- Один поток Zen 4 на 5+ ГГц быстрее ядра M1 Pro, но ненамного (оценка 10–30 %).
- **Видеокарта симулятору почти не нужна.** MuJoCo считает на процессоре, кадры камеры глубины
  рисуются на процессоре. Видеокарта пригодится только окну мастерской.
- **Последние знаки могут разойтись с маком.** Другая архитектура (x86_64 против arm64) и другая сборка
  MuJoCo дают другое округление. Прогон детерминирован на одной машине. Судить надо по критериям
  приёмки, а не по совпадению с маковскими числами до знака.

## Какая система

Linux x86_64 (Ubuntu 24.04). Если на ПК Windows — WSL2 с Ubuntu, а не Windows напрямую: кампании
`sim-cli` и openEMS местами написаны только под `cfg(unix)`, а внешние платы
(`sim-runtime/src/control/external_board.rs`) уже умеют macOS и Linux. Окно мастерской в WSL2
работает через WSLg.

## Что привязано к маку

| Где | Что | Что сделать |
|---|---|---|
| `crates/sim-mujoco/build.rs` | линковка с `mujoco.framework`, bindgen с `-F` | под Linux: `-I include`, `rustc-link-search=native=lib`, `rustc-link-lib=dylib=mujoco`, rpath на `lib`; через `links` отдавать ту же переменную `framework_dir` (каталог библиотеки), её читают остальные `build.rs` |
| `crates/workshop/build.rs` | rpath `@executable_path/...` | под Linux `$ORIGIN/../../assets/third_party/...` |
| `crates/sim-cli/build.rs` | rpath только под `target_os = "macos"` | добавить ветку Linux |
| `crates/sim-world`, `sim-scenarios`, `sim-human` `build.rs` | rpath из `DEP_MUJOCO_FRAMEWORK_DIR` | работает и под Linux, если sim-mujoco отдаёт каталог `lib` |
| `assets/third_party/mujoco/` | `mujoco.framework` (macOS) | положить рядом сборку Linux, см. ниже |
| `assets/third_party/ngspice/bin/ngspice` | бинарь под macOS, в git не входит | собрать ngspice 47 из исходников |
| `crates/sim-boards/firmware-tests/esp_*/*.sh` | пути `/Users/...` | поправить под ПК, если нужны тесты прошивок |

Ветку macOS не трогать: на маке всё должно собираться как раньше.

## Шаги

1. Пакеты: `build-essential clang libclang-dev pkg-config python3 git curl`, Rust через rustup.
   Для окна мастерской — заголовки X11, Wayland, ALSA и udev (как требует Bevy).
2. `git clone https://github.com/Oryntai/The-simulation sim`. На ПК `sim` — обычный git-клон: заливать
   прямо из него, без копии `sim-work/publish` и rsync.
3. MuJoCo 4.0.1 для Linux: с https://github.com/google-deepmind/mujoco/releases/tag/4.0.1 взять
   `mujoco-4.0.1-linux-x86_64.tar.gz` и сверить sha256 с опубликованным. Распаковать в
   `assets/third_party/mujoco/linux/` (`include/`, `lib/libmujoco.so*`) и дописать строку в
   `assets/third_party/PROVENANCE.md`.
4. Правки `build.rs` из таблицы выше. Выбирать ветку по `CARGO_CFG_TARGET_OS`, а не по `cfg!` хоста.
5. ngspice 47 из исходников: тот же архив и sha256, что в `PROVENANCE.md`, те же ключи
   `configure`. Положить `bin/ngspice` и `share/ngspice/scripts/spinit` в
   `assets/third_party/ngspice/`. Без него `cargo verify` молча пропускает 11 сверок.
6. Сборка и проверка: `cargo build --offline --workspace --bins` (первый раз без `--offline`),
   `cargo test --workspace`, `cargo verify`.
7. Кронштейн: собрать контроллер (`devices/claude-arm-2/README.md`, «Запуск»). Прогнать налив на
   трёх раскладках — сначала по пути «плечо», потом полную приёмку семи путей параллельно.
8. По желанию — инструменты третьего ТЗ под Linux: ESP-IDF, QEMU Espressif, arduino-cli с ядром
   esp32, openEMS (`docs/DEPTH_RELEASE.md`). Без них 19 тестов пропускаются, вердикты не меняются.

## С чем сверять (MacBook, 27.11.2026, main `db400b1`)

| Что | На маке | На ПК достаточно |
|---|---|---|
| `cargo test --workspace` | 1780 прошли, 0 упали, 21 пропущен | 0 упали; пропуски — только тесты без внешних инструментов |
| `cargo verify` | 430 из 430 (с ngspice) | 430 из 430 |
| Налив, основная раскладка, путь «плечо» | 197.59 мл в кружке, мимо 0.0313 мл, бутылка в 0.6 мм от места, ошибка зрения 1.22 / 1.00 мм | нарушений нет: мимо ≤ 0.05 мл, в кружке 200.4 ± 5 мл |
| Налив, раскладки b и c | 198.66 / 197.98 мл, мимо 0.0419 / 0.0293 мл | то же |

Если на ПК налив не проходит, а на маке проходит, это находка про чувствительность к округлению,
а не повод подгонять. Её нужно разобрать и записать в `DEFECTS.md` кронштейна.

## Что перенести помимо git

- Глобальные правила Claude (`~/.claude/CLAUDE.md`) и память проекта
  (`~/.claude/projects/<папка проекта>/memory/`). Переносит владелец, на ПК путь к проекту другой.
- Снимки `sim-work/backups/` — по желанию, всё нужное есть в git.
- В git нет ngspice (собрать заново) и нет `target/` (собрать заново).
