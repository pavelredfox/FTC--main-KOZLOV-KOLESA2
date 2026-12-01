# FTC Robot Controller — tovarka

Полный Android Studio проект для REV / FTC SDK 12.0: приложение Robot Controller,
модуль TeamCode с кодом робота, Gradle Wrapper, зависимости и тесты.

## Открыть и собрать

1. Скачайте ветку `tovarka` целиком или клонируйте:
   `git clone --branch tovarka --single-branch https://github.com/Anapa02007/FTC-.git`
2. На Windows разместите проект в пути без кириллицы, например `C:\FTC\FTC-`.
3. В Android Studio Narwhal 3 Feature Drop или новее выберите **Open** и корень
   проекта с `settings.gradle`. Дождитесь Gradle Sync и установки предложенных
   компонентов Android SDK. Для Gradle нужен JDK 17 или совместимый более новый.
4. Выберите модуль **TeamCode**. Он собирает полноценный Robot Controller
   с пользовательскими OpMode.

FTC SDK, Vision, AprilTag/OpenCV и JUnit скачиваются Gradle автоматически.
Вручную искать и подключать библиотеки не требуется. Первый запуск требует интернета.
Путь к локальному Android SDK сохраняется Android Studio в `local.properties`
и не загружается в Git.

Команда для Windows:
```powershell
.\gradlew.bat :TeamCode:assembleDebug :TeamCode:testDebugUnitTest
```

Для Linux/macOS:
```bash
./gradlew :TeamCode:assembleDebug :TeamCode:testDebugUnitTest
```

APK: `TeamCode/build/outputs/apk/debug/TeamCode-debug.apk`.
HTML-отчёт тестов: `TeamCode/build/reports/tests/testDebugUnitTest/index.html`.

В GitHub Actions добавлена сборка с загрузкой APK в артефакт
`RobotController-debug`. Артефакт появляется после успешного запуска workflow.

## Где находится код

- `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` — 12 файлов робота.
- `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/` — проверки и JUnit-запуск.
- `FtcRobotController/` — приложение, ресурсы и примеры официального FTC SDK.
- `build.dependencies.gradle` — версии FTC SDK и основные зависимости.

[Подключение, управление и калибровка](README_RU.md) ·
[Камера и траектория](DISTANCE_RU.md) ·
[Проверка сборки](validation.txt) ·
[Основа проекта и лицензии](UPSTREAM.md)

Робот: mecanum, AprilTag-кластеры BIOBUZZ, горизонтальный поворот шутера,
расчётный угол вылета 78°, одиночный бросок после готовности.
`CALIBRATED=false` сохранён: механические настройки и скорость броска требуют
измерения на роботе. Установка приложения на REV в этой работе не выполнялась.