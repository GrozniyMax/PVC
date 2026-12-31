# ЛР4. Компас на FreeRTOS

## ТЗ

Перенести компас из ЛР3 на FreeRTOS. Разделить измерения и обработку команд ПК между задачами, защитить общие данные и проверить обновление OLED при обмене по USART6.

## Реализация

- DeviceTask запускается с периодом 40 мс, опрашивает магнитометр примерно каждые 100 мс и обновляет стрелку, компоненты поля и счётчик кадров на OLED.
- UartTask обрабатывает принятые по прерыванию команды и делает паузу 2 мс. Задачи синхронизируют доступ к общим данным через мьютекс.

## Исходники

- [main.c](project/Core/Src/main.c) — запуск планировщика, задачи, расчёт направления и обработка команд.
- [Core/Src](project/Core/Src) — магнитометр LSM9DS1, дисплей OLED, I²C и UART.
- [FreeRTOSConfig.h](project/Core/Inc/FreeRTOSConfig.h), [Core/RTOS](project/Core/RTOS) и [ядро FreeRTOS](project/Middlewares/FreeRTOS) — настройки и подключение ОС.
- [Клиент Python](project/client/compass_client.py) — просмотр измерений и настройка масштабов.

## Сборка и запуск

Импортируйте каталог `project` в STM32CubeIDE как существующий проект и соберите конфигурацию Debug. **Не генерируйте код из lab3.ioc** — файл унаследован от ЛР3 и не содержит настроек FreeRTOS.

В Windows из каталога `project` можно запустить `.\build-windows.ps1`. При необходимости передайте путь к stm32cubeidec.exe параметром `-CubeIDE`. Скрипт создаёт отдельную рабочую область в TEMP. Результат сборки — `Debug/Lab4_Compass.elf`.

Для записи на стенд скрипт `flash-windows.ps1` использует OpenOCD. Параметр `-Tools` задаёт папку с распакованным `xpack-openocd-0.12.0-7`. Конфигурация JTAG лежит в [openocd](project/openocd).

Для запуска клиента из `project` замените COM7 портом стенда.

```powershell
python -m pip install -r client/requirements.txt
python client/compass_client.py COM7
```

[Заметки о калибровке](project/README_WINDOWS_LR4.md) относятся к исходному стенду. На другой плате поправки могут отличаться.

## Отчёты

[Индивидуальный](docs/lab4.pdf) · [Совместный](docs/lab4-team.pdf)
