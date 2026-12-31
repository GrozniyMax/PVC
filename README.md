# Проектирование вычислительных систем

Лабораторные работы для стенда SDK-1.1M с микроконтроллером STM32F427VIT6.

| Ветка | Работа | Материалы |
| --- | --- | --- |
| main | Стенд | [Учебное пособие](docs/manual.pdf) · [Электрическая схема](docs/schematic.pdf) |
| [lab1](https://github.com/GrozniyMax/PVC/tree/lab1/project) | Гирлянда | GPIO, кнопка, четыре режима, отчёт |
| [lab2](https://github.com/GrozniyMax/PVC/tree/lab2/project) | Программируемая гирлянда | Команды USART6, опрос и прерывания |
| [lab3](https://github.com/GrozniyMax/PVC/tree/lab3/project) | Компас | Магнитометр, OLED, графический клиент Python |
| lab4 | Компас на FreeRTOS | [Прошивка](https://github.com/GrozniyMax/PVC/tree/lab4/project/Core/Src), [клиент Python](https://github.com/GrozniyMax/PVC/tree/lab4/project/client), два отчёта |

## Отчёты в PDF

- [ЛР1. Гирлянда](reports/lab1.pdf)
- ЛР2. Отчёт в исходных материалах отсутствует.
- [ЛР3. Компас](reports/lab3-P3431.pdf) — для справки, авторы А. Мироненко и Д. Амельченко, группа P3431.
- ЛР4. Компас на FreeRTOS — [индивидуальный отчёт](reports/lab4.pdf) и [совместный отчёт](reports/lab4-team.pdf).

## Как открыть работу

Выполните `git switch lab3`, подставив нужную ветку. В корне каждой ветки есть README с заданием и описанием файлов. Формулировки заданий восстановлены по программам и отчётам. Общие PDF остаются в `docs/`. Для возврата выполните `git switch main`.

В ветках lab1–lab4 импортируйте каталог `project/` в STM32CubeIDE как существующий проект и соберите его через **Project → Build Project**. Рабочую область IDE создайте вне репозитория. В [ЛР4](https://github.com/GrozniyMax/PVC/tree/lab4) собирайте проект без регенерации из lab3.ioc, чтобы сохранить настройки FreeRTOS.

## Версии

Концы веток соответствуют рабочим папкам Lab1, Lab2, Lab3 и Lab4_Compass. Для просмотра другой версии без переключения используйте, например, `git show lab3-text:project/README.md`.

| Тег | Источник и отличия |
| --- | --- |
| lab2-archive | Lab2final.zip до добавления приглашения ввода `>` |
| lab3-archive | Lab3.zip, версия с двоичным протоколом до расширения диагностики |
| lab3-text | lab3_final, текстовый протокол и собственный клиент. В lab3 (8).zip и распакованных копиях совпадает main.c |
| lab3-reference | Отдельный проект LR3 группы P3431 с Makefile, тестами и авторским отчётом |

Теги обозначают снимки исходных материалов. Порядок импорта не устанавливает хронологию разработки.
