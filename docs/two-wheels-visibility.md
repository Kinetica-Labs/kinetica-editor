# Двухколёсный робот при частичной потере обзора

Стенд сравнивает геометрический алгоритм из сцены `two_wheels_duel` и штатную сеть из `two_wheels_tunnel` с историей до пяти сканов или одного. Оба режима сети сохраняют обученные веса и GRU. При одном скане исключаются предыдущие наблюдения и их относительная одометрия. Между сканами обе версии используют оценку движения.

## Повторить эксперимент

Нужна сборка с Qt, Python с NumPy и SciPy. Для рисунков нужен Matplotlib. Из корня репозитория выполните

```sh
cmake --build build/slalom-release --target ke_slalom_eval --parallel 2
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
out=outputs/route/tunnel/visibility/sweep
python3 tools/tunnel_visibility.py --out "$out" --jobs 2
python3 tools/tunnel_visibility_note.py "$out"
```

Для короткой проверки укажите отдельный каталог и добавьте к первой команде Python `--courses tight demo clover --seeds 1907 --faults clean rays15 rays15narrow`. Повторный запуск читает уже сохранённые заезды. При смене бинарника, скриптов, модели или сцены выберите новый каталог.

## Постановка

- Трассы по умолчанию — узкий тоннель, S-образный участок с разворотами и трилистник. На каждой трассе совпадают стартовая поза, физика и номера генераторов шума для трёх пилотов. Все заезды отдельные, без взаимных столкновений.
- Штатный лидар даёт 61 направление с шагом 3° на частоте 5,5 Гц. Маска сохраняет индексы и метку времени. Отсутствующие отсчёты получают −1. Режим `clean` сохраняет штатный шум. Дополнительная помеха затрагивает только лидар.
- Для 15 лучей сравниваются шаги 12° и 9° при симметричном расположении относительно курса. Различие показывает чувствительность к размещению лучей. Разделить вклад шага и ширины этим опытом нельзя.
- Судья измеряет траекторию центра оси колёс по физике. Критерии зачёта заданы в `tools/eval_route.py` в функции `report`. Время круга отсчитывается после выхода на курс. Касание стены в любой момент испытания отменяет зачёт. Показатель `started` требует минимум 15 см продвижения вдоль трассы.

## Читать результат

В `results.csv` одна строка на заезд. В `trials/` лежат координаты, курс и команды пилота. В `visibility.npz` лежит массив `scores` с подписями осей. Пример подсчёта зачётов по трассам и вариантам шума

```python
import numpy as np

with np.load("outputs/route/tunnel/visibility/sweep/visibility.npz", allow_pickle=False) as data:
    success = data["scores"][..., list(data["metric"]).index("passed")]
    print(data["controller"], data["fault"])
    print(success.sum(axis=(1, 2)))
```

Пустое время круга в CSV и NaN в тензоре означают, что судья не зафиксировал полный круг. Ошибка положения стоящего робота не характеризует качество движения. Сравнивайте точность вместе с числом зачётов и контактов.

## Прогноз во время торможения

В `examples/scenes/two_wheels_tunnel.kscene.graph/` держите `preview.json` рядом с `pilot.py`, `encoder.json` и `encoder.py`. Стенд и сцена дуэли используют один и тот же код пилота. Для обучения линейного слоя нужен PyTorch, для исполнения достаточно стандартного Python.

```sh
python3 tools/train_tunnel_preview.py --out outputs/route/tunnel/refit
cmp outputs/route/tunnel/refit/preview.json examples/scenes/two_wheels_tunnel.kscene.graph/preview.json
```

Слой получает 128 признаков после свёрток, наклон и единицу для смещения. Он оценивает касательную к дороге относительно робота в пяти точках через 30 см. После 0,28 с без пригодного скана пилот запрашивает торможение и по энкодерам и IMU отслеживает расстояние и поворот с последнего измерения. Прогноз прекращается через 1,65 с, после 1,2 м или при скорости до 4 см/с. Это режим ограниченного движения по инерции в симуляции. Препятствия, появившиеся после последнего скана, он обнаружить не может.

## Повторить проверку на новых трассах

Вариант `brake` начинает торможение в тот же момент и отключает подруливание при потере сканов. В именах `blind…` указано начало двухсекундного пропуска в миллисекундах.

```sh
out=outputs/route/tunnel/validation
python3 tools/tunnel_visibility.py --out "$out/rollout" --drivers history5 brake --seeds 4217 --courses tight demo clover narrow --faults blind3600 blind6000 blind10500 blind14200 blind17100
python3 tools/tunnel_visibility.py --out "$out/grid" --drivers history5 --faults clean fov144 rays21 noise15 mixed_sparse_noise mixed_sector_noise mixed_sparse_sector mixed_all noise2 noise5 noise10 noise20 noise30 noise40 fov156 fov150 fov138 fov132 fov126 fov120 fov90 fov60 fov30 rays31 rays15 rays13 rays11 rays7 drop25 drop50 drop75
python3 tools/tunnel_degradation.py "$out/grid/results.csv" --out "$out/analysis"
build/slalom-release/ke_slalom_eval --tunnel --switchbacks 1907 examples/scenes/two_wheels_switchbacks.kscene 42 trained 0 > "$out/physical.json"
```

Для проверки регрессии каждый раз оставляем одну трассу целиком за пределами обучения. Сравниваем средний квадрат ошибки вероятности зачёта на этой трассе. График строится на всех измерениях, в CSV отдельно записаны ошибки перекрёстной проверки.

В сцене `two_wheels_switchbacks.kscene` у лидара физически 17 лучей и 144° обзора. Пилот помещает их в соответствующие угловые позиции сети. Для сравнения с программной маской используйте `--courses switchbacks --seconds 42` у `tunnel_visibility.py`. У этого варианта источник остаётся на 61 луче, а шум применяется после измерения. При переносе сцены сохраняйте соседние каталоги графов `two_wheels_tunnel`, `two_wheels_route` и `two_wheels_brain`.
