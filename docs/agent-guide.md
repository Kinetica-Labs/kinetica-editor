# Kinetica для агента

1. Определи измеримый результат. Вызови `scene_list`. Если редактор недоступен, вызови `editor_launch`. Сохрани чужую работу.
2. СИ, +X вперёд, +Y вверх, +Z вправо. Выбери `assembly_list` → `assembly_add` или собери тела, суставы, приводы и датчики через `scene_batch`.
3. Датчик → контроллер → привод. Через `graph_compile {}` прочти граф и revision. Проверь изменённый document, затем примени с исходной revision и apply=true. Истина симулятора служит только для проверки.
4. Проверь `assembly_check.problems`. Выполни `sim_step {"frames":120,"state":false}` → `sim_measure` по ID → `sim_stop`. Сообщи результат с единицами.

Пример сборки с проверкой движения — `guide {"topic":"graph"}`. Другие темы — `arm`, `car`, `power`, `lessons`, `api`, `engineer`, `plots`, `film`.
Схема команды — `ops_list {"names":["assembly_joint"]}`. Любая команда доступна через `editor_call` и Python `scene.ed`.
