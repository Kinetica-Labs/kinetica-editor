# Машинка

Готовая — `assembly_add {name: "Спорткар"}`: шасси, амортизаторы, поворотные кулаки с сервоприводами, моторы постоянного
тока от батареи, IMU и пульт. Её ведёт само ядро, без плагинов: оно читает пульт и гироскоп IMU и держит курс.

## Своя машинка

- Образец — `assembly_describe {name: "Спорткар"}`: тела, суставы, моторы и пульт готовой, словами.
- Колёса — `assembly_wheel {target: шасси, side, suspension: true, power: true}`: колесо одним вызовом — с амортизатором,
  мотором на батарее, драйвером и энкодером, положительная скважность везёт вперёд; `side` — `front_left`, `front_right`,
  `rear_left`, `rear_right` (вперёд — +x шасси). Четыре вызова — четыре колеса; руками колёса не собирайте.
- Колесо вручную — цилиндр, повёрнутый вокруг x на 90°: `scene_turn {ids: [колесо], axis: "x", degrees: 90}` — **по одному**:
  несколько ids крутятся вокруг центра последнего и съезжают. Сначала все тела на местах, потом суставы: якорь сустава
  записан в осях тел, и тело, сдвинутое после, сустав тянет к старому месту.
- Подвеска своей формы: одна ступица и одно колесо, `assembly_connect {ids: [ступица, шасси], type: "shock"}` и
  `assembly_connect {ids: [колесо, ступица]}`, затем `scene_mirror {ids: [ступица, колесо], normal: [0, 0, 1]}` и для
  четырёх — `normal: [1, 0, 0]`: копии с суставами, амортизаторы делят вес шасси поровну.
- Ось колеса — `assembly_joint {a: колесо, b: шасси, type: "hinge", anchor, axis: [0, 0, 1]}`; мотор на ней —
  тема `power`. Колёса крутит мотор, машинку везёт трение: сил к шасси никто не прикладывает.
- Руль — кулак между колесом и шасси на шарнире с осью y и сервоприводом (`assembly_actuator {a: кулак, b: шасси,
  axis: [0, 1, 0]}`).
- IMU — `assembly_sensor {target: шасси, kind: "imu"}`: без `face` ложится на верх тела.

## Пульт

Действия машинки — `throttle` и `steer`, `drive value` с `target` = id **шасси** (не руля и не мотора): ядро по ним
само ведёт и руль, и моторы; пока IMU слушает свой ноль (первые полсекунды), машинка стоит. `CHASSIS` ниже — id шасси; пустой пульт и его строки — одним `scene_batch`, строка за строкой, как в карточке:

```json
{"ops": [
  {"as": "пульт", "op": "controller_add", "args": {"name": "Пульт"}},
  {"op": "scene_set", "args": {"id": "$пульт", "line": "action steer", "values": ["axis", "drive", "value", "target", CHASSIS, "speed", 1.5]}},
  {"op": "scene_set", "args": {"id": "$пульт", "line": "action throttle", "values": ["axis", "drive", "value", "target", CHASSIS, "speed", 2]}},
  {"op": "scene_set", "args": {"id": "$пульт", "line": "bind steer", "key": "keys", "values": ["Right", "Left"]}},
  {"op": "scene_set", "args": {"id": "$пульт", "line": "bind steer", "key": "gamepad", "values": ["right_x"]}},
  {"op": "scene_set", "args": {"id": "$пульт", "line": "bind throttle", "key": "keys", "values": ["Up", "Down"]}},
  {"op": "scene_set", "args": {"id": "$пульт", "line": "bind throttle", "key": "gamepad", "values": ["left_y"]}}]}
```

Клавиши — по именам Qt (`Up Down Left Right W Space`), геймпад — `left_y right_x left_trigger …`. Проверка:
`sim_play`, `controller_input {values: {"throttle": 0.5}}`, через 2 с `sim_measure` — `speed` шасси.

## Рельеф

`terrain_make {size, height, hills, flat, seed}` — неподвижные холмы, ровная середина радиусом `flat`. `track: true`
добавляет горку, лежачих полицейских и свой набор лёгких ящиков и мячей; если задание просит другое число тел, не
ставьте `track`, а добавьте тела сами: `scene_add {shape, size, position, density: 150}`.
