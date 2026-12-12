# Чужой код в Kinetica Editor и его лицензии

Собственный код редактора распространяется по лицензии MIT (файл [LICENSE](LICENSE)).

Сторонние библиотеки остаются под **своими** лицензиями:

| Что | Где | Лицензия | Что требует |
|---|---|---|---|
| Box3D (Erin Catto) | сабмодуль `extern/box3d` | MIT | Приложить текст лицензии `extern/box3d/LICENSE` к распространяемой программе. |
| kinetica-physics (Kinetica-Labs) | сабмодуль `extern/kinetica-physics` (ветка `dev-physics`) | MIT | Приложить текст лицензии `extern/kinetica-physics/LICENSE` к распространяемой программе. |
| Qt 6 | подключается при сборке окна | LGPL-3.0 | Qt подключается динамически. Раздавая программу, приложите текст LGPL-3.0 и ссылку на исходники Qt (https://download.qt.io/) и не мешайте заменить библиотеки Qt своими. |
| Среда выполнения Microsoft Visual C++ (`vcruntime140*.dll`, `msvcp140*.dll`) | рядом с `kinetica.exe` в архиве для Windows | лицензия Visual Studio на распространяемые файлы | Только файлы из списка распространяемых (папка `VC\Redist` Visual Studio), без изменений, вместе с программой. |
| Меши UR5e (ROS-Industrial Consortium, 2018) | `examples/models/ur5e/` | BSD-3-Clause | Сохранять текст лицензии `examples/models/ur5e/LICENSE` рядом с мешами; имя консорциума не использовать для продвижения. |
| Модель PX4 X500 (Rudis Laboratories; репозиторий PX4/PX4-gazebo-models) | `examples/models/px4-x500/` | BSD-3-Clause | Сохранять текст лицензии `examples/models/px4-x500/LICENSE` рядом с сетками и текстурами; имена авторов не использовать для продвижения. |
| Сетки Husky A200 (Clearpath Robotics; пакет `husky_description`) | `examples/models/husky-a200/` | BSD-3-Clause | Сохранять текст лицензии `examples/models/husky-a200/LICENSE` рядом с сетками; имена авторов не использовать для продвижения. |
| URDF и сетки столкновений UR5e (репозиторий UniversalRobots/Universal_Robots_ROS2_Description) | `examples/models/ur5e-urdf/` | BSD-3-Clause | Сохранять текст лицензии `examples/models/ur5e-urdf/LICENSE` рядом с файлами; имена авторов не использовать для продвижения. |
| Tux (Larry Ewing, lewing@isc.tamu.edu, нарисован в The GIMP; SVG с Wikimedia Commons) | `data/icons/platforms/linux.svg` - знак сборки под Linux | использование разрешено с указанием автора и The GIMP | Указывать автора, как здесь |
| Логотип Windows (Microsoft Corporation; SVG с Wikimedia Commons) | `data/icons/platforms/windows.svg` - знак сборки под Windows | товарный знак Microsoft, не охраняется авторским правом (простые фигуры) | Знак указывает на систему, для которой собрана игра; не означает одобрения Microsoft |
| Робот Android (Google LLC; SVG с Wikimedia Commons) | `data/icons/platforms/android.svg` - знак сборки под Android | CC BY 3.0 | Указывать: «The Android robot is reproduced or modified from work created and shared by Google and used according to terms described in the Creative Commons 3.0 Attribution License» |
| Значки Lucide (Lucide Icons and Contributors; часть из Feather, Cole Bemis) | `data/icons/render/*.svg`, молоток `data/icons/tools/build.svg` (цвет и толщина штриха наши) | ISC (часть - MIT) | Сохранять текст лицензии `data/icons/render/LICENSE` рядом со значками |
