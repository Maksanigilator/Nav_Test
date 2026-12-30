#!/usr/bin/env python3
"""Навигация на НАСТОЯЩЕМ роботе: карта по RGB-D и езда по ней.

Всё считается на ноутбуке, который едет на роботе: к нему воткнуты
реалсенс и плата с MPU6050. На робота по сети уходит только скорость.

РАЗДЕЛЕНИЕ МАШИН. На роботе стоит ROS 2 Humble, здесь Jazzy. Через
границу ходит одно сообщение — geometry_msgs/Twist в топике /cmd_nav, и
этот тип между дистрибутивами не менялся. Проверено передачей: значения
доходят без искажений. Собственные типы RTAB-Map границу бы не прошли, но
им и не нужно: весь SLAM на одной стороне.

КУДА ПУБЛИКУЕТСЯ СКОРОСТЬ. Только в /cmd_nav, никогда в /cmd_vel.
На роботе стоит мультиплексор: он принимает /cmd_vel_teleop с геймпада и
/cmd_nav отсюда, а в /cmd_vel пишет сам. Режим переключается кнопкой X на
геймпаде, программного пути нет — и это правильно, кнопка остаётся
аварийным выключателем. Если писать в /cmd_vel напрямую, мы обойдём и
мультиплексор, и сторожа по геймпаду.

ЧЕГО ЗДЕСЬ НЕТ. Колёсной одометрии: на роботе /wheel_odometry имеет тип
Twist, то есть это скорость, а не поза, и одометрией служить не может в
принципе. Положение ведёт только зрение с ИНС.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, Substitution
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (PythonExpression, Command, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import Node, SetRemap
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from typing import List
from nav2_common.launch import RewrittenYaml


class SpeedParams(Substitution):
    """Файл параметров со скоростями из speeds:=, путь к нему.

    part='nav2' — копия agro_nav2.yaml с пределами из секции nav2;
    part='rail_server' — параметры сервера рельсов из одноимённой секции.
    Файл скоростей известен только при запуске, поэтому собирается здесь,
    а не в generate_launch_description.
    """

    def __init__(self, pkg, part):
        super().__init__()
        self.pkg, self.part = pkg, part

    def perform(self, context):
        with open(LaunchConfiguration('speeds').perform(context)) as f:
            sp = yaml.safe_load(f)
        if self.part == 'rail_server':
            out = {'rail_server': {'ros__parameters': sp['rail_server']}}
        else:
            n = sp['nav2']
            with open(os.path.join(self.pkg, 'params', 'agro_nav2.yaml')) as f:
                out = yaml.safe_load(f)
            mppi = out['controller_server']['ros__parameters']['FollowPath']
            for k in ('vx_max', 'vx_min', 'vy_max', 'wz_max'):
                mppi[k] = float(n[k])
            # Разброс выборок поворота не шире предела, иначе они обрежутся.
            mppi['wz_std'] = min(float(mppi['wz_std']), float(n['wz_max']))
            vs = out['velocity_smoother']['ros__parameters']
            vs['max_velocity'] = [float(n['vx_max']), float(n['vy_max']),
                                  float(n['wz_max'])]
            vs['min_velocity'] = [float(n['vx_min']), -float(n['vy_max']),
                                  -float(n['wz_max'])]
            bs = out['behavior_server']['ros__parameters']
            bs['max_rotational_vel'] = float(n['wz_max'])
            bs['min_rotational_vel'] = min(float(bs['min_rotational_vel']),
                                           float(n['wz_max']))
            # Здесь, а не в agro_nav2.yaml: этим файлом пользуется и симулятор.
            #
            # Карта со стенками от внешней камеры, см. ext_cam_map.py.
            #
            # КОНТУР РОБОТА ДЛЯ NAV2 — ПЯТНА КОНТАКТА КОЛЁС, А НЕ КУЗОВ. Граница
            # отмечает край площадки, и за него нельзя выезжать колесом, а кузов
            # может нависать. С контуром кузова робот не мог бы развернуться
            # дальше 0.23 м от середины двухметровой площадки. Размер:
            # оси колёс 0.3178 и 0.3554 м плюс 0.0237 м ролика под 45 градусов.
            # Запас 5 см — это ошибка, с которой мы сейчас знаем позу.
            #
            # Цена: настоящее препятствие Nav2 пропустит под нависающий кузов.
            # На площадке их нет, но при ином месте работы контур надо вернуть.
            for costmap in ('global_costmap', 'local_costmap'):
                params = out[costmap][costmap]['ros__parameters']
                params['static_layer']['map_topic'] = '/map_bounded'
                params['footprint'] = ('[[0.342, 0.379], [0.342, -0.379], '
                                       '[-0.342, -0.379], [-0.342, 0.379]]')
                params['footprint_padding'] = 0.05
        fd, path = tempfile.mkstemp(prefix=f'speeds_{self.part}_',
                                    suffix='.yaml')
        with os.fdopen(fd, 'w') as f:
            yaml.safe_dump(out, f, allow_unicode=True)
        return path


def generate_launch_description():
    pkg = get_package_share_directory('maze_nav')
    imu = LaunchConfiguration('imu')
    prof = LaunchConfiguration('profile')

    rgb = '/camera/color/image_raw'
    info = '/camera/color/camera_info'
    depth = '/camera/aligned_depth_to_color/image_raw'

    # ═══ Описание робота ═══
    # Берём описание для ЖЕЛЕЗА: без блоков Gazebo и без оптического кадра
    # камеры — его ведёт драйвер реалсенса. Отсюда же берётся связка
    # base_footprint -> camera_link, без которой одометрия не сможет
    # пересчитать движение камеры в движение робота.
    urdf = os.path.join(pkg, 'urdf', 'agro_robot_real.urdf.xacro')
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               output='screen',
               parameters=[{'robot_description': ParameterValue(
                   Command(['xacro ', urdf]), value_type=str)}])

    # ═══ Камера ═══
    #
    # ДВЕ КАМЕРЫ НА ВЫБОР, аргумент camera:=realsense|zed. Весь стек ниже
    # знает ТОЛЬКО три имени топиков, объявленных выше (rgb, info, depth),
    # и про камеру не осведомлён вовсе. Ветка ZED переименовывает свои
    # топики в эти же три, поэтому ни RTAB-Map, ни детектор кромки, ни
    # сегментация рельсов при смене камеры не меняются ни на строку.
    #
    # Форматы глубины у них разные — RealSense отдаёт 16UC1 в миллиметрах,
    # ZED 32FC1 в метрах, — но и это уже учтено: детектор различает их по
    # полю encoding, а отбор отсчётов идёт через isfinite, что ловит и
    # NaN от ZED, и нули от RealSense.
    # Потоки ИНС камеры нужны и когда она источник ориентации (imu), и
    # когда снимают угол крепления (cam_imu).
    cam_imu_on = PythonExpression(
        ["'", LaunchConfiguration('imu'), "'.lower() in ('true','1','yes')"
         " or '", LaunchConfiguration('cam_imu'),
         "'.lower() in ('true','1','yes')"])
    use_rs = PythonExpression(
        ["'", LaunchConfiguration('camera'), "' != 'zed'"])
    use_zed = PythonExpression(
        ["'", LaunchConfiguration('camera'), "' == 'zed'"])

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('realsense2_camera'), 'launch',
            'rs_launch.py')),
        launch_arguments={
            'camera_name': 'camera',
            'camera_namespace': '',
            # Живое плотное облако с текстурой. По умолчанию ВЫКЛЮЧЕНО:
            # 848x480 точек с цветом тридцать раз в секунду — это заметный
            # поток, а нужен он только чтобы посмотреть глазами, что под
            # роботом прямо сейчас.
            #
            # Карта такой текстуры не даст и не должна: мы кормим RTAB-Map
            # СВОИМ облаком, где цвет означает смысл (серое — пол, зелёное
            # — рельсы, красное — кромка), а не вид поверхности. Это
            # сознательный размен разметки на текстуру.
            'pointcloud.enable': LaunchConfiguration('cloud'),
            'align_depth.enable': 'true',
            'enable_sync': 'true',
            'depth_module.depth_profile': prof,
            'rgb_camera.color_profile': prof,
            # ИНС камеры НЕ трогаем: её забирает ядро модулями hid_sensor_*,
            # и попытка открыть модуль движения роняет весь узел драйвера.
            # Угловую скорость даёт отдельная плата.
            # СОБСТВЕННАЯ ИНС КАМЕРЫ. По умолчанию выключена: для карты
            # она не нужна, а в ядре её разбирают модули hid_sensor_*, из-за
            # чего драйвер натыкается на «Permission denied».
            #
            # Включается ради калибровки угла крепления: акселерометр
            # камеры меряет тяжесть В ЕЁ СОБСТВЕННОМ кадре, то есть даёт
            # наклон камеры напрямую, без посредников и без URDF.
            #
            # Если драйвер ругнётся на доступ — выгрузить модули ядра,
            # которые забрали прибор себе: sudo modprobe -r hid_sensor_accel_3d
            'enable_gyro': cam_imu_on,
            'enable_accel': cam_imu_on,
            # 2 — линейная интерполяция: гироскоп и акселерометр сводятся
            # в ОДИН топик /camera/imu. Без этого они идут раздельно, с
            # разными frame_id, и rtabmap постоянно сбрасывает свой буфер
            # ИНС, а фильтру ориентации их нечем связать.
            'unite_imu_method': '2',
            'initial_reset': 'false',
        }.items(),
        condition=IfCondition(use_rs))

    # ═══ Камера: ветка ZED ═══
    #
    # Переименование делает SetRemap в группе: обёртка ZED публикует под
    # своими именами, а наружу они выходят теми же тремя, что и у
    # RealSense. Глубина у ZED уже совмещена с цветом, отдельного
    # выравнивания (align_depth) не требуется.
    #
    # СВОИ ПРЕОБРАЗОВАНИЯ И ПРИВЯЗКУ ВЫКЛЮЧАЕМ. ZED умеет считать
    # собственную одометрию и публиковать map->odom, но этим у нас
    # занимается RTAB-Map. Два источника одного преобразования дают
    # рваное дерево TF и карту, которая дёргается, — мы это уже проходили
    # с двумя robot_state_publisher.
    zed = GroupAction(
        condition=IfCondition(use_zed),
        actions=[
            # ИМЕНА СНЯТЫ С ЖИВОГО УЗЛА, а не взяты из памяти. В обёртке
            # 5.5 они не такие, как в прежних выпусках: цветной кадр
            # теперь rgb/color/rect/image, а не rgb/image_rect_color.
            # Если камера перестанет доходить до RTAB-Map после
            # обновления обёртки — первым делом сверить этот список с
            # разделом «PUBLISHED TOPICS» в её логе при старте.
            SetRemap('/zed/zed_node/rgb/color/rect/image', rgb),
            SetRemap('/zed/zed_node/rgb/color/rect/camera_info', info),
            SetRemap('/zed/zed_node/depth/depth_registered', depth),
            # ПУТЬ ИЩЕТСЯ ЛЕНИВО, подстановкой, а не get_package_share_directory.
            # Слой ZED из образа убран (см. docker/Dockerfile), и пакета
            # zed_wrapper в нём нет. Обычный поиск сработал бы ПРИ СБОРКЕ
            # описания запуска — то есть при ЛЮБОМ camera:=, в том числе
            # realsense, — и весь запуск падал бы на PackageNotFoundError.
            # FindPackageShare разворачивается только когда группа реально
            # исполняется, а её держит IfCondition(use_zed).
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([
                    FindPackageShare('zed_wrapper'), 'launch',
                    'zed_camera.launch.py'])),
                launch_arguments={
                    'camera_model': 'zedm',
                    'camera_name': 'zed',
                    # РАЗРЕШЕНИЕ И ТЕМП СНИЖЕНЫ НАМЕРЕННО.
                    #
                    # По умолчанию ZED отдаёт 1920x1080 на тридцати
                    # герцах. Замерено, что с этим связка не справляется:
                    # обработка кадра в RTAB-Map занимала до 1.2 с при
                    # темпе 0.5 с, задержки доходили до 1.6 с, одометрия
                    # шла 11 Гц при кадрах 27 — то есть между двумя
                    # обработанными кадрами камера успевала уехать, и
                    # сопоставление валилось с «Not enough inliers 0/15».
                    # Каждый такой провал сбрасывает одометрию, а сброс
                    # начинает НОВУЮ карту: в рабочей памяти набралось 799
                    # узлов, не связанных между собой, и единой карты не
                    # получалось вовсе.
                    #
                    # HD720 это 1280x720 против 848x480 у RealSense —
                    # всё ещё вдвое больше, но уже посильно. Если и этого
                    # много, следующая ступень VGA (672x376).
                    'param_overrides': PythonExpression([
                        "'general.grab_resolution:=' + '",
                        LaunchConfiguration('zed_res'),
                        "' + ';general.pub_frame_rate:=' + '",
                        LaunchConfiguration('zed_fps'), "'"]),
                    'publish_tf': 'false',
                    'publish_map_tf': 'false',
                    # А ВОТ СВЯЗКУ ИНС С КОРПУСОМ ПУБЛИКОВАТЬ НАДО.
                    # Это отдельный ключ, и по умолчанию он false. Без
                    # него кадра zed_imu_link в дереве нет, хотя
                    # сообщения ИНС на него ссылаются, и одометрия
                    # отказывается её принимать:
                    #   «Dropping imu data! A valid TF between
                    #    camera_link and zed_imu_link is required»
                    # Сам узел при этом молча пишет в лог
                    # «Broadcast IMU TF: FALSE» — заметить легко только
                    # задним числом.
                    'publish_imu_tf': 'true',
                    # publish_urdf ОСТАЁТСЯ ВКЛЮЧЁННЫМ, и это не
                    # недосмотр. Сперва я его выключил, рассудив, что
                    # описание камеры нам ни к чему: своё есть. Узел
                    # после этого вставал на «Starting Positional
                    # Tracking / Waiting for valid static
                    # transformations» и кадры не публиковал вовсе —
                    # привязка ждёт преобразований, которые публикует
                    # именно этот издатель.
                    #
                    # Выключены только publish_tf и publish_map_tf:
                    # odom->base и map->odom дают rgbd_odometry и
                    # RTAB-Map, а два источника одного преобразования
                    # рвут дерево TF.
                    'publish_urdf': 'true',
                }.items()),
            # СВЯЗКА С РОБОТОМ. Узел ZED публикует свою цепочку кадров
            # (zed_camera_link -> ... -> zed_left_camera_frame_optical), но
            # её корень ни к чему не прицеплен: для TF это отдельное
            # дерево. RTAB-Map не смог бы пересчитать глубину в кадр
            # робота и отказался бы работать вовсе.
            #
            # ГЕОМЕТРИЯ ЗДЕСЬ ЗАГЛУШКА — нули. ZED встаёт ровно туда, где
            # в URDF стоит RealSense, вместе с его наклоном 50.1° и
            # высотой 723 мм. Это заведомо неверно: у камер разные
            # габариты и разное положение оптического центра. Для
            # проверки «есть ли картинка и облако» годится, ездить по
            # такой карте НЕЛЬЗЯ.
            #
            # Когда крепление измерят, числа ставятся сюда: смещение в
            # метрах и поворот в радианах от camera_link к zed_camera_link.
            Node(package='tf2_ros', executable='static_transform_publisher',
                 name='zed_mount', output='log',
                 arguments=['--frame-id', 'camera_link',
                            '--child-frame-id', 'zed_camera_link',
                            '--x', '0', '--y', '0', '--z', '0',
                            '--roll', '0', '--pitch', '0', '--yaw', '0']),
        ])

    # ═══ ИНС ═══
    #
    # Источник — СОБСТВЕННАЯ ИНС КАМЕРЫ. Раньше здесь был MPU6050 на Pico,
    # он удалён: датчик внутри D435i меряет наклон САМОЙ КАМЕРЫ, то есть
    # ровно ту величину, которая нужна подгонке плоскости, и размечает его
    # теми же часами, что кадры глубины. Плата на корпусе давала наклон
    # корпуса и метку времени, поставленную хостом при приёме по USB.
    #
    # Если драйвер не сможет открыть модуль движения — ядро забрало прибор
    # себе: sudo modprobe -r hid_sensor_accel_3d hid_sensor_gyro_3d
    madgwick = Node(package='imu_filter_madgwick',
                    executable='imu_filter_madgwick_node',
                    name='imu_filter', output='screen',
                    condition=IfCondition(imu),
                    parameters=[{'use_mag': False, 'world_frame': 'enu',
                                 'publish_tf': False}],
                    # Сырые данные у камеры в /camera/imu: туда их сводит
                    # unite_imu_method выше.
                    remappings=[('imu/data_raw', '/camera/imu'),
                                ('imu/data', '/imu/data')])

    # ═══ Одометрия ═══
    # frame_id = base_footprint, а не камера: узел меряет движение камеры,
    # но обязан отдать движение РОБОТА, и пересчёт идёт через TF. Поэтому
    # ошибка в креплении камеры превращается в систематическую ошибку
    # одометрии, а не в шум.
    odom_common = dict(
        package='rtabmap_odom', executable='rgbd_odometry', output='screen',
        remappings=[('rgb/image', rgb), ('rgb/camera_info', info),
                    ('depth/image', depth), ('imu', '/imu/data')])
    # ТРИ СТЕПЕНИ СВОБОДЫ ВМЕСТО ШЕСТИ, по флагу force_2d.
    #
    # Робот ездит по ровному настилу, и физически у него три степени
    # свободы: x, y и курс. Зрение же оценивает все шесть, и три лишние —
    # шум, который НАКАПЛИВАЕТСЯ. Замерено в симуляторе: крен 3.5 и тангаж
    # 5.6 градуса за сорок секунд езды по ровному полу, при истинных нулях.
    #
    # На живом роботе это проявилось иначе и больнее. Порог пола у
    # RTAB-Map — три сантиметра (Grid/MaxGroundHeight ниже). Когда карта
    # наклоняется, дальние части ровного пола поднимаются выше порога и
    # становятся ПРЕПЯТСТВИЯМИ: костмап закрашивался непроезжим там, где
    # робот только что проехал. Заодно переставала выделяться кромка — она
    # публикуется приподнятой, но на фоне поднявшегося пола терялась.
    #
    # Расплата: настоящие наклоны корпуса (подвеска при разгоне, ступенька
    # на рельсах) в оценку не попадут. Для заезда это не опасно — там крен
    # проверяется ПО ИНС напрямую, а не по одометрии.
    force_2d = ParameterValue(LaunchConfiguration('force_2d'), value_type=str)

    odom_params = {
        'Reg/Force3DoF': force_2d,
        'frame_id': 'base_footprint',
        'approx_sync': True,
        'publish_tf': True,
        # СБРОС ОДОМЕТРИИ ПОСЛЕ ПЕРВОГО ЖЕ НЕСОПРОВОЖДЁННОГО КАДРА.
        #
        # Единица — самая строгая настройка из возможных: потеряли
        # сопровождение на одном кадре, и одометрия перезапускается с нуля,
        # а RTAB-Map заводит новую карту. Смысл в том, чтобы не тащить
        # заведомо испорченную оценку: после срыва она уезжает быстрее, чем
        # успеет восстановиться.
        #
        # ЧЕМ ЭТО ПЛАТИТСЯ. Каждый сброс обнуляет кадр odom, и всё, что в
        # нём накоплено снаружи RTAB-Map, разом становится неверным — без
        # всякого признака. Для накопленного слоя рельсов это означает не
        # плавный дрейф, а скачок.
        #
        # ЕСЛИ СТАНЕТ ПЛОХО — поднять до 2-3: тогда одиночный плохой кадр
        # сброса не вызовет, а настоящий срыв всё равно будет пойман.
        # Признак, что пора: в журнале rtabmap растёт номер карты, а слой
        # рельсов рвётся на несовпадающие куски. Значение оставлено
        # единицей осознанно — на прогонах 10 октября 2026 сбросов было
        # немного.
        'Odom/ResetCountdown': '1',
        # Ниже умолчания (20): на однообразном настиле признаков мало, и с
        # 20 срывы шли чаще, чем того стоила их надёжность.
        'Vis/MinInliers': '15',
    }
    odom_imu = Node(**odom_common, condition=IfCondition(imu),
                    parameters=[dict(odom_params, wait_imu_to_init=True)])
    odom_plain = Node(**odom_common, condition=UnlessCondition(imu),
                      parameters=[dict(odom_params, wait_imu_to_init=False)])

    # ═══ SLAM ═══
    # ═══ SLAM ═══
    # Два варианта, и разница принципиальная.
    #
    # Без детектора обрыва RTAB-Map строит сетку занятости сам из глубины.
    # Кромку площадки он при этом НЕ увидит: обрыв — это отрицательное
    # препятствие, пола там просто нет, и для сетки это неотличимо от
    # неизвестности.
    #
    # С детектором RTAB-Map перестаёт смотреть на глубину и принимает
    # готовое облако от него (subscribe_scan_cloud). В этом облаке кромка
    # уже подделана под обычное препятствие — поднята на виртуальную
    # высоту, — и попадает в карту красным. Ровно так это и работало в
    # симуляторе.
    # Стирать ли базу на старте.
    #
    # По умолчанию да: при отладке почти всегда нужна чистая карта, а
    # дописывание в старую даёт путаницу, которую потом не распутать —
    # робот стоит в одном месте, а карта помнит прошлую поездку.
    #
    # Но когда карту собирают НАРОЧНО, чтобы потом по ней ездить, стирать
    # её нельзя. Для этого delete_db:=false: тогда база, указанная в db,
    # переживёт запуск и её можно будет открыть снова.
    #
    # ВАЖНО: RTAB-Map дописывает базу по ходу, но закрывает её корректно
    # только при штатном завершении. Останавливать запуск надо Ctrl-C и
    # дождаться, пока узлы погаснут сами. Убийство через kill -9 оставит
    # базу недописанной.
    slam_common = dict(
        package='rtabmap_slam', executable='rtabmap', output='screen',
        arguments=[PythonExpression(
            ["'--delete_db_on_start' if '",
             LaunchConfiguration('delete_db'), "'.lower() in "
             "('true', '1', 'yes') else ''"])])
    slam_base = {
        # Та же мера для графа карты, см. force_2d выше. Slam2D держит
        # оптимизатор в плоскости: без него граф остаётся трёхмерным, и
        # замыкания петель снова внесут крен с тангажом, уже исправленные
        # в одометрии.
        'Reg/Force3DoF': force_2d,
        'Optimizer/Slam2D': force_2d,
        # ОЧЕРЕДИ СИНХРОНИЗАЦИИ подняты с умолчания 10.
        #
        # RTAB-Map ждёт пять входов с совпадающими метками: одометрию,
        # цвет, глубину, калибровку и облако от детектора. Облако приходит
        # позже остальных — детектор его считает, — а одометрия, как видно
        # в логе, отдаёт результат с задержкой до 0.4 с. Очередь в 10
        # кадров на 30 Гц держит всего 333 мс истории, и набор просто не
        # успевал сойтись: узел работал, но не публиковал НИЧЕГО, включая
        # преобразование map->odom. Снаружи это выглядело как «нет кадра
        # map» и неактивный Nav2, хотя причина была здесь.
        #
        # Тридцать кадров — это секунда истории, с запасом на наблюдаемые
        # задержки. Платим памятью на буферы, её достаточно.
        'topic_queue_size': 30,
        'sync_queue_size': 30,
        'frame_id': 'base_footprint',
        'subscribe_depth': True,
        'subscribe_rgb': True,
        'approx_sync': True,
        'database_path': LaunchConfiguration('db'),
        'Grid/RayTracing': 'true',
        'Rtabmap/DetectionRate': '2.0',
    }
    slam_remap = [('rgb/image', rgb), ('rgb/camera_info', info),
                  ('depth/image', depth), ('imu', '/imu/data')]

    slam_plain = Node(
        **slam_common, condition=UnlessCondition(LaunchConfiguration('dropoff')),
        parameters=[dict(slam_base,
                         **{'Grid/FromDepth': 'true',
                            'Grid/RangeMax': '4.0',
                            # Пол по нормалям: камера наклонена, и
                            # постоянный порог высоты отрезал бы дальнюю
                            # часть пола вместе с препятствиями.
                            'Grid/NormalsSegmentation': 'true',
                            'Grid/MaxGroundAngle': '45'})],
        remappings=slam_remap)

    slam_edge = Node(
        **slam_common, condition=IfCondition(LaunchConfiguration('dropoff')),
        parameters=[dict(slam_base,
                         **{'subscribe_scan_cloud': True,
                            # Сетку строим ТОЛЬКО из облака детектора.
                            'Grid/FromDepth': 'false',
                            # Облако уже в кадре камеры и уже разобрано на
                            # пол и препятствия, поэтому сегментация по
                            # нормалям тут лишняя и только мешает.
                            'Grid/NormalsSegmentation': 'false',
                            # ПОРОГ ПОЛА ПОДНЯТ С 3 ДО 15 СМ.
                            #
                            # Всё выше порога RTAB-Map считает
                            # препятствием. Три сантиметра означали, что
                            # малейший перекос карты делает дальний край
                            # ровного пола непроезжим: при остаточном
                            # наклоне 1.6 градуса пол на трёх метрах
                            # поднимается на 8 см, и костмап закрашивался
                            # фиолетовым там, где робот только что ехал.
                            #
                            # Нам от сетки нужно немногое: знать, где
                            # КРОМКА, и не пускать в неизвестность. Кромку
                            # детектор публикует приподнятой на 30 см
                            # (virtual_height), так что порог 15 см её
                            # по-прежнему ловит с двукратным запасом, а
                            # шум пола и наклон — уже нет.
                            #
                            # Расплата: настоящее препятствие ниже 15 см
                            # на настиле сеткой не заметится. Рельсы в том
                            # числе — но они и не должны быть
                            # препятствием, робот на них заезжает, а
                            # показываются они своим слоем.
                            'Grid/MaxGroundHeight': '0.15',
                            'Grid/MinGroundHeight': '-0.05',
                            'Grid/RangeMax': '3.0',
                            'Grid/Sensor': '0'})],
        remappings=slam_remap + [('scan_cloud', '/dropoff/grid_cloud')])

    # ═══ Nav2 ═══
    # МОНИТОР СТОЛКНОВЕНИЙ ВЫВЕДЕН ИЗ ЦЕПОЧКИ СКОРОСТЕЙ.
    #
    # Штатно цепочка такая: контроллер -> сглаживатель -> монитор -> робот.
    # Монитор требует живой источник облака точек и, не получив его,
    # ОСТАНАВЛИВАЕТ робота. В настройках там стоит /dropoff/grid_cloud от
    # детектора обрыва, которого на роботе может не быть вовсе, и монитор
    # глушил скорость наглухо — снаружи это выглядело как «Nav2 работает,
    # путь построен, а робот стоит».
    #
    # Поэтому монитор обходим: вход переводим на несуществующий топик,
    # выход в тупик, а сглаживатель публикует прямо в /cmd_nav. Теряем
    # автоматический останов перед препятствием, которое Nav2 проглядел;
    # последняя защита — кнопка X на геймпаде.
    nav_params = RewrittenYaml(
        source_file=SpeedParams(pkg, 'nav2'),
        root_key='', convert_types=True,
        param_rewrites={'cmd_vel_in_topic': '/collision_monitor_unused_in',
                        'cmd_vel_out_topic': '/collision_monitor_unused_out'})
    nav2 = GroupAction(
        condition=IfCondition(LaunchConfiguration('nav2')),
        actions=[
            SetRemap('cmd_vel_smoothed', '/cmd_nav_raw'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory('nav2_bringup'), 'launch',
                    'navigation_launch.py')),
                # Глушим ОДИН логгер. computeCircumscribedCost сыпет
                # ошибкой каждый такт, потому что раздувание 0.55 меньше
                # описанного радиуса 0.772 (кузов 1.22 x 0.90 плюс
                # footprint_padding 0.01). Это не поломка: Nav2 лишь
                # сообщает, что не может срезать проверку столкновений по
                # полю стоимости и проверяет весь полигон. Он и так его
                # проверяет — у CostCritic стоит consider_footprint, — а
                # поднять раздувание до 0.772 нельзя: площадка около двух
                # метров, и свободного места не осталось бы вовсе
                # (разбор у inflation_radius в agro_nav2.yaml).
                # Остальные логгеры остаются на info.
                launch_arguments={'use_sim_time': 'false',
                                  'params_file': nav_params,
                                  'use_composition': 'False',
                                  'log_level':
                                      'computeCircumscribedCost:=fatal'
                                  }.items()),
        ])
    # Без внешней камеры он просто передаёт карту дальше, поэтому условие одно:
    # костмапы Nav2 всегда читают его выход.
    map_bounds = Node(package='maze_nav', executable='ext_cam_map.py',
                      name='ext_cam_map', output='screen',
                      condition=IfCondition(LaunchConfiguration('nav2')))

    # Детектор обрыва: кромка платформы по глубине. На железе рельсов
    # может не быть вовсе — маску рельсов он берёт по желанию, и без неё
    # просто не красит ничего зелёным, а кромку находит как обычно.
    dropoff = Node(package='maze_nav', executable='dropoff_detector.py',
                   output='screen',
                   # Два параметра, слитых из разных веток. rail_accumulate
                   # привязан к legacy_rails: слой рельсов нужен только
                   # нашей реализации заезда, у rail_stage1 своя геометрия.
                   parameters=[{
                       'rail_accumulate': ParameterValue(
                           LaunchConfiguration('legacy_rails'),
                           value_type=bool),
                       'rail_graph_bind': ParameterValue(
                           LaunchConfiguration('rail_graph_bind'),
                           value_type=bool)}],
                   condition=IfCondition(LaunchConfiguration('dropoff')),
                   remappings=[('depth', depth),
                               ('camera_info', info),
                               ('dropoff', '/dropoff/points'),
                               ('grid_cloud', '/dropoff/grid_cloud'),
                               ('rails/mask', '/rails/mask')])

    # Автомат заезда. По умолчанию выключен: он СРАЗУ начинает крутить
    # робота на месте, а потом едет, и включать его вместе с картой надо
    # осознанно. Рельсы берёт из накопленного слоя, а не из карты
    # препятствий: при сегментации в 2 Гц зелёного в карте почти не
    # остаётся, и вписывание колеи садится мимо — проверено в симуляторе,
    # колея выходила 261 мм вместо 545.
    # ПОСЛЕДНИЙ УЗЕЛ ПЕРЕД РОБОТОМ. Разворачивает знак поворота и гасит
    # скорость при пропаже команд. Подробности и дата замера — в самом
    # cmd_sign.py.
    #
    # Поднимается БЕЗУСЛОВНО. Раньше условие перечисляло тех, кто пишет в
    # /cmd_nav_raw, и список пришлось бы продлевать с каждым новым
    # источником. Простаивающий ретранслятор не стоит ничего, а забытый
    # означает, что команды уходят в никуда.
    sign = Node(package='maze_nav', executable='cmd_sign.py',
                name='cmd_sign', output='screen',
                parameters=[{'angular_z_sign': ParameterValue(
                    LaunchConfiguration('wz_sign'), value_type=float)}],
                remappings=[('cmd_nav_raw', '/cmd_nav_raw'),
                            ('cmd_nav', '/cmd_nav')])

    # СЕРВЕР РЕЛЬСОВ. Поднимается ВСЕГДА и спит до вызова.
    #
    # Раньше здесь был ключ entry:=true, поднимавший однократный сценарий
    # вместе со стеком. Это была ловушка: сценарий стартовал РАНЬШЕ
    # сегментации, не находил зелёных точек и молча завершался — снаружи
    # выглядело как «заезд не едет», причём процесса в ps уже не было.
    #
    # Сервер пропустить ничего не может: он ничего не делает, пока ему не
    # отправят цель в /rail_entry или /rail_exit. Поэтому и условия у него
    # нет — простаивающий узел не стоит ничего.
    rail_server = Node(package='maze_nav', executable='rail_server.py',
                       name='rail_server', output='screen',
                       parameters=[SpeedParams(pkg, 'rail_server')],
                       condition=IfCondition(LaunchConfiguration('legacy_rails')),
                       remappings=[('odom', '/odom'), ('imu', '/imu/data'),
                                   ('obstacles', '/rails/map')])

    rviz = Node(package='rviz2', executable='rviz2', output='screen',
                condition=IfCondition(LaunchConfiguration('rviz')),
                arguments=['-d', os.path.join(pkg, 'rviz', 'nav.rviz')])

    # Узлы поиска и подъезда Влада. Поиск у него по умолчанию выключен и
    # ждёт вызова, подъезд требует явного действия.
    #
    # ЭТО ПЕРЕКЛЮЧАТЕЛЬ, А НЕ ДВА НЕЗАВИСИМЫХ ФЛАЖКА. Обе реализации
    # командуют движением через /cmd_nav_raw, и поднять обе разом значит
    # дать приводу двух хозяев. У rail_stage1 для этого есть файловая
    # блокировка (motion_lease.py), но rail_server о ней не знает, так что
    # защиты от одновременной работы нет вовсе. Поэтому включение
    # legacy_rails ГАСИТ stage1, а не добавляется к нему.
    #
    # rviz:=false передаётся ЯВНО. У вложенного запуска свой RViz со своим
    # конфигом, и собственное умолчание false у него есть — но настройки с
    # одинаковым именем НАСЛЕДУЮТСЯ от родителя, а у нас rviz=true. Из-за
    # этого открывались два окна сразу.
    _on = "'.lower() in ('true', '1', 'yes')"
    # ОБЁРНУТО В GroupAction НАРОЧНО. launch_arguments вложенного запуска
    # НЕ остаются внутри него: rviz:=false, переданный сюда, перетирал
    # наш собственный rviz=true, и окно RViz молча не открывалось — узел
    # с ложным условием ошибкой не считается и в журнал не попадает.
    # Заметно это стало только когда rail_stage1 собрали: до того весь
    # запуск падал раньше, на PackageNotFoundError. GroupAction со своей
    # областью видимости держит значение внутри.
    stage1 = GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('rail_stage1'), 'launch',
            'rail_stage1.launch.py')),
        launch_arguments={'rviz': 'false'}.items(),
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('rail_stage1'), _on,
            " and not '", LaunchConfiguration('legacy_rails'), _on])))])

    # ═══ ВНЕШНЯЯ КАМЕРА ═══
    #
    # Камера со стороны видит робота по доске ArUco и знает, где он на
    # полу, с точностью доли миллиметра. Отсюда два применения: эталон,
    # с которым сравнивается одометрия, и граница площадки — та самая,
    # которую раньше искали перепадом высоты по глубине.
    #
    # Привязка карты к полу считается ОДИН РАЗ, по стартовой позе, и
    # дальше не пересчитывается. Пересчёт на ходу сводил бы расхождение
    # к нулю по построению, и мерить стало бы нечего.
    #
    # Точка отсчёта здесь base_footprint — та же, что у одометрии. Доска
    # же стоит не в центре, и её положение записано в описании робота, в
    # кадре board_link. Аргументы board_x, board_y и board_yaw добавляются
    # к нему и нужны только для пробы, без правки описания.
    ext_cam_on = IfCondition(LaunchConfiguration('ext_cam'))
    # ТИП ЗАДАЁТСЯ ЯВНО. Значение из командной строки — строка, и launch
    # угадывает её тип сам: "0.30" станет вещественным, а "180" — ЦЕЛЫМ.
    # Узел объявляет эти параметры вещественными, и на целом падает с
    # InvalidParameterTypeException ещё до первой строки в журнале.
    def as_float(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    board = [{'board_x': as_float('board_x'),
              'board_y': as_float('board_y'),
              'board_yaw': as_float('board_yaw'),
              'board_frame': LaunchConfiguration('board_frame'),
              'base_frame': 'base_footprint'}]
    url = [{'url': LaunchConfiguration('ext_cam_url')}]
    ext_cam_nodes = [
        Node(package='maze_nav', executable='ext_cam_pose.py',
             name='ext_cam_pose', output='screen',
             condition=ext_cam_on, parameters=url),
        Node(package='maze_nav', executable='ext_cam_anchor.py',
             name='ext_cam_anchor', output='screen',
             condition=ext_cam_on, parameters=board),
        Node(package='maze_nav', executable='ext_cam_grid.py',
             name='ext_cam_grid', output='screen',
             condition=ext_cam_on, parameters=url),
        Node(package='maze_nav', executable='ext_cam_tracks.py',
             name='ext_cam_tracks', output='screen',
             condition=ext_cam_on, parameters=board),
        # Второе окно: только две траектории, вид сверху. Открывается,
        # когда включены И камера, И сам RViz.
        Node(package='rviz2', executable='rviz2', output='log',
             name='rviz_tracks',
             condition=IfCondition(PythonExpression([
                 "'", LaunchConfiguration('ext_cam'), _on,
                 " and '", LaunchConfiguration('rviz'), _on])),
             arguments=['-d', os.path.join(pkg, 'rviz',
                                           'ext_cam_tracks.rviz')]),
    ]

    return LaunchDescription([
        # Наша реализация заезда: накопленный слой рельсов в
        # dropoff_detector плюс rail_server с действиями /rail_entry и
        # /rail_exit. НЕ устаревшая — оставлена как вторая для сравнения,
        # просто основной сейчас считается rail_stage1. Включение гасит
        # stage1, см. комментарий у его подключения выше.
        DeclareLaunchArgument('legacy_rails', default_value='false',
                              description='наша реализация заезда вместо '
                                          'rail_stage1; гасит stage1'),
        DeclareLaunchArgument('rail_stage1', default_value='true', description='Load switchable map-based discovery and independent approach'),
        DeclareLaunchArgument('imu', default_value='true',
                              description='брать ориентацию с собственной '
                                          'ИНС камеры D435i'),
        DeclareLaunchArgument('zed_res', default_value='HD720',
                              description='разрешение ZED: HD2K, HD1080, '
                                          'HD720, VGA'),
        DeclareLaunchArgument('zed_fps', default_value='15.0',
                              description='темп публикации кадров ZED, Гц'),
        DeclareLaunchArgument('camera', default_value='realsense',
                              description='какая камера: realsense или zed'),
        DeclareLaunchArgument('profile', default_value='848x480x30',
                              description='на порту USB2 нужно 640x480x15'),
        DeclareLaunchArgument('db', default_value='/datasets/robot_map.db',
                              description='файл карты; /datasets смонтирован '
                                          'из datasets/ в корне проекта'),
        DeclareLaunchArgument('delete_db', default_value='true',
                              description='стирать карту на старте; false — '
                                          'продолжать в уже существующей'),
        DeclareLaunchArgument('dropoff', default_value='false',
                              description='искать кромку площадки по '
                                          'глубине; заодно переводит SLAM '
                                          'на ветку с кромкой. Отлажен на '
                                          'стенде при наклоне камеры около '
                                          '50 градусов — нынешние 49 в '
                                          'URDF как раз в этом диапазоне'),
        DeclareLaunchArgument('speeds',
                              default_value=os.path.join(pkg, 'params',
                                                         'speeds.yaml'),
                              description='скорости Nav2 и заезда, см. '
                                          'сам файл'),
        DeclareLaunchArgument('rail_graph_bind', default_value='false',
                              description='привязать слой рельсов к графу '
                                          'RTAB-Map, чтобы он не двоился '
                                          'при дрейфе и сбросе одометрии; '
                                          'разбор — у параметра в '
                                          'dropoff_detector.py'),
        DeclareLaunchArgument('cam_imu', default_value='false',
                              description='включить собственную ИНС D435i; '
                                          'нужна для калибровки угла камеры'),
        DeclareLaunchArgument('cloud', default_value='false',
                              description='живое плотное облако с камеры '
                                          'для просмотра в RViz; поток '
                                          'немалый, включать по нужде'),
        # ВКЛЮЧЕНО ПО УМОЛЧАНИЮ: запуск без флага дал наклон карты 7 градусов
        # за несколько минут езды, и пол начал размечаться препятствиями.
        DeclareLaunchArgument('force_2d', default_value='true',
                              description='держать одометрию и карту в трёх '
                                          'степенях свободы: x, y, курс. '
                                          'Крен, тангаж и высота обнуляются — '
                                          'для ровного настила это правда, а '
                                          'не упрощение'),
        DeclareLaunchArgument('nav2', default_value='false',
                              description='планировщик; скорость уходит '
                                          'в /cmd_nav'),
        DeclareLaunchArgument('wz_sign', default_value='1.0',
                              description='знак поворота перед роботом. '
                              '1.0 — без разворота: 9 октября 2026 в репе '
                              'робота кинематика приведена к REP-103 '
                              '(fl = vx - vy - lw*wz), и +wz даёт левое '
                              'вращение. -1.0 — для прошивки до того '
                              'исправления, иначе инвертор развернёт '
                              'уже верный знак обратно'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('ext_cam', default_value='false',
                              description='внешняя камера: эталон позы, '
                                          'граница площадки и сравнение '
                                          'траекторий'),
        DeclareLaunchArgument('ext_cam_url', default_value='',
                              description='адрес приложения камеры; '
                                          'пусто — поиск по mDNS'),
        DeclareLaunchArgument('board_frame', default_value='board_link',
                              description='кадр доски ArUco из описания робота'),
        DeclareLaunchArgument('board_x', default_value='0.0',
                              description='доска вперёд от board_frame, м'),
        DeclareLaunchArgument('board_y', default_value='0.0',
                              description='доска влево от board_frame, м'),
        DeclareLaunchArgument('board_yaw', default_value='0.0',
                              description='разворот доски, градусы; '
                                          '180 — если закреплена наоборот'),
        rsp, camera, zed, madgwick, odom_imu, odom_plain,
        rail_server,
        stage1,
        slam_plain, slam_edge, dropoff, nav2, map_bounds, sign, rviz,
        *ext_cam_nodes,
    ])
