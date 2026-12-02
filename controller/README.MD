# controller

Package ROS 2 untuk mengendalikan AUV/ROV dengan joystick Xbox.

## Alur Data

```
Joystick digerakkan
        |
        v
   joy_node  (package joy)
   membaca joystick, lalu publish ke topic /joy
        |
        v
 joy_controller  (package ini)
 subscribe /joy, ubah axis jadi perintah gerak
        |
        v
   topic /cmd_vel
```

## Pemetaan

| Gerakan stick | Hasil di /cmd_vel |
|---|---|
| Kiri atas/bawah | x (maju/mundur) |
| Kiri kiri/kanan | y (geser) |
| Kanan atas/bawah | depth (naik/turun) |
| Kanan kiri/kanan | yaw (putar) |

## Cara Menjalankan

```bash
cd ~/ros2_ws
colcon build --packages-select controller
source install/setup.bash
ros2 launch controller controller.launch.py
```

Cek hasil di terminal lain:

```bash
ros2 topic echo /cmd_vel
```
