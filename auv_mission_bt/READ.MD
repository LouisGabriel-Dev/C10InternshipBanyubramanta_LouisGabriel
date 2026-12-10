# AUV Banyubramanta: Safe Patrol & Return-to-Home (Turtlesim + BehaviorTree.CPP)

Simulasi misi AUV sederhana di Turtlesim dengan Behavior Tree, yang mencakup *safety gating*, pemantauan baterai, return-to-home (RTH), dan patroli dalam geofence.

- ROS 2: Jazzy
- Library: BehaviorTree.CPP v4, `behaviortree_ros2`
- Paket: `auv_mission_bt`

## 1. Struktur Paket

```
auv_mission_bt/
├── CMakeLists.txt
├── package.xml
├── src/
│   └── auv_mission_bt.cpp      # node BT + main loop (tick 20 Hz)
└── trees/
    └── auv_mission.xml         # definisi Behavior Tree
```

## 2. Prioritas Misi

| Prioritas | Fungsi | Topic / Aksi | Pena |
|---|---|---|---|
| 1 | Emergency Stop | `/emergency_stop` (`std_msgs/Bool`) | Kuning `(255,255,0)` |
| 2 | Low Battery → RTH ke `(5.5, 5.5)` | `/battery_level` (`std_msgs/Float32`), batas `<= 20.0` | Biru `(0,120,255)` |
| 3a | Geofence Recovery (`margin=2.0`) | `/turtle1/pose` | Merah `(255,0,0)` |
| 3b | Patroli | `/turtle1/cmd_vel` | Hijau `(0,255,0)` |

## 3. Struktur Behavior Tree

```
ReactiveFallback (priority_root)
├── ReactiveSequence P1_emergency_stop
│   ├── IsEmergencyStop
│   └── Sequence: SetPen(kuning) → HoldStill
├── ReactiveSequence P2_low_battery_rth
│   ├── IsBatteryLow (threshold 20.0)
│   └── Sequence:
│       SetPen(biru) → ComputeHeadingTo → {home_theta}
│       → RetryUntilSuccessful(Timeout(RotateTurtle))
│       → MoveToHome (tolerance 0.5) → HoldStill
├── ReactiveSequence P3a_geofence_recovery
│   ├── IsOutsideGeofence (margin 2.0)
│   └── Sequence:
│       SetPen(merah) → ComputeHeadingTo → {safe_theta}
│       → RetryUntilSuccessful(Timeout(RotateTurtle)) → MoveForward
└── Sequence P3b_patrol
    └── SetPen(hijau) → MoveForward
```

### Mengapa `ReactiveFallback` + `ReactiveSequence`?

- Setiap tick, tree dievaluasi ulang dari prioritas tertinggi. Kondisi darurat selalu dicek lebih dulu.
- Jika cabang prioritas tinggi menjadi aktif, cabang di bawahnya otomatis di-**halt**. Untuk `RotateTurtle` (action), halt ini membatalkan goal (**preempt**).
- Jika kondisi kembali normal (misalnya `emergency_stop=false`), cabang tersebut gagal dan kontrol turun ke prioritas berikutnya tanpa restart program.
- `HoldStill` mengirim `cmd_vel` nol terus-menerus dan tidak pernah selesai (RUNNING), sehingga wahana tetap diam sampai kondisinya berubah.

## 4. Node Kustom

| Node | Jenis | Fungsi |
|---|---|---|
| `IsEmergencyStop` | `RosTopicSubNode<Bool>` | SUCCESS jika `true`. Default `false`. |
| `IsBatteryLow` | `RosTopicSubNode<Float32>` | SUCCESS jika baterai `<= threshold`. Default `100.0`. |
| `RotateTurtle` | `RosActionNode<RotateAbsolute>` | Rotasi ke `theta`. Dibatalkan saat halt. |
| `SetPen` | `RosServiceNode<SetPen>` | Mengubah warna pena. |
| `HoldStill` | `StatefulActionNode` | Mengirim kecepatan nol, RUNNING. |
| `MoveForward` | `StatefulActionNode` | Maju dengan kecepatan konstan, RUNNING. |
| `IsOutsideGeofence` | `SyncActionNode` | SUCCESS jika pose di luar `[margin, 11.0889 - margin]`. |
| `ComputeHeadingTo` | `SyncActionNode` | Menghitung `atan2` ke target, menulis ke Blackboard. |
| `MoveToHome` | `StatefulActionNode` | Maju ke home, SUCCESS saat jarak `< 0.5`. |

## 5. Instalasi dan Build

```bash
# dependensi
sudo apt update
sudo apt install -y ros-jazzy-turtlesim ros-jazzy-behaviortree-cpp

# workspace
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/BehaviorTree/BehaviorTree.ROS2.git
ros2 pkg create --build-type ament_cmake auv_mission_bt
mkdir -p auv_mission_bt/trees
# salin CMakeLists.txt, package.xml, src/auv_mission_bt.cpp, trees/auv_mission.xml

# build
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to auv_mission_bt
source install/setup.bash
```

## 6. Menjalankan

```bash
# Terminal 1
source /opt/ros/jazzy/setup.bash
ros2 run turtlesim turtlesim_node

# Terminal 2
source ~/ros2_ws/install/setup.bash
ros2 run auv_mission_bt auv_mission_bt
```

## 7. Skenario Pengujian

Jalankan dari terminal ketiga (`source ~/ros2_ws/install/setup.bash` dulu).

| # | Perintah | Hasil yang diharapkan |
|---|---|---|
| 1 | `ros2 service call /turtle1/teleport_absolute turtlesim/srv/TeleportAbsolute "{x: 10.2, y: 5.5, theta: 0.0}"` | Pena merah, berbalik ke tengah, maju sampai masuk geofence, lalu pena hijau dan patroli. |
| 2 | `ros2 topic pub --once /battery_level std_msgs/msg/Float32 "{data: 15.0}"` | Pena biru, menuju `(5.5, 5.5)`, berhenti saat jarak `< 0.5`. |
| 3 | `ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "{data: true}"` | Berhenti seketika, rotasi dibatalkan, pena kuning. |
| 4a | `ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "{data: false}"` | Lanjut sesuai prioritas berikutnya (RTH jika baterai masih rendah). |
| 4b | `ros2 topic pub --once /battery_level std_msgs/msg/Float32 "{data: 80.0}"` | Kembali ke patroli, pena hijau. |

## 8. Troubleshooting

| Masalah | Solusi |
|---|---|
| `Package 'behaviortree_cpp' not found` | `sudo apt install ros-jazzy-behaviortree-cpp` |
| `behaviortree_ros2` tidak ditemukan | Clone `BehaviorTree.ROS2` ke `src/`, lalu build dengan `--packages-up-to`. |
| Build gagal karena paket lain di workspace (misalnya `interfaces`) | Gunakan `--packages-up-to auv_mission_bt`, atau beri file `COLCON_IGNORE` di paket yang bermasalah. |
| `ros2 run` tidak menemukan paket | Jalankan `source ~/ros2_ws/install/setup.bash`. |
| Kura-kura diam, menunggu server | Pastikan `turtlesim_node` sudah berjalan sebelum `auv_mission_bt`. |
| `rosdep: command not found` | Tidak wajib. Lewati, atau `sudo apt install python3-rosdep2`. |

## 9. Catatan Desain

- Nilai terakhir baterai dan emergency disimpan di dalam node, sehingga tetap valid walaupun pesan hanya dikirim sekali (`--once`).
- `RotateTurtle` dibungkus decorator bawaan BT.CPP (`Timeout` dan `RetryUntilSuccessful`) agar rotasi yang macet tidak menggantung selamanya.
- Arah ke home (`{home_theta}`) dihitung dari `/turtle1/pose` oleh `ComputeHeadingTo`, lalu dibaca `RotateTurtle` lewat Blackboard.
